"""A session-lifetime owner of the dual-PVCAM camera worker pool.

Two physical Kinetix/PVCAM cameras crash the whole process (native
``pvcam64.dll`` exception ``0xc0000409`` / ``STATUS_STACK_BUFFER_OVERRUN``) when
both cameras' driver calls happen concurrently in one OS process -- a
thread-safety bug inside the vendor's compiled driver. The existing fix (see
:mod:`~pymmcore_gui.asi_z_stack.worker_pool`/:mod:`~pymmcore_gui.asi_z_stack.
camera_worker`) gives each physical camera its own OS subprocess, so a driver
crash can't corrupt the other camera / the main GUI process.

That mechanism used to be spawned fresh for every hardware-triggered MDA run
and torn down afterward. Worker spawn + PVCAM device init is bench-measured at
~3-4s *per worker* (see :class:`~pymmcore_gui.asi_z_stack.common.
HardwareConstants`'s docstring comment), which makes spawn-per-use unusable
for Live mode (toggled on/off far more often than an MDA run is started).
:class:`CameraWorkerService` instead spawns the two worker processes **once**,
keeps them alive for the whole program lifetime, and lets Live, Snap, and MDA
all share the one persistent pool as mutually-exclusive clients.

Because a physical camera can only be open in one OS process at a time
(driver exclusivity -- the same reason the old per-MDA handoff unloaded the
cameras from the main process first), once this service is active Camera-1/
Camera-2 are essentially never loaded in the main process's ``CMMCorePlus``
again. :func:`~pymmcore_gui._multi_camera_handler.physical_camera_labels`
falls back to this service's static camera-label list so the rest of the app
doesn't need to know the difference.

Threading invariant, load-bearing, read this before touching any method
below: ``self._lock`` is only ever held for short, non-blocking reads/writes
of ``self._state``/``self._pool``/``self._live_thread`` -- **never** held
across a blocking pool call (``arm_all``, ``iter_frames``, ``stop_all``) or a
``Thread.join()``. Holding it across a join is a real deadlock: the Live
drain thread's own ``finally`` block needs the same lock to record that it
has stopped, and if the joining thread is still holding the lock while
blocked in ``.join()``, neither thread can ever proceed.
"""

from __future__ import annotations

import logging
import threading
from dataclasses import dataclass
from enum import Enum, auto
from typing import TYPE_CHECKING, ClassVar

from pymmcore_plus._logger import logger as _pmp_logger
from PyQt6.QtCore import QObject, QTimer, pyqtSignal
from superqt.utils import create_worker

from pymmcore_gui._exceptions import report_background_exception
from pymmcore_gui.epi._mode import EpiModeRefusal, ScopeMode, current_mode

from .camera_handoff import (
    CameraHandoffSnapshot,
    release_cameras_for_workers,
    reload_cameras_after_handoff,
)
from .camera_worker import CameraWorkerConfig
from .commit_headroom import available_commit_bytes, format_gib, process_private_bytes
from .common import HardwareConstants
from .worker_pool import (
    CameraCommitExhaustedError,
    CameraWorkerHandle,
    CameraWorkerPool,
    CameraWorkersDeadError,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping, Sequence

    import numpy as np
    from pymmcore_plus import CMMCorePlus

    from .camera_handoff import PropertyInfo

logger = logging.getLogger(__name__)

#: Interval of the worker health log line (see CameraWorkerService._health_tick).
_HEALTH_INTERVAL_MS = 60_000

#: _health_tick reports one sticky warning when the system's available commit
#: (RAM + page file) drops below the low mark, and re-arms it only once it has
#: risen above the high mark.
_COMMIT_WARN_LOW_BYTES = 16 * 1024**3
_COMMIT_WARN_REARM_BYTES = 32 * 1024**3

#: Recovery wait (s) for ``_recover_pool`` calls made on the GUI thread
#: (Live start, Snap): short, so a hung worker stalls the GUI for the arm
#: timeout plus this, not plus ``worker_shutdown_timeout_s``.
_GUI_RECOVERY_TIMEOUT_S = 3.0


class LowSystemCommitWarning(RuntimeError):
    """The system is close to running out of commit (RAM + page file)."""

    persistent_notice = True


def has_camera(mmc: CMMCorePlus) -> bool:
    """Whether Snap/Live have a camera to act on.

    ``mmc.getCameraDevice()`` is ``""`` once the service has released the
    cameras (unloading the current camera clears the Core camera role), so a
    plain truthiness check on it would leave Snap/Live disabled for the whole
    session on the worker-owned rig.

    Parameters
    ----------
    mmc : CMMCorePlus
        The main-process core.
    """
    return bool(mmc.getCameraDevice()) or CameraWorkerService.get_active() is not None


@dataclass
class WorkerConfigGroup:
    """A config group that touches a device the main process no longer has.

    Captured by :meth:`CameraWorkerService.begin_release` while every device
    is still loaded, then deleted from the main-process core: once a
    referenced device is unloaded, ``getCurrentConfig``/``setConfig`` on the
    group raise ``No device with label ...``, which takes down every
    consumer that walks all groups (the Config Groups widget, MDA summary
    metadata). Presets are applied through
    :meth:`CameraWorkerService.apply_worker_config` instead.
    """

    #: preset name -> ordered (device, property, value) settings.
    presets: dict[str, tuple[tuple[str, str, str], ...]]
    #: The preset in effect at release time ("" if none matched), then
    #: whatever apply_worker_config last applied.
    current: str


def _detach_unloadable_config_groups(
    mmc: CMMCorePlus, released: set[str]
) -> dict[str, WorkerConfigGroup]:
    """Capture and delete every config group that references a *released* device.

    Must run while the *released* devices are still loaded (for
    ``getCurrentConfig``).

    Parameters
    ----------
    mmc : CMMCorePlus
        The main-process core.
    released : set[str]
        Labels of every device about to be unloaded from *mmc*.
    """
    groups: dict[str, WorkerConfigGroup] = {}
    for group in mmc.getAvailableConfigGroups():
        presets = {
            str(preset): tuple(
                (dev, prop, val) for dev, prop, val in mmc.getConfigData(group, preset)
            )
            for preset in mmc.getAvailableConfigs(group)
        }
        if not any(dev in released for s in presets.values() for dev, _, _ in s):
            continue
        try:
            current = str(mmc.getCurrentConfig(group))
        except Exception:
            current = ""
        groups[str(group)] = WorkerConfigGroup(presets=presets, current=current)
    for name in groups:
        mmc.deleteConfigGroup(name)
    return groups


class CameraWorkerServiceState(Enum):
    """See :class:`CameraWorkerService`'s state-machine summary."""

    #: No service is registered for this session (demo/single-camera/non-ASI
    #: config, or the active service was shut down).
    INACTIVE = auto()
    #: Camera labels/geometry are known (cameras released from the main
    #: process) but the worker processes haven't finished spawning yet.
    SPAWNING = auto()
    #: Pool is up and idle -- Live/Snap/MDA/ROI may all be used.
    IDLE = auto()
    LIVE = auto()
    MDA = auto()


class CameraWorkerService(QObject):
    """Owns one persistent :class:`CameraWorkerPool` for the whole session.

    Registered via a class-level slot (:meth:`get_active`) so free functions
    without a direct reference (e.g. :func:`~pymmcore_gui._multi_camera_handler.
    physical_camera_labels`) can still reach the active instance. Returns
    ``None`` for demo/single-camera/non-ASI configs -- every call site's
    "inactive" branch is exactly today's unchanged, pre-worker-service code
    path.

    Snap is deliberately not a persisted state: it's a short, synchronous
    operation (``IDLE -> busy -> IDLE`` inline within :meth:`snap`) rather
    than something other code needs to observe or react to mid-flight.
    """

    _active: ClassVar[CameraWorkerService | None] = None

    #: False for this OPM service: its camera operations are refused while the app
    #: is in EPI mode (the OPM cameras are idle then, see ``_refuse_in_epi``). A
    #: subclass that serves EPI (the Orca service) sets it True.
    _ALLOW_IN_EPI: ClassVar[bool] = False

    #: (camera_label, slice_idx, frame, camera_metadata, images_remaining).
    #: Emitted for both Live streaming (from the background drain thread,
    #: relying on Qt's auto-queued cross-thread connection to marshal onto
    #: the GUI thread) and Snap (emitted directly from the GUI thread, inside
    #: :meth:`snap`) -- one signal, one consumer
    #: (``NDVViewersManager._on_worker_frame``) for both, since both just
    #: mean "display this frame for this camera." frame/camera_metadata are
    #: typed ``object`` (not ``np.ndarray``/``dict`` directly) for
    #: guaranteed-safe PyQt signal marshaling.
    frameReady = pyqtSignal(str, int, object, object, int)
    #: (group, preset) after apply_worker_config succeeds.
    workerConfigChanged = pyqtSignal(str, str)
    #: A structural edit changed the set of worker config groups/presets
    #: (define/delete/rename); not emitted by apply_worker_config.
    workerConfigGroupsChanged = pyqtSignal()
    #: New Snap/Live exposure (ms) after set_exposure succeeds.
    exposureChanged = pyqtSignal(float)
    liveStateChanged = pyqtSignal(bool)
    #: ``(camera_label)`` -- that camera's hardware ROI changed (see set_roi).
    roiChanged = pyqtSignal(str)
    liveErrored = pyqtSignal(str)
    #: Internal: "camera_label has a new latest Live frame waiting." Carries
    #: no pixel data -- see _run_live_drain for why.
    _liveFrameAvailable = pyqtSignal(str)

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._lock = threading.Lock()
        self._state = CameraWorkerServiceState.INACTIVE
        self._pool: CameraWorkerPool | None = None
        self._snapshot: CameraHandoffSnapshot | None = None
        self._worker_config_groups: dict[str, WorkerConfigGroup] = {}
        self._live_thread: threading.Thread | None = None
        #: Latest undelivered Live frame per camera, written by the drain
        #: thread and consumed on the GUI thread. Guarded by self._lock.
        self._latest_live: dict[str, tuple[int, object, object, int]] = {}
        self._liveFrameAvailable.connect(self._deliver_live_frame)
        self.hw = HardwareConstants()
        self._mmc: CMMCorePlus | None = None
        #: Periodic worker health line; started once the pool is ready.
        self._health_timer = QTimer(self)
        self._health_timer.setInterval(_HEALTH_INTERVAL_MS)
        self._health_timer.timeout.connect(self._health_tick)
        #: Labels of dead workers already reported by _health_tick.
        self._reported_dead: set[str] = set()
        #: True while the low-commit warning has been shown and not yet re-armed.
        self._commit_warned = False
        #: Exposure read from the main-process core once, in begin_release,
        #: while a camera was still loaded there -- a best-effort fallback
        #: for code that would otherwise call the now-cameraless main-process
        #: core's getExposure() (e.g. engine.py's per-sequence exposure
        #: default when a sequence omits it). Not kept live-updated.
        self.last_known_exposure_ms: float = 10.0
        #: Current hardware ROI per camera, full-sensor ``(x, y, w, h)``;
        #: kept in sync by set_roi. See roi().
        self._roi: dict[str, tuple[int, int, int, int]] = {}

    # ------------------------------------------------------------------
    # Registry
    # ------------------------------------------------------------------

    @classmethod
    def get_active(cls) -> CameraWorkerService | None:
        """Return the session's service iff it has ever completed ``begin_release``.

        Returns non-``None`` from the moment camera labels/geometry are known
        (``SPAWNING``), not only once the pool is fully ``IDLE`` -- callers
        that only need :attr:`camera_labels`/:attr:`geometry` (e.g. eager
        preview-dock creation at startup) work correctly even while workers
        are still spawning; callers that need the pool itself must check
        :attr:`state`.
        """
        return cls._active

    # ------------------------------------------------------------------
    # Read-only info
    # ------------------------------------------------------------------

    @property
    def state(self) -> CameraWorkerServiceState:
        """Current state, one of :class:`CameraWorkerServiceState`'s members."""
        return self._state

    @property
    def camera_labels(self) -> tuple[str, ...]:
        """The physical camera labels this service owns, or ``()`` if inactive."""
        return self._snapshot.camera_labels if self._snapshot is not None else ()

    @property
    def geometry(self) -> CameraHandoffSnapshot | None:
        """Cached image/camera geometry captured once at :meth:`begin_release`."""
        return self._snapshot

    @property
    def worker_config_groups(self) -> dict[str, WorkerConfigGroup]:
        """Config groups moved off the main-process core at :meth:`begin_release`."""
        return self._worker_config_groups

    def released_device_properties(self) -> dict[str, dict[str, PropertyInfo]]:
        """Property metadata of every released device, captured at release time.

        Returns
        -------
        dict[str, dict[str, PropertyInfo]]
            Device label -> property name -> metadata; ``{}`` when there is no
            snapshot.
        """
        if self._snapshot is None:
            return {}
        return self._snapshot.device_properties

    def roi(self, camera_label: str) -> tuple[int, int, int, int]:
        """*camera_label*'s current hardware ROI, ``(x, y, w, h)`` on the sensor.

        Frames from a cropped camera are only ``w`` x ``h``; anything stored
        in full-sensor coordinates (spectral regions, overlays) has to be
        shifted by ``(x, y)`` to land on them.
        """
        if camera_label in self._roi:
            return self._roi[camera_label]
        return self.full_frame_roi(camera_label)

    def full_frame_roi(self, camera_label: str) -> tuple[int, int, int, int]:
        """The uncropped ROI -- the geometry the workers' frame slots hold."""
        snap = self._snapshot
        if snap is None:
            raise RuntimeError("Camera worker service is not active.")
        return (0, 0, snap.image_width, snap.image_height)

    def frame_size(self, camera_label: str) -> tuple[int, int]:
        """``(width, height)`` of *camera_label*'s frames at its current ROI."""
        _x, _y, w, h = self.roi(camera_label)
        return w, h

    def camera_timing(self) -> dict[str, dict[str, str]]:
        """Each camera's timing properties from its most recent arm.

        Empty per camera until it has been armed once (Snap, Live or MDA) --
        PVCAM only reports readout/clearing times after an acquisition setup.
        """
        with self._lock:
            pool = self._pool
        return pool.camera_timing() if pool is not None else {}

    # ------------------------------------------------------------------
    # Startup (see _main_window.py::_on_system_config_loaded)
    # ------------------------------------------------------------------

    def begin_release(self, mmc: CMMCorePlus, hw: HardwareConstants) -> bool:
        """Gate-check and release Camera-1/2 from *mmc*, synchronously.

        Must be called at the very top of ``_on_system_config_loaded``,
        before any other ``systemConfigurationLoaded`` listener runs
        (guaranteed by connection order -- ``MicroManagerGUI`` connects that
        handler first, in ``__init__``). This ordering is what lets every
        other listener that needs camera labels (``MultiCameraHandler.
        sequenceStarted``, ``NDVViewersManager.create_default_camera_previews``,
        etc.) source them from this service instead of needing the cameras
        still loaded in-process at their own call time.

        Returns ``False`` (a no-op) for demo/single-camera/non-ASI configs.
        Defensively shuts down any still-active previous state first, in case
        a reload reached here without going through :meth:`prepare_for_reload`
        (e.g. a config loaded from the embedded console or Config Wizard).
        """
        if self._state is not CameraWorkerServiceState.INACTIVE:
            self.shutdown()

        from pymmcore_gui._multi_camera_handler import physical_camera_labels

        from .asi_controller import asi_zstack_hardware_available

        # Gated purely on the same condition MicroManagerGUI._register_mda_engine
        # uses to install ASISPIMEngine -- NOT on camera count. The old
        # per-MDA handoff this replaces was also never camera-count-gated
        # (one worker per camera, for however many are configured -- see
        # engine.py's _handoff_to_workers history); keeping the two gates in
        # lockstep here avoids a split-brain state where ASISPIMEngine is
        # installed but no worker service exists to hand its cameras to
        # (which would happen for a hypothetical single-camera ASI rig if
        # this required exactly 2 cameras).
        labels = physical_camera_labels(mmc)
        if not asi_zstack_hardware_available() or not labels or not all(labels):
            return False

        self.hw = hw
        self._mmc = mmc
        try:
            self.last_known_exposure_ms = mmc.getExposure()
        except Exception:
            pass
        # Everything release_cameras_for_workers is about to unload: the
        # physical cameras plus the Multi Camera composite (when it's the
        # Core camera). Groups referencing any of them must come off the core
        # first -- see WorkerConfigGroup.
        released = set(labels)
        if len(labels) > 1 and (role := mmc.getCameraDevice()):
            released.add(role)
        self._worker_config_groups = _detach_unloadable_config_groups(mmc, released)
        self._snapshot = release_cameras_for_workers(mmc, hw)
        self._roi = {
            label: cam.roi
            for label, cam in self._snapshot.per_camera.items()
            if cam.roi is not None
        }
        # What the workers will actually start with (their Exposure property
        # is restored from this snapshot), rather than the composite's value.
        for cam in self._snapshot.per_camera.values():
            try:
                self.last_known_exposure_ms = float(cam.property_values["Exposure"])
                break
            except (KeyError, ValueError):
                continue
        with self._lock:
            self._state = CameraWorkerServiceState.SPAWNING
        type(self)._active = self
        return True

    def spawn_async(self, on_ready: Callable[[], None] | None = None) -> None:
        """Spawn the worker processes on a background thread (the slow half).

        No-op (calls *on_ready* immediately) if :meth:`begin_release` wasn't
        satisfied for the current config -- keeps the caller's chaining
        simple regardless of which rig is loaded. *on_ready* runs on the GUI
        thread either way (``superqt.utils.create_worker``'s signals are
        auto-queued back to the thread that created the worker).
        """
        snapshot = self._snapshot
        if snapshot is None:
            if on_ready is not None:
                on_ready()
            return

        hw = self.hw

        def _spawn() -> CameraWorkerPool:
            workers = [
                self._build_worker_handle(label) for label in snapshot.camera_labels
            ]
            pool = CameraWorkerPool(workers)
            try:
                pool.spawn_all(ready_timeout=hw.worker_ready_timeout_s)
            except BaseException:
                self._abandon_spawned_pool(pool)
                raise
            return pool

        def _on_finished(pool: object) -> None:
            with self._lock:
                self._pool = pool  # type: ignore[assignment]
                self._state = CameraWorkerServiceState.IDLE
            self._reported_dead.clear()
            self._health_timer.start()
            logger.info(
                f"Persistent camera worker pool ready: {snapshot.camera_labels}."
            )
            if on_ready is not None:
                on_ready()

        def _on_errored(exc: BaseException) -> None:
            logger.error("Failed to start persistent camera worker pool.", exc_info=exc)
            type(self)._active = None
            with self._lock:
                self._state = CameraWorkerServiceState.INACTIVE
            self._snapshot = None
            try:
                self._on_spawn_failed(exc)
            except Exception:
                logger.exception("Spawn-failure hook failed.")
            if self._mmc is not None:
                try:
                    reload_cameras_after_handoff(self._mmc, hw, snapshot)
                except Exception:
                    logger.exception(
                        "Also failed to reload cameras after a failed worker spawn."
                    )
            if on_ready is not None:
                on_ready()

        worker = create_worker(_spawn, _start_thread=True)
        worker.returned.connect(_on_finished)
        worker.errored.connect(_on_errored)

    def _abandon_spawned_pool(self, pool: CameraWorkerPool) -> None:
        """Handle a ``spawn_all`` that raised (spawn thread).

        The OPM service does nothing (as before); a subclass may stop the
        half-started workers.
        """

    def _on_spawn_failed(self, exc: BaseException) -> None:
        """Handle a failed spawn (GUI thread; the state is already ``INACTIVE``).

        The OPM service does nothing here (the failure is only logged); a
        subclass may tell the user.
        """

    def _live_stall_timeout_s(self) -> float:
        """Seconds without a frame before the Live drain gives up."""
        return 5.0

    def _build_worker_handle(self, label: str) -> CameraWorkerHandle:
        snapshot = self._snapshot
        assert snapshot is not None
        cam = snapshot.per_camera.get(label)
        return CameraWorkerHandle(
            camera_label=label,
            config=CameraWorkerConfig(
                camera_label=label,
                adapter_device_name=label,
                property_snapshot=cam.property_values if cam else {},
                roi=cam.roi if cam else None,
                circular_buffer_mb=self.hw.worker_circular_buffer_mb,
                live_max_fps=self.hw.live_max_fps,
            ),
            height=snapshot.image_height,
            width=snapshot.image_width,
            dtype=snapshot.dtype_str,
            n_slots=self.hw.frame_ring_slots_per_camera,
        )

    # ------------------------------------------------------------------
    # Config-reload hazard
    # ------------------------------------------------------------------

    @classmethod
    def prepare_for_reload(cls, mmc: CMMCorePlus) -> None:
        """Tear down the active service, if any, before a system-config reload.

        Must be called before ``mmc.loadSystemConfiguration(...)`` whenever a
        persistent service might be active -- pymmcore-plus has no pre-load
        event, and a new config's ``initializeDevice`` for the same
        Camera-1/2 labels will fail if a previous session's workers still
        hold those PVCAM handles open (driver exclusivity). Raises if an MDA
        is currently running (mirrors ``MicroManagerGUI.
        _confirm_close_with_running_mda``'s own refusal) rather than
        silently tearing down mid-acquisition -- the caller should surface
        this to the user instead of proceeding with the reload.
        """
        svc = cls._active
        if svc is None:
            return
        if mmc.mda.is_running():
            raise RuntimeError(
                "Cannot reload the system configuration while an MDA is "
                "running. Stop or wait for the current acquisition to "
                "finish first."
            )
        svc.shutdown()

    # ------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------

    def shutdown(self, timeout: float | None = None) -> None:
        """Stop Live (if running) and tear down every worker process.

        Safe to call more than once, and when nothing is active. Stops Live
        and joins its drain thread *before* tearing down the pool -- see the
        module docstring's threading invariant for why that order matters.
        """
        self._health_timer.stop()
        self.stop_live(timeout=timeout)
        with self._lock:
            pool = self._pool
            self._pool = None
            was_active = self._state is not CameraWorkerServiceState.INACTIVE
            self._state = CameraWorkerServiceState.INACTIVE
        self._snapshot = None
        self._worker_config_groups = {}
        if type(self)._active is self:
            type(self)._active = None
        if pool is not None:
            try:
                pool.shutdown_all(
                    timeout=timeout
                    if timeout is not None
                    else self.hw.worker_shutdown_timeout_s
                )
            except Exception:
                logger.error(
                    "Error shutting down persistent camera worker pool.",
                    exc_info=True,
                )
        if was_active:
            logger.info("Persistent camera worker service shut down.")

    # ------------------------------------------------------------------
    # Liveness
    # ------------------------------------------------------------------

    def check_workers_alive(self) -> None:
        """Raise :class:`CameraWorkersDeadError` if any worker process is dead.

        Dead workers are never respawned (a native PVCAM crash may leave the
        driver unusable), so refuse clearly instead of failing later with a
        generic arm error. No-op when there is no pool. Logs one error line.
        """
        with self._lock:
            pool = self._pool
        if pool is None:
            return
        dead = pool.dead_workers()
        if not dead:
            return
        _pmp_logger.error(
            "Camera worker(s) dead, refusing: "
            + ", ".join(f"{label} (exit code {code})" for label, code in dead)
        )
        raise CameraWorkersDeadError(dead)

    def _health_tick(self) -> None:
        """Log one worker health line; report newly dead workers once. Never raises."""
        try:
            with self._lock:
                pool = self._pool
                state = self._state
            if pool is None:
                return
            parts = []
            for worker in pool.workers:
                process = worker.process
                if worker.is_dead():
                    parts.append(
                        f"{worker.camera_label} DEAD "
                        f"exitcode={getattr(process, 'exitcode', None)}"
                    )
                else:
                    parts.append(
                        f"{worker.camera_label} alive "
                        f"pid={getattr(process, 'pid', None)}"
                    )
            commit_free = available_commit_bytes()
            logger.info(
                f"camera workers: state={state.name} "
                + ", ".join(parts)
                + f"; main private={format_gib(process_private_bytes())}"
                + f", system commit available={format_gib(commit_free)}"
            )
            self._check_commit_warning(commit_free)
            newly_dead = [
                (label, code)
                for label, code in pool.dead_workers()
                if label not in self._reported_dead
            ]
            if newly_dead:
                self._reported_dead.update(label for label, _ in newly_dead)
                exc = CameraWorkersDeadError(newly_dead)
                _pmp_logger.error(f"Camera worker(s) died: {exc}")
                report_background_exception(exc, "Camera workers")
        except Exception:
            logger.exception("Camera worker health check failed.")

    def _check_commit_warning(self, commit_free: int | None) -> None:
        """One sticky warning below the low mark; re-armed above the high mark."""
        if commit_free is None:
            return
        if commit_free >= _COMMIT_WARN_REARM_BYTES:
            self._commit_warned = False
        elif commit_free < _COMMIT_WARN_LOW_BYTES and not self._commit_warned:
            self._commit_warned = True
            exc = LowSystemCommitWarning(
                f"System commit (RAM + page file) is low: {format_gib(commit_free)} "
                "available. Camera acquisition will be stopped if it runs out; "
                "close MDA viewer tabs or other memory-heavy programs."
            )
            _pmp_logger.error(str(exc))
            report_background_exception(exc, "System memory")

    # ------------------------------------------------------------------
    # Live
    # ------------------------------------------------------------------

    def _refuse_in_epi(self) -> None:
        """Raise `EpiModeRefusal` if this OPM service is driven while in EPI mode.

        Does nothing in OPM, and nothing for a subclass with ``_ALLOW_IN_EPI``.
        """
        if self._ALLOW_IN_EPI or current_mode() is not ScopeMode.EPI:
            return
        raise EpiModeRefusal(
            "The OPM cameras are not available in EPI mode. Switch to OPM first."
        )

    def start_live(self) -> None:
        """Arm both workers for free-running acquisition and start the drain thread."""
        self._refuse_in_epi()
        self.check_workers_alive()
        with self._lock:
            state = self._state
            pool = self._pool
        if state is CameraWorkerServiceState.LIVE:
            return
        if state is not CameraWorkerServiceState.IDLE or pool is None:
            raise RuntimeError(
                f"Camera worker service is not ready for Live (state={state.name})."
            )
        # Explicit exposure: an MDA may have left the cameras at a channel's
        # exposure (All Rows mode sets it per channel).
        try:
            pool.arm_live_all(
                armed_timeout=self.hw.worker_arm_timeout_s,
                exposure_ms=self.last_known_exposure_ms,
            )
        except BaseException:
            # A worker may have armed (or errored) while another did not: stop
            # and drain so the next attempt starts from idle, empty pipes.
            self._recover_pool(pool, _GUI_RECOVERY_TIMEOUT_S)
            raise
        with self._lock:
            self._state = CameraWorkerServiceState.LIVE
            self._live_thread = threading.Thread(
                target=self._run_live_drain,
                args=(pool,),
                name="camera-worker-live-drain",
                daemon=True,
            )
            self._live_thread.start()
        self.liveStateChanged.emit(True)

    def stop_live(self, timeout: float | None = None) -> None:
        """Stop Live streaming and join the drain thread. No-op if not Live."""
        with self._lock:
            if self._state is not CameraWorkerServiceState.LIVE:
                return
            pool = self._pool
            thread = self._live_thread
        assert pool is not None
        pool.stop_all()
        if thread is not None:
            thread.join(
                timeout if timeout is not None else self.hw.worker_shutdown_timeout_s
            )
        if thread is None or not thread.is_alive():
            # The drain thread normally consumes each worker's StoppedMsg, but
            # if it died early (stall/error) the rest of the stream is still
            # queued. Only safe once it's gone: two readers can't share a pipe.
            pool.stop_and_drain(timeout=self.hw.worker_shutdown_timeout_s)
        else:
            logger.warning("Live drain thread did not exit; pipes left undrained.")
        with self._lock:
            self._live_thread = None

    def _recover_pool(
        self, pool: CameraWorkerPool, timeout: float | None = None
    ) -> None:
        """Best-effort ``stop_and_drain`` after a failure; never raises.

        Only call from the thread that owns the pool's pipes. A failure here
        is logged so it cannot mask the error being handled. *timeout*
        defaults to ``worker_shutdown_timeout_s``.
        """
        try:
            pool.stop_and_drain(
                timeout=(
                    timeout
                    if timeout is not None
                    else self.hw.worker_shutdown_timeout_s
                )
            )
        except Exception:
            logger.warning("Camera worker pool recovery failed.", exc_info=True)

    def _run_live_drain(self, pool: CameraWorkerPool) -> None:
        """Background-thread body: drain frames until stopped, then flip to IDLE.

        Never touches Qt widgets directly -- only ever calls ``.emit()`` on
        this ``QObject``'s own signals, exactly the pattern
        ``_main_window.py``'s ``_ArgusStatusRelay`` already establishes for
        marshaling a plain sender thread's callbacks onto the GUI thread.

        Frames are coalesced to the latest one per camera: the cameras can
        free-run far faster than the GUI repaints (two Kinetix at ~11 MB/frame),
        and queueing every frame as its own cross-thread event grows the Qt
        event queue without bound whenever the GUI falls behind. Only the
        first frame after a delivery queues an event; later frames just
        replace the pending one, so at most one event per camera is ever in
        flight.
        """
        try:
            for (
                camera_label,
                slice_idx,
                img,
                camera_metadata,
                images_remaining,
            ) in pool.iter_frames(stall_timeout_s=self._live_stall_timeout_s()):
                with self._lock:
                    already_pending = camera_label in self._latest_live
                    self._latest_live[camera_label] = (
                        slice_idx,
                        img,
                        camera_metadata,
                        images_remaining,
                    )
                if not already_pending:
                    self._liveFrameAvailable.emit(camera_label)
        except Exception as exc:
            logger.error("Live streaming stopped unexpectedly.", exc_info=True)
            # Both workers usually hit the same error (shared system commit):
            # stop the survivor and discard the second, still-queued ErrorMsg
            # so the next Live/Snap/MDA arm is not refused by a stale error.
            # This thread is the pipes' only reader here.
            self._recover_pool(pool)
            self.liveErrored.emit(str(exc))
            if isinstance(exc, CameraCommitExhaustedError):
                # liveErrored has no listener; without this the live view would
                # just stop with no visible reason.
                report_background_exception(exc, "Live view")
        finally:
            with self._lock:
                if self._state is CameraWorkerServiceState.LIVE:
                    self._state = CameraWorkerServiceState.IDLE
            self.liveStateChanged.emit(False)

    def _deliver_live_frame(self, camera_label: str) -> None:
        """GUI-thread half of the Live coalescing in :meth:`_run_live_drain`."""
        with self._lock:
            entry = self._latest_live.pop(camera_label, None)
        if entry is None:
            return
        slice_idx, img, camera_metadata, images_remaining = entry
        self.frameReady.emit(
            camera_label, slice_idx, img, camera_metadata, images_remaining
        )

    # ------------------------------------------------------------------
    # Snap
    # ------------------------------------------------------------------

    def snap(self, timeout: float = 5.0) -> dict[str, np.ndarray]:
        """Grab one frame per camera, synchronously (matches today's blocking Snap UX).

        Called on the GUI thread, so :attr:`frameReady` is emitted directly
        (a plain, same-thread Qt connection) as each frame arrives -- no
        cross-thread marshaling needed here, unlike the Live drain thread.
        """
        self._refuse_in_epi()
        self.check_workers_alive()
        with self._lock:
            if self._state is CameraWorkerServiceState.MDA:
                raise RuntimeError("Cannot Snap while an MDA is running.")
            was_live = self._state is CameraWorkerServiceState.LIVE
            pool = self._pool
        if pool is None:
            raise RuntimeError("Camera worker service has no active pool.")
        if was_live:
            self.stop_live()
            with self._lock:
                still_live = self._state is CameraWorkerServiceState.LIVE
            if still_live:
                # The drain thread did not finish: it still reads the pipes,
                # and a second reader would corrupt both streams.
                raise RuntimeError(
                    "Cannot Snap: Live did not stop (the drain thread is still "
                    "running). Try again in a moment."
                )

        frames: dict[str, np.ndarray] = {}
        needed = set(self.camera_labels)
        # Internal trigger: outside an MDA nothing fires the external one, so
        # an externally-triggered Snap just times out with zero frames.
        try:
            pool.arm_all(
                1,
                armed_timeout=self.hw.worker_arm_timeout_s,
                external_trigger=False,
                exposure_ms=self.last_known_exposure_ms,
            )
        except BaseException:
            self._recover_pool(pool, _GUI_RECOVERY_TIMEOUT_S)
            raise
        try:
            for camera_label, slice_idx, img, meta, remaining in pool.iter_frames(
                stall_timeout_s=timeout
            ):
                frames[camera_label] = img
                self.frameReady.emit(camera_label, slice_idx, img, meta, remaining)
                needed.discard(camera_label)
                if not needed:
                    break
        finally:
            # Snap breaks out of an over-armed sequence after one frame per
            # camera: drain the rest so the next arm doesn't read it.
            pool.stop_and_drain(timeout=self.hw.worker_shutdown_timeout_s)
        return frames

    # ------------------------------------------------------------------
    # MDA
    # ------------------------------------------------------------------

    def acquire_for_mda(self) -> CameraWorkerPool:
        """Return the persistent pool for exclusive MDA use, stopping Live first."""
        self._refuse_in_epi()
        self.check_workers_alive()
        with self._lock:
            if self._state is CameraWorkerServiceState.MDA:
                raise RuntimeError(
                    "Camera worker pool already acquired for an MDA run."
                )
            was_live = self._state is CameraWorkerServiceState.LIVE
            pool = self._pool
        if was_live:
            self.stop_live()
        with self._lock:
            if self._state is not CameraWorkerServiceState.IDLE or pool is None:
                raise RuntimeError(
                    "Camera worker service is not ready for MDA "
                    f"(state={self._state.name})."
                )
            self._state = CameraWorkerServiceState.MDA
        return pool

    def release_from_mda(self) -> None:
        """End this engine's exclusive MDA claim on the pool. No-op if not MDA."""
        with self._lock:
            if self._state is CameraWorkerServiceState.MDA:
                self._state = CameraWorkerServiceState.IDLE

    # ------------------------------------------------------------------
    # Config groups touching worker-owned cameras
    # ------------------------------------------------------------------

    def apply_worker_config(self, group: str, preset: str) -> None:
        """Apply *preset* of a :attr:`worker_config_groups` group.

        Settings on a worker-owned camera go to that camera's worker; settings
        on devices still loaded in the main process go to ``mmc.setProperty``;
        settings on other released devices (the ``Multi Camera`` composite,
        which exists in neither place anymore) are skipped. Live is stopped
        around the change and restarted, since PVCAM rejects settings like
        ``Port`` mid-acquisition. Refused while an MDA holds the pool.

        Parameters
        ----------
        group : str
            A key of :attr:`worker_config_groups`.
        preset : str
            One of that group's presets.
        """
        cfg = self._worker_config_groups[group]
        per_camera: dict[str, list[tuple[str, str]]] = {}
        main_process: list[tuple[str, str, str]] = []
        for dev, prop, val in cfg.presets[preset]:
            if dev in self.camera_labels:
                per_camera.setdefault(dev, []).append((prop, val))
            elif self._mmc is not None and dev in self._mmc.getLoadedDevices():
                main_process.append((dev, prop, val))
            else:
                logger.debug(f"Skipping {group}/{preset}: {dev} is not loaded.")

        self._set_camera_properties(per_camera, main_process)
        cfg.current = preset
        self.workerConfigChanged.emit(group, preset)

    # Structural edits of worker_config_groups. They never touch hardware, so
    # they are allowed in every state (including during an MDA).

    @staticmethod
    def _validated_settings(
        settings: Sequence[tuple[str, str, str]], where: str
    ) -> tuple[tuple[str, str, str], ...]:
        """Normalize *settings* to a tuple of 3-tuples, rejecting bad input."""
        normalized = tuple((str(d), str(p), str(v)) for d, p, v in settings)
        if not normalized:
            raise ValueError(f"{where}: a preset needs at least one setting.")
        pairs = [(d, p) for d, p, _ in normalized]
        if len(set(pairs)) != len(pairs):
            raise ValueError(f"{where}: duplicate (device, property) pair.")
        return normalized

    def _check_group_name_free(self, group: str) -> None:
        """Raise ``ValueError`` if *group* clashes with a core or worker group."""
        if self._mmc is not None and group in self._mmc.getAvailableConfigGroups():
            raise ValueError(f"{group!r} is already a config group of the core.")
        if group in self._worker_config_groups:
            raise ValueError(f"{group!r} is already a worker config group.")

    def define_worker_preset(
        self,
        group: str,
        preset: str,
        settings: Sequence[tuple[str, str, str]],
        *,
        replace: str | None = None,
    ) -> None:
        """Create or overwrite *preset* of *group*, creating the group if needed.

        Nothing is applied to hardware. ``replace=preset`` overwrites that
        preset's settings in place; ``replace=<old name>`` renames it in place
        (same position, and ``current`` follows the rename).

        Parameters
        ----------
        group : str
            Worker group name; created if it does not exist.
        preset : str
            The (new) preset name.
        settings : Sequence[tuple[str, str, str]]
            ``(device, property, value)`` settings of the preset.
        replace : str | None
            Name of an existing preset of *group* that *preset* replaces.

        Raises
        ------
        ValueError
            Empty names or settings, *group* is a new name that clashes with a
            main-process core group, *preset* already exists and is not
            *replace*, or *settings* repeats a (device, property) pair.
        KeyError
            *replace* is not a preset of *group*.
        """
        if not group or not preset:
            raise ValueError("Group and preset names must not be empty.")
        where = f"{group}/{preset}"
        new_settings = self._validated_settings(settings, where)
        cfg = self._worker_config_groups.get(group)
        if cfg is None:
            self._check_group_name_free(group)
        if replace is not None and (cfg is None or replace not in cfg.presets):
            raise KeyError(replace)
        if cfg is not None and preset in cfg.presets and preset != replace:
            raise ValueError(f"Preset {preset!r} already exists in group {group!r}.")

        if cfg is None:
            self._worker_config_groups[group] = WorkerConfigGroup(
                presets={preset: new_settings}, current=""
            )
        elif replace is None:
            cfg.presets[preset] = new_settings
        else:
            cfg.presets = {
                (preset if name == replace else name): (
                    new_settings if name == replace else old
                )
                for name, old in cfg.presets.items()
            }
            if cfg.current == replace:
                cfg.current = preset
        self.workerConfigGroupsChanged.emit()

    def delete_worker_preset(self, group: str, preset: str) -> None:
        """Remove *preset* from *group*; removing the last preset removes the group.

        Parameters
        ----------
        group : str
            A key of :attr:`worker_config_groups`.
        preset : str
            One of that group's presets.

        Raises
        ------
        KeyError
            Unknown *group* or *preset*.
        """
        cfg = self._worker_config_groups[group]
        if preset not in cfg.presets:
            raise KeyError(preset)
        del cfg.presets[preset]
        if cfg.current == preset:
            cfg.current = ""
        if not cfg.presets:
            del self._worker_config_groups[group]
        self.workerConfigGroupsChanged.emit()

    def delete_worker_group(self, group: str) -> None:
        """Remove the whole worker config *group*.

        Parameters
        ----------
        group : str
            A key of :attr:`worker_config_groups`.

        Raises
        ------
        KeyError
            Unknown *group*.
        """
        del self._worker_config_groups[group]
        self.workerConfigGroupsChanged.emit()

    def set_worker_group(
        self,
        group: str,
        presets: Mapping[str, Sequence[tuple[str, str, str]]],
        *,
        rename_from: str | None = None,
    ) -> None:
        """Replace a whole worker group's presets (Add/Edit Group).

        With *rename_from* the old group is replaced by *group* at the same
        position. The group keeps its ``current`` preset if it still exists
        (an existing group is replaced the same way when *group* names it);
        a new group starts with ``current == ""``. Nothing is applied to
        hardware.

        Parameters
        ----------
        group : str
            The group's (new) name.
        presets : Mapping[str, Sequence[tuple[str, str, str]]]
            Preset name -> ``(device, property, value)`` settings.
        rename_from : str | None
            Existing worker group that *group* replaces.

        Raises
        ------
        ValueError
            Empty names, no presets, empty or duplicate-pair settings, or
            *group* clashes with a core group or another worker group.
        KeyError
            *rename_from* is not a worker group.
        """
        if not group:
            raise ValueError("Group name must not be empty.")
        if rename_from is not None and rename_from not in self._worker_config_groups:
            raise KeyError(rename_from)
        if not presets:
            raise ValueError(f"{group}: a group needs at least one preset.")
        new_presets: dict[str, tuple[tuple[str, str, str], ...]] = {}
        for name, settings in presets.items():
            if not name:
                raise ValueError(f"{group}: preset names must not be empty.")
            new_presets[name] = self._validated_settings(settings, f"{group}/{name}")
        replaced = rename_from if rename_from is not None else group
        old = self._worker_config_groups.get(replaced)
        if old is None or replaced != group:
            self._check_group_name_free(group)
        current = old.current if old is not None and old.current in new_presets else ""
        new_cfg = WorkerConfigGroup(presets=new_presets, current=current)

        if old is None:
            self._worker_config_groups[group] = new_cfg
        else:
            self._worker_config_groups = {
                (group if name == replaced else name): (
                    new_cfg if name == replaced else cfg
                )
                for name, cfg in self._worker_config_groups.items()
            }
        self.workerConfigGroupsChanged.emit()

    def set_exposure(self, exposure_ms: float) -> None:
        """Set every worker-owned camera's exposure for Snap/Live.

        The main-process core has no camera to take ``setExposure``. A
        hardware-triggered MDA doesn't use this (Level Trigger: PLogic's pulse
        width sets the exposure) but does fall back to
        :attr:`last_known_exposure_ms` when a sequence carries no exposure.

        Parameters
        ----------
        exposure_ms : float
            Exposure in milliseconds.
        """
        value = f"{exposure_ms:g}"
        self._set_camera_properties(
            {label: [("Exposure", value)] for label in self.camera_labels}
        )
        self.last_known_exposure_ms = exposure_ms
        self.exposureChanged.emit(exposure_ms)

    def _set_camera_properties(
        self,
        per_camera: dict[str, list[tuple[str, str]]],
        main_process: Sequence[tuple[str, str, str]] = (),
    ) -> None:
        """Set properties on worker-owned cameras (and any main-process devices).

        Live is stopped around the change and restarted, since the worker only
        takes property commands while idle and PVCAM rejects settings like
        ``Port`` mid-acquisition. Refused while an MDA holds the pool.
        """
        self._refuse_in_epi()
        with self._lock:
            state = self._state
            pool = self._pool
        if state is CameraWorkerServiceState.MDA:
            raise RuntimeError("Cannot change camera settings while an MDA is running.")
        if pool is None:
            raise RuntimeError(
                f"Camera workers are not ready yet (state={state.name})."
            )

        was_live = state is CameraWorkerServiceState.LIVE
        if was_live:
            self.stop_live()
        try:
            for label, values in per_camera.items():
                pool.set_properties(label, tuple(values))
                # Keep the respawn snapshot current, so a worker restarted by
                # spawn_async's recovery path comes back with these settings.
                if self._snapshot is not None and (
                    cam := self._snapshot.per_camera.get(label)
                ):
                    cam.property_values.update(values)
            if self._mmc is not None:
                for dev, prop, val in main_process:
                    self._mmc.setProperty(dev, prop, val)
        finally:
            if was_live:
                self.start_live()

    # ------------------------------------------------------------------
    # ROI (Camera ROI widget)
    # ------------------------------------------------------------------

    def set_roi(
        self, camera_label: str, x: int, y: int, w: int, h: int, timeout: float = 5.0
    ) -> tuple[int, int, int, int]:
        """Set *camera_label*'s hardware ROI. Only valid while idle."""
        self._refuse_in_epi()
        with self._lock:
            if self._state is not CameraWorkerServiceState.IDLE:
                raise RuntimeError(
                    f"Camera busy (state={self._state.name}); stop Live/MDA "
                    "before changing ROI."
                )
            pool = self._pool
        if pool is None:
            raise RuntimeError("Camera worker service has no active pool.")
        roi = pool.set_roi(camera_label, x, y, w, h, timeout)
        self._roi[camera_label] = roi
        # Keep the respawn snapshot current, so a worker restarted by
        # spawn_async's recovery path comes back with the same crop.
        if self._snapshot is not None and (
            cam := self._snapshot.per_camera.get(camera_label)
        ):
            cam.roi = roi
        self.roiChanged.emit(camera_label)
        return roi

    def get_roi(
        self, camera_label: str, timeout: float = 5.0
    ) -> tuple[int, int, int, int]:
        """Read *camera_label*'s current hardware ROI. Only valid while idle."""
        with self._lock:
            if self._state is not CameraWorkerServiceState.IDLE:
                raise RuntimeError(
                    f"Camera busy (state={self._state.name}); cannot read ROI "
                    "right now."
                )
            pool = self._pool
        if pool is None:
            raise RuntimeError("Camera worker service has no active pool.")
        roi = pool.get_roi(camera_label, timeout)
        self._roi[camera_label] = roi
        return roi
