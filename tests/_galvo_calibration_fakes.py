"""A fake OPM rig for the galvo calibration tests.

A stateful core that records every hardware write in one ordered log, an XY
stage whose read back differs from the command by a known error, a real
``pymmcore_plus.mda.MDARunner`` with the real ``ASISPIMEngine``, and a fake camera
worker pool that streams the planes of a synthetic bead volume rendered for the
stage's current position, with a true galvo step that differs from the nominal
one and a stage rotated against the scan axis.

Not a test module. ``tests`` is not a package, so ``from tests...`` is not
available; a test module loads this file by path with ``importlib`` (see
``_load_fakes`` in ``test_galvo_calibration_sequence.py``) and caches it in
``sys.modules``, which works with the repo conftest and without it.

``FakeRig`` is a context manager: it patches the engine module (PLogic, laser
and camera-service functions, its ``time``) on enter and joins every MDA thread
on exit.
"""

from __future__ import annotations

import math
import threading
import time
from contextlib import ExitStack
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any
from unittest.mock import patch

import numpy as np
from pymmcore_plus.mda import MDARunner

import pymmcore_gui.asi_z_stack.engine as engine_module
from pymmcore_gui.asi_z_stack.camera_handoff import CameraHandoffSnapshot
from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService
from pymmcore_gui.asi_z_stack.common import HardwareConstants
from pymmcore_gui.asi_z_stack.engine import ASISPIMEngine
from pymmcore_gui.galvo_calibration.synthetic import (
    BeadField,
    make_bead_field,
    render_volume,
    stage_displacement,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Iterable, Iterator

    from numpy.typing import NDArray

GALVO = HardwareConstants().galvo_a_label
XY_STAGE = "XYStage:XY:31"
LASER_GROUP = HardwareConstants().laser_config_group
PRESETS = ("405nm", "488nm", "561nm", "638nm", "AllLasers")
GALVO_OFFSET0 = "-0.2600"
GALVO_POSITION0 = (0.0123, -0.26)
XY0 = (1000.0, -500.0)

#: Hardware writes, as logged by the fake core (the first item of each entry).
WRITES = frozenset(
    {
        "setProperty",
        "setGalvoPosition",
        "setXYPosition",
        "setConfig",
        "setAutoShutter",
        "lasers_off",
        "laser_outputs",
        "engine_close_all_lasers",
    }
)


class FakeCore:
    """Just enough of ``CMMCorePlus`` for the ASI engine and the sequence.

    ``log`` holds every call that changes state, in order, as tuples whose
    first item is the method name.
    """

    def __init__(self, rig: FakeRig) -> None:
        self.rig = rig
        self.log: list[tuple[Any, ...]] = []
        self._lock = threading.Lock()
        self.props: dict[tuple[str, str], str] = {
            (GALVO, "SingleAxisYOffset(deg)"): GALVO_OFFSET0,
            (GALVO, "SingleAxisYAmplitude(deg)"): "0.0000",
            (GALVO, "SingleAxisXOffset(deg)"): "0.0000",
            (GALVO, "SingleAxisXAmplitude(deg)"): "0.0000",
            (GALVO, "SPIMState"): "Idle",
            (GALVO, "SPIMNumSlices"): "1",
            (GALVO, "SPIMDelayBeforeLaser(ms)"): "25.7500",
            (GALVO, "SPIMDelayBeforeCamera(ms)"): "25.7500",
            (GALVO, "SPIMDelayBeforeScan(ms)"): "0.0000",
            (GALVO, "SPIMNumScansPerSlice"): "1",
            (GALVO, "BeamEnabled"): "Yes",
        }
        self.galvo_position: tuple[float, float] = GALVO_POSITION0
        self.xy_device = XY_STAGE
        self.xy: tuple[float, float] = XY0
        self.presets: dict[str, tuple[str, ...]] = {LASER_GROUP: PRESETS}
        self.current: dict[str, str] = {LASER_GROUP: "638nm"}
        self.autoshutter = True
        self._last_config: tuple[str, str] = ("", "")
        self.mda_threads: list[threading.Thread] = []
        self.mda_calls: list[tuple[Any, Any]] = []
        self.mda_errors: list[BaseException] = []
        self.mda = MDARunner()
        self.engine = ASISPIMEngine(self, HardwareConstants())  # type: ignore[arg-type]
        self.mda.set_engine(self.engine)

    def _record(self, *entry: Any) -> None:
        with self._lock:
            self.log.append(entry)

    def writes(self) -> list[tuple[Any, ...]]:
        """The hardware writes of :attr:`log`."""
        return [e for e in self.log if e[0] in WRITES]

    # -- devices and properties ------------------------------------------------
    def getLoadedDevices(self) -> tuple[str, ...]:
        devices = [GALVO]
        if self.xy_device:
            devices.append(self.xy_device)
        return tuple(devices)

    def getDevicePropertyNames(self, label: str) -> tuple[str, ...]:
        return tuple(p for d, p in self.props if d == label)

    def hasProperty(self, label: str, prop: str) -> bool:
        return (label, prop) in self.props

    def hasPropertyLimits(self, label: str, prop: str) -> bool:
        return False

    def getAllowedPropertyValues(self, label: str, prop: str) -> tuple[str, ...]:
        if prop == "SPIMState":
            return ("Idle", "Armed", "Running")
        return ()

    def getProperty(self, label: str, prop: str) -> str:
        try:
            return self.props[(label, prop)]
        except KeyError:
            raise RuntimeError(f"no property {label}.{prop}") from None

    def setProperty(self, label: str, prop: str, value: Any) -> None:
        self._record("setProperty", label, prop, str(value))
        self.props[(label, prop)] = str(value)

    # -- galvo -----------------------------------------------------------------
    def getGalvoPosition(self, label: str) -> tuple[float, float]:
        return self.galvo_position

    def setGalvoPosition(self, label: str, x: float, y: float) -> None:
        self._record("setGalvoPosition", label, float(x), float(y))
        self.galvo_position = (float(x), float(y))

    # -- XY stage --------------------------------------------------------------
    def getXYStageDevice(self) -> str:
        return self.xy_device

    def setXYPosition(self, x: float, y: float) -> None:
        self._record("setXYPosition", float(x), float(y))
        self.rig.move_stage(float(x), float(y))

    def getXYPosition(self) -> tuple[float, float]:
        return self.xy

    def waitForDevice(self, label: str) -> None:
        self._record("waitForDevice", label)

    def waitForSystem(self) -> None:
        pass

    # -- configs, shutter, misc ------------------------------------------------
    def getAvailableConfigGroups(self) -> tuple[str, ...]:
        return tuple(self.presets)

    def getAvailableConfigs(self, group: str) -> tuple[str, ...]:
        return self.presets.get(group, ())

    def getCurrentConfig(self, group: str) -> str:
        return self.current.get(group, "")

    def setConfig(self, group: str, preset: str) -> None:
        self._record("setConfig", group, preset)
        if preset in self.rig.ignored_presets:
            return  # the preset silently does not apply
        if preset not in self.presets.get(group, ()):
            raise RuntimeError(f"no preset {group}.{preset}")
        self.current[group] = preset

    def getAutoShutter(self) -> bool:
        return self.autoshutter

    def setAutoShutter(self, state: bool) -> None:
        self._record("setAutoShutter", bool(state))
        self.autoshutter = bool(state)

    def setShutterOpen(self, state: bool) -> None:
        self._record("setShutterOpen", bool(state))

    def getZPosition(self) -> float:
        return 0.0

    def getPixelSizeUm(self, cached: bool = False) -> float:
        return 0.136

    def getExposure(self) -> float:
        return 20.0

    # -- MDA -------------------------------------------------------------------
    def run_mda(self, events: Iterable[Any], *, output: Any = None) -> threading.Thread:
        """Like ``CMMCorePlus.run_mda``, but an error is kept, not raised.

        The real one lets the runner's exception end the thread (the app's
        thread excepthook reports it); here it is kept in :attr:`mda_errors` so
        no unhandled-thread warning fails the test.
        """
        if self.mda.is_running():
            raise ValueError(
                "Cannot start an MDA while the previous MDA is still running."
            )
        self.mda_calls.append((events, output))
        if self.rig.on_run_mda is not None:
            self.rig.on_run_mda(len(self.mda_calls))

        def target() -> None:
            try:
                self.mda.run(events, output=output)
            except Exception as e:
                self.mda_errors.append(e)

        thread = threading.Thread(target=target, name="fake-run-mda", daemon=True)
        self.mda_threads.append(thread)
        thread.start()
        return thread


class FakeService:
    """The camera worker service the engine asks for (``get_active``)."""

    def __init__(self, rig: FakeRig) -> None:
        self.rig = rig
        labels = rig.cameras
        self.geometry = CameraHandoffSnapshot(
            n_cameras=len(labels),
            camera_labels=labels,
            core_camera_role=labels[0],
            image_width=rig.cols,
            image_height=rig.rows,
            bytes_per_pixel=2,
            n_components=1,
        )
        self.last_known_exposure_ms = 20.0
        self.pool = FakePool(rig)
        self.acquired = 0
        self.released = 0

    def frame_size(self, label: str) -> tuple[int, int]:
        return (self.rig.cols, self.rig.rows)

    def check_workers_alive(self) -> None:
        pass

    def camera_timing(self) -> dict[str, Any]:
        return {}

    def acquire_for_mda(self) -> FakePool:
        self.acquired += 1
        return self.pool

    def release_from_mda(self) -> None:
        self.released += 1


class FakePool:
    """Camera worker pool: streams a synthetic volume for the current stage."""

    def __init__(self, rig: FakeRig) -> None:
        self.rig = rig
        self.workers: list[Any] = []
        self.drained = 0

    def arm_all(self, n_images: int, **kwargs: Any) -> None:
        self.rig.armed_with.append(int(n_images))

    def camera_timing(self) -> dict[str, Any]:
        return {}

    def stop_and_drain(self, timeout: float | None = None) -> None:
        self.drained += 1

    def iter_frames(
        self, stall_timeout_s: float = 5.0
    ) -> Iterator[tuple[str, int, NDArray[np.uint16], dict[str, Any], int]]:
        rig = self.rig
        volume = rig.volumes_started
        rig.volumes_started += 1
        vols = {cam: rig.render(cam) for cam in rig.cameras}
        n_planes = (
            rig.n_planes if rig.planes_delivered is None else rig.planes_delivered
        )
        count = 0
        for z in range(n_planes):
            for cam in rig.cameras:
                if rig.fail_at is not None and (volume, count) == rig.fail_at:
                    raise RuntimeError("camera worker failed mid-volume")
                if rig.pause_at is not None and (volume, count) == rig.pause_at:
                    rig.paused.set()
                    rig.wait_for_cancel()
                count += 1
                rig.frames_sent += 1
                yield cam, z, vols[cam][z], {}, 0


class FakeRig:
    """The fake rig: core, service, pool, synthetic sample and patches.

    Parameters
    ----------
    true_step_um : float
        The real galvo step per plane the volumes are rendered with (the
        nominal one is the plan's).
    phi_deg : float
        Rotation of the stage axes against the sample axes.
    stage_scale : float
        The stage really moves ``stage_scale`` times the commanded move (from
        :data:`XY0`); its read back reports where it really is.
    stage_error_um : tuple[float, float]
        A constant finish error of every commanded move, also seen in the read
        back.
    bead_counts : dict[str, int] | None
        Beads in view per camera (0 renders blank volumes); default 40 each.
    """

    def __init__(
        self,
        *,
        n_planes: int = 81,
        rows: int = 48,
        cols: int = 256,
        true_step_um: float = 0.455,
        phi_deg: float = 12.0,
        cameras: tuple[str, ...] = ("Camera-1",),
        bead_counts: dict[str, int] | None = None,
        stage_scale: float = 1.0,
        stage_error_um: tuple[float, float] = (0.04, -0.03),
        noise_sigma: float = 4.45,
        seed: int = 1,
    ) -> None:
        self.n_planes = n_planes
        self.rows = rows
        self.cols = cols
        self.true_step_um = true_step_um
        self.phi_deg = phi_deg
        self.cameras = tuple(cameras)
        self.stage_scale = stage_scale
        self.stage_error_um = stage_error_um
        self.noise_sigma = noise_sigma
        self.rng = np.random.default_rng(seed)
        counts = bead_counts or {}
        self.fields: dict[str, BeadField | None] = {}
        for cam in self.cameras:
            n = counts.get(cam, 40)
            self.fields[cam] = (
                make_bead_field(
                    n,
                    n_planes=n_planes,
                    rows=rows,
                    cols=cols,
                    true_step_um=true_step_um,
                    rng=self.rng,
                )
                if n > 0
                else None
            )
        # failure injection
        self.xy_fail: Callable[[float, float], bool] | None = None
        #: Fraction of a commanded move the stage really makes, per target.
        self.reach: Callable[[float, float], float] = lambda x, y: 1.0
        self.ignored_presets: set[str] = set()
        self.fail_at: tuple[int, int] | None = None
        self.pause_at: tuple[int, int] | None = None
        self.planes_delivered: int | None = None
        # observations
        #: Called with the call count at every ``run_mda``, before it starts.
        self.on_run_mda: Callable[[int], None] | None = None
        self.paused = threading.Event()
        self.volumes_started = 0
        self.frames_sent = 0
        self.armed_with: list[int] = []
        self.core = FakeCore(self)
        self.service = FakeService(self)
        self._stack: ExitStack | None = None

    # -- the sample ------------------------------------------------------------
    def move_stage(self, x: float, y: float) -> None:
        if self.xy_fail is not None and self.xy_fail(x, y):
            raise RuntimeError(f"XY stage refused the move to ({x}, {y})")
        x0, y0 = XY0
        tx = x0 + (x - x0) * self.stage_scale + self.stage_error_um[0]
        ty = y0 + (y - y0) * self.stage_scale + self.stage_error_um[1]
        cx, cy = self.core.xy
        reach = self.reach(x, y)
        self.core.xy = (cx + (tx - cx) * reach, cy + (ty - cy) * reach)

    def render(self, camera: str) -> NDArray[np.uint16]:
        """The volume ``camera`` sees at the stage's current (real) position."""
        rel = (self.core.xy[0] - XY0[0], self.core.xy[1] - XY0[1])
        disp = stage_displacement(rel, phi_deg=self.phi_deg)
        field = self.fields[camera]
        if field is None:
            field = BeadField(xyz_um=np.zeros((0, 3)), amplitude=np.zeros(0))
        return render_volume(
            field,
            n_planes=self.n_planes,
            rows=self.rows,
            cols=self.cols,
            true_step_um=self.true_step_um,
            rng=self.rng,
            displacement_um=disp,
            noise_sigma=self.noise_sigma,
        )

    def wait_for_cancel(self, timeout: float = 10.0) -> None:
        """Hold the frame stream until the runner has a cancel request."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.core.mda.status.cancel_requested:
                return
            time.sleep(0.002)

    # -- lasers ----------------------------------------------------------------
    def lasers_off(self) -> None:
        """The sequence's ``lasers_off`` (stands for ``close_all_lasers``)."""
        self.core._record("lasers_off")

    def _laser_outputs(self, *args: Any) -> None:
        self.core._record("laser_outputs", bool(args[3]))

    def _engine_close_all(self) -> None:
        self.core._record("engine_close_all_lasers")

    # -- context ---------------------------------------------------------------
    def __enter__(self) -> FakeRig:
        stack = ExitStack()
        fake_time = SimpleNamespace(
            sleep=lambda s: None,
            perf_counter=time.perf_counter,
            monotonic=time.monotonic,
            time=time.time,
        )
        for name, value in (
            ("configure_plogic_for_dual_nrt_pulses", lambda *a, **k: None),
            ("set_plogic_evaluation_clock", lambda *a, **k: None),
            ("summary_metadata", lambda *a, **k: {"format": "summary-dict"}),
            ("set_laser_outputs", self._laser_outputs),
            ("close_all_lasers", self._engine_close_all),
            ("time", fake_time),
        ):
            stack.enter_context(patch.object(engine_module, name, value))
        stack.enter_context(
            patch.object(
                CameraWorkerService,
                "get_active",
                staticmethod(lambda: self.service),
            )
        )
        self._stack = stack
        return self

    def __exit__(self, *exc: object) -> None:
        try:
            self.join_threads()
        finally:
            if self._stack is not None:
                self._stack.close()
                self._stack = None

    def join_threads(self, timeout: float = 20.0) -> None:
        """Join every MDA thread; fail if one is still alive."""
        for thread in self.core.mda_threads:
            thread.join(timeout)
        alive = [t for t in self.core.mda_threads if t.is_alive()]
        assert not alive, f"MDA threads still alive: {alive}"

    # -- assertions ------------------------------------------------------------
    def restored(self) -> list[str]:
        """What is NOT back at the start state (empty when all is restored)."""
        core = self.core
        bad = []
        if math.hypot(core.xy[0] - XY0[0], core.xy[1] - XY0[1]) > 0.1:
            bad.append(f"stage at {core.xy}")
        if core.props[(GALVO, "SingleAxisYOffset(deg)")] != GALVO_OFFSET0:
            bad.append("galvo offset " + core.props[(GALVO, "SingleAxisYOffset(deg)")])
        if abs(core.galvo_position[1] - GALVO_POSITION0[1]) > 1e-9:
            bad.append(f"galvo position {core.galvo_position}")
        if core.current[LASER_GROUP] != "638nm":
            bad.append(f"laser preset {core.current[LASER_GROUP]}")
        if core.autoshutter is not True:
            bad.append("autoshutter off")
        return bad

    def lasers_off_last(self) -> bool:
        """True if the sequence switched the lasers off after the last volume."""
        log = self.core.log
        offs = [i for i, e in enumerate(log) if e[0] == "lasers_off"]
        ons = [i for i, e in enumerate(log) if e[0] == "laser_outputs" and e[1]]
        return bool(offs) and (not ons or offs[-1] > ons[-1])
