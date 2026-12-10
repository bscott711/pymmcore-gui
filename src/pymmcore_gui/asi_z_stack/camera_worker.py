"""Subprocess entry point: owns exactly one physical camera for one MDA run.

:func:`run_camera_worker` is the sole ``multiprocessing.Process(target=...)`` this
package spawns. It constructs its own, independent ``CMMCorePlus`` instance (never
:meth:`~pymmcore_plus.CMMCorePlus.instance`), loads exactly one PVCAM camera device,
and drives it through repeated arm/collect/stop cycles under the control of the main
process, communicating over a ``multiprocessing.Pipe`` (see
:mod:`~pymmcore_gui.asi_z_stack.worker_messages`) and a shared-memory frame ring
buffer (see :mod:`~pymmcore_gui.asi_z_stack.worker_pool`).

Running each physical camera in its own OS process -- not just its own device-adapter
thread -- is the point: it gives each camera its own loaded copy of ``pvcam64.dll``,
so a driver-level crash during concurrent dual-camera acquisition can, at worst, take
down one disposable worker process instead of the whole GUI application.
"""

from __future__ import annotations

import faulthandler
import sys
import time
import traceback
from dataclasses import dataclass, field
from multiprocessing.shared_memory import SharedMemory
from typing import TYPE_CHECKING, Any

import numpy as np
from pymmcore_plus import CMMCorePlus

from .asi_controller import (
    EXTERNAL_TRIGGER_MODES,
    preferred_external_trigger_mode,
)
from .commit_headroom import (
    CommitHeadroomError,
    available_commit_bytes,
    format_gib,
    required_headroom_bytes,
)
from .worker_messages import (
    ArmCmd,
    ArmedMsg,
    ArmLiveCmd,
    ErrorMsg,
    FrameMsg,
    GetPropertiesCmd,
    GetROICmd,
    PropertiesSetMsg,
    PropertyValuesMsg,
    ReadyMsg,
    RoiMsg,
    SetPropertiesCmd,
    SetROICmd,
    ShutdownCmd,
    SlotFreeCmd,
    StalledMsg,
    StopCmd,
    StoppedMsg,
)

if TYPE_CHECKING:
    from multiprocessing.connection import Connection
    from typing import TextIO

_ADAPTER_MODULE = "PVCAM"
_STALL_TIMEOUT_S = 5.0
_SLOT_WAIT_WARNING_S = 30.0

# Real hardware-triggered runs occasionally see a camera's own PVCAM
# sequence auto-stop (isSequenceRunning() -> False) one image short of the
# true expected count, confirmed on the bench 2026-07-09: arming for exactly
# n_images and relying on stopOnOverflow to end the sequence races against
# real trigger-count/timing jitter, and whichever camera loses the race
# drops the *last* slice. Arming for more than we'll ever really collect and
# stopping the sequence explicitly once our own software count reaches the
# true target (see _drain_sequence) sidesteps the race entirely -- the same
# fix the old single-process engine already relied on (it over-armed by a
# factor of n_cameras and always decided "done" in software, never via
# stopOnOverflow).
_ARM_COUNT_PADDING = 50

# Bounds how many Live FrameMsgs may be outstanding (sent but not yet
# acknowledged via SlotFreeCmd) at once. The point is to bound pipe-side
# staleness even if the *main* process stalls (a slow Qt paint event, GIL
# contention, a modal dialog) -- with a round-trip ack per frame, a stalled
# main process otherwise lets frames queue up on the worker side exactly
# like the FIFO circular-buffer backlog _drain_live is meant to avoid.
# Always kept <= config.n_slots (see _drain_live), so free_slots can never
# run dry here the way it sometimes does in _drain_sequence.
_LIVE_MAX_IN_FLIGHT = 2

# How often (seconds of worker wall-clock time) _drain_live logs a one-line
# sent/skipped throughput summary while Live is running.
_LIVE_STATUS_REPORT_INTERVAL_S = 10.0

# pymmcore's image getters allocate their numpy result in a SWIG typemap that
# does not check for failure, so with the system commit exhausted they crash the
# process instead of raising MemoryError (see commit_headroom.py). The worker
# therefore waits up to COMMIT_HEADROOM_WAIT_S (a system-managed page file grows
# on demand), polling every _COMMIT_HEADROOM_POLL_S, for the required headroom
# to appear before every such call and before arming, and gives up with a
# CommitHeadroomError otherwise.
COMMIT_HEADROOM_WAIT_S = 2.0
_COMMIT_HEADROOM_POLL_S = 0.05

#: The only image getters the drains may use; each allocates its result in the
#: unchecked typemap, so each goes through :func:`_fetch_image`.
_ALLOCATING_GETTERS = ("popNextImageAndMD", "getLastImageAndMD")


@dataclass(frozen=True)
class CameraWorkerConfig:
    """Everything :func:`run_camera_worker` needs, picklable across the spawn."""

    camera_label: str
    adapter_device_name: str | None = None
    """Device name passed to ``loadDevice``. ``None`` means "same as
    :attr:`camera_label`" (what every PVCAM worker uses today)."""
    adapter_module: str = _ADAPTER_MODULE
    """Micro-Manager device-adapter module the camera is loaded from. Defaults
    to ``"PVCAM"``; the EPI Orca (Hamamatsu C11440-22C, Camera Link) overrides it
    with ``"HamamatsuHam"``."""
    pre_init_props: tuple[tuple[str, str], ...] = ()
    """``(property, value)`` pairs set after ``loadDevice`` but before
    ``initializeDevice``. Empty for PVCAM and for the Orca (the Orca's own
    defaults are never forced)."""
    manage_trigger: bool = True
    """Whether this worker manages the camera's trigger / expose-out / timing
    properties (PVCAM: ``TriggerMode``, expose-out mode, the property-snapshot's
    trigger/timing entries). ``True`` keeps the PVCAM/OPM behaviour. ``False`` is
    the trigger-neutral mode the EPI Orca runs in: no trigger, expose-out or
    timing property is ever written (whatever the camera exposes), so the camera
    stays in its own default (internal/software) trigger; exposure still goes
    through ``setExposure``. The camera's output-trigger properties
    (``OUTPUT TRIGGER ...``) are the one exception: the EPI strobe may write them
    through ``SetPropertiesCmd``."""
    geometry: tuple[int, int, str] | None = None
    """Optional ``(height, width, dtype)`` of this camera's frames, for callers
    that cannot snapshot it before spawn (``ReadyMsg`` carries none); consumed
    by :meth:`~pymmcore_gui.asi_z_stack.worker_pool.CameraWorkerHandle.from_config`.
    ``None`` means the caller supplies the geometry to the handle itself."""
    property_snapshot: dict[str, str] = field(default_factory=dict)
    roi: tuple[int, int, int, int] | None = None
    circular_buffer_mb: int = 4096
    shm_name: str = ""
    slot_nbytes: int = 0
    n_slots: int = 8
    live_max_fps: float = 30.0
    """Rate cap for :func:`_drain_live` (see
    :attr:`~pymmcore_gui.asi_z_stack.common.HardwareConstants.live_max_fps`).
    ``0`` means uncapped."""
    stderr_log_file: str = ""
    """Sibling file this worker's stderr/stdout is redirected to (see
    :func:`~pymmcore_gui.asi_z_stack.worker_pool._worker_stderr_file`).
    Empty means leave stderr as inherited from the parent process. Exists
    because a spawned multiprocessing child on Windows, under a GUI app
    with no attached console, has _log()'s stderr diagnostics go nowhere
    visible -- confirmed on the rig 2026-09-22: a worker hung during
    _apply_snapshot (most likely the TriggerMode set -- see diagnostics.py's
    "Level Trigger hangs" note) with zero trace of which call it was stuck
    on, anywhere."""


def _log(camera_label: str, message: str) -> None:
    """Print a timestamped, worker-prefixed diagnostic line to stderr, flushed.

    Parameters
    ----------
    camera_label : str
        The physical camera this worker owns, used as a log-line prefix.
    message : str
        The line to print.
    """
    now = time.time()
    stamp = f"{time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(now))}"
    stamp += f".{int(now * 1000) % 1000:03d}"
    print(f"{stamp} [worker:{camera_label}] {message}", file=sys.stderr, flush=True)


def _apply_snapshot(mmc: CMMCorePlus, config: CameraWorkerConfig) -> None:
    """Best-effort reapply *config*'s property/ROI snapshot, then set external trigger.

    Restoring the snapshot first and searching for the camera's external
    trigger mode second (rather than receiving a pre-computed value from the
    main process) means this worker's own live ``getAllowedPropertyValues``
    is authoritative -- and correctly overrides any stale/idle-state
    ``TriggerMode`` the generic property sweep in ``config.property_snapshot``
    may have captured.

    Parameters
    ----------
    mmc : CMMCorePlus
        The worker's own core instance.
    config : CameraWorkerConfig
        Carries the property/ROI values to reapply.
    """
    label = config.camera_label
    for prop, value in config.property_snapshot.items():
        if not config.manage_trigger and _is_trigger_or_timing_prop(prop):
            _log(label, f"trigger-neutral: not restoring property {prop!r}")
            continue
        try:
            mmc.setProperty(label, prop, value)
        except Exception as exc:
            _log(label, f"could not restore property {prop!r}={value!r}: {exc}")
    if config.roi is not None:
        try:
            mmc.setROI(label, *config.roi)
        except Exception as exc:
            _log(label, f"could not restore ROI {config.roi}: {exc}")

    if not config.manage_trigger:
        return
    trigger_mode = preferred_external_trigger_mode(mmc, label)
    if trigger_mode is None:
        _log(label, "no external TriggerMode found; leaving current TriggerMode as-is")
        return
    try:
        mmc.setProperty(label, "TriggerMode", trigger_mode)
    except Exception as exc:
        _log(label, f"could not set TriggerMode={trigger_mode!r}: {exc}")


def _drain_incoming(
    conn: Connection, free_slots: list[int]
) -> StopCmd | ShutdownCmd | None:
    """Drain any pending ``SlotFreeCmd``/``StopCmd``/``ShutdownCmd`` without blocking.

    Parameters
    ----------
    conn : Connection
        The pipe to the main process.
    free_slots : list[int]
        Mutated in place: newly-freed slot indices are appended.

    Returns
    -------
    StopCmd | ShutdownCmd | None
        The ``ShutdownCmd`` if one was seen anywhere in this drain pass -- it
        always wins over a ``StopCmd`` seen in the same pass (see
        ``ShutdownCmd``'s docstring: "exit the worker process" is a
        stronger signal than "stop the current sequence"). Otherwise
        ``StopCmd`` if one was seen, otherwise ``None``.
    """
    stop_signal: StopCmd | ShutdownCmd | None = None
    while conn.poll(0):
        msg = conn.recv()
        if isinstance(msg, SlotFreeCmd):
            free_slots.append(msg.slot_index)
        elif isinstance(msg, ShutdownCmd):
            stop_signal = msg
        elif isinstance(msg, StopCmd) and not isinstance(stop_signal, ShutdownCmd):
            # Keep the latest StopCmd: its token is the one being waited on.
            stop_signal = msg
    return stop_signal


def _wait_for_free_slot(
    conn: Connection, free_slots: list[int], label: str
) -> StopCmd | ShutdownCmd | None:
    """Block until a slot frees up or a stop/shutdown is requested.

    Parameters
    ----------
    conn : Connection
        The pipe to the main process.
    free_slots : list[int]
        Mutated in place: a newly-freed slot index is appended.
    label : str
        The owning camera's label, for the slow-drain warning log line.

    Returns
    -------
    StopCmd | ShutdownCmd | None
        The ``StopCmd`` or ``ShutdownCmd`` -- whichever arrives first -- if one
        is seen while waiting, else ``None`` once a slot has freed up.
    """
    waited_s = 0.0
    while not free_slots:
        if conn.poll(1.0):
            msg = conn.recv()
            if isinstance(msg, SlotFreeCmd):
                free_slots.append(msg.slot_index)
            elif isinstance(msg, ShutdownCmd | StopCmd):
                return msg
        else:
            waited_s += 1.0
            if waited_s >= _SLOT_WAIT_WARNING_S:
                _log(label, f"no free frame slot for {waited_s:.0f}s -- main stalled?")
    return None


def _token(stop_signal: StopCmd | ShutdownCmd) -> int:
    """The token a StoppedMsg acknowledging *stop_signal* must echo."""
    return stop_signal.token if isinstance(stop_signal, StopCmd) else 0


def _set_trigger_mode(mmc: CMMCorePlus, label: str, mode: str | None) -> None:
    """Switch *label*'s ``TriggerMode`` to *mode*, only if it differs.

    Snap/Live need the camera's internal trigger and a hardware-triggered MDA
    needs the external one; the persistent worker serves all three, so the
    mode is chosen per arm instead of once at startup. Skipping no-op sets
    keeps back-to-back arms of the same kind free of PVCAM reconfiguration.
    """
    if mode is None or mmc.getProperty(label, "TriggerMode") == mode:
        return
    t0 = time.perf_counter()
    mmc.setProperty(label, "TriggerMode", mode)
    _log(label, f"TriggerMode -> {mode!r} ({(time.perf_counter() - t0) * 1e3:.0f} ms)")


def _expose_out_property(mmc: CMMCorePlus, label: str) -> str | None:
    """Name of *label*'s expose-out mode property (PVCAM), if it has one."""
    for prop in mmc.getDevicePropertyNames(label):
        lowered = prop.lower().replace(" ", "")
        if "exposeout" in lowered and "mode" in lowered:
            return prop
    return None


def _set_expose_out(
    mmc: CMMCorePlus, label: str, prop: str | None, mode: str | None
) -> None:
    """Switch *label*'s expose-out mode to *mode* (matched case-insensitively).

    Raises if the camera has no expose-out property or doesn't offer *mode*,
    so an acquisition that depends on it fails loudly instead of running
    with the wrong illumination timing.
    """
    if mode is None:
        return
    if prop is None:
        raise RuntimeError(f"{label} has no expose-out mode property")
    allowed = list(mmc.getAllowedPropertyValues(label, prop))
    match = next((v for v in allowed if v.lower() == mode.lower()), None)
    if match is None:
        raise RuntimeError(f"{label} {prop} has no {mode!r} mode (allowed: {allowed})")
    if mmc.getProperty(label, prop) != match:
        mmc.setProperty(label, prop, match)
        _log(label, f"{prop} -> {match!r}")


def _set_exposure(mmc: CMMCorePlus, label: str, exposure_ms: float | None) -> None:
    """Set *label*'s exposure if *exposure_ms* is given and differs."""
    if exposure_ms is None:
        return
    if abs(mmc.getExposure(label) - exposure_ms) > 1e-6:
        mmc.setExposure(label, exposure_ms)
        _log(label, f"Exposure -> {exposure_ms:g} ms")


def _require_trigger_mode(mmc: CMMCorePlus, label: str, mode: str) -> str:
    """Return the camera's own name for trigger *mode*, or raise.

    Matched ignoring case, spaces, hyphens and underscores, so e.g. "Level
    Trigger Overlap" finds the adapter's spelling of it. Raises (listing what
    the camera offers) rather than silently arming in the wrong mode.
    """

    def _norm(text: str) -> str:
        return "".join(c for c in text.lower() if c.isalnum())

    allowed = list(mmc.getAllowedPropertyValues(label, "TriggerMode"))
    match = next((v for v in allowed if _norm(v) == _norm(mode)), None)
    if match is None:
        raise RuntimeError(f"{label} has no {mode!r} trigger mode (allowed: {allowed})")
    return match


def _internal_trigger_mode(
    mmc: CMMCorePlus, label: str, snapshot_mode: str | None
) -> str | None:
    """Pick the free-running (non-external) ``TriggerMode`` for Snap/Live.

    Prefers the mode the main process had the camera in before handing it
    off (that's what Snap/Live used before the camera moved to a worker),
    unless that was itself an external mode; then PVCAM's
    ``"Internal Trigger"``.
    """
    if not mmc.hasProperty(label, "TriggerMode"):
        return None
    allowed = set(mmc.getAllowedPropertyValues(label, "TriggerMode"))
    if (
        snapshot_mode
        and snapshot_mode in allowed
        and snapshot_mode not in EXTERNAL_TRIGGER_MODES
    ):
        return snapshot_mode
    if "Internal Trigger" in allowed:
        return "Internal Trigger"
    return None


def _frame_shape(img: np.ndarray) -> tuple[int, int]:
    """``(height, width)`` of a mono frame, or ``(0, 0)`` (slot shape) otherwise."""
    if img.ndim == 2:
        return int(img.shape[0]), int(img.shape[1])
    return 0, 0


#: Substrings of camera property names worth reporting in ArmedMsg.timing.
_TIMING_PROP_KEYS = ("Timing", "Trigger", "Expose", "Port", "Readout", "Clear")


#: Prefix of the Hamamatsu adapter's output-trigger properties (``OUTPUT TRIGGER
#: KIND[0]``, ``... DELAY[0]``, ``... PERIOD UNITS`` and so on): the Orca's SMA
#: output connectors, not the camera's trigger input.
OUTPUT_TRIGGER_PREFIX = "OUTPUT TRIGGER"


def _is_output_trigger_prop(prop: str) -> bool:
    """Whether *prop* configures one of the camera's output-trigger connectors."""
    return prop.upper().startswith(OUTPUT_TRIGGER_PREFIX)


def _is_trigger_or_timing_prop(prop: str) -> bool:
    """Whether *prop* is a trigger/expose-out/timing property (see the keys above).

    Used by the trigger-neutral mode (``CameraWorkerConfig.manage_trigger`` False)
    to refuse writing any such property, so the camera keeps its own internal
    trigger (``TriggerMode`` and friends stay untouched). ``Exposure`` itself is
    not one. The camera's output-trigger properties (``OUTPUT TRIGGER ...``) are
    exempt on purpose: the EPI strobe programs the Orca's programmable output
    (user decision 2026-12-09, lifting the 2026-11-18 rule for these only); they
    never change how the camera is triggered.
    """
    if _is_output_trigger_prop(prop):
        return False
    return prop != "Exposure" and any(k in prop for k in _TIMING_PROP_KEYS)


def _read_properties(
    mmc: CMMCorePlus, label: str, names: tuple[str, ...]
) -> dict[str, tuple[str, tuple[str, ...]]]:
    """``{name: (value, allowed values)}`` for the *names* the camera has."""
    out: dict[str, tuple[str, tuple[str, ...]]] = {}
    for name in names:
        if not mmc.hasProperty(label, name):
            continue
        allowed = tuple(str(v) for v in mmc.getAllowedPropertyValues(label, name))
        out[name] = (str(mmc.getProperty(label, name)), allowed)
    return out


def _read_camera_timing(mmc: CMMCorePlus, label: str) -> dict[str, str]:
    """Read *label*'s timing-related properties (see ``ArmedMsg.timing``).

    Must run after the acquisition is set up -- before that PVCAM refuses the
    ``Timing-*`` reads (``PL_ERR_ACQUISITION_SETUP_REQUIRED``). Unreadable
    properties are skipped, never raised.
    """
    timing: dict[str, str] = {}
    for prop in mmc.getDevicePropertyNames(label):
        if prop != "Exposure" and not any(k in prop for k in _TIMING_PROP_KEYS):
            continue
        try:
            timing[prop] = str(mmc.getProperty(label, prop))
        except Exception:
            continue
    try:
        x, y, w, h = mmc.getROI(label)
        timing["ROI"] = f"{x},{y},{w},{h}"
    except Exception:
        pass
    return timing


def _report_timing(
    mmc: CMMCorePlus, label: str, last: dict[str, str]
) -> dict[str, str]:
    """Read the camera timing, log it to stderr when it changed, return it."""
    timing = _read_camera_timing(mmc, label)
    if timing != last:
        summary = ", ".join(f"{k}={v}" for k, v in sorted(timing.items()))
        _log(label, f"camera timing: {summary}")
    return timing


def _stop_and_clear(mmc: CMMCorePlus, label: str) -> None:
    """Stop the camera's sequence (if running) and drop any buffered frames.

    Called at the end of every arm/drain cycle (bounded or live). New
    requirement now that a worker is armed/drained/stopped repeatedly across
    a whole session (Live toggles, Snaps, MDA runs) rather than exactly once
    per process lifetime, as it was when this module was MDA-only -- without
    this, frames left over in the camera's own circular buffer from one
    cycle could bleed into the next arm cycle's first frames.
    """
    if mmc.isSequenceRunning(label):
        mmc.stopSequenceAcquisition(label)
    mmc.clearCircularBuffer()


def _stop_after_failure(mmc: CMMCorePlus, label: str) -> None:
    """:func:`_stop_and_clear` after an error; a failure here is logged, not raised."""
    try:
        _stop_and_clear(mmc, label)
    except Exception:
        _log(
            label,
            f"stopping the camera after an error also failed:\n"
            f"{traceback.format_exc()}",
        )


def _wait_for_commit_headroom(
    frame_bytes: int,
    label: str,
    *,
    conn: Connection | None = None,
    free_slots: list[int] | None = None,
) -> StopCmd | ShutdownCmd | None:
    """Return once enough system commit is free for *frame_bytes*, else raise.

    Returns ``None`` immediately when the probe is unavailable
    (:func:`available_commit_bytes` is ``None``) or headroom is sufficient.
    Otherwise polls for up to ``COMMIT_HEADROOM_WAIT_S``; with *conn* and
    *free_slots* given, a Stop/Shutdown arriving meanwhile is returned (and
    handled by the caller as in the drain loops).

    Raises
    ------
    CommitHeadroomError
        Headroom did not recover within the wait.
    """
    required = required_headroom_bytes(frame_bytes)
    free = available_commit_bytes()
    if free is None or free >= required:
        return None
    _log(
        label,
        f"commit headroom low: {free // 2**20} MiB free, {required // 2**20} MiB "
        f"needed; waiting up to {COMMIT_HEADROOM_WAIT_S:g}s",
    )
    deadline = time.monotonic() + COMMIT_HEADROOM_WAIT_S
    while True:
        if conn is not None and free_slots is not None:
            stop_signal = _drain_incoming(conn, free_slots)
            if stop_signal is not None:
                return stop_signal
        if time.monotonic() >= deadline:
            raise CommitHeadroomError(free, required)
        time.sleep(_COMMIT_HEADROOM_POLL_S)
        free = available_commit_bytes()
        if free is None or free >= required:
            _log(label, "commit headroom recovered")
            return None


def _fetch_image(
    mmc: CMMCorePlus,
    getter: str,
    *,
    conn: Connection,
    free_slots: list[int],
    frame_bytes: int,
    label: str,
) -> tuple[np.ndarray, Any] | StopCmd | ShutdownCmd:
    """The ONLY place the worker calls an allocating pymmcore image getter.

    Runs the commit-headroom guard, then ``mmc.<getter>()``. Every call of
    ``popNextImageAndMD``/``getLastImageAndMD`` in this module goes through
    here, so none can skip the guard (a test enforces that no other call site
    exists).

    Returns
    -------
    tuple | StopCmd | ShutdownCmd
        ``(image, metadata)``, or the Stop/Shutdown that arrived while waiting
        for headroom (no getter call was made).

    Raises
    ------
    CommitHeadroomError
        Not enough commit, even after waiting; no getter call was made.
    """
    if getter not in _ALLOCATING_GETTERS:
        raise ValueError(f"unknown image getter {getter!r}")
    stop_signal = _wait_for_commit_headroom(
        frame_bytes, label, conn=conn, free_slots=free_slots
    )
    if stop_signal is not None:
        return stop_signal
    result: tuple[np.ndarray, Any] = getattr(mmc, getter)()
    return result


def _commit_error_msg(label: str, exc: CommitHeadroomError) -> ErrorMsg:
    return ErrorMsg(
        camera_label=label,
        exc_type="CommitHeadroomError",
        message=str(exc),
        traceback_text="",
    )


def _drain_sequence(
    mmc: CMMCorePlus,
    conn: Connection,
    shm: SharedMemory,
    config: CameraWorkerConfig,
    n_images: int,
) -> bool:
    """Pop frames off the camera's circular buffer until *n_images* or a stop.

    Parameters
    ----------
    mmc : CMMCorePlus
        The worker's own core instance, already armed via
        ``startSequenceAcquisition``.
    conn : Connection
        The pipe to the main process.
    shm : SharedMemory
        The attached frame ring buffer to write pixel data into.
    config : CameraWorkerConfig
        Supplies ``camera_label`` and ``slot_nbytes``.
    n_images : int
        The number of frames this arm cycle expects.

    Returns
    -------
    bool
        ``True`` if a ``ShutdownCmd`` ended this drain -- the caller
        (``run_camera_worker``) must break its outer command loop and exit
        the process. ``False`` for an ordinary ``StopCmd``, an unexpected
        sequence stop, or normal completion -- the caller returns to
        waiting for the next ``ArmCmd``.
    """
    label = config.camera_label
    free_slots = list(range(config.n_slots))
    slice_idx = 0
    images_collected = 0
    last_image_time = time.monotonic()
    last_stall_report = 0.0

    while images_collected < n_images:
        stop_signal = _drain_incoming(conn, free_slots)
        if stop_signal is not None:
            _stop_and_clear(mmc, label)
            conn.send(StoppedMsg(label, images_collected, _token(stop_signal)))
            return isinstance(stop_signal, ShutdownCmd)

        remaining = mmc.getRemainingImageCount()
        if remaining > 0:
            if not free_slots:
                stop_signal = _wait_for_free_slot(conn, free_slots, label)
                if stop_signal is not None:
                    _stop_and_clear(mmc, label)
                    conn.send(StoppedMsg(label, images_collected, _token(stop_signal)))
                    return isinstance(stop_signal, ShutdownCmd)

            try:
                fetched = _fetch_image(
                    mmc,
                    "popNextImageAndMD",
                    conn=conn,
                    free_slots=free_slots,
                    frame_bytes=config.slot_nbytes,
                    label=label,
                )
            except CommitHeadroomError as exc:
                _log(label, f"stopping acquisition: {exc}")
                _stop_after_failure(mmc, label)
                conn.send(_commit_error_msg(label, exc))
                return False
            if isinstance(fetched, StopCmd | ShutdownCmd):
                _stop_and_clear(mmc, label)
                conn.send(StoppedMsg(label, images_collected, _token(fetched)))
                return isinstance(fetched, ShutdownCmd)
            img, mm_meta = fetched
            slot = free_slots.pop(0)
            try:
                camera_metadata = dict(mm_meta.items())
            except Exception:
                camera_metadata = {}

            data = img.tobytes()
            if len(data) > config.slot_nbytes:
                raise ValueError(
                    f"{label}: frame is {len(data)} bytes, exceeds this "
                    f"worker's {config.slot_nbytes}-byte frame slots"
                )
            offset = slot * config.slot_nbytes
            shm.buf[offset : offset + len(data)] = data
            height, width = _frame_shape(img)
            conn.send(
                FrameMsg(
                    camera_label=label,
                    slot_index=slot,
                    slice_idx=slice_idx,
                    nbytes=len(data),
                    camera_metadata=camera_metadata,
                    images_remaining=remaining - 1,
                    worker_perf_counter=time.perf_counter(),
                    height=height,
                    width=width,
                )
            )
            slice_idx += 1
            images_collected += 1
            last_image_time = time.monotonic()
        elif not mmc.isSequenceRunning():
            _stop_and_clear(mmc, label)
            conn.send(
                ErrorMsg(
                    camera_label=label,
                    exc_type="RuntimeError",
                    message=(
                        f"Sequence stopped unexpectedly after "
                        f"{images_collected}/{n_images} images."
                    ),
                    traceback_text="",
                )
            )
            return False
        else:
            now = time.monotonic()
            if (
                now - last_image_time > _STALL_TIMEOUT_S
                and now - last_stall_report >= 1.0
            ):
                last_stall_report = now
                conn.send(
                    StalledMsg(
                        camera_label=label,
                        images_collected=images_collected,
                        seconds_since_last_image=now - last_image_time,
                    )
                )
            time.sleep(0.005)

    # We deliberately armed for more than n_images (see _ARM_COUNT_PADDING),
    # so the camera's own stopOnOverflow won't have ended the sequence yet --
    # our software count reaching the true target is what decides "done".
    _stop_and_clear(mmc, label)
    conn.send(StoppedMsg(label, images_collected))
    return False


def _drain_live(
    mmc: CMMCorePlus,
    conn: Connection,
    shm: SharedMemory,
    config: CameraWorkerConfig,
) -> bool:
    """Ship the newest camera frame to the main process, dropping the rest.

    Free-running counterpart to :func:`_drain_sequence` for Live streaming:
    no target frame count, no ``_ARM_COUNT_PADDING`` over-arm/software-stop
    dance (there's no hardware trigger jitter to race here -- the camera is
    simply told to run and told to stop).

    Unlike ``_drain_sequence``, this does **not** drain the circular buffer
    oldest-frame-first with ``popNextImageAndMD``. On this rig's real frame
    rate (~100 fps at ~11 MB/frame on a Kinetix/PVCAM camera) that FIFO drain
    could not keep up, so the 4096 MB buffer backed up and the Live preview
    lagged reality by up to ~4 s (observed on the rig 2026-10-05; matches the
    buffer's ~370-frame capacity at that rate). A live preview only ever
    wants to *see* the most recent frame, not work through a backlog -- so
    this instead grabs the newest frame with ``getLastImageAndMD`` and throws
    away everything else in the buffer with ``clearCircularBuffer``,
    mirroring the non-worker preview's own newest-frame logic (see
    ``_pop_latest_frame_group`` in ``widgets/image_preview/_preview_base.py``).

    Two independent caps bound how fast frames are actually shipped, no
    matter how fast the camera itself is running:

    - **Rate cap** (``config.live_max_fps``): a frame is fetched and sent
      only once at least ``1 / live_max_fps`` seconds have elapsed since
      the last send (``<= 0`` means uncapped). Between sends, the camera's
      circular buffer is left alone to keep filling -- the next send drops
      it wholesale, so pixel data is never read unless it's about to be
      used.
    - **In-flight cap** (``_LIVE_MAX_IN_FLIGHT``): at most this many
      ``FrameMsg`` messages may be outstanding (sent but not yet freed via
      ``SlotFreeCmd``) at once, so a stalled *main* process can't let
      frames pile up on the pipe/shm side either. This is always kept
      ``<= config.n_slots``, so (unlike ``_drain_sequence``) a free slot is
      always available whenever a send is actually due, and the
      ``_wait_for_free_slot`` blocking-wait dance is never needed here.

    Parameters
    ----------
    mmc : CMMCorePlus
        The worker's own core instance, already armed via
        ``startContinuousSequenceAcquisition``.
    conn : Connection
        The pipe to the main process.
    shm : SharedMemory
        The attached frame ring buffer to write pixel data into.
    config : CameraWorkerConfig
        Supplies ``camera_label``, ``slot_nbytes``, ``n_slots``, and
        ``live_max_fps``.

    Returns
    -------
    bool
        ``True`` if a ``ShutdownCmd`` ended this drain (caller must exit the
        process), ``False`` for an ordinary ``StopCmd`` or an unexpected
        sequence stop (caller returns to waiting for the next arm command).
    """
    label = config.camera_label
    max_in_flight = min(_LIVE_MAX_IN_FLIGHT, config.n_slots)
    free_slots = list(range(config.n_slots))
    slice_idx = 0
    images_collected = 0
    last_image_time = time.monotonic()
    last_stall_report = 0.0
    # -inf so the first iteration is always "due", whatever time.monotonic()
    # happens to return.
    last_send_time = -float("inf")
    min_send_interval = 1.0 / config.live_max_fps if config.live_max_fps > 0 else 0.0
    sent_since_report = 0
    skipped_since_report = 0
    last_report_time = time.monotonic()

    while True:
        stop_signal = _drain_incoming(conn, free_slots)
        if stop_signal is not None:
            _stop_and_clear(mmc, label)
            conn.send(StoppedMsg(label, images_collected, _token(stop_signal)))
            return isinstance(stop_signal, ShutdownCmd)

        now = time.monotonic()
        if now - last_report_time >= _LIVE_STATUS_REPORT_INTERVAL_S:
            _log(
                label,
                f"live: sent {sent_since_report} frames, skipped "
                f"{skipped_since_report} in {now - last_report_time:.1f}s",
            )
            sent_since_report = 0
            skipped_since_report = 0
            last_report_time = now

        remaining = mmc.getRemainingImageCount()
        if remaining > 0:
            # A frame is actually available -- reset the stall clock here,
            # independent of whether the caps below let us send it. If this
            # only reset on a *send*, the rate cap alone could make a
            # healthy camera look stalled.
            last_image_time = now

        in_flight = config.n_slots - len(free_slots)
        due = min_send_interval <= 0.0 or (now - last_send_time) >= min_send_interval
        if remaining > 0 and due and in_flight < max_in_flight:
            try:
                fetched = _fetch_image(
                    mmc,
                    "getLastImageAndMD",
                    conn=conn,
                    free_slots=free_slots,
                    frame_bytes=config.slot_nbytes,
                    label=label,
                )
            except CommitHeadroomError as exc:
                _log(label, f"stopping live view: {exc}")
                _stop_after_failure(mmc, label)
                conn.send(_commit_error_msg(label, exc))
                return False
            if isinstance(fetched, StopCmd | ShutdownCmd):
                _stop_and_clear(mmc, label)
                conn.send(StoppedMsg(label, images_collected, _token(fetched)))
                return isinstance(fetched, ShutdownCmd)
            img, mm_meta = fetched
            slot = free_slots.pop(0)
            try:
                camera_metadata = dict(mm_meta.items())
            except Exception:
                camera_metadata = {}

            if img.nbytes > config.slot_nbytes:
                raise ValueError(
                    f"{label}: frame is {img.nbytes} bytes, exceeds this "
                    f"worker's {config.slot_nbytes}-byte frame slots"
                )
            # Copy pixels straight into the slot (no tobytes() intermediate),
            # and do it *before* dropping the rest of the buffer below.
            dst: np.ndarray = np.ndarray(
                img.shape,
                dtype=img.dtype,
                buffer=shm.buf,
                offset=slot * config.slot_nbytes,
            )
            dst[...] = img
            mmc.clearCircularBuffer()

            skipped = remaining - 1
            height, width = _frame_shape(img)
            conn.send(
                FrameMsg(
                    camera_label=label,
                    slot_index=slot,
                    slice_idx=slice_idx,
                    nbytes=img.nbytes,
                    camera_metadata=camera_metadata,
                    images_remaining=skipped,
                    worker_perf_counter=time.perf_counter(),
                    height=height,
                    width=width,
                )
            )
            slice_idx += 1
            images_collected += 1
            last_send_time = now
            sent_since_report += 1
            skipped_since_report += skipped
        elif remaining == 0 and not mmc.isSequenceRunning():
            _stop_and_clear(mmc, label)
            conn.send(
                ErrorMsg(
                    camera_label=label,
                    exc_type="RuntimeError",
                    message=(
                        f"Live sequence stopped unexpectedly after "
                        f"{images_collected} images."
                    ),
                    traceback_text="",
                )
            )
            return False
        else:
            # Either nothing is available yet, or a frame is waiting but
            # isn't due to be sent (rate cap) or there's no in-flight
            # headroom -- either way, don't touch the camera; just keep
            # servicing the pipe and check back shortly.
            if (
                now - last_image_time > _STALL_TIMEOUT_S
                and now - last_stall_report >= 1.0
            ):
                last_stall_report = now
                conn.send(
                    StalledMsg(
                        camera_label=label,
                        images_collected=images_collected,
                        seconds_since_last_image=now - last_image_time,
                    )
                )
            time.sleep(0.005)


def run_camera_worker(config: CameraWorkerConfig, conn: Connection) -> None:
    """``Process`` target: own *config.camera_label* for the life of the process.

    Parameters
    ----------
    config : CameraWorkerConfig
        Which camera to load and how to configure it.
    conn : Connection
        The pipe half connected to this worker's
        :class:`~pymmcore_gui.asi_z_stack.worker_pool.CameraWorkerHandle` in
        the main process.
    """
    label = config.camera_label
    log_file: TextIO | None = None
    if config.stderr_log_file:
        # Redirect BEFORE anything else runs, so even a startup failure
        # (the except block just below) or a hang with zero further output
        # still leaves whatever _log()/traceback lines did fire somewhere
        # recoverable -- see CameraWorkerConfig.stderr_log_file's docstring.
        # Best-effort: falling back to inherited stderr beats crashing the
        # worker over a logging setup failure.
        try:
            log_file = open(config.stderr_log_file, "a", buffering=1)
            sys.stderr = log_file
            sys.stdout = log_file
        except OSError:
            pass
    # A native crash (e.g. pvcam64.dll) kills the process without a Python
    # traceback; this dumps every thread's stack into the worker's log file
    # (kept alive by ``log_file``), or onto the original stderr without one.
    # It does not dump for 0xc0000409 (fast-fail / stack buffer overrun) crashes;
    # the exit code is still logged by the service.
    try:
        faulthandler.enable(
            file=log_file if log_file is not None else sys.stderr,
            all_threads=True,
        )
    except Exception:  # best-effort, e.g. no usable stderr under pythonw
        pass
    try:
        mmc = CMMCorePlus()
        mmc.setCircularBufferMemoryFootprint(config.circular_buffer_mb)
        mmc.loadDevice(
            label, config.adapter_module, config.adapter_device_name or label
        )
        for prop, value in config.pre_init_props:
            mmc.setProperty(label, prop, value)
        mmc.initializeDevice(label)
        _apply_snapshot(mmc, config)
        mmc.setCameraDevice(label)
        external_mode: str | None = None
        internal_mode: str | None = None
        expose_out_prop: str | None = None
        normal_expose_out: str | None = None
        if config.manage_trigger:
            external_mode = preferred_external_trigger_mode(mmc, label)
            internal_mode = _internal_trigger_mode(
                mmc, label, config.property_snapshot.get("TriggerMode")
            )
            _log(
                label,
                f"trigger modes: internal={internal_mode!r} external={external_mode!r}",
            )
            expose_out_prop = _expose_out_property(mmc, label)
            normal_expose_out = (
                mmc.getProperty(label, expose_out_prop) if expose_out_prop else None
            )
        else:
            _log(label, "trigger-neutral: TriggerMode/expose-out left untouched")
        shm = SharedMemory(name=config.shm_name, create=False)
    except Exception:
        _log(label, f"startup failed:\n{traceback.format_exc()}")
        conn.send(
            ErrorMsg(
                camera_label=label,
                exc_type="StartupError",
                message="worker failed to load/initialize its camera",
                traceback_text=traceback.format_exc(),
            )
        )
        return

    conn.send(ReadyMsg(label))
    last_timing: dict[str, str] = {}

    try:
        while True:
            try:
                cmd = conn.recv()
            except EOFError:
                break

            if isinstance(cmd, ArmCmd):
                shutdown_requested = False
                _log(
                    label,
                    f"ArmCmd n_images={cmd.n_images} "
                    f"external_trigger={cmd.external_trigger} "
                    f"trigger_mode={cmd.trigger_mode!r} "
                    f"exposure_ms={cmd.exposure_ms} "
                    f"commit_avail={format_gib(available_commit_bytes())}",
                )
                try:
                    _wait_for_commit_headroom(config.slot_nbytes, label)
                    if config.manage_trigger:
                        mode: str | None
                        if cmd.trigger_mode is not None:
                            mode = _require_trigger_mode(mmc, label, cmd.trigger_mode)
                        else:
                            mode = (
                                external_mode if cmd.external_trigger else internal_mode
                            )
                        _set_trigger_mode(mmc, label, mode)
                        _set_expose_out(
                            mmc,
                            label,
                            expose_out_prop,
                            cmd.expose_out_mode or normal_expose_out,
                        )
                    elif (
                        cmd.external_trigger
                        or cmd.trigger_mode is not None
                        or cmd.expose_out_mode is not None
                    ):
                        _log(
                            label,
                            "trigger-neutral: ignoring the requested trigger/"
                            "expose-out mode; the camera's own trigger is kept",
                        )
                    _set_exposure(mmc, label, cmd.exposure_ms)
                    armed_count = cmd.n_images + _ARM_COUNT_PADDING
                    mmc.startSequenceAcquisition(label, armed_count, 0, True)
                    last_timing = _report_timing(mmc, label, last_timing)
                    conn.send(ArmedMsg(label, last_timing))
                    shutdown_requested = _drain_sequence(
                        mmc, conn, shm, config, cmd.n_images
                    )
                except CommitHeadroomError as exc:
                    _log(label, f"arm refused: {exc}")
                    _stop_after_failure(mmc, label)
                    conn.send(_commit_error_msg(label, exc))
                except Exception:
                    _log(label, f"arm/drain failed:\n{traceback.format_exc()}")
                    # Never leave a half-armed camera running: the next arm
                    # would fail with "can not be executed while sequence
                    # acquisition is running".
                    _stop_after_failure(mmc, label)
                    conn.send(
                        ErrorMsg(
                            camera_label=label,
                            exc_type="AcquisitionError",
                            message="worker failed during arm/drain",
                            traceback_text=traceback.format_exc(),
                        )
                    )
                if shutdown_requested:
                    break
            elif isinstance(cmd, ArmLiveCmd):
                shutdown_requested = False
                _log(
                    label,
                    f"ArmLiveCmd exposure_ms={cmd.exposure_ms} "
                    f"commit_avail={format_gib(available_commit_bytes())}",
                )
                try:
                    _wait_for_commit_headroom(config.slot_nbytes, label)
                    if config.manage_trigger:
                        _set_trigger_mode(mmc, label, internal_mode)
                        _set_expose_out(mmc, label, expose_out_prop, normal_expose_out)
                    _set_exposure(mmc, label, cmd.exposure_ms)
                    mmc.startContinuousSequenceAcquisition(0)
                    last_timing = _report_timing(mmc, label, last_timing)
                    conn.send(ArmedMsg(label, last_timing))
                    shutdown_requested = _drain_live(mmc, conn, shm, config)
                except CommitHeadroomError as exc:
                    _log(label, f"live arm refused: {exc}")
                    _stop_after_failure(mmc, label)
                    conn.send(_commit_error_msg(label, exc))
                except Exception:
                    _log(label, f"live arm/drain failed:\n{traceback.format_exc()}")
                    _stop_after_failure(mmc, label)
                    conn.send(
                        ErrorMsg(
                            camera_label=label,
                            exc_type="AcquisitionError",
                            message="worker failed during live arm/drain",
                            traceback_text=traceback.format_exc(),
                        )
                    )
                if shutdown_requested:
                    break
            elif isinstance(cmd, StopCmd):
                running = mmc.isSequenceRunning(label)
                _log(label, f"StopCmd sequence_running={running}")
                if running:
                    mmc.stopSequenceAcquisition(label)
                if cmd.token:
                    conn.send(StoppedMsg(label, 0, cmd.token))
            elif isinstance(cmd, ShutdownCmd):
                break
            elif isinstance(cmd, SetROICmd):
                # Only reachable here (the idle command loop), never mid-drain
                # -- ROI changes only make sense while this camera isn't
                # streaming, matching the real hardware constraint.
                try:
                    mmc.setROI(label, cmd.x, cmd.y, cmd.w, cmd.h)
                    x, y, w, h = mmc.getROI(label)
                    conn.send(RoiMsg(label, x, y, w, h))
                except Exception as exc:
                    conn.send(RoiMsg(label, 0, 0, 0, 0, error=str(exc)))
            elif isinstance(cmd, SetPropertiesCmd):
                # Idle-loop only, like SetROICmd: e.g. PVCAM rejects a Port
                # change while a sequence is running.
                try:
                    for prop, value in cmd.values:
                        if not config.manage_trigger and _is_trigger_or_timing_prop(
                            prop
                        ):
                            raise RuntimeError(
                                f"{label} is trigger-neutral: refusing to set {prop!r}"
                            )
                        mmc.setProperty(label, prop, value)
                    conn.send(PropertiesSetMsg(label))
                except Exception as exc:
                    conn.send(PropertiesSetMsg(label, error=str(exc)))
            elif isinstance(cmd, GetPropertiesCmd):
                try:
                    conn.send(
                        PropertyValuesMsg(
                            label, _read_properties(mmc, label, cmd.names)
                        )
                    )
                except Exception as exc:
                    conn.send(PropertyValuesMsg(label, error=str(exc)))
            elif isinstance(cmd, GetROICmd):
                try:
                    x, y, w, h = mmc.getROI(label)
                    conn.send(RoiMsg(label, x, y, w, h))
                except Exception as exc:
                    conn.send(RoiMsg(label, 0, 0, 0, 0, error=str(exc)))
    finally:
        try:
            if mmc.isSequenceRunning(label):
                mmc.stopSequenceAcquisition(label)
        except Exception:
            pass
        try:
            mmc.unloadDevice(label)
        except Exception:
            pass
        shm.close()
