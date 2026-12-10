"""Best-effort, idempotent hardware shutdown for a `CMMCorePlus` instance.

Closing the app must always cleanly stop acquisition and unload devices
before exit. Skipping this leaves camera device adapters (e.g. PVCAM) without
a call to their C++ `Shutdown()`, which can leave the vendor driver's
kernel-mode component believing the device is still active -- a state that
has been observed to crash (BSOD) the OS when the camera is later
power-cycled.
"""

from __future__ import annotations

import logging
import threading
import time
from functools import wraps
from typing import TYPE_CHECKING, Any

from pymmcore_gui.asi_z_stack.common import HardwareConstants
from pymmcore_gui.asi_z_stack.worker_pool import DEFAULT_STALL_TIMEOUT_S

if TYPE_CHECKING:
    from collections.abc import Callable
    from threading import Thread

    from pymmcore_plus import CMMCorePlus

    from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService

logger = logging.getLogger("pymmcore_gui")

_LIVE_STOP_TIMEOUT_S = 5.0
# The MDA join budget before the camera-worker timeouts were added to it; kept
# for the engine's teardown_sequence and the runner's own finish.
_MDA_TEARDOWN_TIMEOUT_S = 10.0


def _mda_cancel_timeout_s(hw: HardwareConstants) -> float:
    """How long a cancelled MDA on camera workers can take to stop.

    The engine sees a cancel only when ``exec_event`` yields its next frame.
    Until then it may wait for an arm (``worker_arm_timeout_s``) and then for
    a frame (the ``iter_frames`` stall guard); the two waits run one after the
    other, and the ``finally`` that follows runs ``stop_and_drain``
    (``worker_shutdown_timeout_s``) before teardown.
    """
    return (
        hw.worker_arm_timeout_s
        + DEFAULT_STALL_TIMEOUT_S
        + hw.worker_shutdown_timeout_s
        + _MDA_TEARDOWN_TIMEOUT_S
    )


_MDA_CANCEL_TIMEOUT_S = _mda_cancel_timeout_s(HardwareConstants())
_UNLOAD_TIMEOUT_S = 10.0
_WORKER_QUIESCE_TIMEOUT_S = 5.0
_CAMERA_SERVICE_SHUTDOWN_TIMEOUT_S = 10.0
_POLL_INTERVAL_S = 0.05

_LAST_MDA_THREAD_ATTR = "_mmcore_gui_last_mda_thread"
_RUN_MDA_WRAPPED_ATTR = "_mmcore_gui_run_mda_wrapped"


def track_mda_thread(mmc: CMMCorePlus) -> None:
    """Idempotently wrap ``mmc.run_mda`` so its `Thread` is tracked for shutdown.

    Without this, `shutdown_mmcore` can only poll the runner's phase
    while cancelling an in-progress MDA -- and that is racy: `MDARunner.cancel()`
    can flip the runner's state to a non-running one (making `is_running()`
    return `False`) *before* the acquisition thread has actually finished a
    blocking hardware call (e.g. mid-``engine.setup_sequence()``). Capturing the
    real `Thread` and `.join()`-ing it (done in `shutdown_mmcore`) is not racy:
    it only returns once that thread has truly stopped talking to hardware.

    The thread records itself as the first thing it does (by wrapping ``mmc.mda.run``),
    not only after ``run_mda`` returns, so a run that fails at once is already known
    as the run thread when the threading excepthook sees it (`_exceptions`).
    """
    if getattr(mmc, _RUN_MDA_WRAPPED_ATTR, False):
        return
    original_run_mda = mmc.run_mda
    original_run = mmc.mda.run
    lock = threading.Lock()
    # The thread ``id`` of a ``run_mda`` caller whose run thread has not recorded
    # itself yet; None otherwise (also for a ``mda.run`` called directly).
    pending_caller: list[int | None] = [None]

    @wraps(original_run)
    def _recording_run(*args: Any, **kwargs: Any) -> Any:
        # First statement of the run thread: record it before the runner, the engine
        # or a writer can raise, so the threading excepthook (which runs after this
        # thread ends) always finds it. ``run_mda`` only returns the Thread after
        # starting it, which is too late for a run that fails at once.
        me = threading.current_thread()
        with lock:
            if pending_caller[0] is not None and pending_caller[0] != me.ident:
                pending_caller[0] = None
                setattr(mmc, _LAST_MDA_THREAD_ATTR, me)
        return original_run(*args, **kwargs)

    @wraps(original_run_mda)
    def _tracked_run_mda(*args: Any, **kwargs: Any) -> Thread:
        with lock:
            pending_caller[0] = threading.get_ident()
        try:
            thread = original_run_mda(*args, **kwargs)
        except BaseException:
            with lock:  # no thread was started (e.g. a run is already going)
                pending_caller[0] = None
            raise
        # Not cleared on success: the new thread may not have reached
        # ``_recording_run`` yet, and it clears this itself.
        # Also set here: covers a ``run_mda`` that does not go through ``mda.run``.
        setattr(mmc, _LAST_MDA_THREAD_ATTR, thread)
        return thread

    mmc.mda.run = _recording_run  # type: ignore[method-assign]
    mmc.run_mda = _tracked_run_mda  # type: ignore[method-assign]
    setattr(mmc, _RUN_MDA_WRAPPED_ATTR, True)


def shutdown_mmcore(
    mmc: CMMCorePlus,
    *,
    mda_thread: Thread | None = None,
    camera_worker_service: CameraWorkerService | None = None,
    live_stop_timeout: float = _LIVE_STOP_TIMEOUT_S,
    mda_cancel_timeout: float | None = None,
    unload_timeout: float = _UNLOAD_TIMEOUT_S,
    worker_quiesce_timeout: float = _WORKER_QUIESCE_TIMEOUT_S,
    camera_service_shutdown_timeout: float = _CAMERA_SERVICE_SHUTDOWN_TIMEOUT_S,
) -> None:
    """Stop any running acquisition and unload all devices from *mmc*.

    Safe to call more than once (e.g. from both a window's `closeEvent` and
    `QApplication.aboutToQuit`) and safe to call when nothing is running.
    Every step is independently guarded with a try/except and a bounded
    timeout so that one slow or misbehaving device adapter cannot prevent the
    rest of the sequence from running, and cannot prevent the process from
    exiting.

    If *mda_thread* is not given, the thread from the most recent
    ``mmc.run_mda()`` call is used, provided :func:`track_mda_thread` has been
    called on *mmc* at some point (e.g. once at GUI startup).

    Order:

    1. If an MDA is running, cancel it and join its thread **first**. The
       MDA thread reads the camera workers' pipes and shared memory; shutting
       the workers down under it cuts the current volume short (a worker's
       early ``StoppedMsg`` reads as a normal end) and frees shared memory the
       thread may be reading. *mda_cancel_timeout* (default: the engine's arm
       wait, stall wait and drain, plus teardown, plus one exposure when the EPI
       engine is installed) covers that thread's own stop path. If it times
       out, that is logged at ERROR and the rest of the sequence runs anyway.
    2. *camera_worker_service*, if given and active, is shut down before
       ``_stop_live``, whose ``mmc.isSequenceRunning()`` checks are no-ops
       for cameras owned by worker processes (``mmc`` never sees them
       running): the service shutdown is what stops Live on those cameras.
       From its first event to its teardown an MDA holds the workers alone,
       so Live cannot be running then. Before the first event (the runner is
       preparing) Live may still stream; step 1 then delays its stop by the
       join. The lasers are closed after both steps either way.
    3. Live on the main core; then, only if step 1 did not run, the (no-op)
       MDA cancel, joined for at most ``_MDA_TEARDOWN_TIMEOUT_S`` (the old
       budget); then the lasers.
       With no MDA running, including a live MDA thread whose runner is
       already idle (it is only flushing saved data), the steps are the same,
       in the same order and with the same bounds, as before step 1 existed.
    4. Every TGLED channel is closed (a no-op on a configuration without
       TGLED devices), then the EPI (Orca) camera service is shut down, if
       EPI mode ever created one. Both come after step 1 on purpose: an EPI
       MDA reads the Orca's pipes and opens and closes the LEDs from its
       thread, so neither may be touched until that thread has stopped. The
       LEDs are closed before the unload, and the EPI service stops before
       it as well. Then background readers and ``unloadAllDevices``.
    """
    if mda_thread is None:
        mda_thread = getattr(mmc, _LAST_MDA_THREAD_ATTR, None)
    if mda_cancel_timeout is None:
        mda_cancel_timeout = _MDA_CANCEL_TIMEOUT_S + _epi_cancel_extra_s(mmc)
    mda_cancelled = False
    if _mda_is_running(mmc, mda_thread):
        _cancel_mda_and_wait(
            mmc, mda_thread, mda_cancel_timeout, timeout_level=logging.ERROR
        )
        mda_cancelled = True
    if camera_worker_service is not None:
        _shutdown_camera_worker_service(
            camera_worker_service, camera_service_shutdown_timeout
        )
    _stop_live(mmc, live_stop_timeout)
    if not mda_cancelled:
        _cancel_mda_and_wait(
            mmc, mda_thread, min(mda_cancel_timeout, _MDA_TEARDOWN_TIMEOUT_S)
        )
    _close_lasers()
    _close_leds(mmc)
    _shutdown_epi_camera_service(camera_service_shutdown_timeout)
    _quiesce_background_reads(worker_quiesce_timeout)
    _run_with_timeout(mmc.unloadAllDevices, unload_timeout, "unloadAllDevices")


def _epi_cancel_extra_s(mmc: CMMCorePlus) -> float:
    """Extra join seconds for the EPI engine: its frame wait grows with the exposure.

    The budget is built from the OPM constants, whose stall guard is a flat 5 s;
    an EPI event waits ``5 s + exposure``. Zero for any other engine.
    """
    try:
        from pymmcore_gui.epi._engine import EpiMDAEngine

        engine = mmc.mda.engine
        if isinstance(engine, EpiMDAEngine):
            return float(engine.cancel_wait_extra_s())
    except Exception:
        logger.exception("Could not work out the EPI exposure for the MDA join")
    return 0.0


def _shutdown_camera_worker_service(
    camera_worker_service: CameraWorkerService, timeout_s: float
) -> None:
    try:
        camera_worker_service.shutdown(timeout=timeout_s)
    except Exception:
        logger.exception("Error shutting down persistent camera worker service")


def _shutdown_epi_camera_service(timeout_s: float) -> None:
    """Shut the EPI (Orca) camera service down, if EPI ever created one."""
    try:
        from pymmcore_gui.epi._camera_service import shutdown_epi_service

        shutdown_epi_service(timeout_s)
    except Exception:
        logger.exception("Error shutting down the EPI camera worker service")


def _stop_live(mmc: CMMCorePlus, timeout_s: float) -> None:
    try:
        if mmc.isSequenceRunning():
            logger.info("Stopping live sequence acquisition before shutdown")
            _run_with_timeout(
                mmc.stopSequenceAcquisition, timeout_s, "stopSequenceAcquisition"
            )
            _wait_until(lambda: not mmc.isSequenceRunning(), timeout_s)
    except Exception:
        logger.exception("Error stopping live sequence acquisition during shutdown")


def _mda_is_running(mmc: CMMCorePlus, mda_thread: Thread | None) -> bool:
    """Whether the MDA runner is in the middle of a run.

    Decided on the runner's phase: anything but IDLE (PREPARING through
    FINISHING, which includes ``teardown_sequence``, where ``is_running()`` is
    already False) counts, as long as the MDA thread, if known, is alive. An
    IDLE runner does not count even when its thread is still alive: the thread
    then only waits for the save handlers to flush, and nothing it does
    touches the camera workers.
    """
    try:
        from pymmcore_plus.mda import RunState

        if mmc.mda.status.phase is RunState.IDLE:
            return False
    except Exception:
        logger.exception("Error checking whether an MDA is running during shutdown")
        return False
    return mda_thread is None or mda_thread.is_alive()


def _cancel_mda_and_wait(
    mmc: CMMCorePlus,
    mda_thread: Thread | None,
    timeout_s: float,
    *,
    timeout_level: int = logging.WARNING,
) -> None:
    try:
        mmc.mda.cancel()  # no-op if nothing is running
    except Exception:
        logger.exception("Error requesting MDA cancel during shutdown")
        return

    if mda_thread is not None:
        mda_thread.join(timeout_s)
        if mda_thread.is_alive():
            logger.log(
                timeout_level,
                "MDA thread did not finish within %.1fs; continuing shutdown anyway",
                timeout_s,
            )
    else:
        # No thread handle available (e.g. an MDA started outside the GUI's
        # MDA widget). Best-effort fallback.
        # Wait on the runner's phase, not is_running(), which is already False
        # while teardown_sequence still runs.
        _wait_until(lambda: not _mda_is_running(mmc, None), timeout_s)
        if timeout_level >= logging.ERROR and _mda_is_running(mmc, None):
            logger.log(
                timeout_level,
                "MDA did not stop within %.1fs; continuing shutdown anyway",
                timeout_s,
            )


def _quiesce_background_reads(timeout_s: float) -> None:
    """Drain background worker threads (telemetry pollers) before unloading.

    Widget pollers -- CRISP autofocus, stage position, ... -- read device
    properties on ``superqt`` worker threads. ``unloadAllDevices`` runs on its
    own thread (see ``_run_with_timeout``), so a read still in flight races the
    unload and pymmcore-plus logs ``No device with label ...`` warnings. Waiting
    for the workers to finish first lets any in-flight read complete against
    still-loaded devices. Bounded so a stuck read cannot block shutdown.
    """
    try:
        from superqt.utils import WorkerBase

        WorkerBase.await_workers(msecs=int(timeout_s * 1000))
    except RuntimeError:
        logger.warning(
            "Background worker threads did not finish within %.1fs; "
            "continuing shutdown anyway",
            timeout_s,
        )
    except Exception:
        logger.exception("Error waiting for background workers during shutdown")


def _close_lasers() -> None:
    try:
        from pymmcore_gui.asi_z_stack.asi_controller import close_all_lasers

        close_all_lasers()
    except Exception:
        logger.exception("Error closing lasers during shutdown")


def _close_leds(mmc: CMMCorePlus) -> None:
    """Close every TGLED channel, in every mode (never blocks the rest of shutdown)."""
    try:
        from pymmcore_gui._settings import SettingsV1
        from pymmcore_gui.epi._led import all_leds_off
        from pymmcore_gui.epi._strobe import active_session

        if active_session() is not None:
            from pymmcore_gui.epi._camera_service import restore_strobe

            # TGLED percents 0, TTL off, PLogic cleared, Orca output back
            restore_strobe("app shutdown")
        all_leds_off(mmc, SettingsV1.instance().epi.card_address, report="app shutdown")
    except Exception:
        logger.exception("Error closing LEDs during shutdown")


def _wait_until(predicate: Callable[[], bool], timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while not predicate() and time.monotonic() < deadline:
        time.sleep(_POLL_INTERVAL_S)


def _run_with_timeout(fn: Callable[[], None], timeout_s: float, label: str) -> None:
    """Run *fn* on a daemon thread; log and give up (without blocking) on timeout."""
    errors: list[BaseException] = []

    def _target() -> None:
        try:
            fn()
        except BaseException as exc:
            errors.append(exc)

    t = threading.Thread(target=_target, name=f"mmcore-shutdown-{label}", daemon=True)
    t.start()
    t.join(timeout_s)
    if t.is_alive():
        logger.warning(
            "%s did not complete within %.1fs; abandoning and continuing shutdown",
            label,
            timeout_s,
        )
    elif errors:
        logger.exception("Error during %s", label, exc_info=errors[0])
    else:
        logger.debug("%s completed", label)
