"""Defines actions that act on the global CMMCore instance."""

from __future__ import annotations

import logging
from contextlib import suppress
from pathlib import Path
from typing import TYPE_CHECKING

from pymmcore_gui._qt.QtCore import QObject, Qt
from pymmcore_gui.epi._mode import (
    ScopeMode,
    active_controller,
    current_mode,
    force_opm_if_epi,
)

from ._action_info import ActionInfo, ActionKey

if TYPE_CHECKING:
    from collections.abc import Callable

    import numpy as np
    from pymmcore_plus import CMMCorePlus

    from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService

    from ._core_qaction import QCoreAction

logger = logging.getLogger(__name__)

#: True while the laser(s) this module opened for a worker-camera Live are still
#: open: set once ``svc.start_live()`` succeeds, cleared by whatever closes them
#: (the Live button, a Live that ended on its own, a config reload) or hands them
#: over (a Snap from Live, an MDA taking the cameras). GUI thread only.
_live_lasers_open = False


class LiveLasersNotClosedError(RuntimeError):
    """The laser(s) opened for Live could not be closed after Live ended."""

    #: Keep the notification on screen: the sample may still be lit.
    persistent_notice = True


def _close_live_lasers(context: str) -> None:
    """Close the laser(s) Live opened (``close_all_lasers``). Never raises.

    A failure is logged with its traceback and reported as a sticky
    notification instead of raised into Qt.
    """
    global _live_lasers_open
    from pymmcore_gui._exceptions import report_background_exception
    from pymmcore_gui.asi_z_stack.asi_controller import close_all_lasers

    _live_lasers_open = False
    try:
        close_all_lasers()
    except Exception as exc:
        logger.exception("Could not close the laser(s) opened for Live (%s).", context)
        err = LiveLasersNotClosedError(
            f"Could not close the laser(s) opened for Live ({context}); "
            f"they may still be on: {exc}"
        )
        err.__cause__ = exc
        report_background_exception(err, "Live lasers")
    else:
        logger.info("Closed the laser(s) opened for Live (%s).", context)


# ######################## Functions acting on the Core #########################
class CoreAction(ActionKey):
    """Actions that act on the global CMMCore instance."""

    SNAP = "pymmcore_gui.snap_image"
    TOGGLE_LIVE = "pymmcore_gui.toggle_live"
    SAVE_IMAGE = "pymmcore_gui.save_image"
    SAVE_IMAGE_AS = "pymmcore_gui.save_image_as"
    LOAD_DEMO = "pymmcore_gui.load_demo_config"
    LOAD_CONFIG = "pymmcore_gui.load_config"
    SAVE_CONFIG = "pymmcore_gui.save_config"


def _epi_notice(action: QCoreAction, message: str) -> None:
    """Tell the user why an EPI Snap/Live was refused (no hardware is touched)."""
    logger.warning(message)
    window = action.parent() if callable(getattr(action, "parent", None)) else None
    if (nm := getattr(window, "nm", None)) is not None:
        nm.show_warning_message(message)


def _epi_snap(action: QCoreAction) -> None:
    """EPI Snap: light the current ``EPI LEDs`` preset's LED, snap the Orca."""
    from pymmcore_gui.epi._camera_service import epi_snap
    from pymmcore_gui.epi._mode import EpiModeRefusal

    try:
        epi_snap(action.mmc)
    except EpiModeRefusal as exc:
        _epi_notice(action, str(exc))


def _epi_toggle_live(action: QCoreAction) -> None:
    """EPI Live: light the current preset's LED and start the Orca, or stop both."""
    from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerServiceState
    from pymmcore_gui.epi import _camera_service as epi_cam
    from pymmcore_gui.epi._mode import EpiModeRefusal

    svc = epi_cam.get_epi_service()
    if svc is not None and svc.state is CameraWorkerServiceState.LIVE:
        epi_cam.epi_stop_live()
        return
    try:
        epi_cam.epi_start_live(action.mmc)
    except EpiModeRefusal as exc:
        action.setChecked(False)
        _epi_notice(action, str(exc))
    except Exception:
        action.setChecked(False)
        raise


# TODO: perhaps have alternate signatures for these functions that take a
# CMMCorePlus instance, rather than needing to extract it from the QCoreAction.
def snap_image(action: QCoreAction, checked: bool) -> None:
    """Snap an image, firing the selected laser(s) for the exposure."""
    from pymmcore_gui.asi_z_stack.asi_controller import (
        close_selected_lasers,
        open_selected_lasers,
    )
    from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService

    mmc = action.mmc

    if current_mode() is ScopeMode.EPI:
        # The Orca and the current preset's LED (D12); never fire lasers.
        _epi_snap(action)
        return

    if (svc := CameraWorkerService.get_active()) is not None:
        # Camera-1/Camera-2 live permanently in worker processes -- route
        # through the persistent pool instead of mmc.snapImage(), which has
        # no camera loaded to act on. svc.snap() is synchronous (matches
        # today's blocking Snap UX) and emits svc.frameReady per frame as it
        # arrives, which NDVViewersManager is already listening for.
        worker_snap_with_lasers(svc, mmc)
        return

    if mmc.isSequenceRunning():
        mmc.stopSequenceAcquisition()
    open_selected_lasers()
    try:
        mmc.snapImage()
    finally:
        close_selected_lasers()


def _mda_is_running(mmc: CMMCorePlus) -> bool:
    """``mmc.mda.is_running()``, or False (logged) if that check itself fails."""
    try:
        return bool(mmc.mda.is_running())
    except Exception:
        logger.warning("Could not tell whether an MDA is running.", exc_info=True)
        return False


def worker_snap_with_lasers(
    svc: CameraWorkerService, mmc: CMMCorePlus
) -> dict[str, np.ndarray]:
    """``svc.snap()`` with the selected laser(s) open for the exposure.

    Used by the toolbar's Snap and CRISPy's snap provider. Decides before any
    laser write whether *svc* can snap now: while an MDA runs (from the Run
    click on, ``mmc.mda.is_running()``, or while it holds the cameras), or
    while the service has no pool (spawning, shut down), it refuses exactly as
    ``svc.snap()`` does and no laser output is touched -- mid-run, the selected
    laser is the run's own channel, and closing it would leave it off for the
    rest of a one-channel run.
    """
    global _live_lasers_open
    from pymmcore_gui.asi_z_stack.asi_controller import (
        close_selected_lasers,
        open_selected_lasers,
    )
    from pymmcore_gui.asi_z_stack.camera_worker_service import (
        CameraWorkerServiceState,
    )

    state = svc.state
    if state in (
        CameraWorkerServiceState.SPAWNING,
        CameraWorkerServiceState.INACTIVE,
    ):
        return svc.snap()  # refuses: no pool to snap with
    # The service turns MDA only at the run's first event; the runner already
    # runs during setup_sequence, while the service is still IDLE (or LIVE).
    if state is CameraWorkerServiceState.MDA or _mda_is_running(mmc):
        # Same checks, same order and same error as CameraWorkerService.snap.
        # Raised here rather than by calling svc.snap(): if the MDA ended in
        # between, that call would snap with the lasers off.
        svc.check_workers_alive()
        raise RuntimeError("Cannot Snap while an MDA is running.")
    if state is CameraWorkerServiceState.LIVE:
        # svc.snap() stops Live and the close below ends this exposure, as
        # before; the Live-ended listener must not close the lasers again
        # while (or after) this Snap uses them.
        _live_lasers_open = False
    open_selected_lasers()
    try:
        return svc.snap()
    finally:
        close_selected_lasers()


def toggle_live(action: QCoreAction, checked: bool) -> None:
    """Start or stop live mode, firing the selected laser(s) while live."""
    global _live_lasers_open
    from pymmcore_gui.asi_z_stack import asi_controller
    from pymmcore_gui.asi_z_stack.asi_controller import (
        close_all_lasers,
        open_selected_lasers,
    )
    from pymmcore_gui.asi_z_stack.camera_worker_service import (
        CameraWorkerService,
        CameraWorkerServiceState,
    )

    mmc = action.mmc

    if current_mode() is ScopeMode.EPI:
        # The Orca and the current preset's LED (D12); never fire lasers.
        _epi_toggle_live(action)
        return

    if (svc := CameraWorkerService.get_active()) is not None:
        # Camera-1/Camera-2 live permanently in worker processes -- route
        # through the persistent pool instead of
        # mmc.startContinuousSequenceAcquisition(0), which has no camera
        # loaded to act on. The toolbar action's checked state is kept in
        # sync via svc.liveStateChanged (see _init_toggle_live) rather than
        # the mmc sequence-acquisition events used below, which never fire
        # for worker-owned cameras.
        if svc.state is CameraWorkerServiceState.LIVE:
            svc.stop_live()
            # This close is the one for this Live: the Live-ended listener
            # (see _LiveLaserGuard) must not repeat it.
            _live_lasers_open = False
            close_all_lasers()
        elif svc.state is CameraWorkerServiceState.IDLE:
            open_selected_lasers()
            try:
                svc.start_live()
            except BaseException:
                _close_live_lasers("Live failed to start")
                raise
            _live_lasers_open = True
        else:
            # SPAWNING or MDA -- not ready for Live right now.
            action.setChecked(False)
        return

    if mmc.isSequenceRunning():
        mmc.stopSequenceAcquisition()
        close_all_lasers()
    elif asi_controller.circular_buffer_growing:
        # Belt-and-suspenders: the action is normally disabled for this
        # window (see MicroManagerGUI._on_system_config_loaded), but guard
        # here too in case of a click that lands right as it's re-enabling.
        action.setChecked(False)
    else:
        open_selected_lasers()
        mmc.startContinuousSequenceAcquisition(0)


def _save_latest_frames(action: QCoreAction, *, ask_for_folder: bool) -> None:
    """Save each camera's newest Snap/Live frame (see ``_snapshot_save``)."""
    from qtpy.QtWidgets import QFileDialog

    from pymmcore_gui._settings import SettingsV1
    from pymmcore_gui._snapshot_save import collect_scope_state, save_frames

    window = action.parent()
    viewers = getattr(window, "viewers_manager", None)
    notify = getattr(window, "nm", None)
    frames = viewers.latest_frames() if viewers is not None else []
    if not frames:
        if notify is not None:
            notify.show_warning_message(
                "Nothing to save yet -- Snap or start Live first."
            )
        return

    settings = SettingsV1.instance()
    folder = settings.snapshot.save_dir
    if ask_for_folder or folder is None:
        chosen = QFileDialog.getExistingDirectory(
            None, "Folder for saved images", str(folder or "")
        )
        if not chosen:
            return
        settings.snapshot.save_dir = folder = Path(chosen)
        settings.flush()

    try:
        paths = save_frames(frames, folder, collect_scope_state(action.mmc))
    except OSError as exc:
        if notify is not None:
            notify.show_error_message(f"Could not save image: {exc}")
        return
    if notify is not None:
        names = ", ".join(p.name for p in paths)
        notify.show_info_message(f"Saved {len(paths)} image(s) to {folder}: {names}")


def save_image(action: QCoreAction, checked: bool) -> None:
    """Save the newest Snap/Live frame of every camera to the save folder."""
    _save_latest_frames(action, ask_for_folder=False)


def save_image_as(action: QCoreAction, checked: bool) -> None:
    """Choose a folder, then save the newest Snap/Live frame of every camera."""
    _save_latest_frames(action, ask_for_folder=True)


def _has_camera_in_mode(mmc: CMMCorePlus) -> bool:
    """Whether Snap/Live have a camera: the OPM rule, or the Orca service in EPI."""
    from pymmcore_gui.asi_z_stack.camera_worker_service import has_camera
    from pymmcore_gui.epi._camera_service import active_camera_service

    if current_mode() is ScopeMode.EPI:
        return active_camera_service() is not None
    return has_camera(mmc)


def _follow_mode(callback: Callable[[], None]) -> None:
    """Call *callback* on every OPM/EPI mode change (no-op without a controller)."""
    if (signal := getattr(active_controller(), "modeChanged", None)) is not None:
        signal.connect(lambda _mode: callback())


def _init_snap_image(action: QCoreAction) -> None:
    mmc = action.mmc

    def _on_load() -> None:
        # the action's underlying Qt widget may already be gone (e.g. a core
        # event fired during app shutdown, after this action's window closed)
        with suppress(RuntimeError):
            action.setEnabled(_has_camera_in_mode(mmc))

    mmc.events.systemConfigurationLoaded.connect(_on_load)
    _follow_mode(_on_load)

    _on_load()


class _LiveLaserGuard(QObject):
    """Closes the laser(s) opened for Live when Live ends without the Live button.

    Live ends on its own when the drain thread stops (stall, worker death,
    commit exhaustion), when ``shutdown()`` runs, or when an MDA or a Snap takes
    the cameras. The service then emits ``liveErrored`` and/or
    ``liveStateChanged(False)`` from its drain thread. Both are connected
    queued, so the close runs on the GUI thread (this object's thread), the
    same thread as the Live button's own close, never on the drain thread.

    Lives as a child of the Live action and follows the active service across
    config reloads (:meth:`follow`).
    """

    def __init__(self, action: QCoreAction) -> None:
        super().__init__(action)
        self._mmc = action.mmc
        self._service: CameraWorkerService | None = None

    def follow(self, svc: CameraWorkerService | None) -> None:
        """Listen to *svc*'s Live-ended signals instead of the previous service's."""
        if svc is self._service:
            return
        if (old := self._service) is not None:
            with suppress(RuntimeError, TypeError):
                old.liveStateChanged.disconnect(self._on_live_state_changed)
            with suppress(RuntimeError, TypeError):
                old.liveErrored.disconnect(self._on_live_errored)
        self._service = svc
        if svc is None:
            return
        # Queued even for a same-thread emit: the slot always runs later, on
        # the GUI thread, after the caller has updated _live_lasers_open.
        # (PyQt6's stubs omit connect's connection-type argument.)
        queued = Qt.ConnectionType.QueuedConnection
        svc.liveStateChanged.connect(self._on_live_state_changed, queued)  # type: ignore[call-arg]  # pyright: ignore[reportCallIssue]
        svc.liveErrored.connect(self._on_live_errored, queued)  # type: ignore[call-arg]  # pyright: ignore[reportCallIssue]

    def _on_live_state_changed(self, live: bool) -> None:
        if not live:
            self._on_live_ended()

    def _on_live_errored(self, message: str) -> None:
        self._on_live_ended()

    def _on_live_ended(self) -> None:
        """Close the Live lasers once, unless something else now owns them."""
        global _live_lasers_open
        from pymmcore_gui.asi_z_stack.camera_worker_service import (
            CameraWorkerServiceState,
        )

        if not _live_lasers_open:
            return  # closed by the Live button or handed to a Snap
        state = self._service.state if self._service is not None else None
        if state is CameraWorkerServiceState.LIVE:
            return  # Live was started again; its lasers stay on
        if state is CameraWorkerServiceState.INACTIVE:
            # Only shutdown() at app exit gets here with the flag set (a
            # config reload clears it first). shutdown_mmcore closed the
            # lasers while the hub was loaded and has unloaded the devices
            # since (or is unloading them): send nothing now.
            _live_lasers_open = False
            logger.info("Live ended at shutdown; the lasers were closed then.")
            return
        if state is CameraWorkerServiceState.MDA or self._mmc.mda.is_running():
            # The MDA stopped Live after its channel preset routed the BNCs:
            # closing now would darken the first volume.
            _live_lasers_open = False
            logger.info(
                "Live ended for an MDA; its channel presets drive the laser outputs."
            )
            return
        _close_live_lasers("Live ended")


def _init_toggle_live(action: QCoreAction) -> None:
    from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService
    from pymmcore_gui.epi._camera_service import active_camera_service

    mmc = action.mmc
    connected_service: CameraWorkerService | None = None
    laser_guard = _LiveLaserGuard(action)

    def _sync_service_connection() -> None:
        # The mmc sequence-acquisition events below never fire once Live
        # routes through worker-owned cameras, so the toggle button's
        # checked state instead follows svc.liveStateChanged -- needed
        # especially for autonomous stops this action didn't itself
        # trigger (an MDA preempting Live, a worker dying, a config
        # reload). Re-evaluated on every config load since the active
        # service instance can change across a reload.
        nonlocal connected_service
        svc = active_camera_service()
        # The guard always follows the OPM service, also in EPI mode, where
        # ``svc`` is the Orca service: Live ending on the OPM workers closes
        # the lasers whichever mode is current by then.
        laser_guard.follow(CameraWorkerService.get_active())
        if svc is connected_service:
            return
        if connected_service is not None:
            with suppress(RuntimeError, TypeError):
                connected_service.liveStateChanged.disconnect(action.setChecked)
        if svc is not None:
            svc.liveStateChanged.connect(action.setChecked)
        connected_service = svc

    def _on_load() -> None:
        with suppress(RuntimeError):
            action.setEnabled(_has_camera_in_mode(mmc))
        _sync_service_connection()

    mmc.events.systemConfigurationLoaded.connect(_on_load)
    _follow_mode(_on_load)

    def _on_change() -> None:
        with suppress(RuntimeError):
            action.setChecked(mmc.isSequenceRunning())

    mmc.events.sequenceAcquisitionStarted.connect(_on_change)
    mmc.events.continuousSequenceAcquisitionStarted.connect(_on_change)
    mmc.events.sequenceAcquisitionStopped.connect(_on_change)

    _on_load()


def _prepare_for_reload(mmc: CMMCorePlus) -> bool:
    """Tear down an active camera worker service before a config (re)load.

    pymmcore-plus has no pre-load event, and a new config's
    ``initializeDevice`` for Camera-1/Camera-2 will fail if a previous
    session's workers still hold those PVCAM handles open (driver
    exclusivity) -- see ``CameraWorkerService.prepare_for_reload``. Returns
    ``False`` (and shows a message instead of raising into Qt's signal
    machinery) if an MDA is currently running, so the caller can bail out of
    the load entirely.
    """
    from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService

    # A reload always returns to OPM (D3); do it before the OPM workers are torn
    # down. A no-op in OPM, and while an MDA runs (the load is refused below).
    force_opm_if_epi()
    try:
        CameraWorkerService.prepare_for_reload(mmc)
    except RuntimeError as exc:
        from qtpy.QtWidgets import QMessageBox

        QMessageBox.warning(None, "Cannot load configuration", str(exc))
        return False
    if _live_lasers_open:
        # The teardown stopped Live. Close its lasers now, with the hub still
        # loaded, instead of in the queued Live-ended slot after the reload.
        _close_live_lasers("configuration reload")
    return True


def load_demo_config(action: QCoreAction, checked: bool) -> None:
    """Load the demo configuration."""
    if not _prepare_for_reload(action.mmc):
        return
    action.mmc.loadSystemConfiguration()


def load_sys_config_dialog(action: QCoreAction, checked: bool) -> None:
    """Open a dialog to load a system configuration."""
    from qtpy.QtWidgets import QFileDialog

    (path, _filter) = QFileDialog.getOpenFileName(
        None,
        "Select a Micro-Manager configuration file",
        "",
        "cfg(*.cfg)",
    )
    if path and _prepare_for_reload(action.mmc):
        action.mmc.loadSystemConfiguration(path)


def save_sys_config_dialog(action: QCoreAction, checked: bool) -> None:
    """Open a dialog to save a system configuration."""
    from qtpy.QtWidgets import QFileDialog

    (path, _filter) = QFileDialog.getSaveFileName(
        None,
        "Save Micro-Manager configuration file",
        "",
        "cfg(*.cfg)",
    )
    if not path:
        return

    from pymmcore_gui.asi_z_stack.config_save import save_system_configuration

    try:
        save_system_configuration(action.mmc, path)
    except RuntimeError as exc:
        from qtpy.QtWidgets import QMessageBox

        QMessageBox.warning(None, "Cannot save configuration", str(exc))


# ########################## Action Info Instances #############################


snap_action = ActionInfo(
    key=CoreAction.SNAP,
    text="Snap Image",
    shortcut="Ctrl+K",
    auto_repeat=True,
    icon="mdi-light:camera",
    on_triggered=snap_image,
    on_created=_init_snap_image,
)


toggle_live_action = ActionInfo(
    key=CoreAction.TOGGLE_LIVE,
    text="Toggle Live",
    shortcut="Ctrl+L",
    auto_repeat=True,
    icon="mdi:video-outline",
    checkable=True,
    on_triggered=toggle_live,
    on_created=_init_toggle_live,
)

save_image_action = ActionInfo(
    key=CoreAction.SAVE_IMAGE,
    text="Save Image",
    shortcut="Ctrl+S",
    icon="mdi:content-save-outline",
    tooltip="Save the newest Snap/Live frame of each camera (OME-TIFF + JSON)",
    on_triggered=save_image,
)

save_image_as_action = ActionInfo(
    key=CoreAction.SAVE_IMAGE_AS,
    text="Save Image To...",
    icon="mdi:content-save-move-outline",
    tooltip="Choose a folder, then save the newest Snap/Live frame of each camera",
    on_triggered=save_image_as,
)

load_demo_action = ActionInfo(
    key=CoreAction.LOAD_DEMO,
    text="Load Demo Configuration",
    on_triggered=load_demo_config,
)

load_config_action = ActionInfo(
    key="pymmcore_gui.load_config",
    text="Load System Configuration...",
    on_triggered=load_sys_config_dialog,
)

load_config_action = ActionInfo(
    key="pymmcore_gui.save_config",
    text="Save System Configuration...",
    on_triggered=save_sys_config_dialog,
)
