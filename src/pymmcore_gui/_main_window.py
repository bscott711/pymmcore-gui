from __future__ import annotations

import logging
import sys
import time
import weakref
from collections import deque
from collections.abc import Callable
from contextlib import suppress
from enum import Enum
from pathlib import Path
from typing import TYPE_CHECKING, Any, Literal, cast, overload
from weakref import WeakValueDictionary

from psygnal import SignalInstance
from pymmcore_plus import CMMCorePlus
from pymmcore_widgets import ConfigWizard
from PyQt6.QtCore import QObject, QTimer, pyqtSignal
from PyQt6.QtGui import QAction, QCloseEvent, QGuiApplication, QIcon
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QDialog,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMenu,
    QMenuBar,
    QMessageBox,
    QPushButton,
    QStatusBar,
    QToolBar,
    QVBoxLayout,
    QWidget,
)
from PyQt6Ads import (
    CDockAreaWidget,
    CDockManager,
    CDockWidget,
    DockWidgetArea,
    SideBarLocation,
)
from superqt import QIconifyIcon

from ._argus_stream import ArgusStreamSession, ArgusTunnelManager, StreamState
from ._argus_stream import _log as argus_log
from ._design import apply_dock_style
from ._exceptions import find_logged, is_persistent_notice, register_mda_core
from ._mda_dock_retention import MdaDockRetention
from ._mmcore_shutdown import (
    _LAST_MDA_THREAD_ATTR,
    shutdown_mmcore,
    track_mda_thread,
)
from ._ndv_viewers import NDVViewersManager
from ._notification_manager import NotificationManager
from ._settings import USER_DATA_DIR, Settings
from .actions import CoreAction, QCoreAction, WidgetAction, WidgetActionInfo
from .actions._action_info import ActionInfo
from .epi._mode import ModeController, ScopeMode, current_mode
from .widgets._camera_toolbar import CameraToolBar
from .widgets._mode_toolbar import ModeToolBar
from .widgets._toolbars import OCToolBar
from .widgets.image_preview._pixel_readout import (
    PixelReadoutLabel,
    attach_array_viewer_readout,
)

if TYPE_CHECKING:
    import threading
    from collections.abc import Mapping

    import ndv
    from pymmcore_widgets import (
        CameraRoiWidget,
        ConfigWizard,
        GroupPresetTableWidget,
        InstallWidget,
        MDAWidget,
        PixelConfigurationWidget,
        PropertyBrowser,
    )
    from useq import MDASequence

    from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService
    from pymmcore_gui.widgets._about_widget import AboutWidget
    from pymmcore_gui.widgets._exception_log import ExceptionLog
    from pymmcore_gui.widgets._mm_console import MMConsole
    from pymmcore_gui.widgets._stage_control import StagesControlWidget

    from ._app import MMQApplication


logger = logging.getLogger("pymmcore_gui")

RESOURCES = Path(__file__).parent / "resources"
ICON = RESOURCES / ("icon.ico" if sys.platform.startswith("win") else "logo.png")


class Menu(str, Enum):
    """Menu names."""

    PYMM_GUI = "pymmcore-gui"
    WINDOW = "Window"
    DEVICE = "Devices"
    PLUGINS = "Plugins"
    HELP = "Help"

    def __str__(self) -> str:
        return str(self.value)


class Toolbar(str, Enum):
    """Toolbar names."""

    CAMERA_ACTIONS = "Camera Actions"
    OPTICAL_CONFIGS = "Optical Configs"
    WIDGETS = "Widgets"
    SHUTTERS = "Shutters"
    MODE = "Mode"

    def __str__(self) -> str:
        return str(self.value)


ToolDictValue = list[str | None] | Callable[[CMMCorePlus, "MicroManagerGUI"], QToolBar]
MenuDictValue = list[str | None] | Callable[[CMMCorePlus, "MicroManagerGUI"], QMenu]


def _create_window_menu(mmc: CMMCorePlus, parent: MicroManagerGUI) -> QMenu:
    """
    Create the Window menu, containing all WidgetActions not in other menus.

    This function assumes lazy evaluation, i.e. that all Actions that want to be on
    other menus are already there.
    """
    all_actions = set(ActionInfo.widget_actions())

    # Ignore those already in other menus
    parented_actions: set[str] = set()
    for other_menu in parent.MENUS.values():
        if isinstance(other_menu, list):
            parented_actions.update(str(action) for action in other_menu)
    parentless_actions = all_actions - parented_actions

    # Create a new menu with the remaining parentless actions
    menu = QMenu(Menu.WINDOW.value, parent)
    for action in sorted(parentless_actions):
        menu.addAction(parent.get_action(action))
    return menu


class _ArgusStatusRelay(QObject):
    """Marshals :class:`ArgusStreamSession` status callbacks onto the GUI thread.

    ``ArgusStreamSession``'s ``on_state_changed`` callback is invoked directly
    from its per-run sender thread (see ``_argus_stream._session``), so it
    can't touch Qt widgets itself. Routing it through a signal on a QObject
    that lives on the GUI thread lets Qt's normal auto-queued cross-thread
    connection handle the marshaling, the same mechanism
    :class:`~pymmcore_gui._ndv_viewers.NDVViewersManager` relies on for
    ``core.mda.events`` callbacks.
    """

    stateChanged = pyqtSignal(str, str)
    qcReceived = pyqtSignal(object)  # a QCHeader dict


class _RunOutcomeRelay(QObject):
    """Carries the end of an MDA run to the window's GUI-thread slot.

    The app uses the Qt signal backend, so ``core.mda.events.sequenceFinished`` is
    already delivered on the GUI thread (queued from the MDA thread). The relay keeps
    the handler free of widget access and lets it be called from any thread, as for
    :class:`_ArgusStatusRelay`.
    """

    # finish reason ("completed", "canceled", "errored"), wall time, monotonic time
    runFinished = pyqtSignal(str, float, float)


# How long after a run ends in an error to wait for its exception to reach the
# notifications; if none did, the window shows a notice of its own.
_ERRORED_RUN_NOTICE_DELAY_MS = 2000
# How long to wait for a run thread that is still flushing before saying so anyway.
_ERRORED_RUN_MAX_WAIT_MS = 60_000


_ARGUS_STATE_TEXT = {
    StreamState.DISABLED: "Argus: off",
    StreamState.IDLE: "Argus: idle",
    StreamState.SKIPPED: "Argus: skipped",
    StreamState.CONNECTING: "Argus: connecting…",
    StreamState.STREAMING: "Argus: streaming",
    StreamState.RECONNECTING: "Argus: reconnecting…",
    StreamState.BACKLOG_ALARM: "Argus: backlog!",
    StreamState.FINISHING: "Argus: finishing…",
    StreamState.PAUSED: "Argus: PAUSED",
    StreamState.STALLED: "⚠ Argus: NOT RECEIVING",
    StreamState.ERROR: "⚠ Argus: ERROR",
}
# States that mean Argus isn't getting (or won't get) this run's data: the
# label turns red, and a run-ending one also raises a notification. On
# 2026-10-24 ten runs reached Argus empty while the label said "reconnecting…".
_ARGUS_ALERT_STATES = {
    StreamState.STALLED,
    StreamState.PAUSED,
    StreamState.ERROR,
    StreamState.BACKLOG_ALARM,
}
_ARGUS_NOTIFY_STATES = {StreamState.PAUSED, StreamState.ERROR}
# psygnal calls higher priorities first, and stops at the first slot that
# raises. The stream's slots never raise, so running them first means a
# viewer or writer error can no longer starve the stream of frames or of its
# end-of-run signal (the NDV viewers connect earlier, at default priority).
_ARGUS_SLOT_PRIORITY = 100


def _connect_first(signal: Any, slot: Callable[..., Any]) -> None:
    """Connect ``slot`` ahead of default-priority slots where the backend allows.

    ``priority`` is a psygnal feature. The app forces the Qt signals backend
    (``PYMM_SIGNALS_BACKEND=qt``), whose signals reject the keyword. There a
    raising slot doesn't stop the others from running, so the plain connect
    already gives the stream the isolation the priority exists to provide.
    """
    if isinstance(signal, SignalInstance):
        signal.connect(slot, priority=_ARGUS_SLOT_PRIORITY)
    else:
        signal.connect(slot)


class MicroManagerGUI(QMainWindow):
    """Micro-Manager minimal GUI."""

    # Emitted (possibly more than once, on every config load/reload) each
    # time the session's ASI/PLogic circular-buffer grow is confirmed
    # finished -- immediately, if no growth was needed. create_mmgui uses
    # this to delay showing the main window at startup until it's actually
    # safe to interact with; see _on_system_config_loaded.
    bufferReady = pyqtSignal()

    # Emitted once the window has accepted a close and finished shutting down (not
    # when the user cancels the running-MDA prompt). The window never quits the app
    # itself, since it can be embedded; create_mmgui, which owns the app, listens.
    closed = pyqtSignal()

    # Toolbars are a mapping of strings to either a list of ActionKeys or a callable
    # that takes a CMMCorePlus instance and QMainWindow and returns a QToolBar.
    TOOLBARS: Mapping[str, ToolDictValue] = {
        Toolbar.CAMERA_ACTIONS: CameraToolBar,
        Toolbar.OPTICAL_CONFIGS: OCToolBar,
        # Toolbar.SHUTTERS: ShuttersToolbar,
        Toolbar.WIDGETS: [
            WidgetAction.CONSOLE,
            WidgetAction.PROP_BROWSER,
            WidgetAction.MDA_WIDGET,
            WidgetAction.STAGE_CONTROL,
            WidgetAction.CAMERA_ROI,
        ],
        Toolbar.MODE: ModeToolBar,
    }
    # Menus are a mapping of strings to either a list of ActionKeys or a callable
    # that takes a CMMCorePlus instance and QMainWindow and returns a QMenu.
    MENUS: Mapping[str, MenuDictValue] = {
        Menu.PYMM_GUI: [WidgetAction.ABOUT],
        Menu.WINDOW: _create_window_menu,
        Menu.DEVICE: [
            WidgetAction.PROP_BROWSER,
            WidgetAction.CONFIG_WIZARD,
            None,
            CoreAction.LOAD_CONFIG,
            CoreAction.LOAD_DEMO,
            CoreAction.SAVE_CONFIG,
            None,
            WidgetAction.INSTALL_DEVICES,
        ],
        Menu.PLUGINS: [
            WidgetAction.CRISP,
            WidgetAction.SPECTRAL_CHANNELS,
            WidgetAction.SPIM_TIMING,
            WidgetAction.CAMERA_ALIGNMENT,
            WidgetAction.ARGUS_QC,
            WidgetAction.LED_CONTROL,
            WidgetAction.LASER_CONTROL,
        ],
        Menu.HELP: [],
    }

    def __init__(self, *, mmcore: CMMCorePlus | None = None) -> None:
        super().__init__()
        self.setWindowTitle("pyMM")
        self.setWindowIcon(QIcon(str(ICON)))
        self.setObjectName("MicroManagerGUI")

        # Serves to cache created QAction objects so that they can be re-used
        # when the same action is requested multiple times. This is useful to
        # synchronize the state of actions that may appear in multiple menus or
        # toolbars.
        self._qactions = WeakValueDictionary[str, QAction]()
        # widgets that are associated with a QAction
        self._action_widgets = WeakValueDictionary[str, QWidget]()
        # the wrapping QDockWidget for widgets that are associated with a QAction
        self._dock_widgets = WeakValueDictionary[str, CDockWidget]()

        # get global CMMCorePlus instance
        self._mmc = mmcore or CMMCorePlus.instance()

        # Owns the persistent dual-PVCAM camera worker pool, if this
        # session's hardware needs it (see _on_system_config_loaded and
        # camera_worker_service.py's module docstring). Constructed
        # unconditionally, up front -- it's a no-op/inactive object for
        # demo/single-camera/non-ASI configs.
        from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService

        self._camera_worker_service = CameraWorkerService(self)

        # OPM / EPI mode: always starts in OPM, is never persisted, and returns
        # to OPM on every config load (see _on_system_config_loaded). The OPM
        # engine is reinstalled with the unchanged _register_mda_engine.
        self.mode_controller = ModeController(
            self._mmc, register_opm_engine=self._register_mda_engine, parent=self
        )

        self._mmc.events.systemConfigurationLoaded.connect(
            self._on_system_config_loaded
        )
        # so that closeEvent can reliably wait for any in-progress MDA to
        # actually finish before unloading devices (see _mmcore_shutdown.py)
        track_mda_thread(self._mmc)

        self._viewers_manager = NDVViewersManager(self, self._mmc)
        self._viewers_manager.mdaViewerCreated.connect(self._on_mda_viewer_created)
        self._viewers_manager.previewViewerCreated.connect(self._on_previewer_created)
        self._wire_epi_camera_service()
        self._wire_epi_engine()
        self._notification_manager = NotificationManager(self)
        # Notices made while the window is still hidden behind the splash (a plugin
        # that failed to load, a config that failed); None once they are released.
        self._startup_notices: list[tuple[str, Literal["warning", "error"]]] | None = []
        # ``time.monotonic()`` of the latest sticky error notice, and of the latest
        # run that ended in an error, to tell whether that run's exception was shown.
        self._last_sticky_error_t = 0.0
        self._errored_run_t = 0.0
        self._errored_run_thread: threading.Thread | None = None
        if app := QApplication.instance():
            if hasattr(app, "exceptionRaised"):
                cast("MMQApplication", app).exceptionRaised.connect(self._on_exception)

        # Real-time Argus streaming (deskew/decon) -------------
        #
        # A plain (non-QObject) object connected directly to core.mda.events,
        # like NDVViewersManager, so it shares no thread with the local disk
        # writers -- see _argus_stream._session's module docstring. The
        # tunnel is app-lifetime: started HERE (not lazily on first MDA run)
        # so the SSH handshake is already warm by the time any acquisition
        # starts -- ArgusStreamSession.sequenceStarted used to call
        # ArgusTunnelManager.start() itself, which raced _RunWorker's own
        # connect()+SESSION_START against the tunnel's local port not being
        # forwarded yet, right at the start of every single run. That call
        # stays in sequenceStarted too (ArgusTunnelManager.start() is
        # idempotent -- a no-op once already running) purely as a fallback
        # for ArgusStreamSettingsV1.enabled being flipped True mid-session
        # without an app restart: that one first run afterward still pays
        # the JIT cost, every run after it doesn't.
        argus_settings = Settings.instance().argus_stream
        # The stream's own log, on this PC (a copy also goes to Argus).
        argus_log.install(USER_DATA_DIR / "logs")
        self._argus_tunnel = ArgusTunnelManager(
            argus_settings.ssh_host,
            argus_settings.local_port,
            argus_settings.remote_port,
            links=argus_settings.stream_links,
            ssh_processes=argus_settings.ssh_processes,
        )
        if argus_settings.enabled:
            self._argus_tunnel.start()
        self._argus_status_relay = _ArgusStatusRelay(self)
        self._argus_stream = ArgusStreamSession(
            self._mmc,
            self._argus_tunnel,
            get_settings=lambda: Settings.instance(),
            on_state_changed=lambda state, detail: (
                self._argus_status_relay.stateChanged.emit(state.value, detail)
            ),
            on_qc=self._argus_status_relay.qcReceived.emit,
        )
        # Recent QC verdicts, so the Argus QC panel shows the run so far when
        # it's opened mid-acquisition.
        self.argus_qc_history: deque[dict] = deque(maxlen=200)
        self.argus_qc_received = self._argus_status_relay.qcReceived
        argus_mda_ev = self._mmc.mda.events
        stream = self._argus_stream
        _connect_first(argus_mda_ev.sequenceStarted, stream.sequenceStarted)
        _connect_first(argus_mda_ev.frameReady, stream.frameReady)
        _connect_first(argus_mda_ev.sequenceFinished, stream.sequenceFinished)
        _connect_first(argus_mda_ev.sequenceCanceled, stream.sequenceCanceled)
        self._argus_last_notified = ""

        # Status bar -----------------------------------------

        self._status_bar = QStatusBar(self)
        self._status_bar.setMaximumHeight(26)
        self.setStatusBar(self._status_bar)

        self._argus_status_label = QLabel(_ARGUS_STATE_TEXT[StreamState.DISABLED])
        self._argus_status_relay.stateChanged.connect(self._on_argus_state_changed)
        self._status_bar.addPermanentWidget(self._argus_status_label)
        self._argus_qc_label = QLabel("")
        self._argus_status_relay.qcReceived.connect(self._on_argus_qc)
        self._status_bar.addPermanentWidget(self._argus_qc_label)

        # How the last MDA run ended and when; stays until the next run ends.
        self._last_run_label = QLabel("")
        self._status_bar.addPermanentWidget(self._last_run_label)
        self._run_outcome_relay = _RunOutcomeRelay(self)
        self._run_outcome_relay.runFinished.connect(self._on_run_finished)
        self._errored_run_timer = QTimer(self)
        self._errored_run_timer.setSingleShot(True)
        self._errored_run_timer.setInterval(_ERRORED_RUN_NOTICE_DELAY_MS)
        self._errored_run_timer.timeout.connect(self._notify_errored_run_if_unreported)
        self._mmc.mda.events.sequenceFinished.connect(self._on_mda_sequence_finished)
        # an exception that ends the MDA thread is reported as a sticky notice
        register_mda_core(self._mmc)

        self.bell_button = QPushButton(QIconifyIcon("codicon:bell"), None)
        self.bell_button.setFixedWidth(20)
        self.bell_button.setFlat(True)  # Make it blend nicely
        self._status_bar.addPermanentWidget(self.bell_button)

        # MENUS ====================================
        # To add menus or menu items, add them to the MENUS dict above

        for name, entry in self.MENUS.items():
            self._add_menubar(name, entry)

        # TOOLBARS =================================
        # To add toolbars or toolbar items, add them to the TOOLBARS dict above

        for name, tb_entry in self.TOOLBARS.items():
            self._add_toolbar(name, tb_entry)

        # LAYOUT ======================================

        # Create the dock manager. Because the parent parameter is a QMainWindow
        # the dock manager registers itself as the central widget.
        # It controls *all* widgets that are owned by the QMainWindow (both those that
        # are docked and floating).
        CDockManager.setConfigFlag(
            CDockManager.eConfigFlag.DockAreaHasCloseButton, False
        )
        CDockManager.setConfigFlag(CDockManager.eConfigFlag.OpaqueSplitterResize, True)
        # Split new docks evenly with their neighbor on insertion (e.g. two
        # camera preview docks end up 50/50 instead of sized off widget hints).
        CDockManager.setConfigFlag(CDockManager.eConfigFlag.EqualSplitOnInsertion, True)
        CDockManager.setAutoHideConfigFlag(
            CDockManager.eAutoHideFlag.AutoHideFeatureEnabled, True
        )
        self.dock_manager = CDockManager(self)
        apply_dock_style(self.dock_manager)

        self._central = CDockWidget("Viewers", self)
        self._central.setFeature(CDockWidget.DockWidgetFeature.NoTab, True)
        blank = QWidget()
        blank.setObjectName("blank")
        blank.setStyleSheet(
            "background-color: qlineargradient("
            "x1: 0, y1: 0, x2: 0, y2: 1, stop: 0 #333, stop: 1 #111);"
        )
        self._central.setWidget(blank)
        self._central_dock_area = self.dock_manager.setCentralWidget(self._central)

        # Image viewer docks (camera previews and MDA viewers). While any is
        # open, the blank "Viewers" placeholder above is hidden, so a central
        # area emptied by closing its previews (e.g. the Kinetix ones in EPI
        # mode) collapses and the remaining viewers fill the window instead
        # of sharing it with the gradient. See _sync_viewer_placeholder.
        self._viewer_docks: weakref.WeakSet[CDockWidget] = weakref.WeakSet()
        self._placeholder_sync = QTimer(self)
        self._placeholder_sync.setSingleShot(True)
        self._placeholder_sync.setInterval(0)
        self._placeholder_sync.timeout.connect(self._sync_viewer_placeholder)

        # Per-camera preview dock AREAS (not just widgets), keyed by physical
        # camera label -- populated in _on_previewer_created, consulted in
        # _on_mda_viewer_created so each camera's MDA tab joins that camera's
        # own preview area instead of a single shared central area. Reset
        # fresh every session (not persisted) -- see _ensure_camera_previews.
        self._camera_preview_areas: dict[str, CDockAreaWidget] = {}

        # Bounds how many past runs' MDA viewer tabs (and the display data each
        # holds in RAM) stay alive; see _on_mda_viewer_created.
        self._mda_dock_retention = MdaDockRetention(
            self.dock_manager,
            self._viewers_manager,
            lambda: Settings.instance().window.mda_viewer_keep_runs,
        )

        # QTimer.singleShot(0, self._restore_state)

    # --------------------- Properties ----------------------

    @property
    def nm(self) -> NotificationManager:
        """A callable that can be used to show a message in the status bar."""
        return self._notification_manager

    @property
    def mmcore(self) -> CMMCorePlus:
        return self._mmc

    @property
    def viewers_manager(self) -> NDVViewersManager:
        return self._viewers_manager

    # --------------------- Public methods ----------------------
    # -----------------------------------------------------------

    def get_action(self, key: str, create: bool = True) -> QAction:
        """Create a QAction from this key."""
        if key not in self._qactions:
            if not create:  # pragma: no cover
                raise KeyError(
                    f"Action {key} has not been created yet, and 'create' is False"
                )
            # create and cache it
            info = ActionInfo.for_key(key)
            self._qactions[key] = action = info.to_qaction(self._mmc, self)
            # connect WidgetActions to toggle their widgets
            if isinstance(info, WidgetActionInfo):
                action.triggered.connect(self._toggle_action_widget)

        return self._qactions[key]

    # TODO: it's possible this could be expressed using Generics...
    # which would avoid the need for the manual overloads
    # fmt: off
    @overload
    def get_widget(self, key: Literal[WidgetAction.ABOUT], create: bool = ...) -> AboutWidget: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.CAMERA_ROI], create: bool = ...) -> CameraRoiWidget: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.CONFIG_GROUPS], create: bool = ...) -> GroupPresetTableWidget: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.CONFIG_WIZARD], create: bool = ...) -> ConfigWizard: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.CONSOLE], create: bool = ...) -> MMConsole: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.EXCEPTION_LOG], create: bool = ...) -> ExceptionLog: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.INSTALL_DEVICES], create: bool = ...) -> InstallWidget: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.MDA_WIDGET], create: bool = ...) -> MDAWidget: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.PIXEL_CONFIG], create: bool = ...) -> PixelConfigurationWidget: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.PROP_BROWSER], create: bool = ...) -> PropertyBrowser: ...  # noqa: E501
    @overload
    def get_widget(self, key: Literal[WidgetAction.STAGE_CONTROL], create: bool = ...) -> StagesControlWidget: ...  # noqa: E501
    # generic fallback
    @overload
    def get_widget(self, key: str, create: bool = ...) -> QWidget: ...
    # fmt: on
    def get_widget(self, key: str, create: bool = True) -> QWidget:
        """Get (or create) widget for `key` ensuring that it is linked to its QAction.

        If the widget has been "closed" (hidden), it will be re-shown.

        Note that all widgets created this way are singletons, so calling this method
        multiple times will return the same widget instance.

        Parameters
        ----------
        key : WidgetAction
            The widget to get.
        create : bool, optional
            Whether to create the widget if it doesn't exist yet, by default True.

        Raises
        ------
        KeyError
            If the widget doesn't exist and `create` is False.
        """
        if key not in self._action_widgets:
            if not create:  # pragma: no cover
                raise KeyError(
                    f"Widget {key} has not been created yet, and 'create' is False"
                )
            info: WidgetActionInfo = WidgetActionInfo.for_key(key)
            area = info.dock_area
            widget = info.create_widget(self)
            widget.setObjectName(info.key)
            if isinstance(widget, QDialog):
                widget.exec()
                return widget

            self._action_widgets[key] = widget
            if key == WidgetAction.MDA_WIDGET:
                self._watch_mda_plan(cast("MDAWidget", widget))

            action = self.get_action(key)
            dock = CDockWidget(info.text, self)
            dock.setWidget(widget, info.scroll_mode)
            dock.setObjectName(f"docked_{info.key}")
            dock.setToggleViewAction(action)
            dock.setMinimumSize(widget.minimumSize())
            dock.setIcon(action.icon())
            dock.resize(widget.sizeHint())
            self._dock_widgets[key] = dock
            if area is None:
                self.dock_manager.addDockWidgetFloating(dock)
            elif isinstance(area, SideBarLocation):
                if container := self.dock_manager.addAutoHideDockWidget(area, dock):
                    dock.toggleView(True)
                    if area in {
                        SideBarLocation.SideBarLeft,
                        SideBarLocation.SideBarRight,
                    }:
                        size = widget.sizeHint().width()
                    else:
                        size = widget.sizeHint().height()
                    container.setSize(size + 5)
            else:
                self.dock_manager.addDockWidget(area, dock)

            # Set the action checked since the widget is now “open.”
            action.setChecked(True)

        return self._action_widgets[key]

    def _watch_mda_plan(self, mda: MDAWidget) -> None:
        """Warm Argus for the MDA being set up (``ArgusStreamSession.prepare``).

        When the widget opens, and after each edit once the plan has been
        still for a second.
        """
        timer = QTimer(self)
        timer.setSingleShot(True)
        timer.setInterval(1000)

        def prepare() -> None:
            try:
                self._argus_stream.prepare(mda.value())
            except Exception:  # a half-edited plan; the next edit retries
                logger.debug("no MDA plan to prepare", exc_info=True)

        timer.timeout.connect(prepare)
        mda.valueChanged.connect(timer.start)
        timer.start()

    def get_dock_widget(self, key: str) -> CDockWidget:
        """Get the QDockWidget for `key`.

        Note, you can also get the QDockWidget by calling `get_widget(key)`, and then
        calling `widget.parent()`.  The parent will *either* be an instance of
        `QDockWidget` (if it's actually a docked widget), or `MicroManagerGUI`, if
        it's not docked.  You *should* use `isisinstance` in this case to check.

        Parameters
        ----------
        key : WidgetAction
            The key for the *inner* widget owned by the requested QDockWidget.

        Raises
        ------
        KeyError
            If the widget doesn't exist.
        """
        if key not in self._dock_widgets:
            raise KeyError(  # pragma: no cover
                f"Dock widget for {key} has not been created yet, "
                "or it is not owned by a dock widget"
            )
        return self._dock_widgets[key]

    # --------------------- Private methods ---------------------
    # -----------------------------------------------------------

    def _on_system_config_loaded(self) -> None:
        # Menu loads were already reset in _prepare_for_reload; this covers the
        # Config Wizard and Console, which call loadSystemConfiguration directly.
        # Must run first: the handler below re-runs OPM-only hardware writers.
        if current_mode() is ScopeMode.EPI:
            self.mode_controller.force_opm()

        settings = Settings.instance()
        if cfg := self._mmc.systemConfigurationFile():
            settings.last_config = Path(cfg)
        else:
            settings.last_config = None
        settings.flush()

        # Release Camera-1/Camera-2 to the persistent camera worker service
        # (a no-op for demo/single-camera/non-ASI configs) FIRST, before any
        # other systemConfigurationLoaded listener runs -- this handler is
        # connected first (see __init__), so every other listener that needs
        # camera labels (MultiCameraHandler.sequenceStarted,
        # NDVViewersManager.create_default_camera_previews, the spectral/
        # camera-alignment widgets, etc.) can already resolve them via
        # CameraWorkerService.get_active() by the time it's their turn to
        # react -- even though the worker *processes* themselves haven't
        # finished spawning yet (that's the slow, async half, chained below
        # after the buffer grow). See camera_worker_service.py's module
        # docstring for the full rationale.
        from pymmcore_gui.asi_z_stack.camera_worker_service import has_camera
        from pymmcore_gui.asi_z_stack.common import HardwareConstants

        self._camera_worker_service.begin_release(self._mmc, HardwareConstants())

        # On ASI/PLogic configs, raise the fiber-optic global shutter and set up
        # the always-on cell so software snap/live can gate the laser BNCs, and
        # enable the galvo's beam once for the session (matching the
        # microscope-control sibling repo's confirmed-working engine, which
        # does this once at startup rather than per-MDA-run). Also
        # pre-allocate a large circular buffer once here -- see
        # ensure_circular_buffer_capacity_async's docstring for why this must
        # never happen mid-acquisition. All three are no-ops for demo /
        # non-ASI configs.
        from pymmcore_gui.asi_z_stack.asi_controller import (
            ensure_beam_enabled,
            ensure_circular_buffer_capacity_async,
            ensure_global_shutter_open,
        )
        from pymmcore_gui.asi_z_stack.live_offset import restore_live_offset

        ensure_global_shutter_open()
        ensure_beam_enabled()
        # The card forgets its galvo Live offset on power-up; re-apply the saved
        # one now that the beam is on (a static move is ignored while it is off).
        restore_live_offset(self._mmc)
        # No other PLogic writes at startup: the Expose Out BNCs are only
        # configured when an All Rows MDA actually runs, so a legacy session
        # sends exactly the proven PLogic programming.

        # Live stays disabled until BOTH the circular-buffer grow (if any)
        # and the persistent camera worker pool (if this config needs one)
        # are ready -- so it can't start a sequence acquisition against a
        # main-process core whose circular buffer is mid-resize (see
        # asi_controller.circular_buffer_growing), nor against a worker pool
        # that hasn't finished spawning yet. Resolves synchronously, with no
        # visible flicker, when neither is actually needed.
        live_action = self.get_action(CoreAction.TOGGLE_LIVE)
        live_action.setEnabled(False)

        def _on_camera_service_ready() -> None:
            with suppress(RuntimeError):
                live_action.setEnabled(has_camera(self._mmc))
            self._reapply_camera_crop()
            self.bufferReady.emit()

        def _on_buffer_ready() -> None:
            self._camera_worker_service.spawn_async(on_ready=_on_camera_service_ready)

        ensure_circular_buffer_capacity_async(on_done=_on_buffer_ready)

        self._register_mda_engine()

    def _reapply_camera_crop(self) -> None:
        """Restore the saved "crop cameras to spectral regions" ROI at startup.

        Cameras come up full frame after every config load; the crop is a
        persisted preference (``SpectralChannelSettingsV1.crop_camera_roi``).
        """
        from pymmcore_gui._camera_crop import apply_camera_crop
        from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService

        spectral = Settings.instance().spectral
        if not (spectral.enabled and spectral.crop_camera_roi):
            return
        if CameraWorkerService.get_active() is None:
            return
        try:
            apply_camera_crop(self._mmc, spectral)
        except Exception:
            logger.exception("Could not crop cameras to the spectral regions.")

    def _register_mda_engine(self) -> None:
        """Select the MDA engine to match the loaded configuration.

        On ASI/PLogic configs, install the PLogic-triggered
        :class:`~pymmcore_gui.asi_z_stack.engine.ASISPIMEngine` so MDA
        z-stacks step the galvo via hardware triggers instead of running a
        software stage-stepping z-stack. On demo / non-ASI configs, restore
        the stock :class:`~pymmcore_plus.mda.MDAEngine`. Idempotent: the
        engine is only swapped when it doesn't already match the current
        hardware, so demo/test sessions keep the default engine untouched.
        """
        from pymmcore_plus.mda import MDAEngine

        from pymmcore_gui.asi_z_stack.asi_controller import (
            asi_zstack_hardware_available,
        )
        from pymmcore_gui.asi_z_stack.common import HardwareConstants
        from pymmcore_gui.asi_z_stack.engine import ASISPIMEngine

        engine = self._mmc.mda.engine
        if asi_zstack_hardware_available():
            if not isinstance(engine, ASISPIMEngine):
                self._mmc.mda.set_engine(ASISPIMEngine(self._mmc, HardwareConstants()))
        elif isinstance(engine, ASISPIMEngine):
            # returning to a demo / non-ASI config: restore the stock engine
            self._mmc.mda.set_engine(MDAEngine(self._mmc))

    def _add_toolbar(self, name: str, tb_entry: ToolDictValue) -> None:
        if callable(tb_entry):
            tb = tb_entry(self._mmc, self)
            self.addToolBar(tb)
        else:
            tb = cast("QToolBar", self.addToolBar(name))
            for action in tb_entry:
                if action is None:
                    tb.addSeparator()
                else:
                    tb.addAction(self.get_action(action))
        tb.setObjectName(name)

    def _wire_epi_camera_service(self) -> None:
        """Hook the EPI (Orca) camera service into the mode controller.

        The service is created and spawned lazily on the first successful EPI
        entry (the provider), reused afterwards, and never touched by config
        reloads. Entry is refused while the Orca settings are empty. Only weak
        references to this window are kept: it owns the controller.
        """
        from pymmcore_gui.epi._camera_service import (
            epi_camera_precondition,
            epi_service_provider,
            get_epi_service,
        )

        window = weakref.ref(self)

        def _on_created(svc: CameraWorkerService) -> None:
            if (win := window()) is not None:
                win._viewers_manager.connect_epi_service(svc)

        ctrl = self.mode_controller
        ctrl.epi_service_provider = epi_service_provider(self, _on_created)
        ctrl.epi_service_peek = get_epi_service
        ctrl.extra_preconditions.append(epi_camera_precondition)

    def _wire_epi_engine(self) -> None:
        """Hook the EPI MDA engine into the mode controller (built on EPI entry)."""
        from pymmcore_gui.epi._engine import EpiMDAEngine

        self.mode_controller.epi_engine_factory = lambda mmc: EpiMDAEngine(mmc)

    def _add_menubar(self, name: str, menu_entry: MenuDictValue) -> None:
        mb = cast("QMenuBar", self.menuBar())
        if callable(menu_entry):
            menu = menu_entry(self._mmc, self)
            mb.addMenu(menu)
        else:
            menu = cast("QMenu", mb.addMenu(name))
            for action in menu_entry:
                if action is None:
                    menu.addSeparator()
                else:
                    menu.addAction(self.get_action(action))

    def closeEvent(self, a0: QCloseEvent | None) -> None:
        if self._mmc.mda.is_running() and not self._confirm_close_with_running_mda():
            if a0 is not None:
                a0.ignore()
            return
        self._save_state()
        try:
            self._argus_stream.shutdown()
        except Exception:
            logger.exception("Error shutting down Argus stream on close")
        self._argus_tunnel.stop()
        self._stop_spot_locks()
        try:
            shutdown_mmcore(
                self._mmc, camera_worker_service=self._camera_worker_service
            )
        except Exception:
            logger.exception("Error during mmcore shutdown on close")
        super().closeEvent(a0)
        self.closed.emit()

    def _stop_spot_locks(self) -> None:
        """Stop the CRISPy spot-focus lock(s) before the devices are unloaded.

        Otherwise the lock's reader thread keeps moving the piezo through
        ``unloadAllDevices`` and its stop path writes to unloaded devices.
        """
        from pymmcore_gui.widgets._crisp_widget import CrispWidget

        for widget in list(self._action_widgets.values()):
            if isinstance(widget, CrispWidget):
                try:
                    widget.shutdown_spot_lock()
                except Exception:
                    logger.exception("Error stopping spot lock on close")

    def _on_argus_state_changed(self, state: str, detail: str) -> None:
        stream_state = StreamState(state)
        text = _ARGUS_STATE_TEXT.get(stream_state, f"Argus: {state}")
        self._argus_status_label.setText(f"{text} ({detail})" if detail else text)
        self._argus_status_label.setToolTip(detail)
        alert = stream_state in _ARGUS_ALERT_STATES
        self._argus_status_label.setStyleSheet(
            "color: #d32f2f; font-weight: bold;" if alert else ""
        )
        message = f"{text}: {detail}" if detail else text
        notify = stream_state in _ARGUS_NOTIFY_STATES
        if notify and message != self._argus_last_notified:
            self._argus_last_notified = message
            self._notification_manager.show_warning_message(message)

    def _on_argus_qc(self, rec: dict) -> None:
        from pymmcore_gui.widgets._argus_qc import VERDICT_COLORS

        self.argus_qc_history.append(rec)
        verdict = str(rec.get("verdict", ""))
        self._argus_qc_label.setText(f"QC t={rec.get('t', '?')}: {verdict}")
        self._argus_qc_label.setStyleSheet(
            f"color: {VERDICT_COLORS.get(verdict, '#808080')}; font-weight: bold;"
        )
        self._argus_qc_label.setToolTip("\n".join(rec.get("flags") or []))

    def _confirm_close_with_running_mda(self) -> bool:
        box = QMessageBox(
            QMessageBox.Icon.Warning,
            "Acquisition in progress",
            "An acquisition (MDA) is currently running.\n\n"
            "Closing pyMM now will cancel it immediately. Continue?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            self,
        )
        box.setDefaultButton(QMessageBox.StandardButton.No)
        box.setEscapeButton(QMessageBox.StandardButton.No)
        return box.exec() == QMessageBox.StandardButton.Yes

    def restore_state(self, *, show: bool = False) -> None:
        """Restore the state of the window from settings (or load default state).

        show is added as a convenience here because it may be a common use case to
        restore the state in a single shot timer and (only) then show the window.
        This avoids the window flashing on the screen before it is properly positioned.
        """
        settings = Settings.instance()
        open_widgets = settings.window.open_widgets
        for widget in self._open_widgets():
            if widget not in open_widgets:
                # if the widget is not in the settings, close it
                with suppress(KeyError):
                    dw = self.get_dock_widget(widget)
                    dw.toggleView(False)

        # we need to create the widgets first, before calling restoreState.
        for key in open_widgets:
            try:
                self.get_widget(key)
            except KeyError:
                self.nm.show_warning_message(
                    f"Unable to reload widget key stored in settings: {key!r}",
                )
            except Exception:
                # A widget's own construction can fail for reasons outside our
                # control (e.g. a stock pymmcore_widgets widget that assumes
                # every device referenced by a config group is currently
                # loaded -- not true right after a persistent camera worker
                # service releases Camera-1/Camera-2). One broken dock must
                # never prevent the rest of the window from opening.
                logger.exception(f"Failed to reload widget {key!r} from settings")
                self.nm.show_warning_message(
                    f"Failed to reopen {key!r} (see log for details).",
                )

        # restore position and size of the main window
        if geo := settings.window.geometry:
            self.restoreGeometry(geo)
        elif screen := QGuiApplication.primaryScreen():
            # if no geometry is saved, center the window taking up 90% of the screen
            percent = 0.9
            ageo = screen.availableGeometry()
            ageo.setSize(ageo.size() * percent)
            margin = (1 - percent) / 2
            ageo.translate(int(ageo.width() * margin), int(ageo.height() * margin))
            self.setGeometry(ageo)

        # restore state of toolbars and dockwidgets, but only after event loop start
        # https://forum.qt.io/post/794120
        if open_widgets and (state := settings.window.dock_manager_state):
            self.dock_manager.restoreState(state)
            for key in self._open_widgets():
                self.get_action(key).setChecked(True)
            if wdg := self.dock_manager.centralWidget():
                self._central_dock_area = wdg.dockAreaWidget()
            # the saved state may have the placeholder hidden; no viewer is
            # open yet, so show it again until one is
            self._placeholder_sync.start()

        if show:
            self.show()
            self.nm.reposition_notifications()
            # Defer past this event-loop iteration so the window actually
            # paints before we potentially block on the one-time GPU/wgpu
            # init that creating a camera preview triggers (see
            # _ensure_camera_previews) -- otherwise that pause would land
            # before the user ever sees the window at all.
            QTimer.singleShot(0, self._ensure_camera_previews)

    def _ensure_camera_previews(self) -> None:
        """Proactively create + auto-arrange camera preview docks at startup.

        Without this, Camera-1/Camera-2 preview docks only appear after the
        user manually clicks Snap or Live, and have to be manually
        rearranged into a split view every session. This also moves the
        one-time GPU/wgpu initialization (shared with the first MDA's ndv
        viewer) to this deliberate startup pause instead of blocking the
        event loop mid-Acquire on the first MDA of a session.
        """
        self._viewers_manager.create_default_camera_previews()

    def _save_state(self) -> None:
        """Save the state of the window to settings."""
        # save position and size of the main window
        settings = Settings.instance()
        settings.window.geometry = self.saveGeometry().data()
        # remember which widgets are open, and preserve their state.
        settings.window.open_widgets = open_ = self._open_widgets()
        if open_:
            # note that dock_manager.saveState mostly replaces QMainWindow.saveState
            # the one thing it doesn't capture is the Toolbar state.
            # so we will need to add that separately if that is desired.
            settings.window.dock_manager_state = self.dock_manager.saveState().data()
        else:
            settings.window.dock_manager_state = None
        # write to disk, blocking up to 5 seconds
        settings.flush(timeout=5000)

    def _open_widgets(self) -> set[str]:
        """Return the set of open widgets."""
        return {
            key
            for key, widget in self._dock_widgets.items()
            if (action := widget.toggleViewAction()) and action.isChecked()
        }

    def _toggle_action_widget(self, checked: bool) -> None:
        """Callback that toggles the visibility of a widget.

        This is connected to the triggered signal of WidgetAction QActions above in
        `get_action`, so it is assumed that the sender is a QCoreAction with a
        WidgetAction key.  Calling otherwise will do nothing.
        """
        if not (isinstance(action := self.sender(), QCoreAction)):
            return

        # if the widget is a dock widget, we want to toggle the dock widget
        # rather than the inner widget
        if action.key in self._dock_widgets:
            widget: QWidget = self.get_dock_widget(action.key)
        else:
            # this will create the widget if it doesn't exist yet,
            # e.g. for a click event on a Toolbutton that doesn't yet have a widget
            widget = self.get_widget(action.key)
        widget.setVisible(checked)
        if checked:
            widget.raise_()

    def _on_mda_viewer_created(
        self, ndv_viewer: ndv.ArrayViewer, sequence: MDASequence, camera_label: str = ""
    ) -> None:
        q_viewer = cast("QWidget", ndv_viewer.widget())

        sha = str(sequence.uid)[:8]
        # The run serial keeps names unique when the same sequence is run again
        # (deleting an old dock must not drop the new dock's dockWidgetsMap entry).
        serial = self._viewers_manager.run_serial
        suffix = f"-{camera_label}" if camera_label else ""
        q_viewer.setObjectName(f"ndv-{sha}-{serial}{suffix}")
        title = f"MDA {sha}" + (f" — {camera_label}" if camera_label else "")
        q_viewer.setWindowTitle(title)

        # Small header row with a "Lock slice & channel" toggle -- lets the
        # user pin whichever z slice and channel are currently displayed, so
        # the view stops jumping to every new frame and only updates when a
        # new frame arrives at that same z and channel (see
        # NDVViewersManager.set_viewer_slice_locked / _update_mda_viewer).
        container = QWidget(self)
        container_layout = QVBoxLayout(container)
        container_layout.setContentsMargins(0, 0, 0, 0)
        container_layout.setSpacing(0)
        lock_row = QWidget(container)
        lock_layout = QHBoxLayout(lock_row)
        lock_layout.setContentsMargins(4, 2, 4, 2)
        lock_checkbox = QCheckBox("Lock slice && channel", lock_row)
        lock_checkbox.setToolTip(
            "Stay on the displayed z slice and channel, updating only when a "
            "new frame arrives for them. Drag the sliders to re-lock elsewhere."
        )
        lock_checkbox.toggled.connect(
            lambda checked, v=ndv_viewer: self._viewers_manager.set_viewer_slice_locked(
                v, checked
            )
        )
        lock_layout.addWidget(lock_checkbox)
        lock_layout.addStretch()
        container_layout.addWidget(lock_row)
        container_layout.addWidget(q_viewer)
        # x, y (column, row of the displayed frame) and value under the mouse,
        # below the image; ndv's own "[row, col] value" text stays above it.
        readout = PixelReadoutLabel(container)
        container_layout.addWidget(cast("QWidget", readout))
        attach_array_viewer_readout(ndv_viewer, readout)

        # NOTE: don't call q_viewer.setWindowFlags(Qt.WindowType.Dialog) here --
        # changing window flags on an already-parented widget forces Qt to hide
        # and rebuild its native window handle, which (combined with the
        # parentless CDockWidget below) was the cause of the whole main window
        # visibly flickering/disappearing every time an MDA started. The
        # viewer is going straight into a dock, not shown as a standalone
        # dialog, so it doesn't need Dialog window flags.
        dw = CDockWidget(f"ndv-{sha}-{serial}{suffix}", self)
        # small hack ... we need to retain a pointer to the viewer
        # otherwise the viewer will be garbage collected
        dw._viewer = ndv_viewer
        dw.setWidget(container)
        dw.setFeature(dw.DockWidgetFeature.DockWidgetFloatable, False)
        # Closing the tab deletes the dock (and with it the viewer and the run's
        # in-RAM display store); older runs' docks are pruned by the retention
        # helper. ``register`` runs after the dock is placed, below.

        # Route each camera's MDA tab to that camera's own preview area, so
        # multi-camera MDAs don't all pile up as tabs in one shared area.
        # Falls back to the shared central area for the single-camera case
        # or if the tracked area reference has gone stale (e.g. the preview
        # dock was closed/reparented in the meantime).
        area = self._camera_preview_areas.get(camera_label) if camera_label else None
        placed = False
        if area is not None:
            try:
                self.dock_manager.addDockWidgetTabToArea(dw, area)
                placed = True
            except RuntimeError:
                pass
        if not placed:
            self.dock_manager.addDockWidgetTabToArea(dw, self._central_dock_area)
        self._mda_dock_retention.register(dw, ndv_viewer, serial, camera_label)
        self._track_viewer_dock(dw)

    def _on_previewer_created(
        self, dock_widget: CDockWidget, camera_label: str = ""
    ) -> None:
        if self._camera_preview_areas:
            # split beside the most recently placed camera preview, extending
            # the row left-to-right as more cameras are discovered
            target = next(reversed(self._camera_preview_areas.values()))
            area = self.dock_manager.addDockWidget(
                DockWidgetArea.RightDockWidgetArea, dock_widget, target
            )
        else:
            area = self.dock_manager.addDockWidgetTabToArea(
                dock_widget, self._central_dock_area
            )
        if area is not None and camera_label:
            self._camera_preview_areas[camera_label] = area
        self._track_viewer_dock(dock_widget)

    def _track_viewer_dock(self, dock_widget: CDockWidget) -> None:
        """Re-check the placeholder whenever this viewer dock opens or closes."""
        self._viewer_docks.add(dock_widget)
        dock_widget.viewToggled.connect(self._schedule_placeholder_sync)
        # old MDA docks are deleted by the retention helper without a toggle
        dock_widget.destroyed.connect(self._schedule_placeholder_sync)
        self._schedule_placeholder_sync()

    def _schedule_placeholder_sync(self, *_args: Any) -> None:
        # coalesced, after the dock manager has finished the current change
        with suppress(RuntimeError):  # the window itself is being deleted
            self._placeholder_sync.start()

    def _sync_viewer_placeholder(self) -> None:
        """Show the blank central placeholder only while no image viewer is open.

        The placeholder lives in the central dock area, which also holds the
        first camera's preview. If the placeholder stayed visible after that
        preview closed, the emptied central area would keep its share of the
        window beside the remaining viewers (e.g. half the width beside the
        Orca after closing the Kinetix previews). Hiding it lets the dock
        manager hide the empty area and give its space to its neighbors;
        reopening the preview, or a new MDA tab, shows the area again.
        """
        any_open = False
        for dw in list(self._viewer_docks):
            try:
                if not dw.isClosed() and not dw.isFloating() and not dw.isAutoHide():
                    any_open = True
                    break
            except RuntimeError:  # C++ object already deleted
                self._viewer_docks.discard(dw)
        with suppress(RuntimeError):  # window already being torn down
            # The central area hides its title bar (tabs and close buttons)
            # whenever only one dock in it is open. That is meant for the
            # placeholder alone; with the placeholder hidden, a single preview
            # left there would lose its tab and its close button.
            if area := self._central.dockAreaWidget():
                area.setDockAreaFlag(
                    CDockAreaWidget.eDockAreaFlag.HideSingleWidgetTitleBar,
                    not any_open,
                )
            if self._central.isClosed() != any_open:
                self._central.toggleView(not any_open)

    def post_startup_notice(
        self, message: str, severity: Literal["warning", "error"] = "warning"
    ) -> None:
        """Show a sticky notice once the main window is shown (now, if it already is).

        A toast made while the window is still hidden behind the splash is placed from
        the hidden window and is not seen; startup problems (a plugin or the hardware
        config failing to load) are held until :meth:`release_startup_notices`.
        """
        if self._startup_notices is None or self.isVisible():
            self._show_sticky(message, severity)
        else:
            self._startup_notices.append((message, severity))

    def release_startup_notices(self) -> None:
        """Show the notices held back since startup; later ones show immediately."""
        held, self._startup_notices = self._startup_notices or [], None
        for message, severity in held:
            self._show_sticky(message, severity)

    def _show_sticky(self, message: str, severity: Literal["warning", "error"]) -> None:
        if severity == "error":
            self._notification_manager.show_error_message(message, sticky=True)
        else:
            self._notification_manager.show_warning_message(message, sticky=True)

    def _on_mda_sequence_finished(self, *_: Any) -> None:
        """Note how the run ended and hand it to the GUI thread (touches no widget).

        With the Qt signal backend the app forces, this bound method is queued to the
        GUI thread, so the finish reason and the time stamp are read when the event is
        delivered, shortly after the run ended, not on the MDA thread.
        """
        try:
            status = getattr(self._mmc.mda, "status", None)
            reason = getattr(status, "finish_reason", None)
            outcome = str(getattr(reason, "value", reason) or "unknown")
            self._run_outcome_relay.runFinished.emit(
                outcome, time.time(), time.monotonic()
            )
        except Exception:
            logger.exception("Could not record how the MDA run ended")

    def _on_run_finished(self, outcome: str, wall_t: float, monotonic_t: float) -> None:
        """Keep the last run's outcome and time in the status bar."""
        when = time.localtime(wall_t)
        self._last_run_label.setText(
            f"Last run: {outcome.upper()} at {time.strftime('%H:%M:%S', when)}"
        )
        self._last_run_label.setToolTip(time.strftime("%Y-%m-%d %H:%M:%S", when))
        if outcome == "errored":
            self._errored_run_t = monotonic_t
            # The run's thread re-raises only after the output handlers have flushed,
            # which can take longer than the grace period; wait for it (see below).
            self._errored_run_thread = getattr(self._mmc, _LAST_MDA_THREAD_ATTR, None)
            self._errored_run_timer.start()

    def _notify_errored_run_if_unreported(self) -> None:
        """Show a sticky notice if a run ended in an error and nothing else said so."""
        thread = self._errored_run_thread
        if thread is not None:
            waited_ms = (time.monotonic() - self._errored_run_t) * 1000
            if thread.is_alive() and waited_ms < _ERRORED_RUN_MAX_WAIT_MS:
                # Still flushing its writers: its exception has not left the thread.
                self._errored_run_timer.start()
                return
            self._errored_run_thread = None
            if not thread.is_alive():
                # The thread queued its exception before it ended; let the event
                # loop deliver it before deciding (one more turn of the timer).
                self._errored_run_timer.start()
                return
        if self._last_sticky_error_t >= self._errored_run_t:
            return  # the run's exception already got a sticky notice
        self._notification_manager.show_error_message(
            "The last run ended with an error. No error details were reported; "
            "see the log file.",
            sticky=True,
        )

    def _on_exception(self, exc: BaseException) -> None:
        """Show a notification when an exception is raised."""
        see_tb = "See traceback"
        # Find the log entry now, while ``exc`` is alive: an ``id()`` is reused once an
        # exception is freed, so a lookup at click time could open another error's
        # text. The closure keeps the entry (text only), not the exception, whose
        # traceback (frames and locals) would stay in memory as long as the notice.
        record = find_logged(id(exc))
        if record is not None and record.message != str(exc):
            record = None  # emitted without being recorded; the id belongs to another

        def _open_traceback(choice: str | None) -> None:
            if choice == see_tb:
                log = self.get_widget(WidgetAction.EXCEPTION_LOG)
                log.show_record(record)
                log.show()

        sticky = is_persistent_notice(exc)
        if sticky:
            self._last_sticky_error_t = time.monotonic()
        self._notification_manager.show_error_message(
            str(exc),
            see_tb,
            on_action=_open_traceback,
            sticky=sticky,
        )
