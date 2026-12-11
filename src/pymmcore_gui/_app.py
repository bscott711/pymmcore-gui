from __future__ import annotations

import importlib
import importlib.util
import logging
import os
import sys
import traceback
import warnings
from contextlib import suppress
from typing import TYPE_CHECKING, Literal, cast

from superqt.utils import WorkerBase

from pymmcore_gui import __version__
from pymmcore_gui._exceptions import EXCEPTION_LOG as EXCEPTION_LOG
from pymmcore_gui._exceptions import record_exception
from pymmcore_gui._main_window import ICON, RESOURCES, MicroManagerGUI
from pymmcore_gui._plugins import load_plugins
from pymmcore_gui._qt.QtCore import (
    QCoreApplication,
    QPointF,
    QRect,
    Qt,
    QTimer,
    Signal,
)
from pymmcore_gui._qt.QtGui import (
    QColor,
    QFont,
    QFontMetricsF,
    QIcon,
    QPainter,
    QPixmap,
)
from pymmcore_gui._qt.QtWidgets import (
    QApplication,
    QCheckBox,
    QMessageBox,
    QSplashScreen,
    QWidget,
)
from pymmcore_gui._settings import Settings

from . import _sentry

if TYPE_CHECKING:
    from pathlib import Path
    from types import TracebackType

    from pymmcore_plus import CMMCorePlus

logger = logging.getLogger(__name__)

APP_NAME = "pyMM"
APP_VERSION = __version__
ORG_NAME = "pymmcore-plus"
ORG_DOMAIN = "pymmcore-plus"
APP_ID = f"{ORG_DOMAIN}.{ORG_NAME}.{APP_NAME}.{APP_VERSION}"
TESTING = bool(os.getenv("PYTEST_VERSION"))
IS_FROZEN = getattr(sys, "frozen", False)
_QAPP: MMQApplication | None = None


def _set_osx_app_name(app_title: str) -> None:
    if not sys.platform.startswith("darwin"):
        return

    from ctypes import Structure, c_int, cdll, pointer
    from ctypes.util import find_library

    class ProcessSerialNumber(Structure):
        _fields_ = (("highLongOfPSN", c_int), ("lowLongOfPSN", c_int))

    if app_services := find_library("ApplicationServices"):
        lib = cdll.LoadLibrary(app_services)
        psn = ProcessSerialNumber()
        psn_p = pointer(psn)
        if lib.GetCurrentProcess(psn_p) >= 0:
            lib.CPSSetProcessName(psn_p, app_title.encode("utf-8"))


class MMQApplication(QApplication):
    exceptionRaised = Signal(BaseException)

    def __init__(self, argv: list[str]) -> None:
        super().__init__(argv)

        self.setWindowIcon(QIcon(str(ICON)))
        self.setApplicationName(APP_NAME)
        self.setApplicationVersion(APP_VERSION)
        self.setOrganizationName(ORG_NAME)
        self.setOrganizationDomain(ORG_DOMAIN)
        if not IS_FROZEN:
            if os.name == "nt":
                import ctypes

                ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(APP_ID)  # type: ignore
            elif sys.platform.startswith("darwin"):
                _set_osx_app_name(APP_NAME)

        self.aboutToQuit.connect(WorkerBase.await_workers)


def _shutdown_on_quit(win: MicroManagerGUI) -> None:
    """Shut the core down when the app quits (``aboutToQuit``).

    Safety net for exit paths that bypass ``MicroManagerGUI.closeEvent`` (e.g.
    ``app.quit()`` from the embedded console). Idempotent: calling this after
    ``closeEvent`` already ran is a cheap no-op. Never raises; a failure is logged.
    """
    try:
        from pymmcore_gui._mmcore_shutdown import shutdown_mmcore

        shutdown_mmcore(win.mmcore, camera_worker_service=win._camera_worker_service)
    except Exception:
        logger.exception("Error during mmcore shutdown on quit")


def create_mmgui(
    *,
    mm_config: Path | str | None | Literal[False] = None,
    mmcore: CMMCorePlus | None = None,
    install_sys_excepthook: bool = True,
    install_sentry: bool = True,
    exec_app: bool = True,
) -> MicroManagerGUI:
    """Initialize the pymmcore-gui application and Main Window.

    This is the primary way to start pymmcore-gui.  (It is also called by
    `__main__.main()` when running from the command line.)

    Parameters
    ----------
    mm_config : str | None | False
        The path to the Micro-Manager configuration file to load.
        - If `False`, no configuration will be loaded.
        - If a non-empty string, that configuration will be loaded.
        - If None (or the empty string), auto-deciding logic will be used based on the
          stored user settings (based on the settings values for
          `Settings.last_config` and `Settings.auto_load_last_config`).
    mmcore : CMMCorePlus | None
        The CMMCorePlus instance to use.  If `None` (default), the global
        `CMMCorePlus.instance()` will be used if it exists, or a new (global) instance
        will be created (which you may access later with `CMMCorePlus.instance()`).
        Note: you may wish to also pass `mm_config = False` to prevent loading a
        system configuration, if you have already loaded one in your instance.
    install_sys_excepthook : bool
        If True (the default), installs a custom excepthook that does not raise
        sys.exit(). This is necessary to prevent the application from closing when an
        unhandled exception is raised in the main thread.
    install_sentry : bool
        If True (the default), the user will be given an option to send error reports
        to the developers, unless they have previously opted in/out.  If False, no
        prompt will be shown, and no error reports will be sent.
    exec_app : bool
        If True (the default), the QApplication event loop will be started.  If
        False, the event loop will not be started, and the caller is responsible for
        starting it with `QApplication.instance().exec()`.
    """
    global _QAPP
    # Note: in practice this should almost never be None,
    # but in the case of testing, it's conceivable that it could be.
    if (app := QApplication.instance()) is None:
        # store the app instance in a global variable to prevent garbage collection
        _QAPP = app = MMQApplication(sys.argv)
    elif not isinstance(app, MMQApplication):  # pragma: no cover
        warnings.warn(
            "A QApplication instance already exists, but it is not MMQApplication. "
            " This may cause unexpected behavior.",
            RuntimeWarning,
            stacklevel=2,
        )

    # Install the hooks before anything can raise inside a Qt slot: under PyQt6 an
    # exception in a slot with the default ``sys.excepthook`` aborts the process,
    # and a slot that raises while the window is built or the config loads
    # (e.g. ``systemConfigurationLoaded``) is exactly that case.
    if install_sys_excepthook:
        _install_excepthook()

    # Everything below this point -- building the main window, loading a
    # hardware config -- runs synchronously on this thread *before* app.exec()
    # starts, so there's no event loop yet to paint anything. Without a
    # splash, that shows up as a blank/unresponsive process for however long
    # config loading takes. Skipped under pytest: popping a real window
    # during the test suite is noise, not signal. See TESTING/_show_splash.
    splash = None if TESTING else _show_splash(app)

    def _set_status(msg: str) -> None:
        if splash is not None:
            splash.set_status(msg)
            app.processEvents()

    _set_status("Building interface...")
    win = MicroManagerGUI(mmcore=mmcore)

    # Plugins (entry-point group ``pymmcore_gui.plugins``) get the fully built
    # window -- Plugins menu and ``win.mmcore`` exist -- but run before any
    # configuration is loaded, so they can hook core signals such as
    # ``systemConfigurationLoaded`` and see the config load below.
    _set_status("Loading plugins...")
    load_plugins(win)

    def _show_main_window() -> None:
        win.restore_state(show=True)
        if splash is not None:
            splash.finish(win)
        # Startup failures (plugins, config) were held back until now: a toast made
        # while the window is hidden behind the splash would never be seen.
        win.release_startup_notices()

    # Don't show the window until the session's ASI/PLogic circular-buffer
    # grow (if any) has actually finished. It runs on a background thread
    # (see ensure_circular_buffer_capacity_async), but that background call
    # is a long-running pymmcore-plus/C call that doesn't release the GIL --
    # so showing the window while it's still in flight just trades a
    # frozen splash for a frozen, now-*visible* main window (spinning
    # beach ball). Keeping it behind the splash until bufferReady fires
    # means the window only ever appears once it's actually interactive.
    # bufferReady can fire again later (e.g. a config reload from the
    # menu); only react to the first one, at startup.
    _startup_shown = False

    def _on_startup_ready() -> None:
        nonlocal _startup_shown
        if _startup_shown:
            return
        _startup_shown = True
        with suppress(RuntimeError):
            win.bufferReady.disconnect(_on_startup_ready)
        QTimer.singleShot(0, _show_main_window)

    win.bufferReady.connect(_on_startup_ready)

    app.aboutToQuit.connect(lambda: _shutdown_on_quit(win))

    # Closing the main window ends the app. Qt's automatic quit-on-last-window-closed
    # is skipped if another visible primary window exists at that moment, and is never
    # re-evaluated if that window is later hidden (rather than closed), leaving
    # app.exec() running forever with every window hidden. Quit explicitly instead;
    # aboutToQuit then runs _shutdown_on_quit, WorkerBase.await_workers and
    # rendercanvas' canvas teardown. Deferred so the close has fully completed first.
    win.closed.connect(lambda: QTimer.singleShot(0, app.quit))

    # Optional auto-close delay for test_bundle.py
    if quit_s := os.environ.get("PYMMGUI_TEST_QUIT_AFTER"):
        QTimer.singleShot(int(float(quit_s) * 1000), win.close)

    # if False was passed, don't load any config at all
    config_loaded = False
    if mm_config is not False:
        # if a string was passed, load that config
        if mm_config:
            # if mm_config is a string, load that config
            _set_status("Loading configuration...")
            win.mmcore.loadSystemConfiguration(mm_config)
            config_loaded = True
        # otherwise, fall back to auto-loading / cli-based
        elif config := _decide_configuration(mm_config, win):
            try:
                _set_status("Loading configuration...")
                win.mmcore.loadSystemConfiguration(config)
                config_loaded = True
            except Exception as e:
                logger.exception("Failed to load system configuration %s", config)
                win.post_startup_notice(
                    f"Failed to load system configuration {config}: {e}",
                    severity="error",
                )

    if config_loaded:
        # loadSystemConfiguration() above already fired MicroManagerGUI.
        # _on_system_config_loaded synchronously, which kicks off the
        # background buffer grow (if one is needed) before returning here.
        # If none was needed, bufferReady already fired synchronously and
        # _startup_shown is already True -- don't show a misleading message.
        if not _startup_shown:
            _set_status("Allocating memory...")
    else:
        # No config was loaded at all (mm_config=False, none chosen, or the
        # load failed) -- systemConfigurationLoaded never fired, so nothing
        # will ever call _on_startup_ready. Show the window now instead of
        # waiting forever.
        _on_startup_ready()

    if install_sentry:
        _sentry.install_error_reporter()

    # close the PyInstaller splash screen if it exists
    _close_splash_screen()

    if exec_app:
        app.exec()
    return win


# Geometry measured from logo.png (1024x1024). The opaque white card sits at
# x/y 101-922 with a soft drop shadow trailing to y=937, and everything outside
# that is transparent padding -- hence the crop, which is the art's real alpha
# bounding box. The yellow base graphic ends at y=827, leaving a band of plain
# white card from y=828 to y=922 with nothing in it.
_CARD_CROP = QRect(95, 101, 834, 837)
_BAND_TOP_SRC, _BAND_BOT_SRC = 828, 922
# 256px of card yields a ~29px band -- enough for 11pt with clearance above the
# yellow base and below for descenders. Smaller sizes crowd both.
_CARD_ART_WIDTH = 256
_CARD_MARGIN = 8
_STATUS_INK = "#1f3b52"


class _SplashScreen(QSplashScreen):
    """Splash screen that paints its status text inside the logo card itself.

    ``QSplashScreen.showMessage()`` can only draw flat, single-color text, and
    the color it used to be given was white -- which landed on the logo's white
    card and vanished. Adding a colored strip or a full background behind the
    text fixes legibility but reads as a box bolted onto the artwork. Instead
    the text goes in the empty white margin the card art already has beneath
    the microscope, in a dark ink: nothing is added to the splash at all, so it
    stays just the app icon floating, and the text can never collide with
    whatever happens to be on the desktop behind it.

    Painting it requires overriding :meth:`drawContents`, which Qt calls on
    every repaint after blitting the pixmap.
    """

    def __init__(self, pixmap: QPixmap, font: QFont, baseline: float) -> None:
        super().__init__(pixmap)
        self._font = font
        self._baseline = baseline

    def set_status(self, message: str) -> None:
        """Show ``message`` in the card's text band and repaint.

        Parameters
        ----------
        message : str
            The status text to display.
        """
        # showMessage()'s alignment and color arguments are inert here --
        # drawContents() ignores them -- but it is still what stores the
        # message and triggers the repaint.
        self.showMessage(message)

    def drawContents(self, painter: QPainter) -> None:
        """Paint the current status message centered in the card's white band.

        Parameters
        ----------
        painter : QPainter
            Painter supplied by Qt, already clipped to the splash.
        """
        if not (message := self.message()):
            return
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setFont(self._font)
        painter.setPen(QColor(_STATUS_INK))
        advance = QFontMetricsF(self._font).horizontalAdvance(message)
        painter.drawText(
            QPointF((self.width() - advance) / 2.0, self._baseline), message
        )


def _show_splash(app: QCoreApplication) -> _SplashScreen:
    """Show a splash screen immediately, before the main window is built.

    Loading a real hardware config -- especially one that grows the ASI/
    PLogic circular buffer, see :func:`~pymmcore_gui.asi_z_stack.
    asi_controller.ensure_circular_buffer_capacity_async` -- can take several
    seconds, and that work currently happens before the Qt event loop even
    starts. A splash gives the user something responsive to look at during
    that gap instead of a blank, seemingly-frozen window. Closed via
    ``QSplashScreen.finish(win)`` once the main window is shown.

    Parameters
    ----------
    app : QCoreApplication
        The running application, used to pump events so the splash paints
        before the (synchronous) startup work begins.
    """
    art = (
        QPixmap(str(RESOURCES / "logo.png"))
        .copy(_CARD_CROP)
        .scaledToWidth(_CARD_ART_WIDTH, Qt.TransformationMode.SmoothTransformation)
    )

    pixmap = QPixmap(art.width() + 2 * _CARD_MARGIN, art.height() + 2 * _CARD_MARGIN)
    # QSplashScreen sets WA_TranslucentBackground when its pixmap has an alpha
    # channel, so filling with transparent is what makes the card actually
    # float rather than sit on a window-colored rectangle. QPixmap(w, h) is
    # uninitialized memory -- the fill is required, not cosmetic.
    pixmap.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pixmap)
    painter.drawPixmap(_CARD_MARGIN, _CARD_MARGIN, art)
    painter.end()

    # Build the font only now: QFont created before a QApplication exists
    # silently falls back to another family, which shifts every metric below.
    font = QFont(QApplication.font())
    font.setPointSizeF(11.0)
    font.setWeight(QFont.Weight.Medium)
    font.setLetterSpacing(QFont.SpacingType.PercentageSpacing, 101.0)

    scale = _CARD_ART_WIDTH / _CARD_CROP.width()
    band_top = (_BAND_TOP_SRC - _CARD_CROP.y()) * scale
    band_bottom = (_BAND_BOT_SRC - _CARD_CROP.y()) * scale
    metrics = QFontMetricsF(font)
    # Center the visual block (cap top..descender bottom) in the band. Centering
    # on cap height alone pushes descenders onto the card's rounded edge.
    baseline = (
        _CARD_MARGIN
        + (band_top + band_bottom) / 2.0
        + (metrics.capHeight() - metrics.descent()) / 2.0
    )

    splash = _SplashScreen(pixmap, font, baseline)
    # Deliberately no WindowStaysOnTopHint: this used to force the splash
    # above every other window on the machine for the whole loading time,
    # with no way to bring anything else forward. Without it, the splash
    # still shows on top initially, but clicking another window covers it
    # like a normal window.
    splash.set_status("Starting pymmcore-gui...")
    splash.show()
    app.processEvents()
    return splash


def _close_splash_screen() -> None:  # pragma: no cover
    if "_PYI_SPLASH_IPC" in os.environ and importlib.util.find_spec("pyi_splash"):
        import pyi_splash  # pyright: ignore [reportMissingModuleSource]

        pyi_splash.update_text("UI Loaded ...")
        pyi_splash.close()


def _decide_configuration(
    config: Path | str | None = None, parent: QWidget | None = None
) -> str | None:
    settings = Settings.instance()
    if config:
        return str(config)

    if last_config := settings.last_config:
        if auto_load := settings.auto_load_last_config:
            return str(last_config)

        # show dialog to ask if the user wants to load the last config
        if auto_load is None:
            dialog = LoadConfigDialog(last_config)
            if (btn := dialog.exec()) != QMessageBox.StandardButton.Cancel:
                auto_load = btn == QMessageBox.StandardButton.Yes
                if dialog.dont_ask_again.isChecked():
                    settings.auto_load_last_config = auto_load
                    settings.flush()
                if auto_load:
                    return str(last_config)

    if settings.fallback_to_demo_config:
        return "MMConfig_demo.cfg"
    return None


class LoadConfigDialog(QMessageBox):
    def __init__(self, last_config: Path | str):
        super().__init__(
            QMessageBox.Icon.Question,
            "Load last config?",
            f"Do you want to load the last-used config file:\n\n{last_config}?",
            QMessageBox.StandardButton.Yes
            | QMessageBox.StandardButton.No
            | QMessageBox.StandardButton.Cancel,
        )
        self.setDefaultButton(QMessageBox.StandardButton.Yes)
        self.setEscapeButton(QMessageBox.StandardButton.Cancel)

        self.dont_ask_again = QCheckBox("Don't ask again")
        self.setCheckBox(self.dont_ask_again)


# ------------------- Custom excepthook -------------------


def _install_excepthook() -> None:
    """Install a custom excepthook that does not raise sys.exit().

    This is necessary to prevent the application from closing when an exception
    is raised.
    """
    if hasattr(sys, "_original_excepthook_"):
        return
    sys._original_excepthook_ = sys.excepthook  # type: ignore
    sys.excepthook = ndv_excepthook

    # Also cover worker threads -- otherwise a thread that dies on an unhandled
    # exception (e.g. the MDA save relay) only prints to an unseen stderr.
    from pymmcore_gui._exceptions import install_threading_excepthook

    install_threading_excepthook()


def _show_locals() -> bool:
    """Whether the printed traceback includes local variables: only under ``--debug``.

    ``--debug`` sets the ``asi_z_stack`` logger to DEBUG (see ``_cli.run``); nothing
    else does. Printing locals is slow and writes large values to the console.
    """
    return logging.getLogger("pymmcore_gui.asi_z_stack").isEnabledFor(logging.DEBUG)


def rich_print_exception(
    exc_type: type[BaseException],
    exc_value: BaseException,
    exc_traceback: TracebackType | None,
) -> None:
    import psygnal
    from rich.console import Console
    from rich.traceback import Traceback

    tb = Traceback.from_exception(
        exc_type,
        exc_value,
        exc_traceback,
        suppress=[psygnal],
        max_frames=100 if IS_FROZEN else 10,
        show_locals=_show_locals(),
    )
    Console(stderr=True).print(tb)


def _print_exception(
    exc_type: type[BaseException],
    exc_value: BaseException,
    exc_traceback: TracebackType | None,
) -> None:
    try:
        rich_print_exception(exc_type, exc_value, exc_traceback)
    except ImportError:
        traceback.print_exception(exc_type, value=exc_value, tb=exc_traceback)


# ``EXCEPTION_LOG`` (imported above from ``_exceptions``) is used by the ExceptionLog
# widget. It is bounded and holds formatted text, not live exceptions or tracebacks.
# Be aware that it's currently possible for that widget to clear it.


def ndv_excepthook(
    exc_type: type[BaseException], exc_value: BaseException, tb: TracebackType | None
) -> None:
    record_exception(exc_type, exc_value, tb)
    _print_exception(exc_type, exc_value, tb)
    if sig := getattr(QApplication.instance(), "exceptionRaised", None):
        sig.emit(exc_value)
    if not tb:
        return

    # if we're running in a vscode debugger, let the debugger handle the exception
    if (
        (debugpy := sys.modules.get("debugpy"))
        and debugpy.is_client_connected()
        and ("pydevd" in sys.modules)
    ):  # pragma: no cover
        with suppress(Exception):
            import threading

            import pydevd  # pyright: ignore [reportMissingImports]

            if (py_db := pydevd.get_global_debugger()) is None:
                return

            py_db = cast("pydevd.PyDB", py_db)
            thread = threading.current_thread()
            additional_info = py_db.set_additional_thread_info(thread)
            additional_info.is_tracing += 1

            try:
                arg = (exc_type, exc_value, tb)
                py_db.stop_on_unhandled_exception(py_db, thread, additional_info, arg)
            finally:
                additional_info.is_tracing -= 1
    # otherwise, if MMGUI_DEBUG_EXCEPTIONS is set, drop into pdb
    elif os.getenv("MMGUI_DEBUG_EXCEPTIONS"):
        import pdb  # noqa: T100

        pdb.post_mortem(tb)

    # after handling the exception, exit if MMGUI_EXIT_ON_EXCEPTION is set
    if os.getenv("MMGUI_EXIT_ON_EXCEPTION"):
        print("\nMMGUI_EXIT_ON_EXCEPTION is set, exiting.")
        sys.exit(1)
