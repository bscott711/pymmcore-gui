"""The galvo slice calibration as a plugin of the GUI (entry point ``install``).

Registered in ``pyproject.toml`` under the ``pymmcore_gui.plugins`` group, so
:func:`pymmcore_gui._plugins.load_plugins` calls :func:`install` with the main
window at every start, before any configuration is loaded. :func:`install` only
registers the dock panel's action and adds it to the Plugins menu: no hardware
access, no thread, no heavy import. The panel (numpy, the analysis and the
sequence) is imported when it is first opened.

The panel puts a :class:`CloseGuard` on the main window: when the window closes
during a calibration run, the run is cancelled and its worker, which puts the
stage and galvo back itself, gets a bounded wait before the window's own
``closeEvent`` unloads the devices.
"""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING, Any, cast

from pymmcore_gui._qt.QtAds import DockWidgetArea
from pymmcore_gui._qt.QtCore import QEvent, QObject
from pymmcore_gui.actions import WidgetActionInfo

if TYPE_CHECKING:
    from collections.abc import Callable

    from pymmcore_gui._qt.QtWidgets import QWidget
    from pymmcore_gui.actions.widget_actions import QWidgetType

__all__ = ["ACTION_KEY", "ACTION_TEXT", "CloseGuard", "install", "register_action"]

logger = logging.getLogger(__name__)

ACTION_KEY = "pymmcore_gui.galvo_calibration"
ACTION_TEXT = "Galvo Slice Calibration"
PLUGINS_MENU = "Plugins"


class CloseGuard(QObject):
    """Event filter that calls ``stop`` when ``window`` gets a Close event.

    ``stop`` runs before the window's own ``closeEvent``; the event is never
    consumed, so the close goes on as usual afterwards. Give the guard a parent
    (the panel) so it is removed together with it.
    """

    def __init__(
        self,
        window: QObject,
        stop: Callable[[], Any],
        parent: QObject | None = None,
    ) -> None:
        super().__init__(parent)
        self._window = window
        self._stop = stop
        window.installEventFilter(self)

    def eventFilter(self, watched: QObject | None, event: QEvent | None) -> bool:
        """Call ``stop`` on the window's Close event; never consume the event."""
        if (
            watched is self._window
            and event is not None
            and event.type() == QEvent.Type.Close
        ):
            try:
                self._stop()
            except Exception:
                logger.exception("Could not stop the galvo calibration on close")
        return False


def _create_widget(parent: QWidgetType) -> QWidget:
    from pymmcore_gui.galvo_calibration.panel import GalvoCalibrationPanel

    # QWidgetType is the PyQt6 widget of the action table; the panel is typed
    # against the wrapper in pymmcore_gui._qt (the same class at run time)
    window = cast("QWidget", parent)
    panel = GalvoCalibrationPanel(mmcore=getattr(window, "mmcore", None), parent=window)
    CloseGuard(window, panel.shutdown, parent=panel)
    return panel


def register_action() -> WidgetActionInfo:
    """Register the panel's ``WidgetActionInfo`` (idempotent)."""
    try:
        return WidgetActionInfo.for_key(ACTION_KEY)
    except KeyError:
        pass
    return WidgetActionInfo(
        key=ACTION_KEY,
        text=ACTION_TEXT,
        icon="mdi:ruler",
        tooltip="Measure the galvo slice slope with the XY stage as ruler",
        create_widget=_create_widget,
        dock_area=DockWidgetArea.RightDockWidgetArea,
    )


def install(win: Any) -> None:
    """Add the calibration panel to the Plugins menu of ``win`` (idempotent).

    Touches no hardware and starts no thread: the panel is only built when the
    user opens it.
    """
    register_action()
    action = win.get_action(ACTION_KEY)
    for menu_action in win.menuBar().actions():
        menu = menu_action.menu()
        if menu_action.text().replace("&", "") == PLUGINS_MENU and menu is not None:
            if action not in menu.actions():
                menu.addAction(action)
            return
    logger.warning("No Plugins menu; the galvo calibration was not added to a menu")
    try:
        win.nm.show_warning_message(
            f"No {PLUGINS_MENU} menu: {ACTION_TEXT} was not added to a menu."
        )
    except Exception:
        logger.debug("Could not show the missing-menu warning", exc_info=True)
