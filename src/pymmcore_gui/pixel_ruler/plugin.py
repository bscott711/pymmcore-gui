"""The stage-ruler pixel-size measurement as a plugin of the GUI (``install``).

Registered in ``pyproject.toml`` under the ``pymmcore_gui.plugins`` group, like
:mod:`pymmcore_gui.galvo_calibration.plugin`: :func:`install` registers the dock
panel's action and adds it to the Plugins menu, with no hardware access, no thread
and no heavy import. The panel is imported and built when the user opens it, and it
reads (never writes) through the providers made here: the viewers' latest frames,
the main core's XY stage position and the mode's configured pixel size.
"""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING, Any, cast

from pymmcore_gui._qt.QtAds import DockWidgetArea
from pymmcore_gui.actions import WidgetActionInfo

if TYPE_CHECKING:
    from collections.abc import Callable

    import numpy as np

    from pymmcore_gui._qt.QtWidgets import QWidget
    from pymmcore_gui.actions.widget_actions import QWidgetType

__all__ = ["ACTION_KEY", "ACTION_TEXT", "install", "register_action"]

logger = logging.getLogger(__name__)

ACTION_KEY = "pymmcore_gui.pixel_ruler"
ACTION_TEXT = "Pixel Size (Stage Ruler)"
PLUGINS_MENU = "Plugins"


def _providers(
    window: Any,
) -> tuple[
    Callable[[], list[tuple[str, np.ndarray]]],
    Callable[[], tuple[float, float]],
    Callable[[], tuple[str, float]],
]:
    """Return the frame, stage and configured-size readers of *window* (read-only)."""

    def frames() -> list[tuple[str, np.ndarray]]:
        manager = getattr(window, "viewers_manager", None)
        if manager is None:
            return []
        return [(f.camera_label, f.frame) for f in manager.latest_frames()]

    def stage() -> tuple[float, float]:
        mmc = window.mmcore
        label = mmc.getXYStageDevice()
        if not label:
            raise RuntimeError("no XY stage is loaded")
        x, y = mmc.getXYPosition()
        return float(x), float(y)

    def configured() -> tuple[str, float]:
        from pymmcore_gui.epi._mode import current_mode
        from pymmcore_gui.epi._pixel_size import mode_pixel_size_um

        try:
            core_value = float(window.mmcore.getPixelSizeUm())
        except Exception:
            core_value = 0.0
        return current_mode().name, float(mode_pixel_size_um(core_value))

    return frames, stage, configured


def _create_widget(parent: QWidgetType) -> QWidget:
    from pymmcore_gui.pixel_ruler.panel import PixelRulerPanel

    # QWidgetType is the PyQt6 widget of the action table; the panel is typed
    # against the wrapper in pymmcore_gui._qt (the same class at run time)
    window = cast("QWidget", parent)
    frames, stage, configured = _providers(window)
    controller = getattr(window, "mode_controller", None)
    return PixelRulerPanel(
        frame_provider=frames,
        stage_provider=stage,
        configured_provider=configured,
        mode_changed=getattr(controller, "modeChanged", None),
        parent=window,
    )


def register_action() -> WidgetActionInfo:
    """Register the panel's ``WidgetActionInfo`` (idempotent)."""
    try:
        return WidgetActionInfo.for_key(ACTION_KEY)
    except KeyError:
        pass
    return WidgetActionInfo(
        key=ACTION_KEY,
        text=ACTION_TEXT,
        icon="mdi:ruler-square",
        tooltip="Measure the camera pixel size with the XY stage as ruler",
        create_widget=_create_widget,
        dock_area=DockWidgetArea.RightDockWidgetArea,
    )


def install(win: Any) -> None:
    """Add the pixel-ruler panel to the Plugins menu of ``win`` (idempotent).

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
    logger.warning("No Plugins menu; the pixel ruler was not added to a menu")
    try:
        win.nm.show_warning_message(
            f"No {PLUGINS_MENU} menu: {ACTION_TEXT} was not added to a menu."
        )
    except Exception:
        logger.debug("Could not show the missing-menu warning", exc_info=True)
