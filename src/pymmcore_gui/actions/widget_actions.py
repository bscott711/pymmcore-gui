"""Defines actions that toggle/create singleton widgets."""

from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING, Annotated, TypeVar, cast

from pymmcore_plus import CMMCorePlus
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QAction
from PyQt6.QtWidgets import QDialog, QVBoxLayout, QWidget
from PyQt6Ads import CDockWidget, DockWidgetArea, SideBarLocation

from ._action_info import ActionKey, WidgetActionInfo, _ensure_isinstance

if TYPE_CHECKING:
    import pymmcore_widgets as pmmw
    from PyQt6.QtCore import QObject

    from pymmcore_gui._main_window import MicroManagerGUI
    from pymmcore_gui.widgets._exception_log import ExceptionLog
    from pymmcore_gui.widgets._mm_console import MMConsole
    from pymmcore_gui.widgets._stage_control import StagesControlWidget

QWidgetType = Annotated[QWidget, _ensure_isinstance(QWidget)]

CT = TypeVar("CT", bound=Callable[[QWidget], QWidget])


class WidgetAction(ActionKey):
    """Widget Actions toggle/create singleton widgets."""

    ABOUT = "pymmcore_gui.about_widget"
    PROP_BROWSER = "pymmcore_gui.property_browser"
    PIXEL_CONFIG = "pymmcore_gui.pixel_config_widget"
    INSTALL_DEVICES = "pymmcore_gui.install_devices_widget"
    MDA_WIDGET = "pymmcore_gui.mda_widget"
    CONFIG_GROUPS = "pymmcore_gui.config_groups_widget"
    CAMERA_ROI = "pymmcore_gui.camera_roi_widget"
    CONSOLE = "pymmcore_gui.console"
    EXCEPTION_LOG = "pymmcore_gui.exception_log"
    STAGE_CONTROL = "pymmcore_gui.stage_control_widget"
    CONFIG_WIZARD = "pymmcore_gui.hardware_config_wizard"
    CRISP = "pymmcore_gui.crisp_widget"
    SPECTRAL_CHANNELS = "pymmcore_gui.spectral_channel_config"
    SPIM_TIMING = "pymmcore_gui.spim_timing_widget"
    CAMERA_ALIGNMENT = "pymmcore_gui.camera_alignment_widget"
    ARGUS_QC = "pymmcore_gui.argus_qc_widget"
    LED_CONTROL = "pymmcore_gui.led_control_widget"
    LASER_CONTROL = "pymmcore_gui.laser_control_widget"


# ######################## Functions that create widgets #########################


def _get_mm_main_window(obj: QObject) -> MicroManagerGUI | None:
    if obj.objectName() == "MicroManagerGUI":
        return cast("MicroManagerGUI", obj)
    parent = obj.parent()
    while parent is not None:
        if parent.objectName() == "MicroManagerGUI":
            return cast("MicroManagerGUI", parent)
        parent = parent.parent()
    return None


def _get_core(obj: QObject) -> CMMCorePlus:
    if win := _get_mm_main_window(obj):
        return win.mmcore
    return CMMCorePlus.instance()


def create_property_browser(parent: QWidget) -> pmmw.PropertyBrowser:
    """Create a Property Browser widget."""
    from pymmcore_widgets import PropertyBrowser

    return PropertyBrowser(parent=parent, mmcore=_get_core(parent))


def create_mm_console(parent: QWidget) -> MMConsole:
    """Create a console widget."""
    from pymmcore_gui.widgets._mm_console import MMConsole

    return MMConsole(parent=parent)


def create_install_widgets(parent: QWidget) -> pmmw.InstallWidget:
    """Create the Install Devices widget."""
    from pymmcore_widgets import InstallWidget

    class InstallDialog(QDialog, InstallWidget): ...

    wdg = InstallDialog(parent=parent)
    wdg.setWindowFlags(Qt.WindowType.WindowStaysOnTopHint | Qt.WindowType.Window)
    wdg.resize(800, 400)
    return wdg


def create_mda_widget(parent: QWidget) -> pmmw.MDAWidget:
    """Create the MDA widget (multi-camera aware saving)."""
    from pymmcore_gui.widgets._mda_widget import GuiMDAWidget

    return GuiMDAWidget(parent=parent, mmcore=_get_core(parent))


class _ModeFollowingRoi(QWidget):
    """Hosts the Camera ROI widget of the active service; rebuilt on a mode change.

    The widget action is a cached singleton, but the service it must drive changes
    between OPM (the PVCAM workers) and EPI (the Orca worker).
    """

    def __init__(self, parent: QWidget, controller: QObject) -> None:
        super().__init__(parent)
        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        self._child: QWidget | None = None
        self._rebuild()
        controller.modeChanged.connect(self._rebuild)

    def _rebuild(self, _mode: object = None) -> None:
        old, self._child = self._child, _build_camera_roi(self)
        self._layout.addWidget(self._child)
        if old is not None:
            self._layout.removeWidget(old)
            old.setParent(None)
            old.deleteLater()


def create_camera_roi(parent: QWidget) -> QWidget:
    """Create the Camera ROI widget.

    In the app (a mode controller exists) it follows the active service across
    OPM/EPI mode changes; otherwise it is :func:`_build_camera_roi` directly.
    """
    from pymmcore_gui.epi._mode import active_controller

    ctrl = active_controller()
    if hasattr(ctrl, "modeChanged"):
        return _ModeFollowingRoi(parent, cast("QObject", ctrl))
    return _build_camera_roi(parent)


def _build_camera_roi(parent: QWidget) -> QWidget:
    """Build the Camera ROI widget for the active camera service.

    Camera-1/Camera-2 are never loaded on the main-process core once a
    persistent :class:`~pymmcore_gui.asi_z_stack.camera_worker_service.
    CameraWorkerService` is active, so the stock ``pymmcore_widgets.
    CameraRoiWidget`` (which calls ``mmcore.setROI``/``getROI`` directly)
    would go permanently inert for them. Swap in a small worker-aware
    replacement in that case; fall back to the stock widget otherwise
    (demo/single-camera/non-ASI configs -- unaffected, unchanged). In EPI mode
    the active service is the Orca's.
    """
    from pymmcore_gui.epi._camera_service import active_camera_service

    if (svc := active_camera_service()) is not None:
        from pymmcore_gui.widgets._worker_camera_roi_widget import (
            WorkerCameraRoiWidget,
        )

        return WorkerCameraRoiWidget(parent=parent, service=svc)

    from pymmcore_widgets import CameraRoiWidget

    return CameraRoiWidget(parent=parent, mmcore=_get_core(parent))


def create_config_groups(parent: QWidget) -> pmmw.GroupPresetTableWidget:
    """Create the Config Groups widget.

    Worker-aware when a persistent camera worker service is active, so config
    groups touching Camera-1/Camera-2 stay usable (see
    ``WorkerGroupPresetTableWidget``), mirroring :func:`create_camera_roi`.
    """
    from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerService

    if (svc := CameraWorkerService.get_active()) is not None:
        from pymmcore_gui.widgets._worker_group_preset_table import (
            WorkerGroupPresetTableWidget,
        )

        return WorkerGroupPresetTableWidget(
            svc, parent=parent, mmcore=_get_core(parent)
        )

    from pymmcore_widgets import GroupPresetTableWidget

    return GroupPresetTableWidget(parent=parent, mmcore=_get_core(parent))


def create_pixel_config(parent: QWidget) -> pmmw.PixelConfigurationWidget:
    """Create the Pixel Configuration widget."""
    from pymmcore_widgets import PixelConfigurationWidget

    return PixelConfigurationWidget(parent=parent, mmcore=_get_core(parent))


def create_exception_log(parent: QWidget) -> ExceptionLog:
    """Create the Exception Log widget."""
    from pymmcore_gui.widgets._exception_log import ExceptionLog

    wdg = ExceptionLog(parent=parent)
    wdg.setWindowFlags(Qt.WindowType.WindowStaysOnTopHint | Qt.WindowType.Window)
    wdg.resize(800, 400)
    return wdg


def create_stage_widget(parent: QWidget) -> StagesControlWidget:
    """Create the Stage Control widget."""
    from pymmcore_gui.widgets._stage_control import StagesControlWidget

    return StagesControlWidget(parent=parent, mmcore=_get_core(parent))


def create_config_wizard(parent: QWidget) -> pmmw.ConfigWizard:
    """Create the Hardware Configuration Wizard."""
    from pymmcore_widgets import ConfigWizard

    mmcore = _get_core(parent)
    config_file = mmcore.systemConfigurationFile() or ""
    return ConfigWizard(config_file=config_file, core=mmcore, parent=parent)


def create_crisp_widget(parent: QWidget) -> QWidget:
    """Create the CRISPy ASI CRISP autofocus widget."""
    from pymmcore_gui.widgets._crisp_widget import CrispWidget

    return CrispWidget(parent=parent, mmcore=_get_core(parent))


def create_spectral_channel_config(parent: QWidget) -> QWidget:
    """Create the image-splitter spectral-channel crop configuration widget."""
    from pymmcore_gui.widgets._spectral_channel_config import (
        SpectralChannelConfigWidget,
    )

    return SpectralChannelConfigWidget(parent=parent, mmcore=_get_core(parent))


def create_spim_timing_widget(parent: QWidget) -> QWidget:
    """Create the ASI galvo SPIM advanced slice-timing widget."""
    from pymmcore_gui.widgets._spim_timing_widget import SpimTimingWidget

    # PySide6-typed widget (pymmcore_gui._qt) vs this module's PyQt6 QWidget;
    # the bindings are duck-type compatible at runtime.
    return SpimTimingWidget(parent=parent, mmcore=_get_core(parent))  # type: ignore[return-value]


def create_camera_alignment_widget(parent: QWidget) -> QWidget:
    """Create the dual-camera overlay/alignment widget."""
    from pymmcore_gui.widgets.camera_alignment import CameraAlignmentWidget

    return CameraAlignmentWidget(parent=parent, mmcore=_get_core(parent))


def create_argus_qc_widget(parent: QWidget) -> QWidget:
    """Create the Argus live-QC panel, fed by the main window's stream relay."""
    from pymmcore_gui.widgets._argus_qc import ArgusQCWidget

    widget = ArgusQCWidget(parent=parent)
    if win := _get_mm_main_window(parent):
        for rec in win.argus_qc_history:
            widget.update_qc(rec)
        win.argus_qc_received.connect(widget.update_qc)
    return widget


def create_led_control_widget(parent: QWidget) -> QWidget:
    """Create the ASI TGLED epifluorescence LED on/off panel."""
    from pymmcore_gui.widgets._led_control import LedControlWidget

    # PySide6-typed widget (pymmcore_gui._qt) vs this module's PyQt6 QWidget;
    # the bindings are duck-type compatible at runtime.
    return LedControlWidget(parent=parent, mmcore=_get_core(parent))  # type: ignore[return-value]


def create_laser_control_widget(parent: QWidget) -> QWidget:
    """Create the Oxxius laser power panel."""
    from pymmcore_gui.widgets._laser_control import LaserControlWidget

    return LaserControlWidget(parent=parent, mmcore=_get_core(parent))  # type: ignore[return-value]


# ######################## WidgetAction Enum #########################


# ######################## WidgetActionInfos #########################


def create_about_widget(parent: QWidget) -> QWidget:
    """Create an "about this program" widget."""
    from pymmcore_gui.widgets._about_widget import AboutWidget

    return AboutWidget(parent=parent)


show_about = WidgetActionInfo(
    key=WidgetAction.ABOUT,
    text="About Pymmcore Gui...",
    create_widget=create_about_widget,
    dock_area=None,
    checkable=False,
    menu_role=QAction.MenuRole.AboutRole,
    scroll_mode=CDockWidget.eInsertMode.ForceNoScrollArea,
)

show_console = WidgetActionInfo(
    key=WidgetAction.CONSOLE,
    text="Console",
    shortcut="Ctrl+Shift+C",
    icon="iconoir:terminal",
    create_widget=create_mm_console,
    dock_area=DockWidgetArea.BottomDockWidgetArea,
)

show_property_browser = WidgetActionInfo(
    key=WidgetAction.PROP_BROWSER,
    text="Device Property Browser...",
    shortcut="Ctrl+Shift+P",
    icon="mdi-light:format-list-bulleted",
    create_widget=create_property_browser,
    dock_area=SideBarLocation.SideBarLeft,
)

show_install_devices = WidgetActionInfo(
    key=WidgetAction.INSTALL_DEVICES,
    text="Install Devices...",
    shortcut="Ctrl+Shift+I",
    icon="mdi-light:download",
    create_widget=create_install_widgets,
    dock_area=None,
    checkable=False,
    scroll_mode=CDockWidget.eInsertMode.ForceNoScrollArea,
)

show_mda_widget = WidgetActionInfo(
    key=WidgetAction.MDA_WIDGET,
    text="MDA",
    shortcut="Ctrl+Shift+M",
    icon="qlementine-icons:cube-16",
    create_widget=create_mda_widget,
)

show_camera_roi = WidgetActionInfo(
    key=WidgetAction.CAMERA_ROI,
    text="Camera ROI",
    shortcut="Ctrl+Shift+R",
    icon="material-symbols-light:screenshot-region-rounded",
    create_widget=create_camera_roi,
    dock_area=DockWidgetArea.LeftDockWidgetArea,
)

show_config_groups = WidgetActionInfo(
    key=WidgetAction.CONFIG_GROUPS,
    text="Config Groups",
    shortcut="Ctrl+Shift+G",
    icon="mdi-light:format-list-bulleted",
    create_widget=create_config_groups,
    dock_area=DockWidgetArea.LeftDockWidgetArea,
    scroll_mode=CDockWidget.eInsertMode.ForceNoScrollArea,
)

show_pixel_config = WidgetActionInfo(
    key=WidgetAction.PIXEL_CONFIG,
    text="Pixel Size Configuration",
    shortcut="Ctrl+Shift+X",
    icon="mdi-light:grid",
    create_widget=create_pixel_config,
)

show_exception_log = WidgetActionInfo(
    key=WidgetAction.EXCEPTION_LOG,
    text="Exception Log",
    shortcut="Ctrl+Shift+E",
    icon="mdi-light:alert",
    create_widget=create_exception_log,
    dock_area=None,
)

show_stage_control = WidgetActionInfo(
    key=WidgetAction.STAGE_CONTROL,
    text="Stage Control",
    shortcut="Ctrl+Shift+S",
    icon="fa:arrows",
    create_widget=create_stage_widget,
    dock_area=DockWidgetArea.LeftDockWidgetArea,
)

show_config_wizard = WidgetActionInfo(
    key=WidgetAction.CONFIG_WIZARD,
    text="Hardware Config Wizard...",
    icon="mdi:cog",
    create_widget=create_config_wizard,
    dock_area=None,
    checkable=False,
)

show_crisp = WidgetActionInfo(
    key=WidgetAction.CRISP,
    text="CRISPy Autofocus",
    icon="mdi:focus-auto",
    create_widget=create_crisp_widget,
    dock_area=DockWidgetArea.RightDockWidgetArea,
)

show_spectral_channels = WidgetActionInfo(
    key=WidgetAction.SPECTRAL_CHANNELS,
    text="Spectral Channels",
    icon="mdi:grid-large",
    create_widget=create_spectral_channel_config,
    dock_area=DockWidgetArea.LeftDockWidgetArea,
)

show_spim_timing = WidgetActionInfo(
    key=WidgetAction.SPIM_TIMING,
    text="SPIM Timing",
    icon="mdi:timer-cog-outline",
    create_widget=create_spim_timing_widget,
    dock_area=DockWidgetArea.LeftDockWidgetArea,
)

show_argus_qc = WidgetActionInfo(
    key=WidgetAction.ARGUS_QC,
    text="Argus QC",
    icon="mdi:clipboard-check-outline",
    create_widget=create_argus_qc_widget,
    dock_area=DockWidgetArea.RightDockWidgetArea,
)

show_led_control = WidgetActionInfo(
    key=WidgetAction.LED_CONTROL,
    text="Epi LEDs (TGLED)",
    icon="mdi:led-on",
    create_widget=create_led_control_widget,
    dock_area=DockWidgetArea.RightDockWidgetArea,
)

show_laser_control = WidgetActionInfo(
    key=WidgetAction.LASER_CONTROL,
    text="Lasers (Oxxius)",
    icon="mdi:laser-pointer",
    create_widget=create_laser_control_widget,
    dock_area=DockWidgetArea.RightDockWidgetArea,
)

show_camera_alignment = WidgetActionInfo(
    key=WidgetAction.CAMERA_ALIGNMENT,
    text="Camera Alignment",
    icon="mdi:crosshairs",
    create_widget=create_camera_alignment_widget,
    dock_area=DockWidgetArea.RightDockWidgetArea,
)
