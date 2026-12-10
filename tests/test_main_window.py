from __future__ import annotations

import gc
import sys
import urllib.error
from typing import TYPE_CHECKING, cast
from unittest.mock import patch

import pytest
import useq

from pymmcore_gui import MicroManagerGUI
from pymmcore_gui._app import MMQApplication
from pymmcore_gui._notification_manager import NotificationManager
from pymmcore_gui._qt.QtCore import QCoreApplication, QEvent
from pymmcore_gui._qt.QtWidgets import QApplication, QDialog, QMessageBox
from pymmcore_gui.actions import CoreAction, WidgetAction
from pymmcore_gui.widgets._toolbars import ShuttersToolbar

if TYPE_CHECKING:
    from collections.abc import Iterator

    from pytestqt.qtbot import QtBot

    from pymmcore_gui._qt.QtAds import CDockAreaWidget
    from pymmcore_gui._settings import Settings

pytestmark = pytest.mark.requires_mm


@pytest.fixture(autouse=True)
def _settle_windows_before_core_teardown(qtbot: QtBot) -> Iterator[None]:
    """Deliver queued core signals, then delete leaked windows, before the core goes.

    Several tests here build a second ``MicroManagerGUI`` that nothing closes. It is
    a reference cycle, so it is deleted whenever the garbage collector gets to it. If
    that falls between a queued ``systemConfigurationLoaded`` and its delivery, the
    pymmcore widgets' ``DevicePropertyTable._rebuild_table`` runs on a deleted table
    and pytest-qt reports "Exceptions caught in Qt event loop" as a teardown error
    (Windows in 3 of 3 full runs, ubuntu once, 2026-12-10, different parametrizations).
    Delivering first and collecting after makes the order the same every time.
    """
    yield
    app = QApplication.instance()
    assert app is not None
    for _ in range(3):
        app.processEvents()
    gc.collect()
    app.processEvents()
    QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)


@pytest.fixture
def gui(qtbot: QtBot, qapp: QApplication) -> Iterator[MicroManagerGUI]:
    gui = MicroManagerGUI()
    qtbot.addWidget(gui)
    yield gui


@pytest.mark.parametrize(
    "w_action",
    [
        pytest.param(a, marks=pytest.mark.requires_gpu)
        if a is WidgetAction.CAMERA_ALIGNMENT
        else a
        for a in WidgetAction
    ],
)
def test_main_window_widget_actions(
    gui: MicroManagerGUI, w_action: WidgetAction
) -> None:
    gui = MicroManagerGUI()
    action = gui.get_action(w_action)
    with patch.object(QDialog, "exec", lambda x: x.show()):
        try:
            wdg = gui.get_widget(w_action)
        except urllib.error.URLError as exc:
            # the install dialog lists the Micro-Manager versions from the download
            # server (HTTP 404 from the CI runners on 2026-12-09); not our code
            reason = f"needs the Micro-Manager download server: {exc}"
            if isinstance(exc, urllib.error.HTTPError):
                exc.close()  # else its socket is reported as unraisable in a later test
            del exc
            gc.collect()
            pytest.skip(reason)
        assert w_action in gui._qactions
    if isinstance(wdg, QDialog):
        ...
    else:
        assert w_action in gui._action_widgets
        assert action.isChecked()
        gui.get_dock_widget(w_action).toggleView(False)
        assert not action.isChecked()


@pytest.mark.parametrize("c_action", list(CoreAction))
def test_main_window_core_actions(gui: MicroManagerGUI, c_action: CoreAction) -> None:
    gui = MicroManagerGUI()
    with patch.object(QDialog, "exec", lambda x: x.show()):
        _ = gui.get_action(c_action)
    assert c_action in gui._qactions


# this warning only occurs on PySide6 for some reason
@pytest.mark.filterwarnings("ignore:No device with label")
def test_shutter_toolbar(gui: MicroManagerGUI, qtbot: QtBot) -> None:
    sh_toolbar = ShuttersToolbar(gui._mmc, gui)

    # in our test cfg we have 3 shutters
    assert (layout := sh_toolbar.layout()) is not None
    assert layout.count() == 3
    assert len(sh_toolbar.actions()) == 3

    # loading default cfg
    with qtbot.waitSignal(gui._mmc.events.systemConfigurationLoaded):
        gui._mmc.loadSystemConfiguration()
    # in our test cfg we have 2 shutters
    assert layout.count() == 2
    assert len(sh_toolbar.actions()) == 2


def test_save_restore_state(gui: MicroManagerGUI, settings: Settings) -> None:
    assert not gui._open_widgets()
    settings.window.open_widgets.clear()

    # save the state
    assert not settings.window.open_widgets
    assert not settings.window.geometry
    gui._save_state()
    assert settings.window.geometry

    # add a widget
    gui.get_widget(WidgetAction.STAGE_CONTROL)
    assert WidgetAction.STAGE_CONTROL in gui._open_widgets()
    # restore the state
    assert not settings.window.open_widgets
    gui.restore_state()
    assert WidgetAction.STAGE_CONTROL not in gui._open_widgets()


def test_ndv_viewers_in_main_window(gui: MicroManagerGUI) -> None:
    central_area = cast("CDockAreaWidget", gui._central_dock_area)
    assert central_area.dockWidgetsCount() == 1
    gui.mmcore.mda.run(
        useq.MDASequence(
            time_plan=useq.TIntervalLoops(interval=1, loops=2),  # pyright: ignore
            channels=["DAPI", "FITC"],  #  pyright: ignore
        ),
    )
    assert central_area.dockWidgetsCount() == 2


@pytest.mark.requires_gpu
def test_startup_camera_previews_split_layout(
    gui: MicroManagerGUI, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Startup should auto-create + split-layout a preview for every camera."""
    vm = gui._viewers_manager
    central_area = cast("CDockAreaWidget", gui._central_dock_area)
    before = central_area.dockWidgetsCount()  # the blank placeholder widget
    monkeypatch.setattr(gui.mmcore, "getCameraDevice", lambda: "MultiCam")
    monkeypatch.setattr(
        vm, "_get_physical_camera_labels", lambda: ["Camera-1", "Camera-2"]
    )

    gui._ensure_camera_previews()

    assert set(vm._camera_previews) == {"Camera-1", "Camera-2"}
    assert set(gui._camera_preview_areas) == {"Camera-1", "Camera-2"}
    area1 = gui._camera_preview_areas["Camera-1"]
    area2 = gui._camera_preview_areas["Camera-2"]
    # the first camera preview tabs into the existing central area; the
    # second gets its own new area, split beside the first (not tabbed)
    assert area1 is central_area
    assert area2 is not area1
    assert area1.dockWidgetsCount() == before + 1
    assert area2.dockWidgetsCount() == 1

    # calling it again (e.g. a second startup) doesn't duplicate anything
    gui._ensure_camera_previews()
    assert area1.dockWidgetsCount() == before + 1
    assert area2.dockWidgetsCount() == 1


def test_emptied_central_area_gives_its_space_to_remaining_previews(
    gui: MicroManagerGUI, qtbot: QtBot
) -> None:
    """Closing the previews in the central area must not leave the blank gradient.

    EPI mode: the Kinetix previews (the first tabbed into the central area) are
    closed and only the Orca, split to their right, is left; it has to fill the
    window instead of sharing it with the empty central area.
    """
    from pymmcore_gui._qt.QtAds import CDockWidget
    from pymmcore_gui._qt.QtWidgets import QWidget

    gui.resize(1400, 900)
    gui.show()
    qtbot.waitExposed(gui)
    docks: dict[str, CDockWidget] = {}
    for label in ("Camera-1", "Camera-2", "Orca"):
        docks[label] = dw = CDockWidget(f"Preview: {label}", gui)
        dw.setWidget(QWidget())
        gui._viewers_manager.previewViewerCreated.emit(dw, label)
    central_area = cast("CDockAreaWidget", gui._central_dock_area)
    assert gui._camera_preview_areas["Camera-1"] is central_area
    # a viewer is open, so the placeholder is hidden behind it
    qtbot.waitUntil(gui._central.isClosed)
    # the first preview, now alone in the central area, keeps its tab, so it
    # can still be closed (the area hides its title bar for a single dock)
    assert central_area.titleBar().isVisible()

    docks["Camera-1"].toggleView(False)
    docks["Camera-2"].toggleView(False)
    qtbot.waitUntil(lambda: not central_area.isVisible())
    # the splitter hands the space over on its next layout pass
    qtbot.waitUntil(lambda: docks["Orca"].width() > 0.9 * gui.dock_manager.width())

    # reopening the first preview brings its area back, still without the gradient
    docks["Camera-1"].toggleView(True)
    qtbot.waitUntil(central_area.isVisible)
    assert gui._central.isClosed()
    assert central_area.titleBar().isVisible()

    # with no viewer left, the placeholder is shown again, without a title bar
    docks["Camera-1"].toggleView(False)
    docks["Orca"].toggleView(False)
    qtbot.waitUntil(lambda: not gui._central.isClosed())
    assert central_area.isVisible()
    assert not central_area.titleBar().isVisible()


def test_ensure_camera_previews_noop_without_camera(
    gui: MicroManagerGUI, monkeypatch: pytest.MonkeyPatch
) -> None:
    """No camera configured yet (e.g. no config loaded) -> no-op, no crash."""
    monkeypatch.setattr(gui.mmcore, "getCameraDevice", lambda: "")
    gui._ensure_camera_previews()
    assert not gui._viewers_manager._camera_previews
    assert not gui._camera_preview_areas


@pytest.mark.requires_gpu
def test_mda_viewer_routed_to_own_camera_preview_area(
    gui: MicroManagerGUI, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Each camera's MDA viewer tab should join that camera's own preview area."""
    import ndv

    vm = gui._viewers_manager
    monkeypatch.setattr(gui.mmcore, "getCameraDevice", lambda: "MultiCam")
    monkeypatch.setattr(
        vm, "_get_physical_camera_labels", lambda: ["Camera-1", "Camera-2"]
    )
    gui._ensure_camera_previews()
    area1 = gui._camera_preview_areas["Camera-1"]
    area2 = gui._camera_preview_areas["Camera-2"]
    before1, before2 = area1.dockWidgetsCount(), area2.dockWidgetsCount()

    seq = useq.MDASequence(channels=["DAPI"])  # pyright: ignore
    vm.mdaViewerCreated.emit(ndv.ArrayViewer(), seq, "Camera-1")
    vm.mdaViewerCreated.emit(ndv.ArrayViewer(), seq, "Camera-2")

    assert area1.dockWidgetsCount() == before1 + 1
    assert area2.dockWidgetsCount() == before2 + 1

    # single-camera case (empty camera_label) still falls back to central,
    # which is the same area object as area1 here (Camera-1 was first)
    before = area1.dockWidgetsCount()
    vm.mdaViewerCreated.emit(ndv.ArrayViewer(), seq, "")
    assert area1.dockWidgetsCount() == before + 1


def test_main_window_notifications(gui: MicroManagerGUI) -> None:
    """Test that notifications are created and removed correctly."""
    assert isinstance(gui.nm, NotificationManager)

    with patch.object(gui.nm, "show_error_message") as mock_show_error:
        err = ValueError("Boom!")
        app = QApplication.instance()
        assert isinstance(app, MMQApplication)
        app.exceptionRaised.emit(err)
        mock_show_error.assert_called_once()
        assert mock_show_error.call_args[0][0] == "Boom!"


@pytest.mark.requires_gpu
def test_snap(gui: MicroManagerGUI, qtbot: QtBot) -> None:
    """Test that snapping creates and updates a single image preview."""
    vm = gui._viewers_manager
    assert not vm._camera_previews
    core = gui._mmc
    # generous timeout: the first preview build does a one-time GPU init.
    with qtbot.waitSignal(vm.previewViewerCreated, timeout=15000):
        core.snapImage()
    # One preview dock for the single camera.
    assert len(vm._camera_previews) == 1
    cam_label = core.getCameraDevice()
    assert cam_label in vm._camera_previews
    preview_dw = vm._camera_previews[cam_label]
    assert preview_dw.widget().data is not None
    assert len(vm._preview_dock_widgets) == 1

    # A pixel-type / shape change is handled in place by the fast preview (the GPU
    # texture is recreated on the fly) — the *same* dock is reused, no churn.
    core.setProperty(core.getCameraDevice(), "PixelType", "32bitRGB")
    with qtbot.waitSignal(core.events.imageSnapped):
        core.snapImage()
    qtbot.wait(20)
    assert len(vm._camera_previews) == 1
    assert vm._camera_previews[cam_label] is preview_dw
    assert len(vm._preview_dock_widgets) == 1

    # an exposure change likewise does not spawn a new preview
    core.setProperty(core.getCameraDevice(), "Exposure", "42")
    with qtbot.waitSignal(core.events.imageSnapped):
        core.snapImage()
    assert len(vm._camera_previews) == 1
    assert len(vm._preview_dock_widgets) == 1


def test_snap_fires_selected_lasers(gui: MicroManagerGUI) -> None:
    """Snap turns the selected laser(s) on before the exposure and off after."""
    core = gui._mmc
    calls: list[str] = []
    with (
        patch(
            "pymmcore_gui.asi_z_stack.asi_controller.open_selected_lasers",
            lambda: calls.append("open"),
        ),
        patch(
            "pymmcore_gui.asi_z_stack.asi_controller.close_selected_lasers",
            lambda: calls.append("close"),
        ),
        patch.object(core, "snapImage", lambda: calls.append("snap")),
    ):
        gui.get_action(CoreAction.SNAP).trigger()

    assert calls == ["open", "snap", "close"]


def test_toggle_live_fires_and_clears_lasers(gui: MicroManagerGUI) -> None:
    """Live turns the selected laser(s) on at start and clears all on stop."""
    core = gui._mmc
    calls: list[str] = []
    running = [False]

    def _start(interval: int = 0) -> None:
        calls.append("start")
        running[0] = True

    def _stop() -> None:
        calls.append("stop")
        running[0] = False

    with (
        patch(
            "pymmcore_gui.asi_z_stack.asi_controller.open_selected_lasers",
            lambda: calls.append("open"),
        ),
        patch(
            "pymmcore_gui.asi_z_stack.asi_controller.close_all_lasers",
            lambda: calls.append("close_all"),
        ),
        patch.object(core, "startContinuousSequenceAcquisition", _start),
        patch.object(core, "stopSequenceAcquisition", _stop),
        patch.object(core, "isSequenceRunning", lambda: running[0]),
    ):
        live_action = gui.get_action(CoreAction.TOGGLE_LIVE)
        live_action.trigger()  # start live
        live_action.trigger()  # stop live

    assert calls == ["open", "start", "stop", "close_all"]


def test_laser_gating_noop_without_plogic(gui: MicroManagerGUI) -> None:
    """Laser gating is a safe no-op when the PLogic hardware is not loaded."""
    from pymmcore_gui.asi_z_stack import asi_controller

    assert "PLogic:E:36" not in gui._mmc.getLoadedDevices()
    assert "Scanner:AB:33" not in gui._mmc.getLoadedDevices()
    # Should not raise or send any serial commands on a non-ASI config.
    asi_controller.open_selected_lasers()
    asi_controller.close_selected_lasers()
    asi_controller.close_all_lasers()
    asi_controller.ensure_global_shutter_open()
    asi_controller.ensure_beam_enabled()


def test_mda_engine_defaults_without_asi_hardware(gui: MicroManagerGUI) -> None:
    """Without ASI hardware the MDA keeps the stock engine (no PLogic z-stack)."""
    from pymmcore_gui.asi_z_stack.asi_controller import asi_zstack_hardware_available
    from pymmcore_gui.asi_z_stack.engine import ASISPIMEngine

    assert "PLogic:E:36" not in gui._mmc.getLoadedDevices()
    assert asi_zstack_hardware_available() is False
    gui._register_mda_engine()
    assert not isinstance(gui._mmc.mda.engine, ASISPIMEngine)


def test_mda_engine_registered_when_asi_hardware_present(
    gui: MicroManagerGUI,
) -> None:
    """The PLogic-triggered engine is installed only while ASI hardware is loaded."""
    from pymmcore_plus.mda import MDAEngine

    from pymmcore_gui.asi_z_stack.engine import ASISPIMEngine

    try:
        with patch(
            "pymmcore_gui.asi_z_stack.asi_controller.asi_zstack_hardware_available",
            lambda: True,
        ):
            gui._register_mda_engine()
        assert isinstance(gui._mmc.mda.engine, ASISPIMEngine)

        # switching back to a non-ASI config restores the stock engine
        gui._register_mda_engine()
        assert isinstance(gui._mmc.mda.engine, MDAEngine)
        assert not isinstance(gui._mmc.mda.engine, ASISPIMEngine)
    finally:
        # don't leak an ASI engine onto the shared global core
        gui._mmc.mda.set_engine(MDAEngine(gui._mmc))


@pytest.mark.skipif(
    bool(sys.platform == "darwin"),
    reason="need to debug hanging test on macOS CI",
)
@pytest.mark.requires_gpu
def test_stream(gui: MicroManagerGUI, qtbot: QtBot) -> None:
    """Test that streaming creates an image preview that receives frames."""
    from pymmcore_gui.widgets.image_preview._pygfx_preview import PygfxPreview

    vm = gui._viewers_manager
    assert not vm._camera_previews
    core = gui._mmc
    with qtbot.waitSignal(vm.previewViewerCreated, timeout=15000):
        core.startContinuousSequenceAcquisition()

    assert vm._camera_previews
    cam_label = core.getCameraDevice()
    preview = vm._camera_previews[cam_label].widget()
    assert isinstance(preview, PygfxPreview)

    # let a few frames stream and confirm the preview received data
    qtbot.wait(150)
    assert preview.data is not None

    # changing the exposure should not break streaming
    core.setExposure(11)
    qtbot.wait(50)
    core.stopSequenceAcquisition()


def test_mda(gui: MicroManagerGUI, qtbot: QtBot) -> None:
    vm = gui._viewers_manager
    assert vm._active_mda_viewer is None
    core = gui._mmc
    with qtbot.waitSignal(vm.mdaViewerCreated):
        core.mda.run(
            useq.MDASequence(
                time_plan=useq.TIntervalLoops(interval=1, loops=2),  # pyright: ignore
                channels=["DAPI", "FITC"],  #  pyright: ignore
            ),
        )
    assert vm._active_mda_viewer is not None


@pytest.mark.requires_gpu
def test_close_stops_live_and_unloads_devices(gui: MicroManagerGUI) -> None:
    """Closing the window while live must stop the camera and unload devices."""
    core = gui._mmc
    core.startContinuousSequenceAcquisition(0)
    assert core.isSequenceRunning()

    assert gui.close()

    assert not core.isSequenceRunning()
    assert core.getLoadedDevices() == ("Core",)


def test_close_with_running_mda_confirmed_cancels(
    gui: MicroManagerGUI, qtbot: QtBot
) -> None:
    """Confirming the close-while-running-MDA prompt cancels the MDA and unloads."""
    core = gui._mmc
    thread = core.run_mda(
        useq.MDASequence(
            time_plan=useq.TIntervalLoops(interval=1, loops=1000),  # pyright: ignore
        ),
    )
    qtbot.waitUntil(lambda: core.mda.is_running(), timeout=2000)

    with patch.object(QMessageBox, "exec", lambda self: QMessageBox.StandardButton.Yes):
        assert gui.close()

    thread.join(2)
    assert not thread.is_alive()
    assert not core.mda.is_running()
    assert core.getLoadedDevices() == ("Core",)


def test_close_with_running_mda_declined_keeps_open(
    gui: MicroManagerGUI, qtbot: QtBot
) -> None:
    """Declining the close-while-running-MDA prompt keeps the MDA alive."""
    core = gui._mmc
    thread = core.run_mda(
        useq.MDASequence(
            time_plan=useq.TIntervalLoops(interval=1, loops=1000),  # pyright: ignore
        ),
    )
    qtbot.waitUntil(lambda: core.mda.is_running(), timeout=2000)

    with patch.object(QMessageBox, "exec", lambda self: QMessageBox.StandardButton.No):
        assert not gui.close()

    # closeEvent was ignored: devices are still loaded and the MDA is untouched
    assert core.mda.is_running()
    assert core.getLoadedDevices() != ("Core",)

    # clean up: cancel the still-running acquisition before the test ends
    core.mda.cancel()
    thread.join(2)


# ----------------------------------------------------------------------------
# Argus streaming: tunnel lifecycle
# ----------------------------------------------------------------------------


def test_argus_tunnel_starts_at_launch_when_enabled(
    qtbot: QtBot,
    qapp: QApplication,
    settings: Settings,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The SSH tunnel must be warm before any acquisition starts, not spun
    up just-in-time on the first MDA run -- a JIT start used to race
    ``_RunWorker``'s own ``connect()`` + ``SESSION_START`` against the
    tunnel's local port not being forwarded yet, right at the start of
    every single run. See ``_main_window.py``'s Argus streaming setup
    comment for the history."""
    from pymmcore_gui._argus_stream._tunnel import ArgusTunnelManager

    settings.argus_stream.enabled = True
    started: list[bool] = []
    monkeypatch.setattr(ArgusTunnelManager, "start", lambda self: started.append(True))

    gui = MicroManagerGUI()
    qtbot.addWidget(gui)

    assert started == [True]


def test_argus_tunnel_not_started_at_launch_when_disabled(
    qtbot: QtBot,
    qapp: QApplication,
    settings: Settings,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from pymmcore_gui._argus_stream._tunnel import ArgusTunnelManager

    assert settings.argus_stream.enabled is False  # default
    started: list[bool] = []
    monkeypatch.setattr(ArgusTunnelManager, "start", lambda self: started.append(True))

    gui = MicroManagerGUI()
    qtbot.addWidget(gui)

    assert started == []


def test_camera_toolbar_has_snap_live_and_exposure(gui: MicroManagerGUI) -> None:
    from pymmcore_gui.widgets._camera_toolbar import CameraToolBar

    toolbar = gui.findChild(CameraToolBar)
    assert toolbar is not None
    assert toolbar.objectName() == "Camera Actions"  # saved layouts still restore
    assert gui.get_action(CoreAction.SNAP) in toolbar.actions()
    assert gui.get_action(CoreAction.TOGGLE_LIVE) in toolbar.actions()
    assert toolbar.exposure.spin.value() == pytest.approx(gui._mmc.getExposure())


def test_config_load_restores_the_galvo_live_offset(gui: MicroManagerGUI) -> None:
    """Every config load re-applies the saved galvo Live offset to the card."""
    with patch("pymmcore_gui.asi_z_stack.live_offset.restore_live_offset") as restore:
        gui._on_system_config_loaded()
    restore.assert_called_once_with(gui._mmc)
