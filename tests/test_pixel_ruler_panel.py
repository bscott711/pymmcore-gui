"""The pixel-ruler panel (stub providers, no Micro-Manager) and its plugin."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import numpy as np
import pytest
import tomllib

from pymmcore_gui._qt.QtWidgets import QMessageBox
from pymmcore_gui.pixel_ruler import panel as panel_mod
from pymmcore_gui.pixel_ruler.panel import PixelRulerPanel
from pymmcore_gui.pixel_ruler.plugin import (
    ACTION_KEY,
    install,
    register_action,
)

if TYPE_CHECKING:
    from pytestqt.qtbot import QtBot

    from pymmcore_gui._settings import SettingsV1

ENTRY_POINT = "pymmcore_gui.pixel_ruler.plugin:install"
PYPROJECT = Path(__file__).resolve().parents[1] / "pyproject.toml"

SHIFT = 150  # px of the synthetic move
FIELD = np.random.default_rng(3)


def _field() -> np.ndarray:
    """A smooth random 'bead' field wider than a frame (no wrap on a crop)."""
    raw = FIELD.normal(size=(256, 1024))
    k = np.fft.fftfreq(1024)[None, :] ** 2 + np.fft.fftfreq(256)[:, None] ** 2
    smooth = np.fft.ifft2(np.fft.fft2(raw) * np.exp(-k * 300)).real
    return 1000 + 5000 * smooth


BIG = _field()
FRAME_A = BIG[:, SHIFT : SHIFT + 512].copy()  # a feature of B is SHIFT px left in A
FRAME_B = BIG[:, :512].copy()  # so the shift of B relative to A is +SHIFT px


class Stubs:
    """Stub providers that count their calls and can be changed between captures."""

    def __init__(self, mode: str = "OPM", size: float = 0.136) -> None:
        self.frames: list[tuple[str, np.ndarray]] = [("Camera-1", FRAME_A)]
        self.stage = (1000.0, 500.0)
        self.mode = mode
        self.size = size
        self.calls = {"frames": 0, "stage": 0, "configured": 0, "apply": 0}
        self.applied: list[float] = []

    def frame_provider(self) -> list[tuple[str, np.ndarray]]:
        self.calls["frames"] += 1
        return list(self.frames)

    def stage_provider(self) -> tuple[float, float]:
        self.calls["stage"] += 1
        return self.stage

    def configured_provider(self) -> tuple[str, float]:
        self.calls["configured"] += 1
        return self.mode, self.size

    def apply_provider(self, value: float) -> None:
        self.calls["apply"] += 1
        self.applied.append(value)

    def make(self, qtbot: QtBot, **kwargs: Any) -> PixelRulerPanel:
        p = PixelRulerPanel(
            self.frame_provider,
            self.stage_provider,
            self.configured_provider,
            **kwargs,
        )
        qtbot.addWidget(p)
        return p


def _measure(stubs: Stubs, panel: PixelRulerPanel, move_um: float = 100.0) -> None:
    """Capture A, change the stage and frame, Capture B."""
    stubs.frames = [("Camera-1", FRAME_A)]
    stubs.stage = (1000.0, 500.0)
    panel.capture_a_btn.click()
    stubs.frames = [("Camera-1", FRAME_B)]
    stubs.stage = (1000.0 + move_um, 500.0)
    panel.capture_b_btn.click()


def test_no_provider_is_called_while_building(qtbot: QtBot) -> None:
    stubs = Stubs()
    panel = stubs.make(qtbot)
    assert stubs.calls == {"frames": 0, "stage": 0, "configured": 0, "apply": 0}
    assert "click Capture A" in panel.configured_label.text()
    assert not panel.apply_btn.isEnabled()
    assert not panel.camera_row.isVisibleTo(panel)


def test_capture_a_then_b_gives_the_pixel_size(qtbot: QtBot) -> None:
    stubs = Stubs()
    panel = stubs.make(qtbot)
    _measure(stubs, panel)
    expected = 100000 / SHIFT  # 666.67 nm/px
    text = panel.result_label.text()
    assert f"{expected:.2f} nm/px along columns (x)" in text
    assert "axis X" in text
    assert "dx 150" in text
    pct = (expected - 136.0) / 136.0 * 100
    assert f"{pct:+.2f} %" in panel.configured_label.text()
    assert "0.136 um (OPM" in panel.configured_label.text()
    assert panel.warnings_label.text() == ""
    assert panel.keep_btn.isEnabled()


def test_keep_lists_the_measurement_with_mean_and_clear(qtbot: QtBot) -> None:
    stubs = Stubs()
    panel = stubs.make(qtbot)
    _measure(stubs, panel)
    panel.keep_btn.click()
    assert panel.table.rowCount() == 1
    assert panel.table.item(0, 0).text() == "X"
    assert panel.table.item(0, 1).text() == "100.000"
    assert panel.table.item(0, 3).text() == f"{100000 / SHIFT:.2f}"
    assert "%" in panel.table.item(0, 4).text()
    assert "n = 1" in panel.summary_label.text()
    _measure(stubs, panel, move_um=100.0)
    panel.keep_btn.click()
    assert panel.table.rowCount() == 2
    assert "n = 2" in panel.summary_label.text()
    assert "std" in panel.summary_label.text()
    panel.clear_btn.click()
    assert panel.table.rowCount() == 0
    assert not panel.clear_btn.isEnabled()


def test_apply_is_disabled_in_opm_and_writes_nothing(
    qtbot: QtBot, settings: SettingsV1
) -> None:
    stubs = Stubs("OPM", 0.136)
    panel = stubs.make(qtbot, apply_provider=stubs.apply_provider)
    _measure(stubs, panel)
    panel.keep_btn.click()
    assert not panel.apply_btn.isEnabled()
    assert "EPI" in panel.apply_btn.toolTip()
    panel.apply_btn.click()  # disabled: no effect
    assert stubs.applied == []
    assert settings.epi.camera.pixel_size_um == 0.065


def _epi_panel(qtbot: QtBot, stubs: Stubs, **kw: Any) -> PixelRulerPanel:
    panel = stubs.make(qtbot, **kw)
    panel.manual_check.setChecked(True)  # exact clicks: 1545.1 px for 100 um
    stubs.stage = (0.0, 0.0)
    panel.capture_a_btn.click()
    stubs.stage = (100.0, 0.0)
    panel.capture_b_btn.click()
    panel.a_x.setValue(100.0)
    panel.a_y.setValue(300.0)
    panel.b_x.setValue(1645.1)
    panel.b_y.setValue(300.0)
    panel.compute_btn.click()
    panel.keep_btn.click()
    return panel


def test_epi_apply_writes_only_the_one_setting(
    qtbot: QtBot, settings: SettingsV1, monkeypatch: pytest.MonkeyPatch
) -> None:
    asked: list[str] = []

    def yes(parent: Any, title: str, text: str, *a: Any) -> Any:
        asked.append(text)
        return QMessageBox.StandardButton.Yes

    monkeypatch.setattr(QMessageBox, "question", yes)
    stubs = Stubs("EPI", 0.065)
    panel = _epi_panel(qtbot, stubs)  # default apply: the real settings write
    before = settings.model_dump()
    assert panel.apply_btn.isEnabled()
    panel.apply_btn.click()
    assert len(asked) == 1
    assert "0.065 um to 0.06472 um" in asked[0]
    assert "epi.camera.pixel_size_um" in asked[0]
    after = settings.model_dump()
    assert after["epi"]["camera"]["pixel_size_um"] == pytest.approx(0.06472)
    after["epi"]["camera"]["pixel_size_um"] = before["epi"]["camera"]["pixel_size_um"]
    assert after == before  # nothing else changed


def test_epi_apply_no_writes_nothing(
    qtbot: QtBot, settings: SettingsV1, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        QMessageBox, "question", lambda *a, **k: QMessageBox.StandardButton.No
    )
    stubs = Stubs("EPI", 0.065)
    panel = _epi_panel(qtbot, stubs, apply_provider=stubs.apply_provider)
    panel.apply_btn.click()
    assert stubs.applied == []
    assert settings.epi.camera.pixel_size_um == 0.065
    assert "Nothing written" in panel.status_label.text()


def test_apply_through_an_injected_provider_gets_the_rounded_mean(
    qtbot: QtBot, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        QMessageBox, "question", lambda *a, **k: QMessageBox.StandardButton.Yes
    )
    stubs = Stubs("EPI", 0.065)
    panel = _epi_panel(qtbot, stubs, apply_provider=stubs.apply_provider)
    panel.apply_btn.click()
    assert stubs.applied == [0.06472]


def test_write_epi_pixel_size_validates(settings: SettingsV1) -> None:
    for bad in (0.0, -1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="positive"):
            panel_mod.write_epi_pixel_size(bad)
    assert settings.epi.camera.pixel_size_um == 0.065


def test_missing_frame_stage_failure_and_shape_change_are_messages(
    qtbot: QtBot,
) -> None:
    stubs = Stubs()
    panel = stubs.make(qtbot)
    stubs.frames = []
    panel.capture_a_btn.click()
    assert "No frame yet" in panel.status_label.text()
    assert stubs.calls["stage"] == 0

    stubs.frames = [("Camera-1", FRAME_A)]

    def boom() -> tuple[float, float]:
        raise RuntimeError("serial timeout")

    panel._stage = boom
    panel.capture_a_btn.click()
    assert "serial timeout" in panel.status_label.text()
    panel._stage = stubs.stage_provider

    panel.capture_a_btn.click()
    stubs.frames = [("Camera-1", FRAME_B[:, :400])]
    panel.capture_b_btn.click()
    assert "differ in shape" in panel.status_label.text()
    assert panel.result_label.text() == "No measurement yet."


def test_capture_stores_a_copy_and_pairs_the_camera(qtbot: QtBot) -> None:
    stubs = Stubs()
    panel = stubs.make(qtbot)
    stubs.frames = [("Camera-1", FRAME_A.copy()), ("Camera-2", FRAME_B.copy())]
    panel.capture_a_btn.click()
    assert panel.camera_row.isVisibleTo(panel)
    assert panel.camera_combo.count() == 2
    assert panel._a is not None
    assert panel._a.frame is not stubs.frames[0][1]
    stubs.frames[0][1][:] = 0
    assert panel._a.frame is not None
    assert panel._a.frame.max() > 0
    stubs.frames = [("Camera-2", FRAME_B)]  # A's camera has no frame now
    panel.capture_b_btn.click()
    assert "has no frame now" in panel.status_label.text()


def test_mode_change_clears_captures_and_list(qtbot: QtBot) -> None:
    class Sig:
        def __init__(self) -> None:
            self.slots: list[Any] = []

        def connect(self, fn: Any) -> None:
            self.slots.append(fn)

    sig = Sig()
    stubs = Stubs()
    panel = stubs.make(qtbot, mode_changed=sig)
    _measure(stubs, panel)
    panel.keep_btn.click()
    assert panel.table.rowCount() == 1
    stubs.mode, stubs.size = "EPI", 0.065
    for fn in sig.slots:
        fn("EPI")
    assert panel.table.rowCount() == 0
    assert panel._a is None
    assert "0.065 um (EPI" in panel.configured_label.text()
    assert not panel.apply_btn.isEnabled()


# --------------------------------------------------------------------------- #
# the plugin
# --------------------------------------------------------------------------- #


class _FakeMenu:
    def __init__(self) -> None:
        self.added: list[Any] = []

    def actions(self) -> list[Any]:
        return list(self.added)

    def addAction(self, action: Any) -> None:
        self.added.append(action)


def test_install_registers_the_action_once_even_if_called_twice() -> None:
    menu = _FakeMenu()
    win = MagicMock()
    menu_action = MagicMock()
    menu_action.text.return_value = "&Plugins"
    menu_action.menu.return_value = menu
    win.menuBar.return_value.actions.return_value = [menu_action]
    first = register_action()
    install(win)
    install(win)
    assert register_action() is first
    assert win.get_action.call_args.args == (ACTION_KEY,)
    assert len(menu.added) == 1
    # the providers are only built when the panel is opened: nothing was called
    win.mmcore.getXYPosition.assert_not_called()
    win.viewers_manager.latest_frames.assert_not_called()


def test_pyproject_declares_the_entry_point() -> None:
    data = tomllib.loads(PYPROJECT.read_text(encoding="utf-8"))
    group = data["project"]["entry-points"]["pymmcore_gui.plugins"]
    assert group["pixel-ruler"] == ENTRY_POINT
    assert group["galvo-calibration"].endswith("galvo_calibration.plugin:install")
    assert ENTRY_POINT in PYPROJECT.read_text(encoding="utf-8")


def test_real_providers_read_the_window(qtbot: QtBot) -> None:
    from pymmcore_gui.pixel_ruler.plugin import _providers

    win = MagicMock()
    frame = np.zeros((4, 4), dtype=np.uint16)
    win.viewers_manager.latest_frames.return_value = [
        MagicMock(camera_label="Camera-1", frame=frame)
    ]
    win.mmcore.getXYStageDevice.return_value = "XYStage:XY:31"
    win.mmcore.getXYPosition.return_value = (12.5, -3.0)
    win.mmcore.getPixelSizeUm.return_value = 0.136
    frames, stage, configured = _providers(win)
    assert frames() == [("Camera-1", frame)]
    assert stage() == (12.5, -3.0)
    assert configured() == ("OPM", 0.136)
    win.mmcore.getXYStageDevice.return_value = ""
    with pytest.raises(RuntimeError, match="no XY stage"):
        stage()
