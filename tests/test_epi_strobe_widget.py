"""The LED panel's strobe controls: settings, window readout, warnings, locks."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import pytest

from pymmcore_gui import _exceptions
from pymmcore_gui._settings import SettingsV1
from pymmcore_gui.epi import _camera_service, _strobe
from pymmcore_gui.epi._mode import ScopeMode, set_active_controller
from pymmcore_gui.widgets._led_control import LedControlWidget
from test_epi_strobe import FakeOrca, TigerCore, TigerFake, _enable, _session

if TYPE_CHECKING:
    from collections.abc import Iterator

    from pytestqt.qtbot import QtBot


class _EpiCtrl:
    mode = ScopeMode.EPI


@pytest.fixture(autouse=True)
def _reset(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    set_active_controller(_EpiCtrl())
    monkeypatch.setattr(_strobe, "_SERIAL_SETTLE_S", 0.0)
    monkeypatch.setattr(_strobe, "_active", None)
    monkeypatch.setattr(_camera_service, "_epi_service", None)
    monkeypatch.setattr(_camera_service, "_live_led", None)
    monkeypatch.setattr(_camera_service, "_live_strobe", None)
    yield
    set_active_controller(None)


def _core(firmware: float | None = 3.45) -> TigerCore:
    core = TigerCore(TigerFake(firmware))
    core.events = MagicMock()  # type: ignore[attr-defined]
    core.mda = MagicMock()  # type: ignore[attr-defined]
    return core


def _widget(core: TigerCore, qtbot: QtBot) -> LedControlWidget:
    w = LedControlWidget(mmcore=core)  # type: ignore[arg-type]
    qtbot.addWidget(w)
    return w


def test_strobe_off_shows_no_readout_and_reads_no_hardware(qtbot: QtBot) -> None:
    core = _core()
    w = _widget(core, qtbot)
    assert not w.strobe_enable.isChecked()
    assert "Off" in w.strobe_info.text()
    assert core.tiger.commands == []
    # negative control: turning it on does produce a window readout
    w.strobe_enable.setChecked(True)
    assert "All-rows window" in w.strobe_info.text()


def test_the_controls_save_to_settings_rounded_to_ticks(qtbot: QtBot) -> None:
    w = _widget(_core(), qtbot)
    s = SettingsV1.instance().epi.strobe
    w.strobe_enable.setChecked(True)
    w.strobe_width.setValue(2.0)
    w.strobe_auto.setChecked(False)
    w.strobe_delay.setValue(3.5)
    assert (s.enabled, s.width_ms, s.auto_delay, s.delay_ms) == (True, 2.0, False, 3.5)
    assert w.strobe_delay.isEnabled()
    w.strobe_auto.setChecked(True)
    assert not w.strobe_delay.isEnabled()  # auto ignores the typed delay


def test_the_readout_shows_the_window_and_warns_when_the_pulse_falls_outside(
    qtbot: QtBot,
) -> None:
    _enable(width_ms=1.0, auto_delay=False, delay_ms=0.0)
    w = _widget(_core(), qtbot)
    # no camera service: 10 ms default exposure, full-frame estimate ~9.9 ms readout
    text = w.strobe_info.text()
    assert "All-rows window 0.07 ms" in text
    assert "Warning" in text  # a 1 ms pulse does not fit in a 0.07 ms window
    # a long exposure leaves room: no warning (negative control)
    svc = MagicMock()
    svc.last_known_exposure_ms = 20.0
    svc.camera_rows.return_value = 512
    svc.read_orca_properties.return_value = {}
    _camera_service._epi_service = svc  # type: ignore[assignment]
    w.strobe_delay.setValue(5.0)  # triggers a re-read through the service
    assert "Warning" not in w.strobe_info.text()


def test_an_old_firmware_is_explained_in_the_panel(qtbot: QtBot) -> None:
    _enable(width_ms=1.5)
    w = _widget(_core(firmware=3.2), qtbot)
    assert "TTL mode 20" in w.strobe_info.text()
    assert "2 ms" in w.strobe_info.text()  # 1.5 ms is applied as 2 ms
    ok = _widget(_core(firmware=3.45), qtbot)
    assert "TTL mode 20" not in ok.strobe_info.text()


def test_a_firmware_too_old_for_ttl_is_said_not_raised(qtbot: QtBot) -> None:
    _enable()
    w = _widget(_core(firmware=3.0), qtbot)
    assert "too old" in w.strobe_info.text()


def test_hand_switching_an_led_on_is_refused_while_a_strobe_is_programmed(
    qtbot: QtBot,
) -> None:
    core = _core()
    orca = FakeOrca()
    session = _session(core, orca)
    session.start()
    w = _widget(core, qtbot)
    row = w._rows[2]
    row.power.setChecked(True)
    assert "strobe run is active" in w._status.text()
    assert not row.power.isChecked()
    assert ("setShutterOpen", "LED:L:37:2", True) not in core.calls
    session.stop("test")


def test_hand_switching_an_led_on_works_without_a_strobe(qtbot: QtBot) -> None:
    core = _core()
    w = _widget(core, qtbot)
    w._rows[2].power.setChecked(True)
    assert ("setShutterOpen", "LED:L:37:2", True) in core.calls


def test_all_off_undoes_a_strobe_that_failed_to_restore(
    qtbot: QtBot, monkeypatch: pytest.MonkeyPatch
) -> None:
    seen: list[Any] = []
    monkeypatch.setattr(
        _exceptions, "report_background_exception", lambda exc, _w: seen.append(exc)
    )
    core = _core()
    orca = FakeOrca()
    session = _session(core, orca)
    session.start()
    core.tiger.refuse = ["TTL X=0"]
    session.stop("EPI Snap")
    assert core.tiger.ttl == 22 and len(seen) == 1  # stuck, and the user was told
    core.tiger.refuse = []
    w = _widget(core, qtbot)
    w.turn_all_off()
    assert core.tiger.ttl == 0
    assert orca.values()["OUTPUT TRIGGER KIND[0]"] == "EXPOSURE"
    assert _strobe.active_session() is None


def test_all_off_without_a_strobe_sends_nothing_to_the_tiger(qtbot: QtBot) -> None:
    core = _core()
    w = _widget(core, qtbot)
    w.turn_all_off()
    assert core.tiger.commands == []


def test_the_wiring_selector_defaults_to_direct_and_sets_the_steps(
    qtbot: QtBot,
) -> None:
    w = _widget(_core(), qtbot)
    s = SettingsV1.instance().epi.strobe
    assert w.strobe_wiring.currentData() == "direct" and s.wiring == "direct"
    assert w.strobe_width.singleStep() == 0.1 and w.strobe_width.minimum() == 0.01
    w.strobe_width.setValue(1.37)
    assert s.width_ms == 1.37  # direct keeps 0.01 ms
    w.strobe_wiring.setCurrentIndex(w.strobe_wiring.findData("plogic"))
    assert str(s.wiring) == "plogic"
    assert w.strobe_width.singleStep() == 0.25 and w.strobe_width.minimum() == 0.25
    assert s.width_ms == 1.25  # re-rounded to a tick on the switch
    # negative control: switching back restores the finer step
    w.strobe_wiring.setCurrentIndex(w.strobe_wiring.findData("direct"))
    assert s.wiring == "direct" and w.strobe_width.singleStep() == 0.1


def test_a_saved_plogic_wiring_is_shown_and_the_readout_follows_the_step(
    qtbot: QtBot,
) -> None:
    _enable(wiring="plogic", auto_delay=True)
    w = _widget(_core(), qtbot)
    assert w.strobe_wiring.currentData() == "plogic"
    assert w.strobe_width.singleStep() == 0.25
    direct = _widget(_core(), qtbot)
    direct.strobe_wiring.setCurrentIndex(direct.strobe_wiring.findData("direct"))
    assert direct.strobe_width.singleStep() == 0.1
