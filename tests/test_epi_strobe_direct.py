# ruff: noqa: F811  (fixtures imported from test_epi_strobe are used by name)
"""EPI strobe with direct wiring: Orca TIMING 1 straight to the TGLED's TTL IN.

The default wiring. The PLogic is never touched: every test checks the Tiger
fake's command log for a PLogic command, and a negative control proves the check
sees one when the PLogic wiring is used. Reuses the fakes of ``test_epi_strobe``.
"""

from __future__ import annotations

import json
from typing import TYPE_CHECKING, Any

import pytest

from pymmcore_gui._settings import EpiStrobeSettingsV1, SettingsV1
from pymmcore_gui.epi import _camera_service
from pymmcore_gui.epi._strobe import (
    StrobeUnavailable,
    active_session,
    centred_delay_ms,
    edge_pulse_ms,
    frame_warning,
    make_plan,
    plan_orca_output,
    prepare_session,
    restore_active,
)
from test_epi_strobe import (  # noqa: F401  (fixtures)
    FakeOrca,
    TigerCore,
    TigerFake,
    _dark,
    _enable,
    _orca_props,
    _reset,
    _Svc,
    core,
    notices,
    orca,
    snap_rig,
    tiger,
)

if TYPE_CHECKING:
    from pymmcore_gui.epi._strobe import StrobeSession


def plogic_commands(tiger: TigerFake) -> list[str]:
    """Every command that reached the PLogic: its card prefix or its pointer."""
    return [c for c in tiger.commands if c.startswith(("36", "M E="))]


def _direct(
    core: TigerCore, orca: FakeOrca, *, exposure: float = 12.0, **kw: Any
) -> StrobeSession:
    kw.setdefault("wiring", "direct")
    _enable(**kw)
    session = prepare_session(
        core,  # type: ignore[arg-type]
        channel=2,
        exposure_ms=exposure,
        orca=orca,
    )
    assert session is not None
    return session


def _no_plogic_left_behind(tiger: TigerFake) -> None:
    assert plogic_commands(tiger) == []
    assert tiger.io == tiger.initial_io()
    assert all(c == {"Y": 0, "Z": 0, "CCB": (0, 0, 0, 0)} for c in tiger.cells.values())


# ------------------------------------------------------------------ settings


def test_direct_is_the_default_wiring() -> None:
    assert EpiStrobeSettingsV1().wiring == "direct"
    assert SettingsV1().epi.strobe.wiring == "direct"


def test_an_old_settings_file_without_the_key_loads_as_direct() -> None:
    old = {"epi": {"strobe": {"enabled": True, "width_ms": 1.25, "orca_output": 1}}}
    s = SettingsV1.model_validate_json(json.dumps(old))
    assert s.epi.strobe.wiring == "direct"
    assert (s.epi.strobe.enabled, s.epi.strobe.width_ms) == (True, 1.25)
    # negative control: a file that names plogic keeps it
    again = SettingsV1.model_validate_json(
        json.dumps({"epi": {"strobe": {"wiring": "plogic"}}})
    )
    assert again.epi.strobe.wiring == "plogic"
    # an unknown value never routes to the PLogic
    bogus = SettingsV1.model_validate_json(
        json.dumps({"epi": {"strobe": {"wiring": "bogus"}}})
    )
    assert bogus.epi.strobe.wiring == "direct"


def test_wiring_round_trips_and_sets_the_rounding() -> None:
    s = SettingsV1()
    s.epi.strobe.wiring = "plogic"
    assert (
        SettingsV1.model_validate_json(s.model_dump_json()).epi.strobe.wiring
        == "plogic"
    )
    # direct: 0.01 ms; plogic: 0.25 ms ticks (negative control)
    assert EpiStrobeSettingsV1(width_ms=1.234, delay_ms=0.456).width_ms == 1.23
    assert EpiStrobeSettingsV1(width_ms=1.234, delay_ms=0.456).delay_ms == 0.46
    assert EpiStrobeSettingsV1(width_ms=1.234, wiring="plogic").width_ms == 1.25


# --------------------------------------------------------------- timing maths


def test_centred_delay_has_a_finer_step_in_direct_mode() -> None:
    assert centred_delay_ms(7.4, 1.0, 0.01) == 3.2
    assert centred_delay_ms(7.4, 1.0) == 3.0  # PLogic tick (negative control)
    assert centred_delay_ms(0.5, 1.0, 0.01) is None


def test_the_edge_pulse_is_short_and_below_the_frame_period() -> None:
    assert edge_pulse_ms(12.0, 9.8) == 1.0
    assert edge_pulse_ms(1.2, 0.5) == 0.6  # half a short frame
    assert edge_pulse_ms(0.0, 0.0) == 0.01
    assert edge_pulse_ms(12.0, 9.8) < 12.0


def test_the_frame_warning_fires_only_when_the_pulse_cannot_fit() -> None:
    assert frame_warning(12.0, 9.8, 3.0, 1.0) is None
    assert "frame period" in (frame_warning(12.0, 9.8, 11.5, 1.0) or "")


def test_a_direct_plan_has_no_tick_and_records_the_orca_values() -> None:
    s = EpiStrobeSettingsV1(width_ms=1.37, auto_delay=True)
    plan = make_plan(
        s,
        channel=1,
        firmware=3.41,
        exposure_ms=12.0,
        readout_ms=9.8,
        readout_source="t",
    )
    assert (plan.wiring, plan.ttl_mode, plan.width_ms) == ("direct", 22, 1.37)
    assert plan.orca_period_ms == 1.37
    assert plan.delay_ms == 0.41  # (2.2 - 1.37) / 2 = 0.415 floored to 0.01
    meta = plan.metadata()
    assert meta["wiring"] == "direct" and meta["orca_delay_ms"] == 0.41
    assert "plogic_cells" not in meta and "tick_ms" not in meta
    # negative control: the same settings on the PLogic wiring record the cells
    pl = make_plan(
        s.model_copy(update={"wiring": "plogic"}),
        channel=1,
        firmware=3.41,
        exposure_ms=12.0,
        readout_ms=9.8,
        readout_source="t",
    )
    assert pl.metadata()["plogic_cells"] == [6, 7] and pl.width_ms == 1.25


def test_the_orca_program_carries_the_delay_and_period() -> None:
    plan = plan_orca_output(_orca_props(), 0, delay_ms=0.615, period_ms=1.37)
    assert dict(plan.program)["OUTPUT TRIGGER DELAY[0]"] == "0.61"  # 0.01 ms
    assert dict(plan.program)["OUTPUT TRIGGER PERIOD[0]"] == "1.37"
    assert dict(plan.program)["OUTPUT TRIGGER POLARITY[0]"] == "POSITIVE"
    assert dict(plan.program)["OUTPUT TRIGGER PERIOD UNITS"] == "MILLISECONDS"


# ---------------------------------------------------- mode 22 (firmware 3.30+)


def test_mode_22_sets_the_orca_delay_and_width_and_sends_no_plogic(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.firmware = 3.41  # the rig's TGLED
    session = _direct(core, orca, width_ms=1.37, auto_delay=False, delay_ms=0.5)
    session.start()
    session.select_led(2, 45)
    assert plogic_commands(tiger) == []  # negative-control-checked below
    _no_plogic_left_behind(tiger)
    assert tiger.ttl == 22 and "37RT" not in " ".join(tiger.commands)
    assert tiger.leds == {"X": 0, "Y": 45, "Z": 0, "F": 0}
    v = orca.values()
    assert v["OUTPUT TRIGGER KIND[0]"] == "PROGRAMABLE"
    assert v["OUTPUT TRIGGER POLARITY[0]"] == "POSITIVE"
    assert v["OUTPUT TRIGGER DELAY UNITS"] == "MILLISECONDS"
    assert v["OUTPUT TRIGGER PERIOD UNITS"] == "MILLISECONDS"
    assert v["OUTPUT TRIGGER SOURCE"] == "READOUT END"
    assert v["OUTPUT TRIGGER DELAY[0]"] == "0.5"
    assert v["OUTPUT TRIGGER PERIOD[0]"] == "1.37"  # the width, 0.01 ms resolution
    assert session.applied["ttl_mode"] == 22
    assert session.applied["wiring"] == "direct"
    assert session.applied["orca_period_ms"] == 1.37
    assert not session.plan.note  # nothing to explain on 3.30+
    # the TGLED was put in TTL mode before any percent was written
    cmds = tiger.commands
    assert cmds.index("37TTL X=22") < cmds.index("37LED X=0 Y=45 Z=0 F=0")
    session.stop("test")


def test_mode_22_auto_delay_centres_the_pulse_in_the_all_rows_window(
    core: TigerCore, orca: FakeOrca
) -> None:
    session = _direct(core, orca, exposure=12.0, width_ms=1.0)  # readout 9.8 ms
    session.start()
    assert session.plan.window_ms == pytest.approx(2.2)
    assert orca.values()["OUTPUT TRIGGER DELAY[0]"] == "0.6"
    assert orca.values()["OUTPUT TRIGGER PERIOD[0]"] == "1"
    assert session.plan.warning is None
    session.stop("test")


def test_negative_control_the_plogic_check_sees_the_plogic_wiring(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    session = _direct(core, orca, wiring="plogic")
    session.start()
    assert plogic_commands(tiger) != []  # the very check the direct tests rely on
    assert "M E=6" in tiger.commands
    session.stop("test")


def test_negative_control_direct_survives_a_plogic_that_refuses_everything(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.refuse = ["M E=", "36CC"]  # any PLogic command raises
    session = _direct(core, orca)
    session.start()  # direct never asks the PLogic: no error
    session.select_led(1, 10)
    assert session.stop("test") == []
    plogic_stuck = _direct(core, orca, wiring="plogic")
    with pytest.raises(Exception, match="refused"):
        plogic_stuck.start()  # the same fake does stop the PLogic wiring


def test_a_pulse_that_does_not_fit_warns_but_is_not_refused(
    core: TigerCore, orca: FakeOrca
) -> None:
    session = _direct(core, orca, auto_delay=False, delay_ms=11.5)
    session.start()  # warns, does not raise
    assert "frame period" in (session.plan.warning or "")
    assert orca.values()["OUTPUT TRIGGER DELAY[0]"] == "11.5"
    session.stop("test")


def test_retiming_rewrites_only_the_orca_delay_and_period(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    session = _direct(core, orca, exposure=12.0, width_ms=1.0)
    session.start()
    n = len(orca.writes)
    session.set_exposure(12.0)  # same exposure: nothing to rewrite
    assert len(orca.writes) == n
    session.set_exposure(20.0)  # window 10.2 ms: centred delay 4.6
    assert len(orca.writes) == n + 1
    assert dict(orca.writes[-1]) == {
        "OUTPUT TRIGGER DELAY[0]": "4.6",
        "OUTPUT TRIGGER PERIOD[0]": "1",
    }
    assert plogic_commands(tiger) == []
    session.stop("test")


# ------------------------------------------------------ mode 20 (3.14 - 3.29)


def test_mode_20_sets_rt_and_a_short_orca_pulse_and_sends_no_plogic(
    tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.firmware = 3.2
    core = TigerCore(tiger)
    session = _direct(core, orca, width_ms=1.5, auto_delay=False, delay_ms=0.8)
    session.start()
    assert plogic_commands(tiger) == []
    assert tiger.ttl == 20 and tiger.rt == 2  # 1.5 ms -> whole ms
    assert tiger.commands.index("37RT Y=2") < tiger.commands.index("37TTL X=20")
    v = orca.values()
    assert v["OUTPUT TRIGGER DELAY[0]"] == "0.8"  # the Orca gives the delay
    assert v["OUTPUT TRIGGER PERIOD[0]"] == "1"  # a short edge pulse, not the width
    assert float(v["OUTPUT TRIGGER PERIOD[0]"]) < session.plan.exposure_ms
    assert session.applied["width_ms"] == 2.0
    assert session.applied["requested_width_ms"] == 1.5
    assert session.applied["orca_period_ms"] == 1.0
    assert "TTL mode 20" in session.plan.note
    session.stop("test")
    assert tiger.ttl == 0


def test_mode_20_edge_pulse_stays_below_a_short_frame(
    tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.firmware = 3.2
    core = TigerCore(tiger)
    orca.props["ReadoutTime"] = ("0.0003", ())  # a small ROI: 0.3 ms readout
    session = _direct(core, orca, exposure=1.2, width_ms=1.0, auto_delay=False)
    session.start()
    assert orca.values()["OUTPUT TRIGGER PERIOD[0]"] == "0.6"  # half the 1.2 ms frame
    session.stop("test")


def test_unreadable_firmware_is_mode_20_in_direct_wiring_too(
    tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.firmware = None
    core = TigerCore(tiger)
    session = _direct(core, orca)
    assert session.plan.ttl_mode == 20 and "could not be read" in session.plan.note
    session.start()
    assert plogic_commands(tiger) == []
    session.stop("test")


def test_firmware_below_3_14_is_refused_in_direct_wiring(
    tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.firmware = 3.0
    _enable(wiring="direct")
    with pytest.raises(StrobeUnavailable, match="too old"):
        prepare_session(
            TigerCore(tiger),  # type: ignore[arg-type]
            channel=1,
            exposure_ms=12.0,
            orca=orca,
        )
    assert tiger.commands == [] and orca.writes == []


# ------------------------------------------------------------------- restore


def test_stop_restores_in_the_safe_order_without_touching_the_plogic(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    before = orca.values()
    session = _direct(core, orca)
    session.start()
    session.select_led(2, 45)
    n = len(tiger.commands)
    assert session.stop("test") == []
    after = tiger.commands[n:]
    assert after.index("37LED X=0 Y=0 Z=0 F=0") < after.index("37TTL X=0")
    assert plogic_commands(tiger) == []
    assert tiger.hazards == [] and tiger.ttl == 0
    assert tiger.leds == {"X": 0, "Y": 0, "Z": 0, "F": 0}
    assert orca.values() == before  # the Orca output is back to its own values
    assert active_session() is None and not session.needs_restore


def test_a_failed_ttl_restore_is_a_notice_that_names_no_plogic_and_retries(
    core: TigerCore,
    tiger: TigerFake,
    orca: FakeOrca,
    notices: list[BaseException],
) -> None:
    session = _direct(core, orca)
    session.start()
    tiger.refuse = ["TTL X=0"]
    assert session.stop("EPI Snap") == ["TGLED TTL mode off"]
    assert len(notices) == 1 and "PLogic" not in str(notices[0])
    assert orca.values() == {k: v[0] for k, v in _orca_props().items()}
    tiger.refuse = []
    assert restore_active("LED panel") == []
    assert tiger.ttl == 0 and plogic_commands(tiger) == []


def test_a_failed_orca_restore_is_reported_in_direct_wiring(
    core: TigerCore,
    tiger: TigerFake,
    orca: FakeOrca,
    notices: list[BaseException],
) -> None:
    session = _direct(core, orca)
    session.start()
    orca.fail_on = {"OUTPUT TRIGGER KIND[0]"}
    assert session.stop("EPI run") == ["Orca output trigger settings"]
    assert "Orca" in str(notices[0])
    assert tiger.ttl == 0 and plogic_commands(tiger) == []


def test_a_failure_during_start_undoes_it_in_direct_wiring(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    orca.fail_once = {"OUTPUT TRIGGER PERIOD[0]"}
    session = _direct(core, orca)
    with pytest.raises(RuntimeError, match="cannot set"):
        session.start()
    assert tiger.ttl == 0 and plogic_commands(tiger) == []
    assert not session.needs_restore
    assert orca.values()["OUTPUT TRIGGER KIND[0]"] == "EXPOSURE"


def test_direct_wiring_without_the_orca_is_refused_before_any_command(
    core: TigerCore, tiger: TigerFake
) -> None:
    _enable(wiring="direct")
    session = prepare_session(
        core,  # type: ignore[arg-type]
        channel=1,
        exposure_ms=12.0,
        orca=None,
    )
    assert session is not None
    with pytest.raises(StrobeUnavailable, match="needs the Orca"):
        session.start()
    assert tiger.commands == []


# ------------------------------------------------------------- Snap and Live


def test_snap_with_the_default_wiring_strobes_directly_and_restores(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    s = SettingsV1.instance().epi.strobe
    s.enabled = True  # wiring left at its default: direct
    assert s.wiring == "direct"
    _camera_service.epi_snap(core)  # type: ignore[arg-type]
    (during,) = snap_rig.seen
    assert during["ttl"] == 22 and during["kind"] == "PROGRAMABLE"
    assert during["leds"] == {"X": 0, "Y": 45, "Z": 0, "F": 0}
    assert plogic_commands(tiger) == []
    _dark(tiger, orca, core)
    assert active_session() is None
