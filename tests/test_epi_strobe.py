"""EPI stroboscopic illumination: plan, Tiger/PLogic/Orca programming, restore.

Hardware-free. ``TigerCore`` is an ASITiger-shaped fake core with a comm hub that
interprets the raw serial commands the strobe sends (PLogic pointer, cells, BNC
types and sources, TGLED percents and TTL mode), so a test can assert the final
state, not only the command list. ``FakeOrca`` stands in for the camera's property
access. Every behaviour has a negative control: the same check on the opposite
input (or on a deliberately wrong sequence) must fail.
"""

from __future__ import annotations

import re
from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import pytest
from pydantic import ValidationError

from pymmcore_gui import _exceptions
from pymmcore_gui._settings import (
    STROBE_TICK_MS,
    EpiStrobeSettingsV1,
    SettingsV1,
    _round_to_tick,
)
from pymmcore_gui.asi_z_stack.camera_worker import (
    _is_output_trigger_prop,
    _is_trigger_or_timing_prop,
    _read_properties,
)
from pymmcore_gui.epi import _camera_service, _strobe
from pymmcore_gui.epi._mode import ScopeMode, set_active_controller
from pymmcore_gui.epi._strobe import (
    BNC_IN_ADDR,
    BNC_OUT_ADDR,
    CELL_DELAY,
    CELL_WIDTH,
    StrobeHardwareError,
    StrobeUnavailable,
    TigerLink,
    active_session,
    centred_delay_ms,
    estimate_readout_ms,
    make_plan,
    plan_orca_output,
    prepare_session,
    readout_from_property,
    restore_active,
    ticks,
    ttl_plan,
    window_ms,
    window_warning,
)
from test_epi_led import TGLED, FakeLedCore

if TYPE_CHECKING:
    from collections.abc import Iterator, Sequence

HUB = "TigerCommHub"
OWNED_ADDRS = {CELL_DELAY, CELL_WIDTH, BNC_IN_ADDR, BNC_OUT_ADDR}
LETTERS = {1: "X", 2: "Y", 3: "Z", 4: "F"}


class _EpiCtrl:
    mode = ScopeMode.EPI


# ------------------------------------------------------------------- fakes


class TigerFake:
    """The Tiger controller behind the comm hub, as far as the strobe talks to it."""

    def __init__(self, firmware: float | None = 3.45) -> None:
        self.firmware = firmware
        self.commands: list[str] = []
        self.dropped: list[str] = []
        self.only_on_change = "Yes"  # the hub's default
        self.pointer = 0
        # BNC2 / BNC4 as the diSPIM preset might leave them (BNC4 not the default).
        self.io = {34: {"Y": 2, "Z": 0}, 36: {"Y": 1, "Z": 5}}
        self.cells: dict[int, dict[str, Any]] = {
            n: {"Y": 0, "Z": 0, "CCB": (0, 0, 0, 0)} for n in range(1, 17)
        }
        self.leds = {"X": 0, "Y": 0, "Z": 0, "F": 0}
        self.ttl = 0
        self.rt = 0
        self.refuse: list[str] = []
        self.hazards: list[str] = []
        self.reply = ""
        self._last = ""

    def initial_io(self) -> dict[int, dict[str, int]]:
        return {34: {"Y": 2, "Z": 0}, 36: {"Y": 1, "Z": 5}}

    def send(self, cmd: str) -> None:
        if self.only_on_change == "Yes" and cmd == self._last:
            self.dropped.append(cmd)
            return
        self._last = cmd
        self.commands.append(cmd)
        if any(bad in cmd for bad in self.refuse):
            self.reply = ":N-2"
            return
        self.reply = ":A"
        if cmd.startswith("M E="):
            self.pointer = int(cmd[4:])
        elif cmd.startswith("36CCA"):
            self._cca(cmd[5:].split())
        elif cmd.startswith("36CCB"):
            vals = dict(t.split("=") for t in cmd[5:].split())
            self.cells[self.pointer]["CCB"] = tuple(int(vals.get(k, 0)) for k in "XYZF")
        elif cmd.startswith("37LED"):
            for tok in cmd[5:].split():
                k, v = tok.split("=")
                self.leds[k] = int(v)
        elif cmd.startswith("37TTL"):
            mode = int(cmd.split("=")[1])
            if mode == 0 and any(self.leds.values()):
                self.hazards.append(
                    "TTL X=0 with a non-zero LED percent: continuous light"
                )
            self.ttl = mode
        elif cmd.startswith("37RT"):
            self.rt = int(cmd.split("=")[1])

    def _cca(self, toks: list[str]) -> None:
        target = (
            self.io[self.pointer]
            if self.pointer in self.io
            else self.cells[self.pointer]
        )
        for tok in toks:
            if tok.endswith("?"):
                self.reply = f":A {tok[0]}={target[tok[0]]}"
            else:
                k, v = tok.split("=")
                target[k] = int(v)

    def lit_continuously(self) -> bool:
        return self.ttl == 0 and any(self.leds.values())

    def owned_violations(self) -> list[str]:
        """Commands that moved the pointer off the strobe's cells/BNCs, or saved."""
        bad = []
        for c in self.commands:
            m = re.match(r"M E=(\d+)", c)
            if m and int(m.group(1)) not in OWNED_ADDRS:
                bad.append(c)
            if "SS Z" in c:
                bad.append(c)
        return bad


class TigerCore(FakeLedCore):
    """``FakeLedCore`` plus the Tiger comm hub and the LEDs' ``FirmwareVersion``."""

    def __init__(self, tiger: TigerFake, labels: list[str] | None = None) -> None:
        super().__init__(labels=labels)
        self.tiger = tiger
        self.preset = "LED488"

    def getLoadedDevices(self) -> list[str]:
        return [HUB, *self.labels]

    def getCurrentConfig(self, _group: str) -> str:
        return self.preset

    def hasProperty(self, label: str, prop: str) -> bool:
        if label == HUB:
            return prop in (
                "SerialCommand",
                "SerialResponse",
                "OnlySendSerialCommandOnChange",
            )
        return prop == "FirmwareVersion" and self.tiger.firmware is not None

    def getProperty(self, label: str, prop: str) -> str:
        if label == HUB:
            if prop == "SerialResponse":
                return self.tiger.reply
            if prop == "OnlySendSerialCommandOnChange":
                return self.tiger.only_on_change
        if prop == "FirmwareVersion":
            return f"{self.tiger.firmware:.2f}"
        return super().getProperty(label, prop)

    def setProperty(self, label: str, prop: str, value: Any) -> None:
        if label == HUB:
            if prop == "SerialCommand":
                self.tiger.send(str(value))
            elif prop == "OnlySendSerialCommandOnChange":
                self.tiger.only_on_change = str(value)
            return
        super().setProperty(label, prop, value)


def _orca_props() -> dict[str, tuple[str, tuple[str, ...]]]:
    return {
        "OUTPUT TRIGGER KIND[0]": (
            "EXPOSURE",
            ("LOW", "HIGH", "EXPOSURE", "PROGRAMABLE", "TRIGGER READY"),
        ),
        "OUTPUT TRIGGER POLARITY[0]": ("NEGATIVE", ("POSITIVE", "NEGATIVE")),
        "OUTPUT TRIGGER DELAY[0]": ("0.001", ()),
        "OUTPUT TRIGGER PERIOD[0]": ("0.005", ()),
        "OUTPUT TRIGGER DELAY UNITS": ("SECONDS", ("SECONDS", "MILLISECONDS")),
        "OUTPUT TRIGGER PERIOD UNITS": ("SECONDS", ("SECONDS", "MILLISECONDS")),
        "OUTPUT TRIGGER SOURCE": ("EXPOSURE", ("EXPOSURE", "READOUT END", "VSYNC")),
        "ReadoutTime": ("0.0098", ()),  # seconds: ~9.9 ms for 2048 rows, fast scan
        "ScanMode": ("2", ("1", "2")),
    }


class FakeOrca:
    """The Orca's property access (what the camera service gives the strobe)."""

    def __init__(self) -> None:
        self.props = _orca_props()
        self.writes: list[list[tuple[str, str]]] = []
        self.fail_on: set[str] = set()
        self.fail_once: set[str] = set()
        self.last_known_exposure_ms = 12.0

    def read_orca_properties(
        self, names: Sequence[str]
    ) -> dict[str, tuple[str, tuple[str, ...]]]:
        return {n: self.props[n] for n in names if n in self.props}

    def write_orca_properties(self, values: Sequence[tuple[str, str]]) -> None:
        self.writes.append(list(values))
        for name, value in values:
            if name in self.fail_once:
                self.fail_once.discard(name)
                raise RuntimeError(f"cannot set {name}")
            if name in self.fail_on:
                raise RuntimeError(f"cannot set {name}")
            self.props[name] = (value, self.props[name][1])

    def values(self) -> dict[str, str]:
        return {k: v[0] for k, v in self.props.items()}


@pytest.fixture(autouse=True)
def _reset(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    set_active_controller(_EpiCtrl())
    monkeypatch.setattr(_strobe, "_SERIAL_SETTLE_S", 0.0)
    monkeypatch.setattr(_strobe, "_active", None)
    monkeypatch.setattr(_camera_service, "_live_led", None)
    monkeypatch.setattr(_camera_service, "_live_strobe", None)
    yield
    set_active_controller(None)


@pytest.fixture
def notices(monkeypatch: pytest.MonkeyPatch) -> list[BaseException]:
    seen: list[BaseException] = []
    monkeypatch.setattr(
        _exceptions, "report_background_exception", lambda exc, _where: seen.append(exc)
    )
    return seen


@pytest.fixture
def tiger() -> TigerFake:
    return TigerFake()


@pytest.fixture
def core(tiger: TigerFake) -> TigerCore:
    return TigerCore(tiger)


@pytest.fixture
def orca() -> FakeOrca:
    return FakeOrca()


def _enable(**kw: Any) -> None:
    """Turn the strobe on. The PLogic wiring unless the test says otherwise: the
    tests in this module cover that path; ``test_epi_strobe_direct`` the default."""
    s = SettingsV1.instance().epi.strobe
    s.enabled = True
    kw.setdefault("wiring", "plogic")
    for k, v in kw.items():
        setattr(s, k, v)


def _session(
    core: TigerCore, orca: FakeOrca, *, exposure: float = 12.0, channel: int = 2
) -> _strobe.StrobeSession:
    _enable()
    session = prepare_session(core, channel=channel, exposure_ms=exposure, orca=orca)
    assert session is not None
    return session


# ------------------------------------------------------------------ settings


def test_strobe_is_off_by_default_and_rounds_to_ticks() -> None:
    s = EpiStrobeSettingsV1()
    assert s.enabled is False
    assert (s.width_ms, s.delay_ms, s.auto_delay, s.orca_output) == (1.0, 0.0, True, 0)
    p = {"wiring": "plogic"}
    assert EpiStrobeSettingsV1(width_ms=1.1, delay_ms=2.4, **p).width_ms == 1.0
    assert EpiStrobeSettingsV1(width_ms=1.2, delay_ms=2.4, **p).width_ms == 1.25
    assert EpiStrobeSettingsV1(delay_ms=2.4, **p).delay_ms == 2.5
    assert _round_to_tick(0.37) == 0.25
    # negative controls: below one tick (PLogic), negative delay, bad connector
    for bad in (
        {"width_ms": 0.1, **p},
        {"delay_ms": -1},
        {"orca_output": 3},
        {"width_ms": 0.0},
    ):
        with pytest.raises(ValidationError):
            EpiStrobeSettingsV1(**bad)


def test_strobe_settings_round_trip_through_the_settings_file() -> None:
    s = SettingsV1()
    s.epi.strobe.enabled = True
    s.epi.strobe.width_ms = 2.5
    again = SettingsV1.model_validate_json(s.model_dump_json())
    assert again.epi.strobe.enabled is True
    assert again.epi.strobe.width_ms == 2.5
    assert SettingsV1().epi.strobe.enabled is False


# ---------------------------------------------------------------- timing maths


def test_ticks_and_window_maths() -> None:
    assert ticks(1.0) == 4
    assert ticks(0.25) == 1
    assert STROBE_TICK_MS == 0.25
    # 2048 rows, fast scan: ~9.9 ms; slow scan ~30.7 ms; 512 rows ~2.5 ms
    assert estimate_readout_ms(2048) == pytest.approx(9.93, abs=0.01)
    assert estimate_readout_ms(2048, "1") == pytest.approx(30.72)
    assert estimate_readout_ms(512) == pytest.approx(2.48, abs=0.01)
    assert window_ms(12.0, 9.9) == pytest.approx(2.1)
    assert window_ms(5.0, 9.9) == 0.0
    # centred: (7.5 - 1) / 2 = 3.25, floored to a tick
    assert centred_delay_ms(7.5, 1.0) == 3.25
    assert centred_delay_ms(7.4, 1.0) == 3.0  # 3.2 floored to a tick
    assert centred_delay_ms(0.5, 1.0) is None  # does not fit


def test_readout_property_unit_is_inferred_from_the_row_model() -> None:
    model = estimate_readout_ms(2048)
    assert readout_from_property("0.0098", model) == pytest.approx(9.8)  # seconds
    assert readout_from_property("9.8", model) == pytest.approx(9.8)  # milliseconds
    assert readout_from_property("junk", model) is None
    assert readout_from_property(None, model) is None
    assert readout_from_property("0", model) is None


def test_window_warning_is_a_warning_never_a_refusal() -> None:
    assert window_warning(7.5, 3.25, 1.0) is None  # inside, with room
    assert "ends after" in (window_warning(7.5, 7.0, 1.0) or "")
    assert "No all-rows" in (window_warning(0.0, 0.0, 1.0) or "")
    assert "before the window" in (window_warning(7.5, 6.2, 1.0) or "") or (
        "before the all-rows window" in (window_warning(7.5, 6.2, 1.0) or "")
    )


@pytest.mark.parametrize(
    ("fw", "mode", "width", "note"),
    [
        (3.45, 22, 1.25, False),
        (3.30, 22, 1.25, False),
        (3.29, 20, 1.0, True),  # whole ms, and the user is told
        (3.14, 20, 1.0, True),
        (None, 20, 1.0, True),
    ],
)
def test_ttl_mode_follows_the_firmware(
    fw: float | None, mode: int, width: float, note: bool
) -> None:
    got_mode, got_width, got_note = ttl_plan(fw, 1.25)
    assert (got_mode, got_width, bool(got_note)) == (mode, width, note)


def test_firmware_too_old_for_any_ttl_mode_is_unavailable() -> None:
    with pytest.raises(StrobeUnavailable, match="too old"):
        ttl_plan(3.0, 1.0)
    # negative control: 3.14 is the first that works
    assert ttl_plan(3.14, 1.0)[0] == 20


def test_make_plan_centres_or_uses_the_set_delay() -> None:
    s = EpiStrobeSettingsV1(width_ms=1.0, delay_ms=2.0, auto_delay=True)
    plan = make_plan(
        s,
        channel=2,
        firmware=3.45,
        exposure_ms=12.0,
        readout_ms=4.5,
        readout_source="t",
    )
    assert plan.window_ms == 7.5
    assert plan.delay_ms == 3.25  # centred, not the set 2.0
    assert plan.warning is None
    manual = make_plan(
        s.model_copy(update={"auto_delay": False}),
        channel=2,
        firmware=3.45,
        exposure_ms=12.0,
        readout_ms=4.5,
        readout_source="t",
    )
    assert manual.delay_ms == 2.0
    # no window: auto cannot place it, falls back to the set delay and warns
    tight = make_plan(
        s, channel=2, firmware=3.45, exposure_ms=5.0, readout_ms=9.9, readout_source="t"
    )
    assert tight.delay_ms == 2.0
    assert tight.warning is not None and "No all-rows" in tight.warning


def test_retime_follows_the_exposure_only_in_auto_mode() -> None:
    s = EpiStrobeSettingsV1(width_ms=1.0, delay_ms=2.0, auto_delay=True)
    plan = make_plan(
        s,
        channel=1,
        firmware=3.45,
        exposure_ms=12.0,
        readout_ms=4.5,
        readout_source="t",
    )
    assert plan.retime(20.0) is True
    assert plan.delay_ms == 7.25  # (15.5 - 1) / 2
    fixed = make_plan(
        s.model_copy(update={"auto_delay": False}),
        channel=1,
        firmware=3.45,
        exposure_ms=12.0,
        readout_ms=4.5,
        readout_source="t",
    )
    assert fixed.retime(20.0) is False
    assert fixed.delay_ms == 2.0


# ------------------------------------------------------------------ the link


def test_a_tiger_error_reply_raises(core: TigerCore, tiger: TigerFake) -> None:
    link = TigerLink(core, HUB)
    assert link.send("M E=6") == ":A"
    tiger.refuse = ["CCA"]
    with pytest.raises(StrobeHardwareError, match=":N-2"):
        link.send("36CCA Y=15 Z=4")
    # negative control: a query is not checked, so a refusal gives None
    assert link.query_int("36CCA Y?", "Y") is None


def test_every_command_defeats_only_send_on_change(
    core: TigerCore, tiger: TigerFake
) -> None:
    link = TigerLink(core, HUB)
    link.send("37LED X=0 Y=0 Z=0 F=0")
    link.send("37LED X=0 Y=0 Z=0 F=0")
    assert tiger.dropped == ["37LED X=0 Y=0 Z=0 F=0"]  # the hub eats the repeat
    tiger.dropped.clear()
    with link.every_command():
        link.send("37LED X=0 Y=0 Z=0 F=0")
        link.send("37LED X=0 Y=0 Z=0 F=0")
    assert tiger.dropped == []
    assert tiger.only_on_change == "Yes"  # setting restored


# ----------------------------------------------------------- the Orca program


def test_the_orca_is_programmed_to_a_positive_ms_programmable_output() -> None:
    cur = _orca_props()
    plan = plan_orca_output(cur, 0)
    assert dict(plan.program) == {
        "OUTPUT TRIGGER DELAY UNITS": "MILLISECONDS",
        "OUTPUT TRIGGER PERIOD UNITS": "MILLISECONDS",
        "OUTPUT TRIGGER SOURCE": "READOUT END",
        "OUTPUT TRIGGER POLARITY[0]": "POSITIVE",
        "OUTPUT TRIGGER DELAY[0]": "0",
        "OUTPUT TRIGGER PERIOD[0]": "1",
        "OUTPUT TRIGGER KIND[0]": "PROGRAMABLE",
    }
    # units go first (the values are in them), and the restore also puts units first
    assert [k for k, _ in plan.program][:2] == [
        "OUTPUT TRIGGER DELAY UNITS",
        "OUTPUT TRIGGER PERIOD UNITS",
    ]
    assert [k for k, _ in plan.restore][:2] == [
        "OUTPUT TRIGGER DELAY UNITS",
        "OUTPUT TRIGGER PERIOD UNITS",
    ]
    assert dict(plan.restore)["OUTPUT TRIGGER KIND[0]"] == "EXPOSURE"
    assert dict(plan.restore)["OUTPUT TRIGGER DELAY[0]"] == "0.001"


def test_other_connectors_use_their_own_properties() -> None:
    cur = {k.replace("[0]", "[2]"): v for k, v in _orca_props().items()}
    plan = plan_orca_output(cur, 2)
    assert "OUTPUT TRIGGER KIND[2]" in dict(plan.program)
    assert not any("[0]" in k for k, _ in plan.program)


@pytest.mark.parametrize(
    "missing",
    [
        "OUTPUT TRIGGER KIND[0]",
        "OUTPUT TRIGGER PERIOD UNITS",  # units unknown: the pulse could be seconds long
    ],
)
def test_a_missing_orca_property_is_unavailable(missing: str) -> None:
    cur = _orca_props()
    del cur[missing]
    with pytest.raises(StrobeUnavailable, match="no property"):
        plan_orca_output(cur, 0)


def test_an_orca_without_a_programmable_kind_is_unavailable() -> None:
    cur = _orca_props()
    cur["OUTPUT TRIGGER KIND[0]"] = ("LOW", ("LOW", "HIGH"))
    with pytest.raises(StrobeUnavailable, match="programmable"):
        plan_orca_output(cur, 0)


# ------------------------------------------------------------- start / stop


def test_start_programs_the_expected_commands_and_only_owned_cells(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    session = _session(core, orca, exposure=12.0)  # window 2.1 ms -> pulse centred
    session.start()
    session.select_led(2, 45)
    cmds = tiger.commands
    # delay cell 6 (NRT delay) triggered by BNC2's rising edge, then width cell 7
    assert "M E=6" in cmds and "M E=7" in cmds
    assert "36CCB X=162 Y=192 Z=0" in cmds  # BNC2 (34) + 128 rising edge
    assert "36CCA Y=14 Z=4" in cmds  # one-shot, 1 ms = 4 ticks
    assert "36CCB X=6 Y=192 Z=0" in cmds  # width cell triggered by the delay cell
    assert tiger.io[34] == {"Y": 0, "Z": 0}  # BNC2 is an input now
    assert tiger.io[36] == {"Y": 2, "Z": 7}  # BNC4 drives from cell 7, push-pull
    assert tiger.cells[CELL_WIDTH]["Y"] == 14 and tiger.cells[CELL_WIDTH]["Z"] == 4
    assert tiger.cells[CELL_DELAY]["Y"] == 15
    assert tiger.cells[CELL_DELAY]["Z"] == ticks(session.plan.delay_ms)
    assert tiger.ttl == 22
    assert tiger.leds == {"X": 0, "Y": 45, "Z": 0, "F": 0}  # chosen channel only
    assert "37RT" not in " ".join(cmds)  # mode 22 needs no on-time
    assert tiger.owned_violations() == []
    # the Orca: output programmable and positive, in ms
    assert orca.values()["OUTPUT TRIGGER KIND[0]"] == "PROGRAMABLE"
    assert orca.values()["OUTPUT TRIGGER PERIOD UNITS"] == "MILLISECONDS"
    # the TGLED was put in TTL mode before any percent was written
    assert cmds.index("37TTL X=22") < cmds.index("37LED X=0 Y=45 Z=0 F=0")
    assert active_session() is session


def test_negative_control_the_owned_check_catches_an_opm_cell(
    tiger: TigerFake,
) -> None:
    tiger.send("M E=9")  # an OPM cell
    tiger.send("M E=36")
    tiger.send("36SS Z")
    assert tiger.owned_violations() == ["M E=9", "36SS Z"]


def test_older_firmware_uses_mode_20_with_the_on_time(
    tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.firmware = 3.2
    core = TigerCore(tiger)
    _enable(width_ms=1.5)
    session = prepare_session(core, channel=1, exposure_ms=12.0, orca=orca)
    assert session is not None
    session.start()
    assert tiger.ttl == 20 and tiger.rt == 2  # 1.5 ms -> whole ms
    cmds = tiger.commands
    assert cmds.index("37RT Y=2") < cmds.index("37TTL X=20")
    assert session.applied["ttl_mode"] == 20
    assert session.applied["width_ms"] == 2.0
    assert session.applied["requested_width_ms"] == 1.5
    assert session.applied["tgled_firmware"] == 3.2
    assert "TTL mode 20" in session.plan.note


def test_unreadable_firmware_falls_back_to_mode_20_and_says_so(
    tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.firmware = None
    core = TigerCore(tiger)
    _enable()
    session = prepare_session(core, channel=1, exposure_ms=12.0, orca=orca)
    assert session is not None
    assert session.plan.ttl_mode == 20 and "could not be read" in session.plan.note


def test_a_zero_delay_skips_the_delay_cell(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    _enable(auto_delay=False, delay_ms=0.0)
    session = prepare_session(core, channel=1, exposure_ms=12.0, orca=orca)
    assert session is not None
    session.start()
    assert tiger.cells[CELL_DELAY]["Y"] == 0  # cleared
    assert tiger.cells[CELL_WIDTH]["CCB"][0] == BNC_IN_ADDR + 128  # BNC2 edge direct


def test_select_led_lights_one_channel_only(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    session = _session(core, orca)
    session.start()
    session.select_led(1, 30)
    assert tiger.leds == {"X": 30, "Y": 0, "Z": 0, "F": 0}
    session.select_led(3, 80)  # switching channel zeroes the previous one
    assert tiger.leds == {"X": 0, "Y": 0, "Z": 80, "F": 0}
    session.dark()
    assert tiger.leds == {"X": 0, "Y": 0, "Z": 0, "F": 0}
    assert tiger.ttl == 22  # still programmed
    assert session.applied["ttl_mode"] == 22


def test_stop_puts_every_device_back_in_the_safe_order(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    before_orca = orca.values()
    session = _session(core, orca)
    session.start()
    session.select_led(2, 45)
    n_before = len(tiger.commands)
    assert session.stop("test") == []
    after = tiger.commands[n_before:]
    # percents to 0 first, then TTL off: never continuous light
    assert after.index("37LED X=0 Y=0 Z=0 F=0") < after.index("37TTL X=0")
    assert tiger.hazards == []
    assert tiger.leds == {"X": 0, "Y": 0, "Z": 0, "F": 0} and tiger.ttl == 0
    # BNC2 / BNC4 back to what they were, cells cleared
    assert tiger.io == tiger.initial_io()
    for cell in (CELL_DELAY, CELL_WIDTH):
        assert tiger.cells[cell] == {"Y": 0, "Z": 0, "CCB": (0, 0, 0, 0)}
    assert orca.values() == before_orca  # the Orca output is back to its own kind
    assert tiger.owned_violations() == []
    assert active_session() is None and not session.needs_restore


def test_negative_control_the_fake_flags_leaving_ttl_with_a_lit_percent(
    tiger: TigerFake,
) -> None:
    tiger.send("37LED Y=45")
    tiger.send("37TTL X=0")
    assert tiger.hazards and tiger.lit_continuously()


def test_a_failed_restore_is_a_sticky_notice_stays_active_and_retries(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, notices: list[BaseException]
) -> None:
    session = _session(core, orca)
    session.start()
    session.select_led(2, 45)
    tiger.refuse = ["TTL X=0"]
    failed = session.stop("EPI Snap")
    assert failed == ["TGLED TTL mode off"]
    assert len(notices) == 1
    assert notices[0].persistent_notice is True  # type: ignore[attr-defined]
    assert "EPI Snap" in str(notices[0]) and "TTL mode" in str(notices[0])
    assert tiger.leds == {"X": 0, "Y": 0, "Z": 0, "F": 0}  # percents still went to 0
    assert active_session() is session and session.needs_restore
    # the other parts were still restored
    assert tiger.io == tiger.initial_io()
    # retry (the panel's All off) succeeds and clears it
    tiger.refuse = []
    assert restore_active("LED panel") == []
    assert tiger.ttl == 0 and active_session() is None
    assert len(notices) == 1  # no second notice


def test_a_failed_orca_restore_is_reported_and_the_tiger_side_is_still_restored(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, notices: list[BaseException]
) -> None:
    session = _session(core, orca)
    session.start()
    orca.fail_on = {"OUTPUT TRIGGER KIND[0]"}
    assert session.stop("EPI run") == ["Orca output trigger settings"]
    assert "Orca" in str(notices[0])
    assert tiger.ttl == 0 and tiger.io == tiger.initial_io()


def test_a_failed_plogic_restore_names_the_cells(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, notices: list[BaseException]
) -> None:
    session = _session(core, orca)
    session.start()
    tiger.refuse = ["CCA Y=0 Z=0"]  # clearing the cells fails
    assert session.stop("EPI run") == ["PLogic cells and BNC2/BNC4"]
    assert "PLogic cells 6-7" in str(notices[0])


def test_a_failure_during_start_undoes_what_was_done_and_raises(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    orca.fail_once = {"OUTPUT TRIGGER PERIOD[0]"}
    session = _session(core, orca)
    with pytest.raises(RuntimeError, match="cannot set"):
        session.start()
    assert tiger.ttl == 0 and tiger.io == tiger.initial_io()
    assert not session.needs_restore
    assert orca.values()["OUTPUT TRIGGER KIND[0]"] == "EXPOSURE"  # restored
    # negative control: the same failure with nothing to undo leaves nothing active
    assert active_session() is None


def test_a_tiger_refusal_during_start_undoes_it(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    tiger.refuse = ["TTL X=22"]
    session = _session(core, orca)
    with pytest.raises(StrobeHardwareError):
        session.start()
    assert tiger.ttl == 0 and tiger.io == tiger.initial_io()
    assert orca.writes == []  # the Orca was never touched
    assert not session.needs_restore


def test_an_unusable_orca_is_refused_before_any_tiger_command(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    del orca.props["OUTPUT TRIGGER KIND[0]"]
    session = _session(core, orca)
    with pytest.raises(StrobeUnavailable):
        session.start()
    assert tiger.commands == []


def test_start_outside_epi_mode_is_refused(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    session = _session(core, orca)
    set_active_controller(None)
    with pytest.raises(StrobeUnavailable, match="not in EPI"):
        session.start()
    assert tiger.commands == [] and orca.writes == []


def test_the_camera_readout_time_beats_the_estimate_at_start(
    core: TigerCore, orca: FakeOrca
) -> None:
    orca.props["ReadoutTime"] = ("0.0045", ())  # ROI: 4.5 ms
    session = _session(core, orca)
    session.start()
    assert session.plan.readout_ms == pytest.approx(4.5)
    assert session.plan.readout_source == "camera ReadoutTime"
    assert session.plan.window_ms == pytest.approx(7.5)
    assert session.plan.delay_ms == 3.25  # centred for the new window


def test_prepare_session_is_none_when_the_strobe_is_off(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    assert prepare_session(core, channel=1, exposure_ms=12.0, orca=orca) is None
    assert tiger.commands == [] and orca.writes == []
    _enable()
    assert prepare_session(core, channel=1, exposure_ms=12.0, orca=orca) is not None


def test_prepare_session_refuses_without_a_tgled(
    tiger: TigerFake, orca: FakeOrca
) -> None:
    core = TigerCore(tiger, labels=[])
    _enable()
    with pytest.raises(StrobeUnavailable, match="No TGLED"):
        prepare_session(core, channel=1, exposure_ms=12.0, orca=orca)


# ---------------------------------------------------- the worker's trigger rule


def test_output_trigger_properties_are_exempt_but_the_trigger_mode_is_not() -> None:
    for name in ("OUTPUT TRIGGER KIND[0]", "OUTPUT TRIGGER DELAY UNITS"):
        assert _is_output_trigger_prop(name)
        assert not _is_trigger_or_timing_prop(name)
    # negative controls: the camera's own trigger stays off limits
    for name in ("TriggerMode", "Timing-ReadoutTime", "TriggerPolarity"):
        assert _is_trigger_or_timing_prop(name), name
    assert not _is_output_trigger_prop("TriggerMode")


def test_the_worker_reads_value_and_allowed_values_and_skips_unknown_names() -> None:
    mmc = MagicMock()
    mmc.hasProperty.side_effect = lambda _l, n: n != "Nope"
    mmc.getAllowedPropertyValues.return_value = ("A", "B")
    mmc.getProperty.return_value = "A"
    got = _read_properties(mmc, "Orca", ("ReadoutTime", "Nope"))
    assert got == {"ReadoutTime": ("A", ("A", "B"))}


# ----------------------------------------------- the camera service Orca port


def test_the_service_writes_orca_properties_without_touching_the_respawn_snapshot(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from PyQt6.QtCore import QObject

    from pymmcore_gui._settings import EpiCameraSettingsV1
    from pymmcore_gui.asi_z_stack.camera_worker_service import (
        CameraWorkerServiceState as S,
    )
    from pymmcore_gui.epi._camera_service import EpiCameraWorkerService

    monkeypatch.setattr(EpiCameraWorkerService, "spawn_async", lambda self, **_k: None)
    owner = QObject()
    svc = EpiCameraWorkerService(owner)
    svc.begin(EpiCameraSettingsV1(label="Orca"))
    pool = MagicMock()
    pool.get_properties.return_value = {"ReadoutTime": ("1", ())}
    svc._pool = pool
    svc._state = S.IDLE
    assert svc.camera_rows() == 2048  # no ROI set: the full frame
    svc._roi["Orca"] = (0, 0, 2048, 512)
    assert svc.camera_rows() == 512  # the ROI height drives the readout estimate
    assert svc.read_orca_properties(["ReadoutTime"]) == {"ReadoutTime": ("1", ())}
    svc.write_orca_properties([("OUTPUT TRIGGER KIND[0]", "PROGRAMABLE")])
    pool.set_properties.assert_called_once()
    assert svc._snapshot is not None
    assert svc._snapshot.per_camera["Orca"].property_values == {}
    # negative control: not while Live drains frames over the same pipe
    svc._state = S.LIVE
    with pytest.raises(RuntimeError, match="busy"):
        svc.write_orca_properties([("OUTPUT TRIGGER KIND[0]", "EXPOSURE")])
    svc._state = S.IDLE
    svc.begin  # noqa: B018 - keep the service alive until here
    del owner


# ---------------------------------------------------------- Snap and Live


class _Svc:
    """A stand-in EPI service: ``FakeOrca`` properties plus snap / Live."""

    def __init__(self, core: TigerCore, orca: FakeOrca, tiger: TigerFake) -> None:
        from pymmcore_gui.asi_z_stack.camera_worker_service import (
            CameraWorkerServiceState as S,
        )

        self.S = S
        self.core, self.orca, self.tiger = core, orca, tiger
        self.state = S.IDLE
        self.snap_error: Exception | None = None
        self.start_error: Exception | None = None
        self.seen: list[dict[str, Any]] = []
        self.last_known_exposure_ms = 12.0

    def read_orca_properties(self, names: Sequence[str]) -> Any:
        return self.orca.read_orca_properties(names)

    def write_orca_properties(self, values: Sequence[tuple[str, str]]) -> None:
        self.orca.write_orca_properties(values)

    def _snapshot_state(self) -> dict[str, Any]:
        t = self.tiger
        return {
            "ttl": t.ttl,
            "leds": dict(t.leds),
            "kind": self.orca.values()["OUTPUT TRIGGER KIND[0]"],
            "open": dict(self.core.open),
        }

    def snap(self) -> dict[str, Any]:
        self.seen.append(self._snapshot_state())
        if self.snap_error is not None:
            raise self.snap_error
        return {"Orca": object()}

    def start_live(self) -> None:
        self.seen.append(self._snapshot_state())
        if self.start_error is not None:
            raise self.start_error
        self.state = self.S.LIVE

    def stop_live(self) -> None:
        self.state = self.S.IDLE


@pytest.fixture
def snap_rig(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, monkeypatch: pytest.MonkeyPatch
) -> _Svc:
    svc = _Svc(core, orca, tiger)
    monkeypatch.setattr(_camera_service, "_epi_service", svc)
    SettingsV1.instance().epi.leds[1].percent = 45  # channel 2 (561)
    core.preset = "LED561"
    return svc


def _dark(tiger: TigerFake, orca: FakeOrca, core: TigerCore) -> None:
    assert tiger.ttl == 0 and not any(tiger.leds.values())
    assert tiger.io == tiger.initial_io()
    assert orca.values() == {k: v[0] for k, v in _orca_props().items()}
    assert not any(core.open.values())
    assert tiger.hazards == []


def test_snap_with_the_strobe_off_is_unchanged(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    _camera_service.epi_snap(core)
    assert tiger.commands == [] and orca.writes == []  # no serial, no Orca write
    assert ("setShutterOpen", "LED:L:37:2", True) in core.calls  # the old LED path
    assert ("setShutterOpen", "LED:L:37:2", False) in core.calls


def test_snap_with_the_strobe_on_strobes_the_chosen_channel_and_restores(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    _enable()
    _camera_service.epi_snap(core)
    (during,) = snap_rig.seen
    assert during["ttl"] == 22
    assert during["leds"] == {"X": 0, "Y": 45, "Z": 0, "F": 0}  # 561 only, at 45 %
    assert during["kind"] == "PROGRAMABLE"
    # the LED shutter path is never used for light
    assert not any(c[0] == "setShutterOpen" for c in core.calls)
    assert not any(
        c[:3] == ("setProperty", "LED:L:37:2", "LED Intensity(%)") for c in core.calls
    )
    _dark(tiger, orca, core)
    assert active_session() is None


def test_snap_restores_the_strobe_when_the_snap_fails(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    _enable()
    snap_rig.snap_error = TimeoutError("no frame")
    with pytest.raises(TimeoutError):
        _camera_service.epi_snap(core)
    _dark(tiger, orca, core)


def test_snap_is_refused_without_light_when_the_strobe_cannot_start(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    from pymmcore_gui.epi._mode import EpiModeRefusal

    _enable()
    del orca.props["OUTPUT TRIGGER PERIOD UNITS"]
    with pytest.raises(EpiModeRefusal, match="no property"):
        _camera_service.epi_snap(core)
    assert snap_rig.seen == []  # nothing snapped
    assert tiger.commands == [] and orca.writes == []  # nothing programmed
    # negative control: not a silent fall back to continuous light
    assert not any(c[0] == "setShutterOpen" for c in core.calls)


def test_live_strobes_until_stopped_then_restores(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    _enable()
    _camera_service.epi_start_live(core)
    assert tiger.ttl == 22 and tiger.leds["Y"] == 45
    assert active_session() is not None
    _camera_service.epi_stop_live()
    _dark(tiger, orca, core)
    assert active_session() is None


def test_live_that_ends_on_its_own_restores_the_strobe(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    _enable()
    _camera_service.epi_start_live(core)
    snap_rig.state = snap_rig.S.IDLE
    _camera_service.close_live_led()  # what the service does when Live dies
    _dark(tiger, orca, core)


def test_live_that_fails_to_start_restores_the_strobe(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    _enable()
    snap_rig.start_error = RuntimeError("worker died")
    with pytest.raises(RuntimeError, match="worker died"):
        _camera_service.epi_start_live(core)
    _dark(tiger, orca, core)
    assert _camera_service._live_strobe is None


def test_restore_strobe_stops_live_first_so_the_orca_takes_the_write(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    _enable()
    _camera_service.epi_start_live(core)
    assert _camera_service.restore_strobe("app shutdown") == []
    _dark(tiger, orca, core)
    assert snap_rig.state is snap_rig.S.IDLE
    # negative control: with nothing programmed it does nothing at all
    n = len(tiger.commands)
    assert _camera_service.restore_strobe("again") == []
    assert len(tiger.commands) == n


# ------------------------------------------------- mode exit and app shutdown


def test_leaving_epi_undoes_a_strobe_that_is_still_programmed(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    from pymmcore_gui.epi import _tiger_guard

    _enable()
    session = _session(core, orca)
    session.start()
    session.select_led(2, 45)
    _tiger_guard.exit_epi(
        MagicMock(), _tiger_guard.TigerSnapshot(), restore_state=False
    )
    assert tiger.ttl == 0 and not any(tiger.leds.values())
    assert tiger.io == tiger.initial_io()
    assert orca.values()["OUTPUT TRIGGER KIND[0]"] == "EXPOSURE"
    assert active_session() is None


def test_leaving_epi_without_a_strobe_sends_nothing_to_the_tiger(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca
) -> None:
    from pymmcore_gui.epi import _tiger_guard

    _tiger_guard.exit_epi(core, _tiger_guard.TigerSnapshot(), restore_state=False)
    assert tiger.commands == [] and orca.writes == []


def test_app_shutdown_undoes_the_strobe(
    core: TigerCore, tiger: TigerFake, orca: FakeOrca, snap_rig: _Svc
) -> None:
    from pymmcore_gui import _mmcore_shutdown

    _enable()
    _camera_service.epi_start_live(core)
    _mmcore_shutdown._close_leds(core)  # type: ignore[arg-type]
    _dark(tiger, orca, core)


def test_app_shutdown_without_a_strobe_touches_only_the_led_shutters(
    core: TigerCore, tiger: TigerFake
) -> None:
    from pymmcore_gui import _mmcore_shutdown

    _mmcore_shutdown._close_leds(core)  # type: ignore[arg-type]
    assert tiger.commands == []
    assert ("setShutterOpen", "LED:L:37:1", False) in core.calls


def test_tgled_labels_used_in_these_tests_are_the_card_37_channels() -> None:
    assert TGLED[1] == "LED:L:37:2"
