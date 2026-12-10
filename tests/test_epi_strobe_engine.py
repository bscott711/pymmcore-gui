# ruff: noqa: F811  (fixtures imported from test_epi_engine are used by name)
"""EPI stroboscopic illumination in the MDA engine: per-event light, restore, metadata.

Reuses the engine test rig (a ``MagicMock`` main core, an Orca service on a mock
pool) and wires the main core's serial hub to ``test_epi_strobe``'s ``TigerFake``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

import pytest

from pymmcore_gui import _exceptions
from pymmcore_gui._settings import SettingsV1
from pymmcore_gui.epi import _strobe
from pymmcore_gui.epi._engine import EpiMDAEngine, EpiSequenceRefused
from pymmcore_gui.epi._strobe import CELL_DELAY, active_session
from pymmcore_gui.epi._tiger_guard import EPI_CHANNEL_GROUP
from test_epi_engine import (  # noqa: F401  (fixtures)
    ORCA,
    Rig,
    _run,
    _seq,
    _stock_summary,
    epi_mode,
    owner,
    pool,
    svc,
)
from test_epi_strobe import (
    FakeOrca,
    TigerCore,
    TigerFake,
    _orca_props,
)

if TYPE_CHECKING:
    from collections.abc import Iterator
    from unittest.mock import MagicMock

    from pymmcore_gui.epi._camera_service import EpiCameraWorkerService


@pytest.fixture(autouse=True)
def _strobe_reset(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    monkeypatch.setattr(_strobe, "_SERIAL_SETTLE_S", 0.0)
    monkeypatch.setattr(_strobe, "_active", None)
    yield


@pytest.fixture(autouse=True)
def _plogic_wiring(settings: Any) -> None:
    """These tests cover the PLogic wiring; the direct wiring has its own below."""
    settings.epi.strobe.wiring = "plogic"


@pytest.fixture
def notices(monkeypatch: pytest.MonkeyPatch) -> list[BaseException]:
    seen: list[BaseException] = []
    monkeypatch.setattr(
        _exceptions, "report_background_exception", lambda exc, _where: seen.append(exc)
    )
    return seen


class Bench:
    """The rig, the Tiger fake and the Orca fake, wired together."""

    def __init__(self, pool: MagicMock, firmware: float | None = 3.45) -> None:
        self.tiger = TigerFake(firmware)
        self.orca = FakeOrca()
        self.rig = Rig()
        self.led = TigerCore(self.tiger)
        self.rig.led = self.led
        core = self.rig.core
        core.getLoadedDevices.return_value = [
            *core.getLoadedDevices.return_value,
            "TigerCommHub",
        ]
        core.getLoadedDevicesOfType.side_effect = self.led.getLoadedDevicesOfType
        core.getDeviceLibrary.side_effect = self.led.getDeviceLibrary
        core.setShutterOpen.side_effect = self.led.setShutterOpen
        core.setProperty.side_effect = self.led.setProperty
        core.hasProperty.side_effect = self.led.hasProperty
        core.getProperty.side_effect = self._get_property
        pool.get_properties.side_effect = lambda _l, names, timeout=None: (
            self.orca.read_orca_properties(names)
        )
        pool.set_properties.side_effect = lambda _l, values, timeout=None: (
            self.orca.write_orca_properties(values)
        )
        #: what the world looked like each time the Orca was armed
        self.at_arm: list[dict[str, Any]] = []

        def arm(*_a: Any, **_k: Any) -> None:
            self.at_arm.append(
                {
                    "ttl": self.tiger.ttl,
                    "leds": dict(self.tiger.leds),
                    "kind": self.orca.values()["OUTPUT TRIGGER KIND[0]"],
                    "delay_ticks": self.tiger.cells[CELL_DELAY]["Z"],
                    "shutters_open": any(self.led.open.values()),
                }
            )

        pool.arm_all.side_effect = arm

    def _get_property(self, dev: str, prop: str) -> str:
        if prop in (
            "SerialResponse",
            "OnlySendSerialCommandOnChange",
            "FirmwareVersion",
        ):
            return self.led.getProperty(dev, prop)
        return self.rig._get_property(dev, prop)

    def assert_dark_and_restored(self) -> None:
        t = self.tiger
        assert t.ttl == 0 and not any(t.leds.values())
        assert t.io == t.initial_io()
        assert self.orca.values() == {k: v[0] for k, v in _orca_props().items()}
        assert not any(self.led.open.values())
        assert t.hazards == []
        assert active_session() is None


@pytest.fixture
def bench(pool: MagicMock, svc: EpiCameraWorkerService, epi_mode: None) -> Bench:
    svc._roi[ORCA] = (0, 0, 2048, 2048)  # the readout model assumes the full frame
    return Bench(pool)


def _two_channel_seq(loops: int = 2, exposures: tuple[float, float] = (20, 20)) -> Any:
    return _seq(
        loops=loops,
        channels=[
            {"config": "LED488", "group": EPI_CHANNEL_GROUP, "exposure": exposures[0]},
            {"config": "LED561", "group": EPI_CHANNEL_GROUP, "exposure": exposures[1]},
        ],
    )


def test_a_run_with_the_strobe_off_is_unchanged(bench: Bench) -> None:
    summary, frames = _run(EpiMDAEngine(bench.rig.core), _seq())
    assert bench.tiger.commands == [] and bench.orca.writes == []
    assert "strobe" not in summary["extra"]["epi"]
    assert all("strobe" not in m["extra"]["epi"] for _i, _e, m in frames)
    # the continuous-LED path: the shutter opened for the exposure
    assert ("setShutterOpen", "LED:L:37:1", True) in bench.led.calls
    assert [m["hardware_triggered"] for _i, _e, m in frames] == [False, False]


def test_a_strobed_run_lights_one_channel_per_event_and_restores(
    bench: Bench,
) -> None:
    s = SettingsV1.instance().epi
    s.strobe.enabled = True
    s.leds[0].percent = 30
    s.leds[1].percent = 45
    summary, frames = _run(EpiMDAEngine(bench.rig.core), _two_channel_seq(loops=2))
    assert len(frames) == 4
    # at every arm: TTL mode 22, the Orca output programmable, only this event's
    # channel non-zero, and no LED shutter opened for light
    assert [a["ttl"] for a in bench.at_arm] == [22] * 4
    assert [a["kind"] for a in bench.at_arm] == ["PROGRAMABLE"] * 4
    assert [a["leds"] for a in bench.at_arm] == [
        {"X": 30, "Y": 0, "Z": 0, "F": 0},
        {"X": 0, "Y": 45, "Z": 0, "F": 0},
        {"X": 30, "Y": 0, "Z": 0, "F": 0},
        {"X": 0, "Y": 45, "Z": 0, "F": 0},
    ]
    assert not any(a["shutters_open"] for a in bench.at_arm)
    assert not any(c[0] == "setShutterOpen" and c[2] is True for c in bench.led.calls)
    # programmed once per run, not per event
    assert bench.tiger.commands.count("37TTL X=22") == 1
    assert len(bench.orca.writes) == 2  # program, then restore
    bench.assert_dark_and_restored()
    assert bench.tiger.owned_violations() == []
    # metadata: the settings actually applied, in the summary and on each frame
    applied = summary["extra"]["epi"]["strobe"]
    assert applied["ttl_mode"] == 22 and applied["tgled_firmware"] == 3.45
    assert applied["width_ms"] == 1.0 and applied["orca_output"] == 0
    for _i, _e, meta in frames:
        got = meta["extra"]["epi"]["strobe"]
        assert got["ttl_mode"] == 22 and got["width_ms"] == 1.0
        assert got["readout_source"] == "camera ReadoutTime"
        assert got["window_ms"] == pytest.approx(20 - 9.8)
        assert got["delay_ms"] == 4.5  # centred: (10.2 - 1) / 2 floored to a tick
        assert ORCA == meta["camera_device"]


def test_the_auto_delay_follows_each_events_exposure(bench: Bench) -> None:
    SettingsV1.instance().epi.strobe.enabled = True
    _summary, frames = _run(
        EpiMDAEngine(bench.rig.core), _two_channel_seq(loops=1, exposures=(20, 12))
    )
    delays = [m["extra"]["epi"]["strobe"]["delay_ms"] for _i, _e, m in frames]
    assert delays == [4.5, 0.5]  # window 10.2 ms, then 2.2 ms
    assert [a["delay_ticks"] for a in bench.at_arm] == [18, 2]
    # negative control: with a fixed delay both events use it
    bench.tiger.commands.clear()
    s = SettingsV1.instance().epi.strobe
    s.auto_delay, s.delay_ms = False, 2.0
    _s2, frames2 = _run(
        EpiMDAEngine(bench.rig.core), _two_channel_seq(loops=1, exposures=(20, 12))
    )
    assert [m["extra"]["epi"]["strobe"]["delay_ms"] for _i, _e, m in frames2] == [
        2.0,
        2.0,
    ]


def test_a_failing_frame_still_restores_everything(
    bench: Bench, pool: MagicMock
) -> None:
    SettingsV1.instance().epi.strobe.enabled = True
    pool.iter_frames.side_effect = TimeoutError("no frame")
    with pytest.raises(TimeoutError):
        _run(EpiMDAEngine(bench.rig.core), _seq())
    bench.assert_dark_and_restored()


def test_a_strobe_that_cannot_start_ends_the_run_without_light(bench: Bench) -> None:
    SettingsV1.instance().epi.strobe.enabled = True
    del bench.orca.props["OUTPUT TRIGGER PERIOD UNITS"]
    with pytest.raises(_strobe.StrobeUnavailable):
        _run(EpiMDAEngine(bench.rig.core), _seq())
    assert bench.tiger.commands == []  # nothing programmed
    assert not any(c[0] == "setShutterOpen" and c[2] is True for c in bench.led.calls)
    assert active_session() is None


def test_setup_refuses_a_strobe_run_on_firmware_too_old_for_ttl(
    pool: MagicMock, svc: EpiCameraWorkerService, epi_mode: None
) -> None:
    b = Bench(pool, firmware=3.0)
    SettingsV1.instance().epi.strobe.enabled = True
    with pytest.raises(EpiSequenceRefused, match="too old"):
        EpiMDAEngine(b.rig.core).setup_sequence(_seq())
    assert b.tiger.commands == [] and b.orca.writes == []


def test_a_failed_dark_write_between_events_is_one_notice_and_the_run_goes_on(
    bench: Bench, notices: list[BaseException], monkeypatch: pytest.MonkeyPatch
) -> None:
    SettingsV1.instance().epi.strobe.enabled = True

    def boom(self: Any) -> None:
        raise _strobe.StrobeHardwareError("serial error")

    monkeypatch.setattr(_strobe.StrobeSession, "dark", boom)
    _summary, frames = _run(EpiMDAEngine(bench.rig.core), _seq(loops=3))
    assert len(frames) == 3  # the run was not stopped
    assert len(notices) == 1 and "TGLED percents" in str(notices[0])
    assert notices[0].persistent_notice is True  # type: ignore[attr-defined]
    bench.assert_dark_and_restored()  # teardown still zeroed the percents


# ------------------------------------------------------------- direct wiring


def _plogic_cmds(tiger: TigerFake) -> list[str]:
    """Every command that reached the PLogic (its address prefix or the pointer)."""
    return [c for c in tiger.commands if c.startswith(("36", "M E="))]


def test_a_direct_strobed_run_sends_no_plogic_and_times_the_orca(bench: Bench) -> None:
    s = SettingsV1.instance().epi
    s.strobe.enabled = True
    s.strobe.wiring = "direct"
    s.leds[0].percent = 30
    s.leds[1].percent = 45
    summary, frames = _run(EpiMDAEngine(bench.rig.core), _two_channel_seq(loops=2))
    assert len(frames) == 4
    assert _plogic_cmds(bench.tiger) == []  # nothing for the PLogic, ever
    assert [a["ttl"] for a in bench.at_arm] == [22] * 4
    assert [a["kind"] for a in bench.at_arm] == ["PROGRAMABLE"] * 4
    assert bench.tiger.commands.count("37TTL X=22") == 1
    assert len(bench.orca.writes) == 2  # program, then restore
    program = dict(bench.orca.writes[0])
    assert program["OUTPUT TRIGGER PERIOD[0]"] == "1"  # the width
    assert program["OUTPUT TRIGGER DELAY[0]"] == "4.6"  # (10.2 - 1) / 2
    bench.assert_dark_and_restored()
    applied = summary["extra"]["epi"]["strobe"]
    assert applied["wiring"] == "direct" and applied["ttl_mode"] == 22
    assert applied["orca_delay_ms"] == 4.6 and applied["orca_period_ms"] == 1.0
    for key in ("plogic_cells", "plogic_bnc_in", "plogic_bnc_out", "tick_ms"):
        assert key not in applied
    for _i, _e, meta in frames:
        assert meta["extra"]["epi"]["strobe"]["wiring"] == "direct"


def test_a_direct_run_rewrites_the_orca_delay_when_the_exposure_changes(
    bench: Bench,
) -> None:
    s = SettingsV1.instance().epi.strobe
    s.enabled, s.wiring = True, "direct"
    _summary, frames = _run(
        EpiMDAEngine(bench.rig.core), _two_channel_seq(loops=1, exposures=(20, 12))
    )
    delays = [m["extra"]["epi"]["strobe"]["delay_ms"] for _i, _e, m in frames]
    assert delays == [4.6, 0.6]  # window 10.2 ms, then 2.2 ms
    # program, one re-timing (delay and period only), restore
    assert len(bench.orca.writes) == 3
    assert dict(bench.orca.writes[1]) == {
        "OUTPUT TRIGGER DELAY[0]": "0.6",
        "OUTPUT TRIGGER PERIOD[0]": "1",
    }
    assert _plogic_cmds(bench.tiger) == []
    bench.assert_dark_and_restored()
