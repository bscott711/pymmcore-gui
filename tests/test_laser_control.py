from __future__ import annotations

from typing import TYPE_CHECKING, Any, ClassVar

import pytest

from pymmcore_gui.widgets._laser_control import (
    POLL_FAST_MS,
    POLL_SLOW_MS,
    LaserControlWidget,
    config_lines,
    detect_laser_peripherals,
    find_combiner_hubs,
    find_laser_devices,
)

if TYPE_CHECKING:
    from pymmcore_plus import CMMCorePlus
    from pytestqt.qtbot import QtBot

HUB = "Combiner"
L1 = "LBX laser source 1"
L2 = "LCX laser source 2"


class FakeOxxiusCore:
    """The slice of CMMCorePlus the laser panel uses, shaped like OxxiusCombiner."""

    def __init__(self, real: CMMCorePlus, *, loaded_lasers: bool = True) -> None:
        self.events = real.events
        self.mda = real.mda
        self.library: dict[str, str] = {
            HUB: "OxxiusCombiner",
            "Shutter 1": "OxxiusCombiner",
            "Camera": "DemoCamera",
        }
        self.parent = {"Shutter 1": HUB}
        self.installed = [L1, L2, "Shutter 1", "Flip-Mirror 1"]
        self.props: dict[str, dict[str, str]] = {
            HUB: {"Port": "COM5"},
            "Shutter 1": {"State": "0"},
            "Camera": {"Exposure": "10"},
        }
        self.fail_set: set[str] = set()
        self.sets: list[tuple[str, str, Any]] = []
        if loaded_lasers:
            for label in (L1, L2):
                self._add(label)

    def _add(self, label: str) -> None:
        self.library[label] = "OxxiusCombiner"
        self.parent[label] = HUB
        self.props[label] = {
            "Power set point": "20.0",
            "Read Power point": "19.5",
            "Emission": "Off",
        }

    def getLoadedDevices(self) -> list[str]:
        return list(self.library)

    def getDeviceLibrary(self, label: str) -> str:
        return self.library[label]

    def getParentLabel(self, label: str) -> str:
        return self.parent.get(label, "")

    def getDevicePropertyNames(self, label: str) -> list[str]:
        return list(self.props[label])

    def hasPropertyLimits(self, label: str, prop: str) -> bool:
        return prop == "Power set point"

    def getPropertyLowerLimit(self, label: str, prop: str) -> float:
        return 0.0

    def getPropertyUpperLimit(self, label: str, prop: str) -> float:
        return 100.0

    def getProperty(self, label: str, prop: str) -> str:
        return self.props[label][prop]

    def setProperty(self, label: str, prop: str, value: Any) -> None:
        if label in self.fail_set:
            raise RuntimeError("serial timeout")
        self.sets.append((label, prop, value))
        self.props[label][prop] = str(value)

    def getAllowedPropertyValues(self, label: str, prop: str) -> list[str]:
        return ["Off", "On"] if prop == "Emission" else []

    def getInstalledDevices(self, hub: str) -> list[str]:
        return self.installed

    def loadDevice(self, label: str, library: str, name: str) -> None:
        self._add(label)

    def setParentLabel(self, label: str, hub: str) -> None:
        self.parent[label] = hub

    def initializeDevice(self, label: str) -> None:
        pass

    def unloadDevice(self, label: str) -> None:
        self.library.pop(label, None)


@pytest.fixture
def fake(mmcore: CMMCorePlus) -> FakeOxxiusCore:
    return FakeOxxiusCore(mmcore)


def _widget(core: FakeOxxiusCore, qtbot: QtBot) -> LaserControlWidget:
    w = LaserControlWidget(mmcore=core)  # type: ignore[arg-type]
    qtbot.addWidget(w)
    return w


def test_discovery_finds_only_laser_sources(fake: FakeOxxiusCore) -> None:
    infos = find_laser_devices(fake)  # type: ignore[arg-type]
    assert [i.label for i in infos] == [L1, L2]
    assert infos[0].has_limits
    assert (infos[0].minimum, infos[0].maximum) == (0.0, 100.0)
    assert infos[0].has_emission
    assert infos[0].readback_prop == "Read Power point"
    assert find_combiner_hubs(fake) == [HUB]  # type: ignore[arg-type]


def test_demo_core_has_no_lasers_and_shows_hint(
    mmcore: CMMCorePlus, qtbot: QtBot
) -> None:
    w = LaserControlWidget(mmcore=mmcore)
    qtbot.addWidget(w)
    assert w.laser_labels() == []
    assert "No Oxxius" in w._status.text()


def test_rows_show_current_values(fake: FakeOxxiusCore, qtbot: QtBot) -> None:
    w = _widget(fake, qtbot)
    assert list(w.laser_labels()) == [L1, L2]
    row = w._rows[L1]
    assert row.spin.value() == 20.0
    assert row.slider.value() == 200
    assert not row.emission.isChecked()
    assert row.readback.text() == "now 19.5"
    assert fake.sets == []  # opening the panel never writes


def test_spin_edit_writes_power_once(fake: FakeOxxiusCore, qtbot: QtBot) -> None:
    w = _widget(fake, qtbot)
    w._rows[L1].spin.setValue(55.0)
    assert fake.sets == [(L1, "Power set point", 55.0)]
    assert w._rows[L1].slider.value() == 550


def test_slider_release_writes_power(fake: FakeOxxiusCore, qtbot: QtBot) -> None:
    w = _widget(fake, qtbot)
    w._rows[L2].slider.setValue(250)
    assert fake.sets == [(L2, "Power set point", 25.0)]
    assert w._rows[L2].spin.value() == 25.0


def test_emission_toggle_uses_allowed_values(
    fake: FakeOxxiusCore, qtbot: QtBot
) -> None:
    w = _widget(fake, qtbot)
    w._rows[L1].emission.setChecked(True)
    assert fake.sets == [(L1, "Emission", "On")]
    w._rows[L1].emission.setChecked(False)
    assert fake.sets[-1] == (L1, "Emission", "Off")


def test_failed_write_snaps_back_and_reports(
    fake: FakeOxxiusCore, qtbot: QtBot
) -> None:
    w = _widget(fake, qtbot)
    fake.fail_set.add(L1)
    w._rows[L1].spin.setValue(77.0)
    assert w._rows[L1].spin.value() == 20.0
    assert "serial timeout" in w._status.text()


def test_locked_during_mda(fake: FakeOxxiusCore, qtbot: QtBot) -> None:
    w = _widget(fake, qtbot)
    w._on_mda_started()
    assert not w._controls.isEnabled()
    assert "Locked" in w._status.text()
    w._on_mda_finished()
    assert w._controls.isEnabled()
    assert "Locked" not in w._status.text()


def test_detect_loads_laser_peripherals_only(mmcore: CMMCorePlus, qtbot: QtBot) -> None:
    core = FakeOxxiusCore(mmcore, loaded_lasers=False)
    w = _widget(core, qtbot)
    assert w.laser_labels() == []
    w.detect()
    assert list(w.laser_labels()) == [L1, L2]  # not Shutter 1 / Flip-Mirror 1
    text = w._status.text()
    assert f"Device,{L1},OxxiusCombiner,{L1}" in text
    assert f"Parent,{L2},{HUB}" in text


def test_detect_reports_failures(mmcore: CMMCorePlus) -> None:
    core = FakeOxxiusCore(mmcore, loaded_lasers=False)

    def boom(label: str) -> None:
        raise RuntimeError("no response")

    core.initializeDevice = boom  # type: ignore[method-assign]
    loaded, errors = detect_laser_peripherals(core, HUB)  # type: ignore[arg-type]
    assert loaded == []
    assert len(errors) == 2 and "no response" in errors[0]


def test_config_lines() -> None:
    assert config_lines("Combiner", "OxxiusCombiner", ["A laser source 1"]) == (
        "Device,A laser source 1,OxxiusCombiner,A laser source 1\n"
        "Parent,A laser source 1,Combiner"
    )


class FakeLaserBoxxCore(FakeOxxiusCore):
    """Standalone ``Oxxius`` LaserBoxx devices on their own serial ports."""

    PORTS: ClassVar[dict[str, str]] = {"Oxxius 488": "COM7", "Oxxius 561": "COM9"}

    def __init__(self, real: CMMCorePlus) -> None:
        super().__init__(real, loaded_lasers=False)
        self.library = {}
        self.parent = {}
        self.props = {}
        self.setpoint = {"COM7": 42.0, "COM9": 65.0}  # mW, per port
        self.serial: list[str] = []
        self.refuse = False
        self.ok_reply = False  # the 561 LCX answers "OK" instead of "P=<mW>"
        self._answer = ""
        for label, model in (("Oxxius 488", "LBX-488"), ("Oxxius 561", "LCX-561")):
            self.library[label] = "Oxxius"
            self.props[label] = {
                "Power set point (%)": "21.0",
                "Monitored power (mW)": "12.0",
                "Emission": "On",
                "Model": model,
                "Port": self.PORTS[label],
            }

    def getPropertyUpperLimit(self, label: str, prop: str) -> float:
        return 110.0

    def hasPropertyLimits(self, label: str, prop: str) -> bool:
        return prop == "Power set point (%)"

    def setSerialPortCommand(self, port: str, command: str, term: str) -> None:
        self.serial.append(f"{port}:{command}")
        if command == "?sp":
            self._answer = f"{self.setpoint[port]:.1f}"
        elif command.startswith("p "):
            if self.refuse:
                self._answer = "????"
            else:
                self.setpoint[port] = float(command[2:])
                self._answer = "OK" if self.ok_reply else f"P={self.setpoint[port]:.1f}"

    def getSerialPortAnswer(self, port: str, term: str) -> str:
        return self._answer


def test_known_lasers_are_shown_in_mw_with_their_range(
    mmcore: CMMCorePlus, qtbot: QtBot
) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _widget(core, qtbot)
    r488, r561 = w._rows["Oxxius 488"], w._rows["Oxxius 561"]
    assert r488.info.unit == r561.info.unit == "mW"
    assert (r488.spin.minimum(), r488.spin.maximum()) == (0.0, 240.0)
    assert (r561.spin.minimum(), r561.spin.maximum()) == (65.0, 240.0)
    assert r488.spin.value() == 42.0  # the laser's own ?sp, not the percent
    assert r488.readback.text() == "now 12.0 mW"
    assert core.sets == []  # reading never writes a property
    assert all(c.endswith("?sp") for c in core.serial)  # nor a set command


def test_mw_edit_sends_p_command_to_the_laser_port(
    mmcore: CMMCorePlus, qtbot: QtBot
) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _widget(core, qtbot)
    w._rows["Oxxius 488"].spin.setValue(150.0)
    assert core.serial[-1] == "COM7:p 150.0"
    assert core.setpoint["COM7"] == 150.0
    w._rows["Oxxius 561"].slider.setValue(1000)  # top of the range
    assert core.serial[-1] == "COM9:p 240.0"
    assert core.sets == []  # the percent property is never touched


def test_refused_mw_write_snaps_back_and_reports(
    mmcore: CMMCorePlus, qtbot: QtBot
) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _widget(core, qtbot)
    core.refuse = True
    w._rows["Oxxius 488"].spin.setValue(200.0)
    assert w._rows["Oxxius 488"].spin.value() == 42.0
    assert "replied" in w._status.text()


def test_unknown_model_falls_back_to_percent(mmcore: CMMCorePlus, qtbot: QtBot) -> None:
    core = FakeLaserBoxxCore(mmcore)
    core.props["Oxxius 488"]["Model"] = "LBX-999"
    infos = {i.label: i for i in find_laser_devices(core)}  # type: ignore[arg-type]
    assert infos["Oxxius 488"].unit == "%"
    assert infos["Oxxius 488"].port is None


def test_ok_reply_to_a_power_write_is_accepted(
    mmcore: CMMCorePlus, qtbot: QtBot
) -> None:
    core = FakeLaserBoxxCore(mmcore)
    core.ok_reply = True
    w = _widget(core, qtbot)
    w._rows["Oxxius 561"].spin.setValue(83.0)
    assert core.setpoint["COM9"] == 83.0
    assert "replied" not in w._status.text()
    assert w._rows["Oxxius 561"].spin.value() == 83.0


def _shown(core: FakeLaserBoxxCore, qtbot: QtBot) -> LaserControlWidget:
    w = _widget(core, qtbot)
    w.show()
    w._poll_timer.stop()  # the tests step the poller by hand
    return w


def test_poll_follows_the_readback_then_slows_down(
    mmcore: CMMCorePlus, qtbot: QtBot
) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _shown(core, qtbot)
    row = w._rows["Oxxius 561"]
    w._kick_polling()
    assert w._poll_timer.interval() == POLL_FAST_MS
    core.props["Oxxius 561"]["Monitored power (mW)"] = "121.3"  # ramping
    w._poll()
    assert row.readback.text() == "now 121.3 mW (settling)"
    assert w._poll_timer.interval() == POLL_FAST_MS
    core.props["Oxxius 561"]["Monitored power (mW)"] = "83.4"
    w._poll()
    assert row.readback.text() == "now 83.4 mW (settling)"
    for _ in range(3):  # three quiet polls in a row
        assert w._poll_timer.interval() == POLL_FAST_MS
        w._poll()
    assert row.readback.text() == "now 83.4 mW"
    assert w._poll_timer.interval() == POLL_SLOW_MS
    core.props["Oxxius 561"]["Monitored power (mW)"] = "100.0"  # moves again
    w._poll()
    assert w._poll_timer.interval() == POLL_FAST_MS


def test_a_write_restarts_fast_polling(mmcore: CMMCorePlus, qtbot: QtBot) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _shown(core, qtbot)
    for _ in range(4):
        w._poll()
    assert w._poll_timer.interval() == POLL_SLOW_MS
    w._rows["Oxxius 488"].spin.setValue(100.0)
    assert w._poll_timer.interval() == POLL_FAST_MS
    assert w._poll_timer.isActive()


def test_polling_only_reads(mmcore: CMMCorePlus, qtbot: QtBot) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _shown(core, qtbot)
    before = (list(core.serial), list(core.sets))
    spin = w._rows["Oxxius 488"].spin.value()
    for _ in range(5):
        w._poll()
    assert (core.serial, core.sets) == before
    assert w._rows["Oxxius 488"].spin.value() == spin


def test_polling_pauses_during_an_mda_and_when_hidden(
    mmcore: CMMCorePlus, qtbot: QtBot
) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _shown(core, qtbot)
    w._on_mda_started()
    assert not w._poll_timer.isActive()
    w._poll()  # a stray tick during the run does nothing
    assert not w._poll_timer.isActive()
    w._on_mda_finished()
    assert w._poll_timer.isActive()
    w._poll_timer.stop()
    w.hide()
    core.props["Oxxius 561"]["Monitored power (mW)"] = "200.0"
    w._poll()  # hidden: no reading, only a slow re-check
    assert w._rows["Oxxius 561"].readback.text() == "now 12.0 mW"
    assert w._poll_timer.interval() == POLL_SLOW_MS
