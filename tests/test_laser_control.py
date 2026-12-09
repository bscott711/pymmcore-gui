from __future__ import annotations

from typing import TYPE_CHECKING, Any

import pytest

from pymmcore_gui.widgets._laser_control import (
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
    """Standalone ``Oxxius`` LaserBoxx devices: percent set point plus a Model."""

    def __init__(self, real: CMMCorePlus) -> None:
        super().__init__(real, loaded_lasers=False)
        self.library = {}
        self.parent = {}
        self.props = {}
        for label, model in (("Oxxius 488", "LBX-488"), ("Oxxius 561", "LCX-561")):
            self.library[label] = "Oxxius"
            self.props[label] = {
                "Power set point (%)": "50.0000",
                "Monitored power (mW)": "12.0",
                "Emission": "On",
                "Model": model,
            }

    def getPropertyUpperLimit(self, label: str, prop: str) -> float:
        return 110.0

    def hasPropertyLimits(self, label: str, prop: str) -> bool:
        return prop == "Power set point (%)"


def test_rated_lasers_are_shown_in_mw(mmcore: CMMCorePlus, qtbot: QtBot) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _widget(core, qtbot)
    r488, r561 = w._rows["Oxxius 488"], w._rows["Oxxius 561"]
    assert r488.info.unit == "mW"
    # 110 % (the adapter's limit) of the 200 mW nominal rating
    assert (r488.spin.minimum(), r488.spin.maximum()) == (0.0, pytest.approx(220.0))
    assert r488.spin.value() == 100.0  # 50 % of 200 mW
    assert r488.readback.text() == "now 12.0 mW"
    assert r561.info.unit == "%"  # LCX percent mapping unverified: stays percent
    assert core.sets == []


def test_mw_edit_is_written_as_percent_of_rating(
    mmcore: CMMCorePlus, qtbot: QtBot
) -> None:
    core = FakeLaserBoxxCore(mmcore)
    w = _widget(core, qtbot)
    w._rows["Oxxius 488"].spin.setValue(50.0)  # 50 of 200 mW = 25 %
    assert core.sets == [("Oxxius 488", "Power set point (%)", pytest.approx(25.0))]
    w._rows["Oxxius 488"].slider.setValue(1000)  # slider top = 110 %
    assert core.sets[-1] == ("Oxxius 488", "Power set point (%)", pytest.approx(110.0))


def test_unknown_model_falls_back_to_percent(mmcore: CMMCorePlus, qtbot: QtBot) -> None:
    core = FakeLaserBoxxCore(mmcore)
    core.props["Oxxius 488"]["Model"] = "LBX-999"
    infos = {i.label: i for i in find_laser_devices(core)}  # type: ignore[arg-type]
    assert infos["Oxxius 488"].unit == "%"
