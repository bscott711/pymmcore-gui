"""Combinations the merge of main (laser guard, shutdown order) and the EPI branch made.

Neither side tested these: the OPM Live action under main's laser guard once the
branch's mode routing is in, which service the guard follows in EPI mode, and
the shutdown order with an EPI camera service present.
"""

from __future__ import annotations

import threading
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock, patch

import pytest
from pymmcore_plus.mda import RunState

from pymmcore_gui import _mmcore_shutdown
from pymmcore_gui._mmcore_shutdown import shutdown_mmcore
from pymmcore_gui._qt.QtCore import QObject, Signal
from pymmcore_gui.actions import core_actions
from pymmcore_gui.actions._core_qaction import QCoreAction
from pymmcore_gui.asi_z_stack import asi_controller, camera_worker_service
from pymmcore_gui.asi_z_stack.camera_worker_service import CameraWorkerServiceState
from pymmcore_gui.epi import _camera_service
from pymmcore_gui.epi._mode import ScopeMode, set_active_controller

if TYPE_CHECKING:
    from collections.abc import Iterator

    from pytestqt.qtbot import QtBot

    from pymmcore_gui._qt.QtWidgets import QApplication

State = CameraWorkerServiceState


class _Ctrl:
    def __init__(self, mode: ScopeMode) -> None:
        self.mode = mode


class _LiveService(QObject):
    """The parts of a camera service that the Live action and its guard use."""

    liveStateChanged = Signal(bool)
    liveErrored = Signal(str)

    def __init__(self, calls: list[str], name: str) -> None:
        super().__init__()
        self._calls = calls
        self._name = name
        self.state = State.IDLE

    def start_live(self) -> None:
        self._calls.append(f"{self._name}.start")
        self.state = State.LIVE
        self.liveStateChanged.emit(True)

    def end_live_by_itself(self) -> None:
        """The drain thread stops: state IDLE, then the Live-ended signal."""
        self.state = State.IDLE
        thread = threading.Thread(target=self.liveStateChanged.emit, args=(False,))
        thread.start()
        thread.join()


@pytest.fixture(autouse=True)
def _reset(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    set_active_controller(None)
    monkeypatch.setattr(core_actions, "_live_lasers_open", False)
    yield
    set_active_controller(None)


@pytest.fixture
def calls(monkeypatch: pytest.MonkeyPatch) -> list[str]:
    calls: list[str] = []
    for name, tag in (
        ("open_selected_lasers", "open"),
        ("close_selected_lasers", "close"),
        ("close_all_lasers", "close_all"),
    ):
        monkeypatch.setattr(asi_controller, name, lambda tag=tag: calls.append(tag))
    return calls


@pytest.fixture
def mmc() -> MagicMock:
    mmc = MagicMock()
    mmc.mda.is_running.return_value = False
    return mmc


def _make_live_action(mmc: MagicMock) -> QCoreAction:
    """A Live action wired like the toolbar's; runs the config-load slot once."""
    action = QCoreAction(mmc)
    action.setCheckable(True)
    core_actions._init_toggle_live(action)
    return action


def _reload(mmc: MagicMock) -> None:
    """Run the slots the action connected to ``systemConfigurationLoaded``."""
    for call in mmc.events.systemConfigurationLoaded.connect.call_args_list:
        call.args[0]()


def test_opm_live_after_a_config_load_follows_the_laser_guard(
    qapp: QApplication,
    qtbot: QtBot,
    calls: list[str],
    mmc: MagicMock,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Creating the Live action and loading a config must not raise (the branch
    removed a function-local import that main's guard line still needs), and in
    OPM mode Live behaves exactly as on main: lasers open for Live and closed
    once when Live ends by itself."""
    opm = _LiveService(calls, "opm")
    monkeypatch.setattr(
        camera_worker_service.CameraWorkerService, "get_active", lambda: opm
    )
    set_active_controller(_Ctrl(ScopeMode.OPM))
    action = _make_live_action(mmc)
    _reload(mmc)  # the config-load slot, as a real load runs it

    core_actions.toggle_live(action, True)
    assert calls == ["open", "opm.start"]
    assert core_actions._live_lasers_open is True

    opm.end_live_by_itself()
    qtbot.waitUntil(lambda: "close_all" in calls)
    qtbot.wait(20)
    assert calls == ["open", "opm.start", "close_all"]
    assert core_actions._live_lasers_open is False
    action.deleteLater()


def test_laser_guard_follows_the_opm_service_also_in_epi_mode(
    qapp: QApplication,
    qtbot: QtBot,
    calls: list[str],
    mmc: MagicMock,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """In EPI mode the button's checked state follows the Orca service, but the
    laser guard must keep following the OPM service: OPM Live ending after a
    mode change still closes its lasers, and an Orca Live ending does not."""
    opm = _LiveService(calls, "opm")
    orca = _LiveService(calls, "orca")
    monkeypatch.setattr(
        camera_worker_service.CameraWorkerService, "get_active", lambda: opm
    )
    monkeypatch.setattr(_camera_service, "active_camera_service", lambda: orca)
    set_active_controller(_Ctrl(ScopeMode.EPI))
    monkeypatch.setattr(core_actions, "_live_lasers_open", True)
    action = _make_live_action(mmc)
    _reload(mmc)

    orca.end_live_by_itself()
    qtbot.wait(50)
    assert calls == []  # the guard does not listen to the Orca service
    assert core_actions._live_lasers_open is True

    opm.end_live_by_itself()
    qtbot.waitUntil(lambda: "close_all" in calls)
    assert calls == ["close_all"]
    assert core_actions._live_lasers_open is False
    action.deleteLater()


class _Mda:
    def __init__(self, calls: list[str]) -> None:
        self._calls = calls
        self.phase = RunState.ACQUIRING

    @property
    def status(self) -> SimpleNamespace:
        return SimpleNamespace(phase=self.phase)

    def cancel(self) -> None:
        self._calls.append("mda.cancel")
        self.phase = RunState.IDLE


class _Core:
    def __init__(self, calls: list[str]) -> None:
        self._calls = calls
        self._live = True
        self.mda = _Mda(calls)

    def isSequenceRunning(self) -> bool:
        return self._live

    def stopSequenceAcquisition(self) -> None:
        self._calls.append("live.stop")
        self._live = False

    def unloadAllDevices(self) -> None:
        self._calls.append("unload")


class _Thread:
    def __init__(self, calls: list[str]) -> None:
        self._calls = calls
        self._alive = True

    def join(self, timeout: float | None = None) -> None:
        self._calls.append("mda.join")
        self._alive = False

    def is_alive(self) -> bool:
        return self._alive


def test_shutdown_order_with_an_epi_service_present() -> None:
    """MDA join, OPM workers, Live stop, lasers, LEDs, EPI service, unload."""
    calls: list[str] = []
    opm_service = SimpleNamespace(
        shutdown=lambda timeout=None: calls.append("opm.shutdown")
    )

    def _epi_shutdown(timeout: Any = None) -> None:
        calls.append("epi.shutdown")

    with (
        patch.object(_mmcore_shutdown, "_close_lasers", lambda: calls.append("lasers")),
        patch.object(_mmcore_shutdown, "_close_leds", lambda mmc: calls.append("leds")),
        patch.object(
            _mmcore_shutdown,
            "_quiesce_background_reads",
            lambda timeout: calls.append("quiesce"),
        ),
        patch.object(_camera_service, "shutdown_epi_service", _epi_shutdown),
    ):
        shutdown_mmcore(
            _Core(calls),  # type: ignore[arg-type]
            mda_thread=_Thread(calls),  # type: ignore[arg-type]
            camera_worker_service=opm_service,  # type: ignore[arg-type]
        )
    assert calls == [
        "mda.cancel",
        "mda.join",
        "opm.shutdown",
        "live.stop",
        "lasers",
        "leds",
        "epi.shutdown",
        "quiesce",
        "unload",
    ]


class _StoppableLiveService(_LiveService):
    """An OPM service whose ``stop_live`` ends Live and emits the Live-ended signal."""

    def stop_live(self) -> None:
        self._calls.append(f"{self._name}.stop")
        self.state = State.IDLE
        self.liveStateChanged.emit(False)


def test_a_refused_epi_entry_after_the_live_stop_still_closes_the_opm_lasers(
    qapp: QApplication,
    qtbot: QtBot,
    calls: list[str],
    mmc: MagicMock,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """EPI-26, pinned: entering EPI stops OPM Live (the preconditions) before the
    Orca-settings check can refuse. On the branch nothing closed the Live lasers
    then; main's laser guard does, through the Live-ended signal. If the guard
    stopped following the OPM service in EPI mode, this fails."""
    from pymmcore_gui.epi._camera_service import NOT_CONFIGURED
    from pymmcore_gui.epi._mode import ModeController
    from test_epi_led import FakeLedCore

    led = FakeLedCore()
    mmc.getLoadedDevicesOfType.side_effect = led.getLoadedDevicesOfType
    mmc.getDeviceLibrary.side_effect = led.getDeviceLibrary
    opm = _StoppableLiveService(calls, "opm")
    monkeypatch.setattr(
        camera_worker_service.CameraWorkerService, "get_active", lambda: opm
    )
    ctrl = ModeController(mmc)  # registers itself: mode OPM
    ctrl.extra_preconditions.append(lambda: NOT_CONFIGURED)
    action = _make_live_action(mmc)
    _reload(mmc)

    core_actions.toggle_live(action, True)
    assert calls == ["open", "opm.start"]
    assert core_actions._live_lasers_open is True

    reason = ctrl.request_mode(ScopeMode.EPI)
    assert reason == NOT_CONFIGURED  # refused after the Live stop
    assert ctrl.mode is ScopeMode.OPM
    assert opm.state is State.IDLE  # Live is stopped ...
    qtbot.waitUntil(lambda: "close_all" in calls)  # ... and its lasers are closed
    assert calls == ["open", "opm.start", "opm.stop", "close_all"]
    assert core_actions._live_lasers_open is False
    assert led.writes() == []  # no LED was touched on the refused entry
    action.deleteLater()
