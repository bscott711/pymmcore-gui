"""Laser outputs around worker-camera Snap and Live (core_actions).

Snap must not touch a laser output while an MDA holds the cameras, and the
laser(s) opened for Live must be closed once however Live ends, except when an
MDA took the cameras over.
"""

from __future__ import annotations

import threading
from typing import TYPE_CHECKING, Any, cast
from unittest.mock import MagicMock

import numpy as np
import pytest

from pymmcore_gui._qt.QtCore import QObject, Signal
from pymmcore_gui.actions import core_actions
from pymmcore_gui.actions._core_qaction import QCoreAction
from pymmcore_gui.asi_z_stack import asi_controller, camera_worker_service
from pymmcore_gui.asi_z_stack.camera_worker_service import (
    CameraWorkerService,
    CameraWorkerServiceState,
)
from pymmcore_gui.widgets._crisp_widget import snap_for_crispy

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator

    from pytestqt.qtbot import QtBot

    from pymmcore_gui._qt.QtWidgets import QApplication

State = CameraWorkerServiceState


class FakeService(QObject):
    """The parts of CameraWorkerService that Snap and Live use."""

    liveStateChanged = Signal(bool)
    liveErrored = Signal(str)

    def __init__(self, calls: list[str]) -> None:
        super().__init__()
        self.calls = calls
        self.state = State.IDLE
        self.start_error: BaseException | None = None
        self.snap_error: BaseException | None = None

    def check_workers_alive(self) -> None:
        self.calls.append("check")

    def snap(self) -> dict[str, np.ndarray]:
        self.calls.append("snap")
        if self.snap_error is not None:
            raise self.snap_error
        return {"Camera-1": np.zeros((2, 2))}

    def start_live(self) -> None:
        self.calls.append("start")
        if self.start_error is not None:
            raise self.start_error
        self.state = State.LIVE
        self.liveStateChanged.emit(True)

    def stop_live(self) -> None:
        # Like the real service: the drain thread emits Live-ended on its way out.
        self.calls.append("stop")
        self.state = State.IDLE
        _emit_from_thread(self.liveStateChanged, False)


def _emit_from_thread(signal: Any, *args: object) -> None:
    """Emit *signal* from a plain thread, as the service's drain thread does."""
    thread = threading.Thread(target=signal.emit, args=args)
    thread.start()
    thread.join()


@pytest.fixture
def calls(monkeypatch: pytest.MonkeyPatch) -> list[str]:
    calls: list[str] = []
    for name, tag in (
        ("open_selected_lasers", "open"),
        ("close_selected_lasers", "close"),
        ("close_all_lasers", "close_all"),
    ):
        monkeypatch.setattr(asi_controller, name, lambda tag=tag: calls.append(tag))
    monkeypatch.setattr(core_actions, "_live_lasers_open", False)
    return calls


@pytest.fixture
def active(monkeypatch: pytest.MonkeyPatch) -> Callable[[object], None]:
    """Set what ``CameraWorkerService.get_active()`` returns."""

    def _set(svc: object) -> None:
        monkeypatch.setattr(
            camera_worker_service.CameraWorkerService, "get_active", lambda: svc
        )

    return _set


@pytest.fixture
def real_service(qapp: QApplication) -> Iterator[CameraWorkerService]:
    """A real, poolless service whose state a test sets."""
    svc = CameraWorkerService()
    yield svc
    svc.deleteLater()


@pytest.fixture
def mmc() -> MagicMock:
    mmc = MagicMock()
    mmc.mda.is_running.return_value = False
    return mmc


@pytest.fixture
def live_action(
    qapp: QApplication, mmc: MagicMock, active: Callable[[object], None]
) -> Iterator[QCoreAction]:
    """A Live action wired like the toolbar's (on_created run, no icon)."""
    active(None)
    action = QCoreAction(mmc)
    action.setCheckable(True)
    core_actions._init_toggle_live(action)
    yield action
    action.deleteLater()


def _reload(mmc: MagicMock) -> None:
    """Run the action's systemConfigurationLoaded slot (follows get_active)."""
    for call in mmc.events.systemConfigurationLoaded.connect.call_args_list:
        call.args[0]()


def _refusal(svc: CameraWorkerService) -> tuple[type[BaseException], str]:
    with pytest.raises(Exception) as info:
        svc.snap()
    return info.type, str(info.value)


def _mda_refusal(svc: CameraWorkerService) -> tuple[type[BaseException], str]:
    """What the real service raises for a Snap while it holds an MDA."""
    state = svc._state
    svc._state = State.MDA
    try:
        return _refusal(svc)
    finally:
        svc._state = state


def _snap_action(mmc: MagicMock) -> QCoreAction:
    """A Snap action stand-in whose core is *mmc*."""
    action = MagicMock()
    action.mmc = mmc
    return cast("QCoreAction", action)


# ----------------------------------------------------------------- Snap


def test_snap_during_mda_touches_no_laser(
    calls: list[str], active: Callable[[object], None], real_service: Any
) -> None:
    real_service._state = State.MDA
    expected = _refusal(real_service)
    active(real_service)
    action = cast("QCoreAction", MagicMock())
    with pytest.raises(expected[0]) as info:
        core_actions.snap_image(action, False)
    assert str(info.value) == expected[1] == "Cannot Snap while an MDA is running."
    assert calls == []


def test_snap_while_spawning_touches_no_laser(
    calls: list[str], active: Callable[[object], None], real_service: Any
) -> None:
    real_service._state = State.SPAWNING
    expected = _refusal(real_service)
    active(real_service)
    with pytest.raises(expected[0], match=expected[1]):
        core_actions.snap_image(cast("QCoreAction", MagicMock()), False)
    assert calls == []


def test_crispy_snap_during_mda_touches_no_laser(
    calls: list[str], active: Callable[[object], None], real_service: Any
) -> None:
    real_service._state = State.MDA
    expected = _refusal(real_service)
    active(real_service)
    with pytest.raises(expected[0]) as info:
        snap_for_crispy(MagicMock())
    assert str(info.value) == expected[1]
    assert calls == []


def test_snap_during_mda_checks_workers_first(
    calls: list[str], active: Callable[[object], None]
) -> None:
    svc = FakeService(calls)
    svc.state = State.MDA
    active(svc)
    with pytest.raises(RuntimeError, match="while an MDA is running"):
        core_actions.snap_image(cast("QCoreAction", MagicMock()), False)
    assert calls == ["check"]  # like CameraWorkerService.snap, no laser


@pytest.mark.parametrize("state", [State.IDLE, State.LIVE])
def test_snap_after_the_run_click_touches_no_laser(
    calls: list[str],
    active: Callable[[object], None],
    real_service: Any,
    mmc: MagicMock,
    state: CameraWorkerServiceState,
) -> None:
    # The runner runs from the Run click; the service turns MDA only at the
    # first event, so during setup_sequence it is still IDLE (or LIVE).
    expected = _mda_refusal(real_service)
    real_service._state = state
    mmc.mda.is_running.return_value = True
    active(real_service)
    with pytest.raises(expected[0]) as info:
        core_actions.snap_image(_snap_action(mmc), False)
    assert str(info.value) == expected[1] == "Cannot Snap while an MDA is running."
    assert calls == []


def test_crispy_snap_after_the_run_click_touches_no_laser(
    calls: list[str],
    active: Callable[[object], None],
    real_service: Any,
    mmc: MagicMock,
) -> None:
    expected = _mda_refusal(real_service)
    real_service._state = State.IDLE
    mmc.mda.is_running.return_value = True
    active(real_service)
    with pytest.raises(expected[0]) as info:
        snap_for_crispy(mmc)
    assert str(info.value) == expected[1]
    assert calls == []


def test_a_failing_mda_check_does_not_block_snap(
    calls: list[str],
    active: Callable[[object], None],
    mmc: MagicMock,
    qapp: QApplication,
) -> None:
    mmc.mda.is_running.side_effect = RuntimeError("runner gone")
    active(FakeService(calls))
    core_actions.snap_image(_snap_action(mmc), False)
    assert calls == ["open", "snap", "close"]

    calls.clear()
    assert list(snap_for_crispy(mmc)) == ["Camera-1"]
    assert calls == ["open", "snap", "close"]


def test_idle_snap_opens_snaps_closes(
    calls: list[str],
    active: Callable[[object], None],
    mmc: MagicMock,
    qapp: QApplication,
) -> None:
    svc = FakeService(calls)
    active(svc)
    core_actions.snap_image(_snap_action(mmc), False)
    assert calls == ["open", "snap", "close"]

    calls.clear()
    svc.snap_error = RuntimeError("worker timed out")
    with pytest.raises(RuntimeError, match="worker timed out"):
        core_actions.snap_image(_snap_action(mmc), False)
    assert calls == ["open", "snap", "close"]


# ----------------------------------------------------------------- Live


def test_failed_live_start_closes_the_lasers(
    calls: list[str], live_action: QCoreAction, active: Callable[[object], None]
) -> None:
    svc = FakeService(calls)
    svc.start_error = RuntimeError("arm timed out")
    active(svc)
    with pytest.raises(RuntimeError, match="arm timed out"):
        core_actions.toggle_live(live_action, True)
    assert calls == ["open", "start", "close_all"]
    assert core_actions._live_lasers_open is False


def test_live_ending_on_its_own_closes_once(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    svc = FakeService(calls)
    active(svc)
    _reload(mmc)
    closed_on: list[threading.Thread] = []

    def _close_all() -> None:
        calls.append("close_all")
        closed_on.append(threading.current_thread())

    monkeypatch.setattr(asi_controller, "close_all_lasers", _close_all)
    core_actions.toggle_live(live_action, True)
    assert calls == ["open", "start"]

    # The drain thread fails: state back to IDLE, then both signals.
    svc.state = State.IDLE
    _emit_from_thread(svc.liveErrored, "stalled")
    _emit_from_thread(svc.liveStateChanged, False)
    qtbot.waitUntil(lambda: "close_all" in calls)
    qtbot.wait(20)
    assert calls == ["open", "start", "close_all"]
    assert closed_on == [threading.main_thread()]  # queued onto the GUI thread
    assert not live_action.isChecked()


def test_toolbar_stop_closes_exactly_once(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
) -> None:
    svc = FakeService(calls)
    active(svc)
    _reload(mmc)
    core_actions.toggle_live(live_action, True)
    core_actions.toggle_live(live_action, False)
    qtbot.wait(20)  # deliver the queued Live-ended signal
    assert calls == ["open", "start", "stop", "close_all"]


def test_restarted_live_keeps_its_lasers(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
) -> None:
    svc = FakeService(calls)
    active(svc)
    _reload(mmc)
    core_actions.toggle_live(live_action, True)
    # The camera crop toggled during Live: stop and start in one GUI call, so
    # the queued Live-ended slot runs while Live is on again.
    svc.stop_live()
    svc.start_live()
    qtbot.wait(20)
    assert calls == ["open", "start", "stop", "start"]
    assert core_actions._live_lasers_open is True


def test_live_ended_by_shutdown_sends_nothing(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
) -> None:
    svc = FakeService(calls)
    active(svc)
    _reload(mmc)
    core_actions.toggle_live(live_action, True)
    # App exit: shutdown() stopped Live, shutdown_mmcore closed the lasers and
    # unloaded the devices before the queued Live-ended slot runs.
    svc.state = State.INACTIVE
    _emit_from_thread(svc.liveStateChanged, False)
    qtbot.wait(20)
    assert calls == ["open", "start"]
    assert core_actions._live_lasers_open is False


def test_mda_takeover_leaves_the_lasers_alone(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
) -> None:
    svc = FakeService(calls)
    active(svc)
    _reload(mmc)
    core_actions.toggle_live(live_action, True)
    svc.state = State.MDA  # acquire_for_mda stopped Live
    _emit_from_thread(svc.liveStateChanged, False)
    qtbot.wait(20)
    assert calls == ["open", "start"]
    assert core_actions._live_lasers_open is False


def test_mda_running_before_the_service_flips_leaves_the_lasers_alone(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
) -> None:
    svc = FakeService(calls)
    active(svc)
    _reload(mmc)
    core_actions.toggle_live(live_action, True)
    svc.state = State.IDLE  # acquire_for_mda has not set MDA yet
    mmc.mda.is_running.return_value = True
    _emit_from_thread(svc.liveStateChanged, False)
    qtbot.wait(20)
    assert calls == ["open", "start"]


def test_snap_from_live_hands_the_lasers_to_the_snap(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
) -> None:
    svc = FakeService(calls)
    active(svc)
    _reload(mmc)
    core_actions.toggle_live(live_action, True)
    core_actions.snap_image(_snap_action(mmc), False)
    svc.state = State.IDLE  # the Snap stopped Live
    _emit_from_thread(svc.liveStateChanged, False)
    qtbot.wait(20)
    assert calls == ["open", "start", "open", "snap", "close"]


def test_replaced_service_is_followed(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
) -> None:
    old = FakeService(calls)
    active(old)
    _reload(mmc)
    core_actions.toggle_live(live_action, True)

    new = FakeService(calls)
    active(new)
    _reload(mmc)  # config reload: the action now follows the new service
    old.state = State.IDLE
    _emit_from_thread(old.liveStateChanged, False)
    qtbot.wait(20)
    assert calls == ["open", "start"]

    _emit_from_thread(new.liveStateChanged, False)
    qtbot.waitUntil(lambda: "close_all" in calls)
    assert calls == ["open", "start", "close_all"]


def test_reload_closes_the_live_lasers(
    calls: list[str], monkeypatch: pytest.MonkeyPatch, mmc: MagicMock
) -> None:
    monkeypatch.setattr(CameraWorkerService, "prepare_for_reload", lambda mmc: None)
    assert core_actions._prepare_for_reload(mmc) is True
    assert calls == []  # Live did not open any laser
    monkeypatch.setattr(core_actions, "_live_lasers_open", True)
    assert core_actions._prepare_for_reload(mmc) is True
    assert calls == ["close_all"]
    assert core_actions._live_lasers_open is False


def test_a_failed_close_is_reported_not_raised(
    calls: list[str],
    live_action: QCoreAction,
    active: Callable[[object], None],
    mmc: MagicMock,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from pymmcore_gui import _exceptions

    reported: list[BaseException] = []
    monkeypatch.setattr(
        _exceptions,
        "report_background_exception",
        lambda exc, context="": reported.append(exc),
    )
    svc = FakeService(calls)
    active(svc)
    _reload(mmc)
    core_actions.toggle_live(live_action, True)

    def _fail() -> None:
        raise OSError("serial port gone")

    monkeypatch.setattr(asi_controller, "close_all_lasers", _fail)
    svc.state = State.IDLE
    _emit_from_thread(svc.liveStateChanged, False)
    qtbot.waitUntil(lambda: bool(reported))
    (err,) = reported
    assert isinstance(err, core_actions.LiveLasersNotClosedError)
    assert _exceptions.is_persistent_notice(err)
    assert isinstance(err.__cause__, OSError)
