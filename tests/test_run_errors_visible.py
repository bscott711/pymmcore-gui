"""Run-ending and startup errors stay visible, and the error bookkeeping is bounded.

Covers roadmap item 8 (GUI-04, GUI-02, GUI-05, GUI-07, GUI-13).
"""

from __future__ import annotations

import gc
import importlib.metadata
import logging
import threading
import time
import weakref
from typing import TYPE_CHECKING, Any

import pytest
from pymmcore_plus import CMMCorePlus
from pymmcore_plus.mda import FinishReason
from useq import MDAEvent, MDASequence

from pymmcore_gui import _app, _exceptions, _main_window
from pymmcore_gui._exceptions import (
    EXCEPTION_LOG,
    EXCEPTION_LOG_MAX,
    LoggedException,
    find_logged,
    record_exception,
)
from pymmcore_gui._mmcore_shutdown import _LAST_MDA_THREAD_ATTR
from pymmcore_gui._notification_manager import NotificationManager
from pymmcore_gui._qt.QtWidgets import QApplication, QWidget
from pymmcore_gui.actions import WidgetAction
from pymmcore_gui.epi._engine import EpiSequenceRefused
from pymmcore_gui.widgets._exception_log import ExceptionLog
from pymmcore_gui.widgets.image_preview._preview_base import ImagePreviewBase

if TYPE_CHECKING:
    from collections.abc import Iterator

    from pytestqt.qtbot import QtBot

_DELAY_MS = 40  # stands in for _ERRORED_RUN_NOTICE_DELAY_MS


_MMQ_APP: list[QApplication] = []  # keeps the app this module creates alive


@pytest.fixture(scope="session", autouse=True)
def _mmq_app() -> None:
    """Make sure the app is an ``MMQApplication`` (it has ``exceptionRaised``).

    The repo conftest asks for one through ``qapp_cls``; an older pytest-qt ignores
    that and creates a plain ``QApplication``, which cannot carry these notices.
    """
    app = QApplication.instance()
    if app is None:
        _MMQ_APP.append(_app.MMQApplication(["pytest"]))
    elif not isinstance(app, _app.MMQApplication):
        pytest.skip("the test session already runs a plain QApplication")


@pytest.fixture
def core() -> CMMCorePlus:
    return CMMCorePlus()


@pytest.fixture(autouse=True)
def _clean_log() -> Iterator[None]:
    EXCEPTION_LOG.clear()
    yield
    EXCEPTION_LOG.clear()


@pytest.fixture
def win(
    qtbot: QtBot, qapp: QApplication, core: CMMCorePlus, monkeypatch: pytest.MonkeyPatch
) -> _main_window.MicroManagerGUI:
    monkeypatch.setattr(_main_window, "_ERRORED_RUN_NOTICE_DELAY_MS", _DELAY_MS)
    w = _main_window.MicroManagerGUI(mmcore=core)
    qtbot.addWidget(w)
    return w


def _raise_in_thread(thread: threading.Thread) -> None:
    thread.start()
    thread.join(timeout=5)
    assert not thread.is_alive()


def _mda_thread(core: CMMCorePlus, message: str) -> threading.Thread:
    """A thread that raises, registered as *core*'s last ``run_mda`` thread."""

    def _boom() -> None:
        raise RuntimeError(message)

    thread = threading.Thread(target=_boom)
    setattr(core, _LAST_MDA_THREAD_ATTR, thread)
    return thread


def _finish_run(core: CMMCorePlus, reason: FinishReason) -> None:
    """Emit ``sequenceFinished`` as the runner does at the end of a run."""
    core.mda._finish_reason = reason
    core.mda.events.sequenceFinished.emit(MDASequence())


# ---------------------------------------------------------------- GUI-04


def test_mda_thread_exception_gives_sticky_notice(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)
    _raise_in_thread(_mda_thread(core, "kaput"))
    qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=2000)

    (note,) = win.nm.notifications()
    assert note.severity == "error"
    assert note.sticky is True
    assert note.message == "Acquisition ended with an error: kaput"
    # the original traceback stays readable in the log
    record = EXCEPTION_LOG[-1]
    assert "Caused by RuntimeError: kaput" in record.details
    assert "_boom" in record.details


def test_other_thread_exception_is_not_sticky(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Negative control: only the MDA thread's exceptions are made sticky."""
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)

    def _boom() -> None:
        raise RuntimeError("elsewhere")

    # a registered core whose last MDA thread is a different thread
    setattr(core, _LAST_MDA_THREAD_ATTR, threading.Thread(target=lambda: None))
    _raise_in_thread(threading.Thread(target=_boom, name="worker-x"))
    qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=2000)

    (note,) = win.nm.notifications()
    assert note.sticky is False
    assert note.message.startswith("thread worker-x: elsewhere")


@pytest.mark.parametrize("reason", [FinishReason.COMPLETED, FinishReason.CANCELED])
def test_completed_or_canceled_run_shows_only_the_label(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    reason: FinishReason,
) -> None:
    _finish_run(core, reason)
    qtbot.waitUntil(lambda: win._last_run_label.text() != "", timeout=2000)
    assert win._last_run_label.text().startswith(
        f"Last run: {reason.value.upper()} at "
    )
    qtbot.wait(_DELAY_MS * 4)
    assert win.nm.notifications() == ()


def test_errored_run_without_reported_exception_gets_sticky_notice(
    win: _main_window.MicroManagerGUI, core: CMMCorePlus, qtbot: QtBot
) -> None:
    _finish_run(core, FinishReason.ERRORED)
    qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=2000)

    assert win._last_run_label.text().startswith("Last run: ERRORED at ")
    assert win._last_run_label.toolTip()  # the date as well
    (note,) = win.nm.notifications()
    assert note.sticky is True
    assert note.severity == "error"
    assert "ended with an error" in note.message


def test_errored_run_with_reported_exception_gets_one_notice(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The runner ends the run (ERRORED), then the exception leaves the thread."""
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)
    _finish_run(core, FinishReason.ERRORED)
    _raise_in_thread(_mda_thread(core, "first failure"))
    qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=2000)
    qtbot.wait(_DELAY_MS * 4)  # past the point where a second notice would appear

    (note,) = win.nm.notifications()
    assert note.sticky is True
    assert "first failure" in note.message
    assert win._last_run_label.text().startswith("Last run: ERRORED at ")


def test_label_keeps_the_latest_run(
    win: _main_window.MicroManagerGUI, core: CMMCorePlus, qtbot: QtBot
) -> None:
    _finish_run(core, FinishReason.COMPLETED)
    qtbot.waitUntil(lambda: "COMPLETED" in win._last_run_label.text(), timeout=2000)
    _finish_run(core, FinishReason.CANCELED)
    qtbot.waitUntil(lambda: "CANCELED" in win._last_run_label.text(), timeout=2000)


def test_errored_run_whose_thread_is_still_flushing_gets_one_notice(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The run thread re-raises only after its writers have flushed (can be slow)."""
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)
    release = threading.Event()

    def _flush_then_raise() -> None:
        release.wait(timeout=5)
        raise RuntimeError("late failure")

    thread = threading.Thread(target=_flush_then_raise)
    setattr(core, _LAST_MDA_THREAD_ATTR, thread)
    thread.start()
    try:
        _finish_run(core, FinishReason.ERRORED)
        qtbot.wait(_DELAY_MS * 6)  # several graces pass while the thread flushes
        assert win.nm.notifications() == (), "the fallback fired before the exception"
    finally:
        release.set()
        thread.join(timeout=5)
    qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=2000)
    qtbot.wait(_DELAY_MS * 4)

    (note,) = win.nm.notifications()
    assert note.sticky is True
    assert "late failure" in note.message


def test_errored_run_whose_thread_never_finishes_still_gets_one_notice(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A hung flush must not leave an errored run without a sticky notice."""
    monkeypatch.setattr(_main_window, "_ERRORED_RUN_MAX_WAIT_MS", _DELAY_MS * 4)
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)
    release = threading.Event()

    def _flush_then_raise() -> None:
        release.wait(timeout=10)
        raise RuntimeError("late failure")

    thread = threading.Thread(target=_flush_then_raise)
    setattr(core, _LAST_MDA_THREAD_ATTR, thread)
    thread.start()
    try:
        _finish_run(core, FinishReason.ERRORED)
        qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=2000)
        qtbot.wait(_DELAY_MS * 4)  # no second generic notice while it still hangs
        assert thread.is_alive()
        (note,) = win.nm.notifications()
        assert note.sticky is True
        assert "ended with an error" in note.message
    finally:
        release.set()
        thread.join(timeout=5)
    # the exception, once it leaves the thread, is reported as well
    qtbot.waitUntil(lambda: len(win.nm.notifications()) == 2, timeout=2000)
    assert "late failure" in win.nm.notifications()[-1].message


def test_fallback_waits_one_more_turn_after_the_thread_ends(
    win: _main_window.MicroManagerGUI, core: CMMCorePlus
) -> None:
    """The ended thread's exception may still be queued: do not decide yet."""
    thread = threading.Thread(target=lambda: None)
    thread.start()
    thread.join(timeout=5)
    setattr(core, _LAST_MDA_THREAD_ATTR, thread)
    win._on_run_finished("errored", time.time(), time.monotonic())
    win._errored_run_timer.stop()

    win._notify_errored_run_if_unreported()  # the thread is seen dead
    assert win.nm.notifications() == (), "decided before the queued exception"
    assert win._errored_run_timer.isActive()

    win._errored_run_timer.stop()
    win._notify_errored_run_if_unreported()  # the next turn, still no exception
    (note,) = win.nm.notifications()
    assert note.sticky is True
    assert "ended with an error" in note.message


class _Engine:
    """An engine that fails in ``exec_event`` (or does not)."""

    def __init__(self, fail: bool) -> None:
        self.fail = fail

    def setup_sequence(self, sequence: MDASequence) -> None:
        return None

    def setup_event(self, event: MDAEvent) -> None:
        pass

    def exec_event(self, event: MDAEvent) -> Any:
        if self.fail:
            raise RuntimeError("exec kaput")
        return ()

    def event_iterator(self, events: Any) -> Any:
        return iter(events)

    def teardown_event(self, event: MDAEvent) -> None:
        pass

    def teardown_sequence(self, sequence: MDASequence) -> None:
        pass


class _SlowWriter:
    """An output handler whose end-of-run flush outlasts the notice delay."""

    def frameReady(self, *args: Any) -> None:
        pass

    def sequenceFinished(self, *args: Any) -> None:
        time.sleep(_DELAY_MS * 20 / 1000)


def _run_real(
    win: _main_window.MicroManagerGUI, core: CMMCorePlus, qtbot: QtBot, **kwargs: Any
) -> None:
    thread = core.run_mda(MDASequence(time_plan={"interval": 0, "loops": 2}), **kwargs)
    # keep the GUI event loop running while the run lives, as in the app
    qtbot.waitUntil(lambda: not thread.is_alive(), timeout=10000)
    thread.join(timeout=10)
    qtbot.waitUntil(lambda: win._last_run_label.text() != "", timeout=2000)
    qtbot.wait(_DELAY_MS * 10)  # past the grace, and past a second notice


def test_real_errored_run_gives_one_sticky_notice(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """End to end: the runner, the tracked thread and the queued delivery."""
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)
    core.mda.set_engine(_Engine(fail=True))
    _run_real(win, core, qtbot)

    (note,) = win.nm.notifications()
    assert note.sticky is True
    assert note.severity == "error"
    assert note.message == "Acquisition ended with an error: exec kaput"
    assert win._last_run_label.text().startswith("Last run: ERRORED at ")


def test_real_errored_run_with_slow_writer_gives_one_notice(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)
    core.mda.set_engine(_Engine(fail=True))
    _run_real(win, core, qtbot, output=_SlowWriter())

    (note,) = win.nm.notifications()
    assert note.message == "Acquisition ended with an error: exec kaput"


class _RefusingEngine(_Engine):
    """Fails in ``setup_sequence`` like the EPI engine does for a refused sequence."""

    def setup_sequence(self, sequence: MDASequence) -> None:
        raise EpiSequenceRefused("The EPI engine only runs in EPI mode.")


def test_real_run_refused_by_the_epi_engine_gives_one_sticky_notice(
    win: _main_window.MicroManagerGUI,
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The EPI engine runs on the same runner, so its failures take the same path."""
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)
    core.mda.set_engine(_RefusingEngine(fail=False))
    _run_real(win, core, qtbot)

    (note,) = win.nm.notifications()
    assert note.sticky is True
    assert note.message == (
        "Acquisition ended with an error: The EPI engine only runs in EPI mode."
    )
    assert win._last_run_label.text().startswith("Last run: ERRORED at ")


def test_run_failing_before_run_mda_returns_gives_one_sticky_notice(
    qtbot: QtBot,
    qapp: QApplication,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """RACE-MDA-THREAD: the run thread is known as such from its first instruction.

    The ordering that used to be a rare flake is forced: the caller of ``run_mda`` is
    held until the run thread has failed and been through the threading excepthook, so
    the thread is dead before ``run_mda`` returns it. Recording it only after the
    return (the old ``track_mda_thread``) lets the hook file a generic notice and the
    errored-run path add a second one.
    """
    monkeypatch.setattr(_main_window, "_ERRORED_RUN_NOTICE_DELAY_MS", _DELAY_MS)
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)
    core = CMMCorePlus()
    real_run_mda = core.run_mda

    def _held_run_mda(*args: Any, **kwargs: Any) -> threading.Thread:
        thread = real_run_mda(*args, **kwargs)
        thread.join(timeout=10)  # the hook has run when the thread is gone
        assert not thread.is_alive()
        return thread

    # `track_mda_thread` (in the window's constructor) wraps this one
    monkeypatch.setattr(core, "run_mda", _held_run_mda)
    win = _main_window.MicroManagerGUI(mmcore=core)
    qtbot.addWidget(win)
    core.mda.set_engine(_RefusingEngine(fail=False))

    thread = core.run_mda(MDASequence(time_plan={"interval": 0, "loops": 2}))
    assert getattr(core, _LAST_MDA_THREAD_ATTR) is thread
    qtbot.waitUntil(lambda: win._last_run_label.text() != "", timeout=2000)
    qtbot.wait(_DELAY_MS * 10)  # past the grace, and past a second notice

    (note,) = win.nm.notifications()
    assert note.sticky is True
    assert note.message == (
        "Acquisition ended with an error: The EPI engine only runs in EPI mode."
    )


def test_mda_run_called_directly_is_not_taken_for_the_run_thread(
    win: _main_window.MicroManagerGUI, core: CMMCorePlus
) -> None:
    """Only the thread ``run_mda`` starts is recorded, not a caller of ``mda.run``."""
    core.mda.set_engine(_Engine(fail=False))
    core.mda.run(MDASequence(time_plan={"interval": 0, "loops": 1}))
    assert getattr(core, _LAST_MDA_THREAD_ATTR, None) is None

    thread = core.run_mda(MDASequence(time_plan={"interval": 0, "loops": 1}))
    thread.join(timeout=10)
    assert getattr(core, _LAST_MDA_THREAD_ATTR) is thread


def test_real_healthy_run_shows_only_the_label(
    win: _main_window.MicroManagerGUI, core: CMMCorePlus, qtbot: QtBot
) -> None:
    core.mda.set_engine(_Engine(fail=False))
    _run_real(win, core, qtbot)

    assert win._last_run_label.text().startswith("Last run: COMPLETED at ")
    assert win.nm.notifications() == ()


def test_threading_hook_survives_a_failing_thread_check(
    win: _main_window.MicroManagerGUI,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    def _fail(thread: threading.Thread | None) -> bool:
        raise RuntimeError("check broke")

    monkeypatch.setattr(_exceptions, "is_mda_thread", _fail)
    monkeypatch.setattr(threading, "excepthook", _exceptions._threading_hook)

    def _boom() -> None:
        raise RuntimeError("original failure")

    with caplog.at_level(logging.ERROR, logger="pymmcore_gui._exceptions"):
        _raise_in_thread(threading.Thread(target=_boom, name="w"))
    qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=2000)

    (note,) = win.nm.notifications()
    assert note.message.startswith("thread w: original failure")
    assert any("could not tell" in r.getMessage() for r in caplog.records)


# ---------------------------------------------------------------- GUI-02


def _raise_and_record(i: int) -> None:
    try:
        raise ValueError(f"e{i}")
    except ValueError as exc:
        record_exception(type(exc), exc, exc.__traceback__)


def test_exception_log_is_bounded_and_drops_the_oldest() -> None:
    for i in range(EXCEPTION_LOG_MAX + 50):
        _raise_and_record(i)

    assert len(EXCEPTION_LOG) == EXCEPTION_LOG_MAX
    assert EXCEPTION_LOG[0].message == "e50"
    assert EXCEPTION_LOG[-1].message == f"e{EXCEPTION_LOG_MAX + 49}"
    assert all(isinstance(r, LoggedException) for r in EXCEPTION_LOG)


def test_exception_log_does_not_pin_frames() -> None:
    class Big:
        pass

    refs: list[weakref.ReferenceType[Big]] = []

    def _fail() -> None:
        big = Big()
        refs.append(weakref.ref(big))
        raise ValueError("pinned?")

    try:
        _fail()
    except ValueError as exc:
        record_exception(type(exc), exc, exc.__traceback__)
        del exc
    gc.collect()

    assert refs[0]() is None, "the log keeps a traceback, and so the frame's locals"
    # the formatted traceback is still there to read
    assert "_fail" in EXCEPTION_LOG[-1].details
    assert "ValueError: pinned?" in EXCEPTION_LOG[-1].details


def test_excepthook_records_text(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(_app, "_print_exception", lambda *a: None)
    try:
        raise KeyError("k")
    except KeyError as exc:
        _app.ndv_excepthook(type(exc), exc, exc.__traceback__)
    (rec,) = EXCEPTION_LOG
    assert isinstance(rec, LoggedException)
    assert rec.type_name == "KeyError"
    assert _app.EXCEPTION_LOG is EXCEPTION_LOG


def test_notification_list_is_bounded(
    qtbot: QtBot, monkeypatch: pytest.MonkeyPatch
) -> None:
    import pymmcore_gui._notification_manager as nm_mod

    monkeypatch.setattr(nm_mod, "MAX_NOTIFICATIONS", 5)
    parent = QWidget()
    qtbot.addWidget(parent)
    nm = NotificationManager(parent)
    for i in range(8):
        nm.show_info_message(f"n{i}")

    notes = nm.notifications()
    assert [n.message for n in notes] == [f"n{i}" for i in range(3, 8)]


def test_notification_action_does_not_hold_the_exception(
    win: _main_window.MicroManagerGUI, qtbot: QtBot
) -> None:
    class Big:
        pass

    refs: list[weakref.ReferenceType[Big]] = []

    def _fail() -> None:
        big = Big()
        refs.append(weakref.ref(big))
        raise ValueError("held?")

    try:
        _fail()
    except ValueError as exc:
        record_exception(type(exc), exc, exc.__traceback__)
        win._on_exception(exc)
        del exc
    gc.collect()

    assert refs[0]() is None, "the notification's action keeps the live exception"
    (note,) = win.nm.notifications()
    assert note.on_action is not None


def test_see_traceback_shows_the_logged_text(
    win: _main_window.MicroManagerGUI, qtbot: QtBot
) -> None:
    try:
        raise ValueError("look here")
    except ValueError as exc:
        record_exception(type(exc), exc, exc.__traceback__)
        win._on_exception(exc)
    (note,) = win.nm.notifications()
    assert note.on_action is not None
    note.on_action("See traceback")
    log = win.get_widget(WidgetAction.EXCEPTION_LOG)
    assert "ValueError: look here" in log._traceback_area.toPlainText()
    assert "test_see_traceback_shows_the_logged_text" in (
        log._traceback_area.toPlainText()
    )


def test_exception_log_widget_lists_records(qtbot: QtBot) -> None:
    for i in range(3):
        _raise_and_record(i)
    wdg = ExceptionLog()
    qtbot.addWidget(wdg)

    assert wdg._list_wdg.count() == 3
    assert wdg._list_wdg.item(0).text() == "ValueError: e0"
    wdg._text_search.setText("e2")
    assert wdg._list_wdg.count() == 1
    wdg._text_search.setText("")
    wdg._list_wdg.setCurrentRow(1)
    assert "ValueError: e1" in wdg._traceback_area.toPlainText()
    wdg._clear()
    assert wdg._list_wdg.count() == 0
    assert len(EXCEPTION_LOG) == 0


def test_find_logged_prefers_the_newest() -> None:
    exc = ValueError("same id")
    EXCEPTION_LOG.append(LoggedException("ValueError", "old", "old", id(exc)))
    EXCEPTION_LOG.append(LoggedException("ValueError", "new", "new", id(exc)))
    found = find_logged(id(exc))
    assert found is not None
    assert found.details == "new"
    assert find_logged(id(exc) + 1) is None


def _open_traceback_text(win: _main_window.MicroManagerGUI, index: int) -> str:
    note = win.nm.notifications()[index]
    assert note.on_action is not None
    log = win.get_widget(WidgetAction.EXCEPTION_LOG)
    log._traceback_area.clear()
    note.on_action("See traceback")
    return str(log._traceback_area.toPlainText())


def test_each_notice_opens_the_traceback_of_its_own_error(
    win: _main_window.MicroManagerGUI,
) -> None:
    """Freed exceptions give their ``id()`` to later ones; notices must not mix up."""
    n = 30
    for i in range(n):
        try:
            raise RuntimeError(f"error number {i}")
        except RuntimeError as exc:
            record_exception(type(exc), exc, exc.__traceback__)
            win._on_exception(exc)
            del exc
        gc.collect()

    assert len(win.nm.notifications()) == n
    for i in range(n):
        assert f"RuntimeError: error number {i}\n" in _open_traceback_text(win, i)


def test_notice_keeps_its_traceback_when_the_id_is_logged_again(
    win: _main_window.MicroManagerGUI,
) -> None:
    """Deterministic form of the id reuse: a later record carries the same key."""
    try:
        raise RuntimeError("the run-ending error")
    except RuntimeError as exc:
        record_exception(type(exc), exc, exc.__traceback__)
        win._on_exception(exc)
        key = id(exc)
    EXCEPTION_LOG.append(LoggedException("ValueError", "unrelated", "unrelated", key))

    assert "the run-ending error" in _open_traceback_text(win, 0)


def test_notice_of_an_unrecorded_exception_shows_no_other_traceback(
    win: _main_window.MicroManagerGUI,
) -> None:
    """An exception emitted without being recorded must not open another's text."""
    exc = RuntimeError("never recorded")
    EXCEPTION_LOG.append(LoggedException("ValueError", "other", "other text", id(exc)))
    win._on_exception(exc)

    assert _open_traceback_text(win, 0) == ""


def test_record_exception_never_raises() -> None:
    class Unprintable(Exception):
        def __str__(self) -> str:
            raise RuntimeError("no str")

    exc = Unprintable()
    record = record_exception(type(exc), exc, None)

    assert record in EXCEPTION_LOG
    assert record.type_name == "Unprintable"
    assert record.message  # a fallback text, not an error


def test_record_exception_survives_a_traceback_that_cannot_be_formatted(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def _fail(*args: Any) -> str:
        raise RuntimeError("format broke")

    monkeypatch.setattr(_exceptions, "format_exception_text", _fail)
    record = record_exception(ValueError, ValueError("v"), None)

    assert "ValueError: v" in record.details
    assert "could not format traceback" in record.details


@pytest.mark.parametrize("debug", [False, True])
def test_show_locals_only_under_debug(
    debug: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    from rich.traceback import Traceback

    seen: list[dict[str, Any]] = []

    def _fake(*args: Any, **kwargs: Any) -> str:
        seen.append(kwargs)
        return "traceback"

    monkeypatch.setattr(Traceback, "from_exception", _fake)
    asi = logging.getLogger("pymmcore_gui.asi_z_stack")
    before = asi.level
    asi.setLevel(logging.DEBUG if debug else logging.WARNING)
    try:
        try:
            raise ValueError("x")
        except ValueError as exc:
            _app.rich_print_exception(type(exc), exc, exc.__traceback__)
    finally:
        asi.setLevel(before)
    assert seen[0]["show_locals"] is debug


# ---------------------------------------------------------------- GUI-05


def _create(core: CMMCorePlus, **kwargs: Any) -> _main_window.MicroManagerGUI:
    return _app.create_mmgui(
        mmcore=core,
        exec_app=False,
        install_sys_excepthook=False,
        install_sentry=False,
        **kwargs,
    )


def test_excepthook_is_installed_before_the_window_is_built(
    core: CMMCorePlus, qapp: QApplication, monkeypatch: pytest.MonkeyPatch
) -> None:
    order: list[str] = []

    class _Stop(Exception):
        pass

    def _fake_window(**kwargs: Any) -> None:
        order.append("window")
        raise _Stop

    monkeypatch.setattr(_app, "_install_excepthook", lambda: order.append("hook"))
    monkeypatch.setattr(_app, "MicroManagerGUI", _fake_window)

    with pytest.raises(_Stop):
        _app.create_mmgui(
            mmcore=core, mm_config=False, exec_app=False, install_sentry=False
        )
    assert order == ["hook", "window"]


def test_config_load_failure_is_a_sticky_error_once_the_window_shows(
    core: CMMCorePlus,
    qapp: QApplication,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def _fail(path: str) -> None:
        raise RuntimeError("cannot read the file")

    monkeypatch.setattr(core, "loadSystemConfiguration", _fail)
    monkeypatch.setattr(_app, "_decide_configuration", lambda *a: "bad.cfg")
    win = _create(core)
    qtbot.addWidget(win)

    # held back while the window is hidden behind the splash ...
    assert win.nm.notifications() == ()
    qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=3000)
    # ... and shown once it is visible
    assert win.isVisible()
    (note,) = win.nm.notifications()
    assert note.severity == "error"
    assert note.sticky is True
    assert "bad.cfg" in note.message
    assert "cannot read the file" in note.message


# ---------------------------------------------------------------- GUI-07


class _FakeEP:
    def __init__(self, name: str, error: Exception) -> None:
        self.name = name
        self._error = error

    def load(self) -> Any:
        raise self._error


def test_plugin_failure_is_a_sticky_notice_after_the_window_shows(
    core: CMMCorePlus,
    qapp: QApplication,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        importlib.metadata,
        "entry_points",
        lambda **kw: [_FakeEP("bad-plugin", ImportError("no module"))],
    )
    win = _create(core, mm_config=False)
    qtbot.addWidget(win)

    assert not win.isVisible()
    assert win.nm.notifications() == ()  # nothing toasted at a hidden window
    qtbot.waitUntil(lambda: bool(win.nm.notifications()), timeout=3000)
    assert win.isVisible()
    (note,) = win.nm.notifications()
    assert note.severity == "warning"
    assert note.sticky is True
    assert "bad-plugin" in note.message
    assert "no module" in note.message


def test_startup_notice_after_release_is_shown_at_once(
    win: _main_window.MicroManagerGUI,
) -> None:
    win.post_startup_notice("held")
    assert win.nm.notifications() == ()
    win.release_startup_notices()
    assert [n.message for n in win.nm.notifications()] == ["held"]
    win.post_startup_notice("late", severity="error")
    late = win.nm.notifications()[-1]
    assert (late.message, late.severity, late.sticky) == ("late", "error", True)


# ---------------------------------------------------------------- GUI-13


def test_quit_safety_net_logs_a_shutdown_failure(
    core: CMMCorePlus,
    qapp: QApplication,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    import pymmcore_gui._mmcore_shutdown as shutdown

    win = _create(core, mm_config=False)
    qtbot.addWidget(win)

    def _fail(*args: Any, **kwargs: Any) -> None:
        raise RuntimeError("unload failed")

    monkeypatch.setattr(shutdown, "shutdown_mmcore", _fail)
    with caplog.at_level(logging.ERROR, logger="pymmcore_gui._app"):
        # the quit handler's body; the app-wide ``aboutToQuit`` is left alone, as it
        # also stops other widgets' event loops for the rest of the session
        _app._shutdown_on_quit(win)

    records = [r for r in caplog.records if r.name == "pymmcore_gui._app"]
    assert records, "the safety net swallowed the failure without a log line"
    assert records[0].exc_info is not None
    assert "unload failed" in str(records[0].exc_info[1])


class _Preview(ImagePreviewBase):
    def append(self, data: Any) -> None:  # pragma: no cover - never reached
        pass


def _preview_failing_with(
    core: CMMCorePlus, qtbot: QtBot, monkeypatch: pytest.MonkeyPatch
) -> tuple[_Preview, list[str]]:
    preview = _Preview(None, core)
    qtbot.addWidget(preview)
    messages = ["first failure"]

    def _fail() -> None:
        raise RuntimeError(messages[0])

    monkeypatch.setattr(core, "getRemainingImageCount", lambda: 1)
    monkeypatch.setattr(core, "getExposure", lambda: 10.0)
    monkeypatch.setattr(preview, "_pop_latest_frame_group", _fail)
    return preview, messages


def test_preview_fetch_failures_are_logged_once_per_message_per_run(
    core: CMMCorePlus,
    qtbot: QtBot,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    preview, messages = _preview_failing_with(core, qtbot, monkeypatch)
    name = "pymmcore_gui.widgets.image_preview._preview_base"

    def _logged() -> list[str]:
        return [
            r.getMessage()
            for r in caplog.records
            if r.name == name and r.levelno == logging.WARNING
        ]

    with caplog.at_level(logging.WARNING, logger=name):
        for _ in range(20):
            preview.timerEvent(None)  # the same failure on every tick
        assert _logged() == ["Failed to get image from core: first failure"]

        messages[0] = "second failure"  # a different message is logged
        preview.timerEvent(None)
        preview.timerEvent(None)
        assert len(_logged()) == 2

        # a new streaming run logs a repeated message again
        preview._on_streaming_start()
        preview._on_streaming_stop()
        messages[0] = "first failure"
        preview.timerEvent(None)
        assert len(_logged()) == 3
    assert caplog.records[0].exc_info is not None
