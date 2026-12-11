"""The exec()-based close scenarios, run one per child process by test_quit_on_close.

Not collected by a plain ``pytest`` run (the name does not match ``test_*.py``);
``tests/test_quit_on_close.py`` runs each test here in its own interpreter. Real
``aboutToQuit`` handlers (rendercanvas closes every canvas still registered) and Qt's
"quit now" flag are process-global, so in-process they would be hit by, and would leak
into, unrelated tests.

Closing the main window must end ``app.exec()`` deterministically.

Qt only quits automatically when the last visible primary top-level window closes. If
some other visible, parentless window exists when the main window closes and is later
*hidden* (not closed), Qt never re-evaluates and ``exec()`` runs forever with every
window hidden. ``create_mmgui`` therefore quits explicitly on
``MicroManagerGUI.closed``.
"""

from __future__ import annotations

import time
from typing import TYPE_CHECKING

from pymmcore_gui import _app
from pymmcore_gui._qt.QtCore import QTimer
from pymmcore_gui._qt.QtWidgets import QApplication, QLabel

if TYPE_CHECKING:
    import pytest
    from pymmcore_plus import CMMCorePlus
    from pytestqt.qtbot import QtBot

    from pymmcore_gui._main_window import MicroManagerGUI

WATCHDOG_MS = 10_000
CLOSE_AFTER_MS = 300
HIDE_EXTRA_AFTER_MS = 800  # after the main window was asked to close


def _run_until_close(
    qtbot: QtBot,
    mmcore: CMMCorePlus,
    *,
    extra: QLabel | None = None,
) -> dict:
    """Run ``app.exec()`` while closing the main window; report how it ended."""
    win = _app.create_mmgui(
        mm_config=False,
        mmcore=mmcore,
        exec_app=False,
        install_sentry=False,
        install_sys_excepthook=False,
    )
    app = QApplication.instance()
    assert app is not None
    result = {"hung": False, "about_to_quit": False, "t_exit": 0.0}
    app.aboutToQuit.connect(lambda: result.__setitem__("about_to_quit", True))
    watchdog = QTimer()
    hide_extra = QTimer()
    try:
        qtbot.waitUntil(win.isVisible, timeout=20_000)
        if extra is not None:
            extra.show()
            qtbot.waitUntil(extra.isVisible, timeout=5_000)

        def _on_watchdog() -> None:
            result["hung"] = True
            app.exit(1)

        watchdog.setSingleShot(True)
        watchdog.timeout.connect(_on_watchdog)
        watchdog.start(WATCHDOG_MS)

        QTimer.singleShot(CLOSE_AFTER_MS, win.close)
        if extra is not None:
            hide_extra.setSingleShot(True)
            hide_extra.timeout.connect(extra.hide)
            hide_extra.start(CLOSE_AFTER_MS + HIDE_EXTRA_AFTER_MS)
        t0 = time.monotonic()
        app.exec()
        result["t_exit"] = time.monotonic() - t0
    finally:
        watchdog.stop()
        hide_extra.stop()
        # an open parentless widget would hang every later test
        if extra is not None:
            extra.hide()
            extra.deleteLater()
        if win.isVisible():  # pragma: no cover - only if the test failed early
            win.close()
        # Quit requests that land after exec() has ended leave Qt's "quit now" flag
        # set, which makes every later QEventLoop (qtbot.wait/waitUntil) return
        # immediately. A fresh exec() clears it, so spin one to leave the shared
        # QApplication usable for the next test.
        QTimer.singleShot(0, app.quit)
        app.exec()
    return result


def test_close_main_window_ends_exec(qtbot: QtBot, mmcore: CMMCorePlus) -> None:
    res = _run_until_close(qtbot, mmcore)
    assert not res["hung"], "app.exec() did not return after closing the main window"
    assert res["about_to_quit"], "aboutToQuit did not fire"
    assert res["t_exit"] < 5


def test_close_main_window_ends_exec_with_other_window(
    qtbot: QtBot, mmcore: CMMCorePlus
) -> None:
    # stand-in for an unidentified visible, parentless window at close time
    extra = QLabel("extra top-level window")
    res = _run_until_close(qtbot, mmcore, extra=extra)
    assert not res["hung"], (
        "app.exec() kept running after the main window closed while another "
        "top-level window was visible and later hidden"
    )
    assert res["about_to_quit"], "aboutToQuit did not fire"
    assert res["t_exit"] < 5


def test_cancelled_close_does_not_quit(
    qtbot: QtBot, mmcore: CMMCorePlus, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A close the user cancels (running-MDA prompt) must not emit ``closed``."""
    win: MicroManagerGUI = _app.create_mmgui(
        mm_config=False,
        mmcore=mmcore,
        exec_app=False,
        install_sentry=False,
        install_sys_excepthook=False,
    )
    try:
        qtbot.waitUntil(win.isVisible, timeout=20_000)
        monkeypatch.setattr(mmcore.mda, "is_running", lambda: True)
        monkeypatch.setattr(win, "_confirm_close_with_running_mda", lambda: False)
        with qtbot.assertNotEmitted(win.closed):
            win.close()
        assert win.isVisible()
    finally:
        monkeypatch.undo()
        win.close()
