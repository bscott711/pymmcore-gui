"""Closing the main window stops the CRISPy spot lock before devices unload.

The spot lock's reader thread moves the piezo and its stop path writes the joystick /
LED back.  If the lock were left to its ``aboutToQuit`` shutdown, both would hit
devices ``unloadAllDevices`` had already torn down.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import pytest

from pymmcore_gui import _app
from pymmcore_gui.actions.widget_actions import WidgetAction
from pymmcore_gui.widgets._crisp_widget import CrispWidget

if TYPE_CHECKING:
    from pymmcore_plus import CMMCorePlus
    from pytestqt.qtbot import QtBot

    from pymmcore_gui._main_window import MicroManagerGUI

# The main window builds pygfx camera previews, which need a wgpu device.
pytestmark = pytest.mark.requires_gpu


def _make_window(mmcore: CMMCorePlus) -> MicroManagerGUI:
    return _app.create_mmgui(
        mm_config=False,
        mmcore=mmcore,
        exec_app=False,
        install_sentry=False,
        install_sys_excepthook=False,
    )


def test_close_stops_spot_lock_before_unload(
    qtbot: QtBot, mmcore: CMMCorePlus, monkeypatch: pytest.MonkeyPatch
) -> None:
    win = _make_window(mmcore)
    try:
        qtbot.waitUntil(win.isVisible, timeout=20_000)
        crisp = win.get_widget(WidgetAction.CRISP)
        assert isinstance(crisp, CrispWidget)

        calls: list[str] = []
        monkeypatch.setattr(
            CrispWidget, "shutdown_spot_lock", lambda _self: calls.append("spot_lock")
        )
        real_unload = mmcore.unloadAllDevices

        def _unload() -> None:
            calls.append("unload")
            real_unload()

        monkeypatch.setattr(mmcore, "unloadAllDevices", _unload)

        win.close()

        assert "spot_lock" in calls, "closing did not stop the spot lock"
        assert "unload" in calls
        assert calls.index("spot_lock") < calls.index("unload"), calls
    finally:
        monkeypatch.undo()
        if win.isVisible():  # pragma: no cover - only if the test failed early
            win.close()


def test_spot_lock_failure_does_not_block_close(
    qtbot: QtBot, mmcore: CMMCorePlus, monkeypatch: pytest.MonkeyPatch
) -> None:
    win = _make_window(mmcore)
    try:
        qtbot.waitUntil(win.isVisible, timeout=20_000)
        win.get_widget(WidgetAction.CRISP)

        def _boom(_self: CrispWidget) -> None:
            raise RuntimeError("spot lock stop failed")

        monkeypatch.setattr(CrispWidget, "shutdown_spot_lock", _boom)
        unloaded: list[bool] = []
        real_unload = mmcore.unloadAllDevices

        def _unload() -> None:
            unloaded.append(True)
            real_unload()

        monkeypatch.setattr(mmcore, "unloadAllDevices", _unload)

        win.close()

        assert unloaded, "a failing spot-lock stop must not skip the device unload"
    finally:
        monkeypatch.undo()
        if win.isVisible():  # pragma: no cover - only if the test failed early
            win.close()
