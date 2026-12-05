"""The galvo calibration plugin: entry point, install, close guard."""

from __future__ import annotations

import importlib.metadata
import subprocess
import sys
import threading
from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import pytest

from pymmcore_gui import _plugins
from pymmcore_gui._qt.QtCore import QEvent, QObject
from pymmcore_gui._qt.QtWidgets import QWidget
from pymmcore_gui.actions import ActionInfo, WidgetActionInfo
from pymmcore_gui.galvo_calibration.plugin import (
    ACTION_KEY,
    ACTION_TEXT,
    CloseGuard,
    install,
    register_action,
)

if TYPE_CHECKING:
    from collections.abc import Iterator

    from pytestqt.qtbot import QtBot

ENTRY_POINT = "pymmcore_gui.galvo_calibration.plugin:install"
PYPROJECT = Path(__file__).resolve().parents[1] / "pyproject.toml"


class FakeEP:
    """The part of ``importlib.metadata.EntryPoint`` the loader uses."""

    def __init__(self, name: str, obj: Any = None, load_error: Exception | None = None):
        self.name = name
        self._obj = obj
        self._load_error = load_error

    def load(self) -> Any:
        if self._load_error:
            raise self._load_error
        return self._obj


def _patch_eps(monkeypatch: pytest.MonkeyPatch, eps: list[FakeEP]) -> None:
    def fake_entry_points(**kwargs: Any) -> list[FakeEP]:
        assert kwargs.get("group") == "pymmcore_gui.plugins"
        return eps

    monkeypatch.setattr(importlib.metadata, "entry_points", fake_entry_points)


class _FakeMenu:
    def __init__(self) -> None:
        self.added: list[Any] = []

    def actions(self) -> list[Any]:
        return list(self.added)

    def addAction(self, action: Any) -> None:
        self.added.append(action)


def _fake_window(menu_title: str | None = "&Plugins") -> tuple[MagicMock, _FakeMenu]:
    """A window whose menu bar has a Plugins menu (or none) and a quiet core."""
    menu = _FakeMenu()
    win = MagicMock()
    menu_actions = []
    if menu_title is not None:
        menu_action = MagicMock()
        menu_action.text.return_value = menu_title
        menu_action.menu.return_value = menu
        menu_actions.append(menu_action)
    win.menuBar.return_value.actions.return_value = menu_actions
    return win, menu


# --------------------------------------------------------------------------- #
# the declaration and the real metadata
# --------------------------------------------------------------------------- #


def test_pyproject_declares_the_entry_point() -> None:
    tomllib = pytest.importorskip("tomllib")  # Python >= 3.11
    data = tomllib.loads(PYPROJECT.read_text(encoding="utf-8"))
    group = data["project"]["entry-points"]["pymmcore_gui.plugins"]
    assert group["galvo-calibration"] == ENTRY_POINT
    module, _, attr = ENTRY_POINT.partition(":")
    resolved = getattr(importlib.import_module(module), attr)
    assert callable(resolved)
    assert resolved is install


def test_installed_metadata_lists_the_entry_point() -> None:
    eps = {
        ep.name: ep
        for ep in importlib.metadata.entry_points(group="pymmcore_gui.plugins")
    }
    if "galvo-calibration" not in eps:
        pytest.skip("the environment was not re-synced since the entry point was added")
    ep = eps["galvo-calibration"]
    assert ep.value == ENTRY_POINT
    assert ep.load() is install


# --------------------------------------------------------------------------- #
# the real loader, a fake window
# --------------------------------------------------------------------------- #


def test_loader_installs_into_the_plugins_menu_once(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    win, menu = _fake_window()
    _patch_eps(monkeypatch, [FakeEP("galvo-calibration", install)])
    _plugins.load_plugins(win)
    _plugins.load_plugins(win)  # twice: still one entry
    win.get_action.assert_called_with(ACTION_KEY)
    assert len(menu.added) == 1
    win.post_startup_notice.assert_not_called()
    win.nm.show_warning_message.assert_not_called()
    assert WidgetActionInfo.for_key(ACTION_KEY).text == ACTION_TEXT


def test_register_action_is_idempotent() -> None:
    first = register_action()
    second = register_action()
    assert first is second
    assert ActionInfo._registry[ACTION_KEY] is first


def test_a_missing_plugins_menu_is_warned_not_fatal(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    win, menu = _fake_window(menu_title=None)
    _patch_eps(monkeypatch, [FakeEP("galvo-calibration", install)])
    _plugins.load_plugins(win)
    assert menu.added == []
    msgs = [c.args[0] for c in win.nm.show_warning_message.call_args_list]
    assert len(msgs) == 1
    assert "Plugins" in msgs[0]


def test_a_broken_install_is_reported_and_the_next_plugin_still_loads(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The loader's contract, asserted for our entry: negative control."""
    win, _ = _fake_window()
    boom = MagicMock(side_effect=RuntimeError("boom"))
    good = MagicMock()
    _patch_eps(
        monkeypatch,
        [FakeEP("galvo-calibration", boom), FakeEP("next", good)],
    )
    _plugins.load_plugins(win)
    boom.assert_called_once_with(win)
    good.assert_called_once_with(win)
    msgs = [c.args[0] for c in win.post_startup_notice.call_args_list]
    assert len(msgs) == 1
    assert "galvo-calibration" in msgs[0]
    assert "boom" in msgs[0]


def test_install_touches_no_hardware_and_starts_no_thread(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class _NoCore:
        def __getattr__(self, name: str) -> Any:
            raise AssertionError(f"install touched the core: {name}")

    win, menu = _fake_window()
    win.mmcore = _NoCore()
    win._mmc = _NoCore()
    before_threads = threading.active_count()
    _patch_eps(monkeypatch, [FakeEP("galvo-calibration", install)])
    _plugins.load_plugins(win)
    assert threading.active_count() == before_threads
    assert len(menu.added) == 1
    win.post_startup_notice.assert_not_called()
    win.nm.show_warning_message.assert_not_called()


# --------------------------------------------------------------------------- #
# the real main window
# --------------------------------------------------------------------------- #


def _build_window() -> Any:
    from pymmcore_gui import MicroManagerGUI

    try:
        return MicroManagerGUI()
    except Exception as e:  # pragma: no cover - needs a working Micro-Manager
        pytest.skip(f"cannot build a MicroManagerGUI here: {e!r}")
        raise


@pytest.fixture
def real_window(qtbot: QtBot, qapp: Any) -> Iterator[Any]:
    win = _build_window()
    qtbot.addWidget(win)
    yield win


def test_real_window_loads_the_plugin_once_and_builds_the_panel(
    monkeypatch: pytest.MonkeyPatch, real_window: Any
) -> None:
    from pymmcore_gui.galvo_calibration.panel import GalvoCalibrationPanel

    win = real_window
    warnings: list[str] = []
    monkeypatch.setattr(win, "post_startup_notice", warnings.append)
    _patch_eps(monkeypatch, [FakeEP("galvo-calibration", install)])
    _plugins.load_plugins(win)
    _plugins.load_plugins(win)

    assert warnings == []
    action = win.get_action(ACTION_KEY)
    assert action.text() == ACTION_TEXT
    plugins_menu = next(
        m
        for a in win.menuBar().actions()
        if (m := a.menu()) is not None and a.text().replace("&", "") == "Plugins"
    )
    assert plugins_menu.actions().count(action) == 1

    panel = win.get_widget(ACTION_KEY)
    assert isinstance(panel, GalvoCalibrationPanel)
    assert win.get_widget(ACTION_KEY) is panel
    assert not panel.running
    assert "Slice slope in use" in panel.status_label.text()
    panel.shutdown()


# --------------------------------------------------------------------------- #
# the close guard
# --------------------------------------------------------------------------- #


def test_close_guard_calls_stop_on_close_only(qtbot: QtBot) -> None:
    window = QWidget()
    qtbot.addWidget(window)
    stop = MagicMock()
    CloseGuard(window, stop, parent=window)
    window.show()
    window.resize(300, 200)
    window.hide()
    stop.assert_not_called()  # other events: no effect
    assert window.close()  # the guard never consumes the event
    stop.assert_called_once_with()


def test_close_guard_survives_a_failing_stop(qtbot: QtBot) -> None:
    window = QWidget()
    qtbot.addWidget(window)
    stop = MagicMock(side_effect=RuntimeError("stuck"))
    CloseGuard(window, stop, parent=window)
    window.show()
    assert window.close()
    stop.assert_called_once_with()


def test_close_guard_ignores_other_objects(qtbot: QtBot) -> None:
    window = QWidget()
    other = QObject()
    qtbot.addWidget(window)
    stop = MagicMock()
    guard = CloseGuard(window, stop, parent=window)
    assert guard.eventFilter(other, QEvent(QEvent.Type.Close)) is False
    stop.assert_not_called()


def test_close_during_a_run_cancels_and_waits_idle_does_nothing(
    qtbot: QtBot,
) -> None:
    """A Close event with a running job cancels it and waits; idle: no effect."""
    from pymmcore_gui.galvo_calibration.panel import GalvoCalibrationPanel, _Job

    core = MagicMock()
    core.mda.is_running.return_value = False
    window = QWidget()
    qtbot.addWidget(window)
    panel = GalvoCalibrationPanel(mmcore=core, parent=window, close_wait_s=10.0)
    CloseGuard(window, panel.shutdown, parent=panel)

    # idle: nothing to cancel, the close goes ahead
    window.show()
    assert window.close()
    assert not panel.running

    # a running job: the Close event cancels it and waits for it to end
    release = threading.Event()
    cancelled = threading.Event()
    ended = threading.Event()

    def work() -> str:
        release.wait(30)
        ended.set()
        return "done"

    def cancel() -> None:
        cancelled.set()
        release.set()

    job = _Job(work, name="galvo-calibration-test", cancel=cancel)
    panel._job = job
    panel._job_kind = "run"
    job.start()
    assert panel.running
    window.show()
    assert window.close()
    assert cancelled.is_set()
    assert ended.is_set()
    assert not job.alive()
    panel._job = None


def test_importing_the_plugin_does_not_import_the_panel() -> None:
    """``install`` runs at every start: the panel is imported on first use."""
    code = (
        "import sys; import pymmcore_gui.galvo_calibration.plugin as p; "
        "bad = [m for m in ('pymmcore_gui.galvo_calibration.panel', "
        "'pymmcore_gui.galvo_calibration.sequence', "
        "'pymmcore_gui.galvo_calibration.analysis') if m in sys.modules]; "
        "sys.exit(1 if bad else 0)"
    )
    done = subprocess.run(
        [sys.executable, "-c", code], capture_output=True, text=True, check=False
    )
    assert done.returncode == 0, done.stderr
