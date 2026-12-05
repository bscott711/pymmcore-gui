"""The galvo calibration dock panel, on the fake rig of the sequence tests.

The panel runs the real ``CalibrationSequence`` (real ``MDARunner`` and
``ASISPIMEngine`` on the fake core of ``_galvo_calibration_fakes.py``) on its
worker thread; results are checked against the fake's true step of 0.455 um
(slope 91 um/deg at 0.005 deg per plane).
"""

from __future__ import annotations

import gc
import importlib.util
import json
import sys
import threading
from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import pytest

from pymmcore_gui._qt.QtCore import QCoreApplication, QEvent, QObject, Signal
from pymmcore_gui._qt.QtWidgets import QWidget
from pymmcore_gui._settings import NOMINAL_SLICE_SLOPE_UM_PER_DEG, SliceCalibrationV1
from pymmcore_gui.asi_z_stack.slice_calibration import (
    save_slice_calibration,
    slice_calibration,
)
from pymmcore_gui.galvo_calibration import acceptance, storage
from pymmcore_gui.galvo_calibration import panel as panel_module
from pymmcore_gui.galvo_calibration.panel import GalvoCalibrationPanel
from pymmcore_gui.galvo_calibration.plugin import CloseGuard
from pymmcore_gui.galvo_calibration.sequence import CalibrationSequence
from pymmcore_gui.widgets._galvo_control import GalvoControlWidget

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator
    from types import ModuleType

    from pytestqt.qtbot import QtBot

    from pymmcore_gui.galvo_calibration.sequence import CalibrationPlan, Progress


def _load_fakes() -> ModuleType:
    """Load ``tests/_galvo_calibration_fakes.py`` by path (``tests`` is no package)."""
    name = "_galvo_calibration_fakes"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(
        name, Path(__file__).with_name(f"{name}.py")
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


fakes = _load_fakes()
XY0 = fakes.XY0
TRUE_SLOPE = 0.455 / 0.005  # the fake's true step over the galvo step per plane
RUN_TIMEOUT_MS = 60_000


class _Events(QObject):
    """The core's ``events``, as far as the panel uses them."""

    systemConfigurationLoaded = Signal()


class _StubGalvo(GalvoControlWidget):
    """A galvo control that only counts its refreshes (no core)."""

    def __init__(self, parent: QWidget) -> None:
        QWidget.__init__(self, parent)
        self.refreshes = 0

    def refresh(self) -> None:
        self.refreshes += 1


def _record_threads(monkeypatch: pytest.MonkeyPatch) -> list[tuple[str, Any, bool]]:
    """Record every progress and result slot call with its thread (GUI or not)."""
    calls: list[tuple[str, Any, bool]] = []
    for name in ("_on_progress", "_on_run_done"):
        original = getattr(GalvoCalibrationPanel, name)

        def wrapper(
            self: GalvoCalibrationPanel,
            *args: Any,
            _name: str = name,
            _original: Any = original,
        ) -> None:
            on_gui = threading.current_thread() is threading.main_thread()
            calls.append((_name, args, on_gui))
            _original(self, *args)

        monkeypatch.setattr(GalvoCalibrationPanel, name, wrapper)
    return calls


@pytest.fixture
def rig(monkeypatch: pytest.MonkeyPatch) -> Iterator[Any]:
    # The runner of the fake rig gets plain psygnal events, not the Qt signaler
    # ``auto`` picks while a QApplication exists. The Qt signaler's connections
    # are made from the MDA thread while the test's event loop spins, and under
    # CPU load that stalled the loop for good (the GUI thread idle in poll with
    # no timer firing) in about half of the runs of this file. The panel does
    # not depend on the backend: it takes the runner's events through a relay.
    monkeypatch.setenv("PYMM_SIGNALS_BACKEND", "psygnal")
    with fakes.FakeRig() as r:
        r.core.events = _Events()
        yield r
    del r
    # The fake rig is a reference cycle holding QObjects (the runner's Qt
    # signaler, the events above). Collect it here, on the GUI thread: left to
    # the cyclic collector, it can be freed on a worker thread of a later test,
    # and a QObject deleted off its thread can deadlock the event loop.
    gc.collect()


def _factory(
    rig: Any,
) -> Callable[[Any, CalibrationPlan, Callable[[Progress], None]], CalibrationSequence]:
    def make(
        mmc: Any, plan: CalibrationPlan, on_progress: Callable[[Progress], None]
    ) -> CalibrationSequence:
        return CalibrationSequence(
            mmc,
            plan,
            on_progress=on_progress,
            lasers_off=rig.lasers_off,
            sleep=lambda s: None,
            volume_timeout_s=30.0,
            poll_s=0.01,
            join_timeout_s=10.0,
        )

    return make


@pytest.fixture
def window(qtbot: QtBot) -> Iterator[QWidget]:
    """Stands for the main window: the panel's parent."""
    win = QWidget()
    qtbot.addWidget(win)
    yield win


@pytest.fixture
def made(qtbot: QtBot) -> Iterator[list[GalvoCalibrationPanel]]:
    """Panels made in a test; each is shut down (worker joined) at the end."""
    panels: list[GalvoCalibrationPanel] = []
    yield panels
    for p in panels:
        try:
            assert p.shutdown(20.0)
        except RuntimeError:  # already deleted by the test
            pass


def _panel(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> GalvoCalibrationPanel:
    panel = GalvoCalibrationPanel(
        mmcore=rig.core,
        parent=window,
        sequence_factory=_factory(rig),
        close_wait_s=20.0,
    )
    made.append(panel)
    panel.laser.setCurrentText("561nm")
    panel.planes.setValue(81)
    panel.step.setValue(0.5)
    panel.moves.setText("5, 10")
    panel.settle.setValue(0.25)
    panel.sample.setText("synthetic beads")
    panel.out_dir.setText(str(tmp_path / "runs"))
    return panel


def _wait_idle(qtbot: QtBot, panel: GalvoCalibrationPanel) -> None:
    qtbot.waitUntil(lambda: not panel.running, timeout=RUN_TIMEOUT_MS)
    qtbot.waitUntil(lambda: panel.shown is not None, timeout=RUN_TIMEOUT_MS)


def _run(qtbot: QtBot, rig: Any, panel: GalvoCalibrationPanel) -> Any:
    assert panel.start()
    _wait_idle(qtbot, panel)
    rig.join_threads()
    shown = panel.shown
    assert shown is not None
    return shown


def _accepted_files(tmp_path: Path) -> list[Path]:
    return sorted((tmp_path / "runs").glob("*/accepted.json"))


def _answer(panel: GalvoCalibrationPanel, yes: bool) -> list[tuple[str, str]]:
    asked: list[tuple[str, str]] = []

    def ask(title: str, text: str) -> bool:
        asked.append((title, text))
        return yes

    panel._ask = ask  # type: ignore[method-assign]
    return asked


# --------------------------------------------------------------------------- #
# idle states
# --------------------------------------------------------------------------- #


def _bare_core(groups: list[str], engine: Any = None) -> MagicMock:
    core = MagicMock()
    core.getAvailableConfigGroups.return_value = groups
    core.getAvailableConfigs.return_value = ["561nm"]
    core.mda.is_running.return_value = False
    core.mda.engine = engine
    return core


@pytest.mark.parametrize(
    "core",
    [
        _bare_core([]),
        _bare_core(["Lasers"]),  # a configuration, but no ASI engine (demo)
    ],
    ids=["no-configuration", "not-asi"],
)
def test_panel_without_a_rig_configuration(
    qtbot: QtBot, window: QWidget, core: MagicMock
) -> None:
    panel = GalvoCalibrationPanel(mmcore=core, parent=window)
    assert not panel.start_btn.isEnabled()
    assert panel.laser.count() == 0
    assert panel.status_label.text() == (
        "Slice slope in use: 100.000 um/deg (nominal, never measured)"
    )
    assert not panel.accept_btn.isEnabled()
    assert not panel.cancel_btn.isEnabled()
    panel.sample.setText("beads")
    assert panel.start() is False  # check_ready refuses
    assert "ASI SPIM engine" in panel.problems.text()
    assert not panel.running
    panel.hide()
    panel.show()
    panel.close()


def test_presets_refresh_on_configuration_load(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    assert panel.start_btn.isEnabled()
    assert [panel.laser.itemText(i) for i in range(panel.laser.count())] == list(
        fakes.PRESETS
    )
    rig.core.presets[fakes.LASER_GROUP] = ("488nm",)
    assert save_slice_calibration(
        SliceCalibrationV1(
            slope_um_per_deg=91.234,
            uncertainty_um_per_deg=0.05,
            measured_at="2026-12-10T10:00:00-06:00",
            method="test method",
            sample="beads",
            raw_data_path=str(tmp_path),
        )
    )
    assert "nominal" in panel.status_label.text()
    rig.core.events.systemConfigurationLoaded.emit()
    assert [panel.laser.itemText(i) for i in range(panel.laser.count())] == ["488nm"]
    assert panel.status_label.text() == (
        "Slice slope in use: 91.234 +/- 0.050 um/deg, measured 2026-12-10, test method"
    )


def test_a_refused_stored_slope_is_said(
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
    settings: Any,
) -> None:
    settings.galvo.slice_calibration = SliceCalibrationV1(
        slope_um_per_deg=1000.0, method="hand edit", measured_at="2026-01-01"
    )
    panel = _panel(rig, window, made, tmp_path)
    text = panel.status_label.text()
    assert text.startswith("Slice slope in use: 100.000 um/deg (nominal). ")
    assert "was refused" in text


def test_derived_scan_length_and_volumes(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    assert "Scan length 40 um" in panel.derived.text()
    assert "10 volumes" in panel.derived.text()
    panel.moves.setText("5, x")
    assert "cannot read 'x'" in panel.derived.text()


# --------------------------------------------------------------------------- #
# a full run
# --------------------------------------------------------------------------- #


def test_full_run_then_explicit_accept(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls = _record_threads(monkeypatch)
    stub = _StubGalvo(window)
    panel = _panel(rig, window, made, tmp_path)
    assert panel.start()
    # while running: no second start, parameters locked, cancel offered
    assert panel.running
    assert panel.start() is False
    assert not panel.start_btn.isEnabled()
    assert panel.cancel_btn.isEnabled()
    assert not panel.params.isEnabled()
    _wait_idle(qtbot, panel)
    rig.join_threads()

    shown = panel.shown
    assert shown is not None and shown.status == "completed", shown
    fit = shown.fit
    assert fit is not None
    assert abs(fit.slope_um_per_deg / TRUE_SLOPE - 1) < 0.005
    progress = [args for name, args, _ in calls if name == "_on_progress"]
    assert progress, "no progress arrived"
    assert progress[-1][1:] == (10, 10)
    assert [name for name, _, _ in calls].count("_on_run_done") == 1
    assert all(on_gui for *_, on_gui in calls), "a report ran off the GUI thread"
    assert panel.progress.maximum() == 10
    text = panel.result_label.text()
    assert f"{fit.slope_um_per_deg:.3f} +/- {fit.slope_se_um_per_deg:.3f}" in text
    assert "Fit residual rms" in text
    assert "matched per move" in text
    assert "The two rulers differ by" in text
    assert "sweep" in text and "more galvo angle" in text
    assert str(shown.run_dir) in text
    assert rig.restored() == []
    # the bead counts reach the run and the stored result
    assert shown.matched_beads["Camera-1"]
    assert len(shown.matched_beads["Camera-1"]) == 9
    assert shown.run_dir is not None
    stored = json.loads((shown.run_dir / storage.RESULT_FILE).read_text())
    assert stored["matched_beads"] == shown.matched_beads

    # negative control: a finished run changes nothing by itself
    assert slice_calibration().slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    assert _accepted_files(tmp_path) == []
    assert stub.refreshes == 0
    assert panel.accept_btn.isEnabled()

    # negative control: the dialog answered Cancel changes nothing
    asked = _answer(panel, yes=False)
    panel.accept_btn.click()
    assert len(asked) == 1
    assert slice_calibration().slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    assert _accepted_files(tmp_path) == []
    assert stub.refreshes == 0
    assert "nominal, never measured" in panel.status_label.text()

    # confirmed: stored, written, controls refreshed, status updated
    asked = _answer(panel, yes=True)
    panel.accept_btn.click()
    title, body = asked[0]
    assert "Accept" in title
    assert "100.000 um/deg (nominal, never measured)" in body
    assert f"{fit.slope_um_per_deg:.3f}" in body
    assert "requested steps become real steps" in body
    assert "keep the slope recorded with them" in body
    assert "Warnings:" in body
    cal = slice_calibration()
    assert cal.slope_um_per_deg == pytest.approx(fit.slope_um_per_deg)
    assert cal.method == acceptance.METHOD_NAME
    assert cal.sample == "synthetic beads"
    assert _accepted_files(tmp_path) == [shown.run_dir / storage.ACCEPTED_FILE]
    assert stub.refreshes == 1
    assert f"{fit.slope_um_per_deg:.3f} +/- " in panel.status_label.text()
    assert "measured" in panel.status_label.text()
    assert str(shown.run_dir / storage.ACCEPTED_FILE) in panel.message.text()


def test_accept_needs_no_running_acquisition(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _run(qtbot, rig, panel)
    assert panel.accept_btn.isEnabled()
    monkeypatch.setattr(rig.core.mda, "is_running", lambda: True)
    panel._on_mda_changed()
    assert not panel.accept_btn.isEnabled()
    asked = _answer(panel, yes=True)
    assert panel.accept() is False
    assert asked == []
    assert slice_calibration().slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG


def test_runner_events_reach_the_panel_on_the_gui_thread(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The runner's start/finish events come from its thread; the panel acts on
    the GUI thread."""
    seen: list[bool] = []
    original = GalvoCalibrationPanel._on_mda_changed

    def record(self: GalvoCalibrationPanel, *args: Any) -> None:
        seen.append(threading.current_thread() is threading.main_thread())
        original(self, *args)

    monkeypatch.setattr(GalvoCalibrationPanel, "_on_mda_changed", record)
    panel = _panel(rig, window, made, tmp_path)
    events = rig.core.mda.events
    thread = threading.Thread(
        target=lambda: (
            events.sequenceStarted.emit(None),
            events.sequenceFinished.emit(None),
        )
    )
    thread.start()
    thread.join()
    qtbot.waitUntil(lambda: len(seen) == 2, timeout=10_000)
    assert seen == [True, True]
    assert panel.start_btn.isEnabled()


def test_settings_file_not_holding_the_value_is_shown(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _run(qtbot, rig, panel)
    written = tmp_path / "accepted.json"
    outcome = acceptance.AcceptOutcome(
        True,
        "Accepted: slope 91 um/deg. The settings file does not show it.",
        persisted=False,
        accepted_file=written,
    )
    monkeypatch.setattr(panel_module.acceptance, "accept", lambda *a, **k: outcome)
    _answer(panel, yes=True)
    assert panel.accept()
    assert "The settings file does not hold the value" in panel.message.text()
    assert str(written) in panel.message.text()


# --------------------------------------------------------------------------- #
# cancel, failure, refusal
# --------------------------------------------------------------------------- #


def test_cancel_during_a_run_restores_and_returns_to_idle(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    rig.pause_at = (1, 20)
    panel = _panel(rig, window, made, tmp_path)
    assert panel.start()
    qtbot.waitUntil(rig.paused.is_set, timeout=RUN_TIMEOUT_MS)
    panel.cancel_btn.click()
    assert panel.progress_msg.text() == "Cancelling, restoring the rig..."
    assert not panel.cancel_btn.isEnabled()
    _wait_idle(qtbot, panel)
    rig.join_threads()
    shown = panel.shown
    assert shown is not None and shown.status == "cancelled"
    assert rig.restored() == []
    assert rig.lasers_off_last()
    assert not panel.accept_btn.isEnabled()
    assert panel.start_btn.isEnabled()
    assert panel.params.isEnabled()
    assert "cancelled" in panel.result_label.text()
    assert "Run cancelled." in panel.progress_msg.text()


def test_failed_run_shows_error_and_restore_report(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    rig.fail_at = (2, 30)
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.status == "failed"
    text = panel.result_label.text()
    assert "Error:" in text
    assert "errored" in text
    assert "Restore:" in text
    assert "stage: ok" in text
    assert "CHECK THE RIG" not in text
    assert not panel.accept_btn.isEnabled()
    assert rig.restored() == []


def test_a_failed_restore_step_is_shown_prominently(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    rig.xy_fail = lambda x, y: (x, y) == XY0  # every move back to the start fails
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.status == "failed"
    text = panel.result_label.text()
    assert text.startswith("<b>CHECK THE RIG: The stage could not be put back")
    assert "stage: <b>FAILED</b>" in text


def test_check_ready_problems_are_shown_and_nothing_runs(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    panel.sample.setText("  ")
    panel.moves.setText("30")
    assert panel.start() is False
    text = panel.problems.text()
    assert text.startswith("Not started:")
    assert "Describe the sample" in text
    assert "more than 25 %" in text
    assert not panel.running
    assert rig.core.writes() == []
    assert rig.core.mda_calls == []
    assert not (tmp_path / "runs").exists()


# --------------------------------------------------------------------------- #
# run folders, revert, restore
# --------------------------------------------------------------------------- #


def _line(text: str, start: str) -> str:
    return next(x for x in text.split("<br>") if x.startswith(start))


def test_load_run_folder_shows_the_same_numbers(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    live = panel.result_label.text()
    viewer = GalvoCalibrationPanel(mmcore=_bare_core([]), parent=window)
    made.append(viewer)
    assert viewer.load_run_folder(shown.run_dir)
    _wait_idle(qtbot, viewer)
    loaded = viewer.shown
    assert loaded is not None and loaded.origin == "folder"
    text = viewer.result_label.text()
    for start in ("<b>Slope:", "Step:", "Pixel ruler:", "Fit residual rms:"):
        assert _line(text, start) == _line(live, start)
    assert loaded.sample == "synthetic beads"
    assert loaded.matched_beads == shown.matched_beads
    assert "Re-analysed from the folder" in text
    assert "stage: ok" in text  # the stored restore report
    assert viewer.accept_btn.isEnabled()  # a loaded folder with a fit
    asked = _answer(viewer, yes=True)
    assert viewer.accept()
    assert asked
    assert slice_calibration().slope_um_per_deg == pytest.approx(
        loaded.fit.slope_um_per_deg if loaded.fit else 0.0
    )


def test_load_of_a_bad_folder_shows_why(
    qtbot: QtBot, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    viewer = GalvoCalibrationPanel(mmcore=_bare_core([]), parent=window)
    made.append(viewer)
    assert viewer.load_run_folder(tmp_path)
    _wait_idle(qtbot, viewer)
    assert viewer.shown is not None and viewer.shown.fit is None
    assert "cannot read" in viewer.result_label.text()
    assert not viewer.accept_btn.isEnabled()


def test_revert_to_nominal_and_restore_from_folder(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    stub = _StubGalvo(window)
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.fit is not None and shown.run_dir is not None
    _answer(panel, yes=True)
    assert panel.accept()
    measured = slice_calibration().slope_um_per_deg
    assert measured != NOMINAL_SLICE_SLOPE_UM_PER_DEG

    # declined: nothing changes
    _answer(panel, yes=False)
    assert panel.revert_to_nominal() is False
    assert slice_calibration().slope_um_per_deg == measured

    _answer(panel, yes=True)
    assert panel.revert_to_nominal()
    assert slice_calibration().slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    assert "nominal, never measured" in panel.status_label.text()
    assert stub.refreshes == 2

    _answer(panel, yes=False)
    assert panel.restore_from_folder(shown.run_dir) is False
    assert slice_calibration().slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG

    asked = _answer(panel, yes=True)
    assert panel.restore_from_folder(shown.run_dir)
    assert f"{measured:.3f}" in asked[0][1]
    assert slice_calibration().slope_um_per_deg == measured
    assert "measured" in panel.status_label.text()
    assert stub.refreshes == 3

    assert panel.restore_from_folder(tmp_path) is False  # no accepted.json
    assert "Cannot restore" in panel.message.text()
    assert slice_calibration().slope_um_per_deg == measured


# --------------------------------------------------------------------------- #
# lifetime
# --------------------------------------------------------------------------- #


def _start_and_hold(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> tuple[GalvoCalibrationPanel, threading.Thread]:
    rig.pause_at = (1, 20)
    panel = _panel(rig, window, made, tmp_path)
    assert panel.start()
    assert panel._job is not None
    thread = panel._job.thread
    qtbot.waitUntil(rig.paused.is_set, timeout=RUN_TIMEOUT_MS)
    assert thread.is_alive()
    return panel, thread


def test_closing_the_panel_while_running_cancels_and_joins(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel, thread = _start_and_hold(qtbot, rig, window, made, tmp_path)
    panel.close()
    assert not thread.is_alive()
    rig.join_threads()
    assert rig.restored() == []


def test_deleting_the_panel_while_running_cancels_and_joins(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel, thread = _start_and_hold(qtbot, rig, window, made, tmp_path)
    made.remove(panel)
    panel.deleteLater()
    QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete.value)
    assert not thread.is_alive()
    rig.join_threads()
    assert rig.restored() == []


def test_closing_the_main_window_while_running_restores_first(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    """The window's own ``closeEvent`` (which unloads the devices) comes after."""
    seen: list[tuple[bool, list[str]]] = []

    class _Window(QWidget):
        def closeEvent(self, a0: Any) -> None:
            seen.append((thread.is_alive(), rig.restored()))
            super().closeEvent(a0)

    main = _Window()
    qtbot.addWidget(main)
    panel, thread = _start_and_hold(qtbot, rig, main, made, tmp_path)
    CloseGuard(main, panel.shutdown, parent=panel)
    main.show()
    assert main.close()
    assert seen == [(False, [])]
    rig.join_threads()
    assert rig.lasers_off_last()
