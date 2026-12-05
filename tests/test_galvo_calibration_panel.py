"""The galvo calibration dock panel, on the fake rig of the sequence tests.

The panel runs the real ``CalibrationSequence`` (real ``MDARunner`` and
``ASISPIMEngine`` on the fake core of ``_galvo_calibration_fakes.py``) on its
worker thread; results are checked against the fake's true step of 0.455 um
(slope 91 um/deg at 0.005 deg per plane).
"""

from __future__ import annotations

import dataclasses
import enum
import gc
import html
import importlib.util
import json
import math
import re
import sys
import threading
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import numpy as np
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
from pymmcore_gui.galvo_calibration.analysis import (
    Geometry,
    ShiftEstimate,
    fit_calibration,
)
from pymmcore_gui.galvo_calibration.panel import GalvoCalibrationPanel
from pymmcore_gui.galvo_calibration.plugin import CloseGuard
from pymmcore_gui.galvo_calibration.sequence import (
    DEFAULT_JOIN_TIMEOUT_S,
    EPI_MODE_MESSAGE,
    FOREIGN_SENTENCE,
    FOREIGN_STEP,
    RESTORE_MARGIN_S,
    WORST_CASE_STOP_S,
    CalibrationSequence,
    RestoreStep,
)
from pymmcore_gui.galvo_calibration.sequence import Progress as Progress_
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
    # The runner of the fake rig uses the Qt signaler, as in the application
    # (``pymmcore_gui`` sets ``PYMM_SIGNALS_BACKEND=qt``).
    monkeypatch.setenv("PYMM_SIGNALS_BACKEND", "qt")
    with fakes.FakeRig() as r:
        assert isinstance(r.core.mda.events, QObject), "not the Qt signaler"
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


def _wait_until(
    condition: Callable[[], bool], timeout_ms: int = RUN_TIMEOUT_MS
) -> None:
    """Process events until ``condition()`` holds; AssertionError at the timeout.

    Not ``qtbot.waitUntil``: that connects a new ``QTimer`` to a Python callable
    every 10 ms, and PyQt6 can kill such a connection while it is being made
    if another thread disconnects a signal by its ``Connection`` object at that
    moment, which the MDA thread does at the end of every run with the Qt
    signaler (``pymmcore_plus._util.listeners_connected``). The dead timer then
    never ends pytest-qt's event loop. This loop makes no connection.
    """
    deadline = time.monotonic() + timeout_ms / 1000.0
    while True:
        QCoreApplication.processEvents()
        if condition():
            return
        assert time.monotonic() < deadline, f"not reached within {timeout_ms} ms"
        time.sleep(0.005)


def _wait_idle(qtbot: QtBot, panel: GalvoCalibrationPanel) -> None:
    _wait_until(lambda: not panel.running)
    _wait_until(lambda: panel.shown is not None)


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


def _tell(panel: GalvoCalibrationPanel) -> list[tuple[str, str]]:
    """Record the notices (OK-only boxes) instead of showing them."""
    told: list[tuple[str, str]] = []

    def inform(title: str, text: str) -> None:
        told.append((title, text))

    panel._inform = inform  # type: ignore[method-assign]
    return told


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
            events.sequenceStarted.emit(None, {}),
            events.sequenceFinished.emit(None),
        )
    )
    thread.start()
    thread.join()
    _wait_until(lambda: len(seen) == 2, 10_000)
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
    monkeypatch.setattr(acceptance, "accept", lambda *a, **k: outcome)
    _answer(panel, yes=True)
    assert panel.accept()
    assert "The settings file does not hold the value" in panel.message.text()
    assert str(written) in panel.message.text()


class _OtherSignals(QObject):
    """An object that has nothing to do with the panel."""

    changed = Signal()


class _InstantSequence:
    """Reports one step and ends at once (no rig, no MDA)."""

    def __init__(self, on_progress: Callable[[Progress], None]) -> None:
        self._on_progress = on_progress

    def run(self) -> Any:
        self._on_progress(Progress_("one step", 1, 2))
        return "no run"

    def cancel(self) -> None:
        pass


def test_reports_arrive_while_another_thread_disconnects_by_connection(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    """The worker's reports do not go through a PyQt slot proxy.

    In PyQt6 ``signal.disconnect(<Connection>)`` on any thread disables the
    proxy of a connection to a Python callable that another thread is making at
    that moment, for good and without an error. The MDA thread disconnects that
    way at the end of every run (Qt signaler), so a report connected while an
    acquisition ends could be lost; decorated slots have no proxy.
    """
    panel = _panel(rig, window, made, tmp_path)  # built before the hammer starts
    panel._sequence_factory = lambda mmc, plan, on_progress: _InstantSequence(
        on_progress
    )
    stop = threading.Event()
    cycles = [0]

    def hammer() -> None:
        other = _OtherSignals()

        def slot() -> None:
            pass

        while not stop.is_set():
            other.changed.disconnect(other.changed.connect(slot))
            # this thread has no event loop: free its dead proxies now, or
            # they pile up until the thread ends
            QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete.value)
            cycles[0] += 1

    thread = threading.Thread(target=hammer, name="hammer", daemon=True)
    thread.start()
    try:
        _wait_until(lambda: cycles[0] > 100, 10_000)
        for i in range(100):
            assert panel.start(), i
            _wait_until(lambda: panel.progress.format() == "failed", 10_000)
            assert (panel.progress.value(), panel.progress.maximum()) == (1, 2), i
            assert not panel.running
            assert panel.load_run_folder(tmp_path / "missing"), i
            _wait_until(lambda: panel.progress.format() == "idle", 10_000)
    finally:
        stop.set()
        thread.join()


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
    _wait_until(rig.paused.is_set)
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
    angles = _line(live, "Scan axis to stage X")
    assert re.search(r"axes angle \d+\.\d\d deg \(90 expected\)", angles)
    assert "deg apart" not in angles
    assert _line(text, "Scan axis to stage X") == angles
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

    told = _tell(panel)
    asked = _answer(panel, yes=True)
    assert panel.restore_from_folder(tmp_path) is False  # no accepted.json
    assert "Cannot restore" in panel.message.text()
    assert asked == [] and len(told) == 1  # a notice, no question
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
    _wait_until(rig.paused.is_set)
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


def test_closing_the_panel_says_why_it_blocks_before_it_waits(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel, thread = _start_and_hold(qtbot, rig, window, made, tmp_path)
    assert panel._job is not None
    job = panel._job
    seen: list[str] = []
    real_stop = job.stop

    def stop(timeout_s: float) -> bool:
        seen.append(panel.progress_msg.text())  # what the user sees while blocked
        return real_stop(timeout_s)

    job.stop = stop  # type: ignore[method-assign]
    panel.close()
    assert seen == ["Cancelling, restoring the rig..."]
    assert not thread.is_alive()
    rig.join_threads()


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
        def closeEvent(self, event: Any) -> None:
            seen.append((thread.is_alive(), rig.restored()))
            super().closeEvent(event)

    main = _Window()
    qtbot.addWidget(main)
    panel, thread = _start_and_hold(qtbot, rig, main, made, tmp_path)
    CloseGuard(main, panel.shutdown, parent=panel)
    main.show()
    assert main.close()
    assert seen == [(False, [])]
    rig.join_threads()
    assert rig.lasers_off_last()


# --------------------------------------------------------------------------- #
# running means a job is held, not only a live worker (review S2)
# --------------------------------------------------------------------------- #


def test_running_holds_until_the_result_is_taken_over(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    """Between the death of the worker and the delivery of ``done`` a Start must
    not begin a second run: the end of the first would orphan it."""
    panel = _panel(rig, window, made, tmp_path)
    built: list[_InstantSequence] = []

    def factory(
        mmc: Any, plan: Any, on_progress: Callable[[Progress_], None]
    ) -> _InstantSequence:
        built.append(_InstantSequence(on_progress))
        return built[-1]

    panel._sequence_factory = factory
    assert panel.start()
    job = panel._job
    assert job is not None
    job.thread.join(10.0)  # the worker is gone; no event has been processed yet
    assert not job.alive()
    assert panel.running
    assert panel.start() is False
    assert panel.load_run_folder(tmp_path) is False
    panel.refresh()
    assert not panel.start_btn.isEnabled()
    assert not panel.load_btn.isEnabled()
    assert len(built) == 1
    _wait_until(lambda: not panel.running)  # done delivered, job taken over
    assert panel.shown is not None
    assert panel.start_btn.isEnabled()
    assert panel.start()  # now a new one may start
    assert len(built) == 2
    _wait_until(lambda: not panel.running)


# --------------------------------------------------------------------------- #
# Accept only when nothing forbids it (review: blockers reach the panel)
# --------------------------------------------------------------------------- #


def _edited_run_json(run_dir: Path, **changes: Any) -> None:
    path = run_dir / storage.RUN_FILE
    data = json.loads(path.read_text())
    data.update(changes)
    path.write_text(json.dumps(data))


def _viewer(
    qtbot: QtBot, window: QWidget, made: list[GalvoCalibrationPanel], folder: Path
) -> GalvoCalibrationPanel:
    viewer = GalvoCalibrationPanel(mmcore=_bare_core([]), parent=window)
    made.append(viewer)
    assert viewer.load_run_folder(folder)
    _wait_idle(qtbot, viewer)
    return viewer


def test_accept_is_disabled_for_a_folder_that_did_not_complete(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.run_dir is not None
    _edited_run_json(shown.run_dir, status="cancelled")
    viewer = _viewer(qtbot, window, made, shown.run_dir)
    assert viewer.shown is not None and viewer.shown.fit is not None
    assert not viewer.accept_btn.isEnabled()
    text = viewer.result_label.text()
    assert "Accept is not possible" in text
    # in the area, not only in a tooltip (the area is rich text: quotes escaped)
    assert html.escape("ended as 'cancelled', not 'completed'") in text
    assert "ended as 'cancelled'" in viewer.accept_btn.toolTip()
    asked = _answer(viewer, yes=True)
    assert viewer.accept() is False
    assert asked == []
    assert slice_calibration().slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    assert _accepted_files(tmp_path) == []


def test_accept_is_disabled_for_a_folder_with_missing_files(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.run_dir is not None
    (shown.run_dir / storage.RESULT_FILE).unlink()
    viewer = _viewer(qtbot, window, made, shown.run_dir)
    assert viewer.shown is not None and viewer.shown.fit is not None
    assert not viewer.accept_btn.isEnabled()
    text = viewer.result_label.text()
    assert "Accept is not possible" in text
    assert "The run folder is incomplete" in text
    assert "There is no result.json." in text


def test_accept_is_disabled_while_the_tilt_sign_is_unconfirmed(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.fit is not None and panel.accept_btn.isEnabled()
    other = shown.fit.step_um * 1.02
    fit = dataclasses.replace(
        shown.fit, tilt_sign_matters=True, step_um_opposite_row_sign=other
    )
    panel._show(dataclasses.replace(shown, fit=fit))
    panel._update_buttons()
    assert not panel.accept_btn.isEnabled()
    text = panel.result_label.text()
    assert "Accept is not possible" in text
    assert "has not been confirmed" in text
    # both candidates, in the blocker and in the fit lines
    other_slope = other / fit.deg_per_plane
    assert text.count(f"{other_slope:.2f}") >= 1
    assert "Tilt sign not confirmed" in text
    assert f"{other_slope:.3f} um/deg" in text
    assert f"{fit.slope_um_per_deg:.3f} um/deg" in text
    assert panel.accept() is False


def test_a_clean_result_shows_no_blocker_and_accept_is_open(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _run(qtbot, rig, panel)
    assert panel.accept_btn.isEnabled()
    assert panel.accept_btn.toolTip() == ""
    assert "Accept is not possible" not in panel.result_label.text()


def test_accept_records_the_measurement_time_and_shows_it(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.fit is not None and shown.measured_at  # the last volume's time
    assert storage.parse_time(shown.measured_at) is not None
    shown.measured_at = "2026-01-02T03:04:05+00:00"  # long ago: not the click time
    asked = _answer(panel, yes=True)
    assert panel.accept()
    body = asked[0][1]
    fit = shown.fit
    assert f"{fit.slope_um_per_deg:.3f} +/- {fit.slope_se_um_per_deg:.3f}" in body
    assert "Measured at: 2026-01-02T03:04:05+00:00" in body
    assert "Sample: 'synthetic beads'" in body
    assert "Now in use: 100.000 um/deg (nominal, never measured)" in body
    assert str(shown.run_dir) in body
    stored = slice_calibration()
    when = storage.parse_time(stored.measured_at)
    assert when is not None
    assert when == storage.parse_time("2026-01-02T03:04:05+00:00")


def test_accept_of_an_unknown_measurement_time_says_so(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    shown.measured_at = ""
    asked = _answer(panel, yes=False)
    assert panel.accept() is False
    assert "Measured at: unknown (the time of the click is recorded)" in asked[0][1]


def test_a_loaded_folder_is_accepted_with_its_own_measurement_time(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.run_dir is not None
    run = storage.load_run(shown.run_dir)
    volumes = run.run["volumes"]
    for v in volumes:
        v["time"] = "2026-03-04T05:06:07+00:00"
    _edited_run_json(shown.run_dir, volumes=volumes)
    viewer = _viewer(qtbot, window, made, shown.run_dir)
    assert viewer.shown is not None
    assert viewer.shown.measured_at == "2026-03-04T05:06:07+00:00"
    asked = _answer(viewer, yes=True)
    assert viewer.accept()
    assert "Measured at: 2026-03-04T05:06:07+00:00" in asked[0][1]
    when = storage.parse_time(slice_calibration().measured_at)
    assert when == storage.parse_time("2026-03-04T05:06:07+00:00")


# --------------------------------------------------------------------------- #
# restore from a folder: preview first (review S3)
# --------------------------------------------------------------------------- #


def _accepted_folder(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> tuple[GalvoCalibrationPanel, Path, float]:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.run_dir is not None
    _answer(panel, yes=True)
    assert panel.accept()
    slope = slice_calibration().slope_um_per_deg
    return panel, shown.run_dir, slope


def test_restore_shows_what_the_file_holds_before_anything_changes(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel, run_dir, slope = _accepted_folder(qtbot, rig, window, made, tmp_path)
    _answer(panel, yes=True)
    assert panel.revert_to_nominal()
    asked = _answer(panel, yes=False)
    assert panel.restore_from_folder(run_dir) is False
    assert len(asked) == 1
    title, body = asked[0]
    assert "Restore" in title
    rec = storage.read_json(run_dir / storage.ACCEPTED_FILE)
    assert f"File: {run_dir / storage.ACCEPTED_FILE}" in body
    assert f"Slope: {slope:.3f} +/- " in body
    assert f"Measured at: {rec['record']['measured_at']}" in body
    assert "Sample: synthetic beads" in body
    assert f"Method: {acceptance.METHOD_NAME}" in body
    assert f"Accepted at: {rec['accepted_at']}" in body
    assert f"Run folder: {rec['run_dir']}" in body
    assert "Now in use: 100.000 um/deg (nominal, never measured)" in body
    # nothing was changed by looking
    assert slice_calibration().slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG


@pytest.mark.parametrize(
    ("edit", "words"),
    [
        (lambda d: d["record"].update(method="typed by hand"), "not made by this"),
        (lambda d: d.update(format_version=99), "newer than"),
        (lambda d: d["record"].update(measured_at="next year"), "not a date"),
        (lambda d: d["record"].update(slope_um_per_deg=5000.0), "not plausible"),
    ],
    ids=["method", "version", "date", "slope"],
)
def test_restore_with_problems_shows_them_and_offers_no_way_to_proceed(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
    edit: Callable[[dict[str, Any]], Any],
    words: str,
) -> None:
    panel, run_dir, _ = _accepted_folder(qtbot, rig, window, made, tmp_path)
    _answer(panel, yes=True)
    assert panel.revert_to_nominal()
    path = run_dir / storage.ACCEPTED_FILE
    data = storage.read_json(path)
    edit(data)
    path.write_text(json.dumps(data))
    asked = _answer(panel, yes=True)  # would confirm, if it were asked
    told = _tell(panel)
    assert panel.restore_from_folder(run_dir) is False
    assert asked == []  # no question, so no way to say yes
    assert len(told) == 1
    assert words in told[0][1]
    assert "Problems:" in told[0][1]
    assert "Nothing was changed." in told[0][1]
    assert words in panel.message.text()
    assert slice_calibration().slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG


# --------------------------------------------------------------------------- #
# the restore report is shown at the top (review: never only in the log)
# --------------------------------------------------------------------------- #


def _bare_shown(restore: list[RestoreStep]) -> panel_module._Shown:
    return panel_module._Shown(
        origin="run",
        status="completed",
        error="",
        fit=None,
        camera="",
        run_dir=None,
        sample="",
        n_volumes=0,
        restore=restore,
    )


def test_a_foreign_acquisition_during_the_restore_is_the_first_thing_shown(
    window: QWidget,
) -> None:
    panel = GalvoCalibrationPanel(mmcore=_bare_core([]), parent=window)
    steps = [
        RestoreStep("lasers_off", True, "all lasers off"),
        RestoreStep(FOREIGN_STEP, False, FOREIGN_SENTENCE),
    ]
    text = panel.result_html(_bare_shown(steps))
    first = text.split("<br>")[0]
    assert first.startswith("<b>CHECK THE RIG: Another acquisition was running")
    assert (
        "lasers were switched off and the stage and galvo were moved under it" in first
    )
    assert "discard that acquisition" in first
    assert text.index("CHECK THE RIG") < text.index("Status:")
    assert f"{FOREIGN_STEP}: <b>FAILED</b>" in text  # and in the report below


def test_every_failed_restore_step_is_shown_at_the_top(window: QWidget) -> None:
    panel = GalvoCalibrationPanel(mmcore=_bare_core([]), parent=window)
    steps = [
        RestoreStep("acquisition", False, "the volume did not stop within 30 s"),
        RestoreStep("lasers_off", True, "all lasers off"),
        RestoreStep("stage", False, "back at (1.00, 2.00), 5.00 um from the start"),
        RestoreStep("some_new_step", False, "boom"),
    ]
    lines = panel.result_html(_bare_shown(steps)).split("<br>")
    top = list(lines[:3])
    assert all(x.startswith("<b>CHECK THE RIG:") for x in top)
    assert "The calibration volume could not be stopped" in top[0]
    assert "The stage could not be put back" in top[1]
    assert "some_new_step" in top[2] and "boom" in top[2]
    assert not any("CHECK THE RIG" in x for x in lines[3:])
    # no failure, no block
    ok = panel.result_html(_bare_shown([RestoreStep("stage", True, "")]))
    assert "CHECK THE RIG" not in ok


# --------------------------------------------------------------------------- #
# what the result area says
# --------------------------------------------------------------------------- #


def test_the_two_rulers_line_says_what_their_agreement_rules_out(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _run(qtbot, rig, panel)
    line = _line(panel.result_label.text(), "The two rulers differ by")
    assert panel_module.RULER_SCOPE_SENTENCE in line
    assert "rules out only a scale error common to both stage axes" in line
    assert "stage-referenced" in line and "pixel-referenced" in line


def test_every_warning_of_the_fit_is_shown(
    qtbot: QtBot,
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    shown = _run(qtbot, rig, panel)
    assert shown.fit is not None
    fit = dataclasses.replace(
        shown.fit, warnings=("First fit warning.", "Second fit warning.")
    )
    # the run's own list lacks them (a loaded folder or an older record)
    panel._show(dataclasses.replace(shown, fit=fit, warnings=["Run warning."]))
    lines = panel.result_label.text().split("<br>")
    assert "Warning: Run warning." in lines
    assert "Warning: First fit warning." in lines
    assert "Warning: Second fit warning." in lines
    # once each when both lists hold one
    panel._show(dataclasses.replace(shown, fit=fit, warnings=["First fit warning."]))
    assert panel.result_label.text().count("First fit warning.") == 1


def test_the_informational_tilt_warning_reaches_the_panel(
    window: QWidget, tmp_path: Path
) -> None:
    # a real fit of exact shifts at 1 deg stage tilt along the scan axis
    g = Geometry()
    pos = np.asarray(
        [(0, 0), (10, 0), (-10, 0), (0, 10), (0, -10), (20, 0), (0, 20), (0, 0)],
        dtype=float,
    )
    tilt = math.tan(math.radians(1.0))
    shifts = []
    for x, y in pos[1:]:
        du = tilt * y / (g.pixel_um * g.sin_theta)
        dk = (y + du * g.pixel_um * g.cos_theta) / 0.455  # rows against the sweep
        shifts.append(
            ShiftEstimate(
                dk=dk,
                du=du,
                dv=x / g.pixel_um,
                se_dk=0.01,
                se_du=0.01,
                se_dv=0.01,
                n_beads=30,
                n_beads_ku=20,
                dk_ku=dk,
                dk_disagreement=0.0,
                n_ref_beads=30,
                n_moved_beads=30,
                vote_ratio=0.1,
            )
        )
    fit = fit_calibration(pos, shifts, deg_per_plane=0.005, nominal_step_um=0.5)
    panel = GalvoCalibrationPanel(mmcore=_bare_core([]), parent=window)
    shown = panel_module._Shown(
        origin="run",
        status="completed",
        error="",
        fit=fit,
        camera="c",
        run_dir=tmp_path,
        sample="s",
        n_volumes=8,
    )
    text = panel.result_html(shown)
    assert "level the sample to make the result independent of this correction" in text
    assert f"{fit.stage_tilt_deg:.2f} deg" in text
    other = fit.step_um_opposite_row_sign / fit.deg_per_plane
    assert f"mounted mirrored the result would be {other:.2f} um/deg" in text
    assert shown.blockers == []  # informational only


# --------------------------------------------------------------------------- #
# close wait (review N4) and the EPI mode (check_ready reaches the panel)
# --------------------------------------------------------------------------- #


def test_the_close_wait_exceeds_the_sequences_worst_case_stop() -> None:
    import inspect

    default_join = inspect.signature(CalibrationSequence).parameters["join_timeout_s"]
    assert default_join.default == DEFAULT_JOIN_TIMEOUT_S
    # a volume that ignores the cancel costs a join in the wait and one in the
    # restore, then the rest of the restore
    assert WORST_CASE_STOP_S >= 2 * DEFAULT_JOIN_TIMEOUT_S + RESTORE_MARGIN_S
    assert panel_module.CLOSE_WAIT_S > WORST_CASE_STOP_S
    assert panel_module.CLOSE_WAIT_S > DEFAULT_JOIN_TIMEOUT_S


class _ScopeMode(enum.Enum):
    OPM = "opm"
    EPI = "epi"


def _install_scope_mode(monkeypatch: pytest.MonkeyPatch, mode: _ScopeMode) -> None:
    """A stand-in ``pymmcore_gui.epi._mode`` that reports ``mode``."""
    module = type(sys)("pymmcore_gui.epi._mode")
    module.current_mode = lambda: mode  # type: ignore[attr-defined]
    module.ScopeMode = _ScopeMode  # type: ignore[attr-defined]
    package = type(sys)("pymmcore_gui.epi")
    package._mode = module  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "pymmcore_gui.epi", package)
    monkeypatch.setitem(sys.modules, "pymmcore_gui.epi._mode", module)


def test_the_run_button_reports_the_epi_mode(
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _install_scope_mode(monkeypatch, _ScopeMode.EPI)
    panel = _panel(rig, window, made, tmp_path)
    assert panel.start_btn.isEnabled()  # the engine is still the light-sheet one
    panel.start_btn.click()
    assert not panel.running
    assert EPI_MODE_MESSAGE in panel.problems.text()
    assert panel.problems.text().startswith("Not started:")
    assert rig.core.writes() == [] and rig.core.mda_calls == []
    assert not (tmp_path / "runs").exists()
    # in EPI mode the installed engine is the other one: the button is off and
    # says why
    rig.core.mda.set_engine(MagicMock())
    panel.refresh()
    assert not panel.start_btn.isEnabled()
    assert panel.start_btn.toolTip() == EPI_MODE_MESSAGE
    assert panel.start() is False
    assert EPI_MODE_MESSAGE in panel.problems.text()
    assert "engine" not in panel.problems.text()  # the cause, not the symptom


def test_in_opm_mode_the_run_button_starts(
    rig: Any,
    window: QWidget,
    made: list[GalvoCalibrationPanel],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _install_scope_mode(monkeypatch, _ScopeMode.OPM)
    panel = _panel(rig, window, made, tmp_path)
    panel.start_btn.click()
    assert panel.running
    assert panel.problems.text() == ""
    panel.cancel_btn.click()
    _wait_until(lambda: not panel.running)
