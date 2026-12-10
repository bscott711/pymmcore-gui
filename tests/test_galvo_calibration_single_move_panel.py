"""The single-move mode of the galvo calibration panel.

Mode selector, the single distance field, the refusal of a bad distance, and the
display of a single-move result (from a run and from a loaded folder), on the fake
rig of the other panel tests (``phi_deg=90``: stage X is the scan axis).
"""

from __future__ import annotations

import gc
import importlib.util
import sys
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import pytest

from pymmcore_gui._qt.QtCore import QCoreApplication, QObject, Signal
from pymmcore_gui._qt.QtWidgets import QWidget
from pymmcore_gui.galvo_calibration.analysis import FULL_MODE, SINGLE_MOVE_MODE
from pymmcore_gui.galvo_calibration.panel import (
    SINGLE_MOVE_LABEL,
    GalvoCalibrationPanel,
)
from pymmcore_gui.galvo_calibration.sequence import CalibrationSequence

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
RUN_TIMEOUT_MS = 60_000


class _Events(QObject):
    systemConfigurationLoaded = Signal()


def _make_rig(monkeypatch: pytest.MonkeyPatch, phi_deg: float) -> Iterator[Any]:
    monkeypatch.setenv("PYMM_SIGNALS_BACKEND", "qt")
    with fakes.FakeRig(phi_deg=phi_deg) as r:
        r.core.events = _Events()
        yield r
    del r
    gc.collect()  # see the rig fixture of test_galvo_calibration_panel.py


@pytest.fixture
def rig(monkeypatch: pytest.MonkeyPatch) -> Iterator[Any]:
    yield from _make_rig(monkeypatch, 90.0)  # stage X is the scan axis


@pytest.fixture
def full_rig(monkeypatch: pytest.MonkeyPatch) -> Iterator[Any]:
    yield from _make_rig(monkeypatch, 12.0)  # the rig of the full-mode tests


@pytest.fixture
def window(qtbot: QtBot) -> Iterator[QWidget]:
    win = QWidget()
    qtbot.addWidget(win)
    yield win


@pytest.fixture
def made(qtbot: QtBot) -> Iterator[list[GalvoCalibrationPanel]]:
    panels: list[GalvoCalibrationPanel] = []
    yield panels
    for p in panels:
        try:
            assert p.shutdown(20.0)
        except RuntimeError:  # already deleted by the test
            pass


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


def _single(panel: GalvoCalibrationPanel) -> None:
    panel.mode_combo.setCurrentIndex(panel.mode_combo.findData(SINGLE_MOVE_MODE))


def _wait_until(condition: Callable[[], bool]) -> None:
    deadline = time.monotonic() + RUN_TIMEOUT_MS / 1000.0
    while True:
        QCoreApplication.processEvents()
        if condition():
            return
        assert time.monotonic() < deadline, f"not reached within {RUN_TIMEOUT_MS} ms"
        time.sleep(0.005)


def _run(rig: Any, panel: GalvoCalibrationPanel) -> Any:
    assert panel.start()
    _wait_until(lambda: not panel.running)
    _wait_until(lambda: panel.shown is not None)
    rig.join_threads()
    shown = panel.shown
    assert shown is not None
    return shown


def _row_hidden(panel: GalvoCalibrationPanel, field: QWidget) -> tuple[bool, bool]:
    """``(field hidden, its label hidden)``; the panel itself is never shown."""
    label = panel._form.labelForField(field)
    assert label is not None
    return field.isHidden(), label.isHidden()


# --------------------------------------------------------------------------- #
# the selector and the rows
# --------------------------------------------------------------------------- #


def test_default_is_full_and_shows_the_moves_row(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    assert [panel.mode_combo.itemData(i) for i in range(panel.mode_combo.count())] == [
        FULL_MODE,
        SINGLE_MOVE_MODE,
    ]
    assert panel.mode_combo.itemText(0) == "Full (stage X and Y)"
    assert panel.mode_combo.itemText(1) == "Single move (stage X only)"
    assert panel.mode == FULL_MODE
    assert _row_hidden(panel, panel.moves) == (False, False)
    assert _row_hidden(panel, panel.single_move) == (True, True)
    plan, problems = panel.build_plan()
    assert problems == [] and plan is not None
    assert plan.mode == FULL_MODE
    assert plan.move_distances_um == (5.0, 10.0)
    assert "10 volumes" in panel.derived.text()


def test_single_mode_shows_one_distance_and_hides_the_moves(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _single(panel)
    assert panel.mode == SINGLE_MOVE_MODE
    assert panel.single_move.value() == 10.0
    assert _row_hidden(panel, panel.single_move) == (False, False)
    assert _row_hidden(panel, panel.moves) == (True, True)
    assert "3 volumes" in panel.derived.text()
    # and back
    panel.mode_combo.setCurrentIndex(panel.mode_combo.findData(FULL_MODE))
    assert _row_hidden(panel, panel.moves) == (False, False)
    assert _row_hidden(panel, panel.single_move) == (True, True)
    assert "10 volumes" in panel.derived.text()


def test_single_plan_has_the_mode_one_distance_and_axis_x(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _single(panel)
    plan, problems = panel.build_plan()
    assert problems == [] and plan is not None
    assert plan.mode == "single_move"
    assert plan.move_distances_um == (10.0,)
    assert plan.move_axis == "x"
    assert plan.validate() == []
    # the Moves text does not matter in this mode, even when unreadable
    panel.moves.setText("not a number")
    plan, problems = panel.build_plan()
    assert problems == [] and plan is not None
    assert plan.move_distances_um == (10.0,)
    panel.single_move.setValue(12.5)
    plan, _ = panel.build_plan()
    assert plan is not None and plan.move_distances_um == (12.5,)


# --------------------------------------------------------------------------- #
# start: refusal and advice
# --------------------------------------------------------------------------- #


def test_distance_zero_is_refused_with_validates_message(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _single(panel)
    panel.single_move.setValue(0.0)
    plan, _ = panel.build_plan()
    assert plan is not None
    reason = plan.validate()[0]
    assert "must be above 0 um" in reason
    assert panel.start() is False
    assert not panel.running
    assert panel.problems.text().startswith("Not started:")
    assert reason in panel.problems.text()
    assert panel.progress_msg.text() == f"Not started: {reason}"
    assert rig.core.writes() == []
    assert rig.core.mda_calls == []


def test_a_short_move_shows_the_planes_note_and_does_not_block_start(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _single(panel)
    panel.single_move.setValue(1.0)
    assert "only about 2 planes" in panel.derived.text()
    plan, _ = panel.build_plan()
    assert plan is not None and plan.notes()
    assert panel.derived.text().endswith(plan.notes()[-1])
    assert panel.start()  # advice, not a refusal
    assert panel.problems.text() == ""
    assert not panel.progress_msg.text().startswith("Not started")
    _wait_until(lambda: not panel.running)
    # a long enough move has no note
    panel.single_move.setValue(10.0)
    assert "only about" not in panel.derived.text()


# --------------------------------------------------------------------------- #
# the result
# --------------------------------------------------------------------------- #


def test_a_single_move_run_is_labelled_complete_and_acceptable(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _single(panel)
    shown = _run(rig, panel)
    assert shown.status == "completed", shown
    fit = shown.fit
    assert fit is not None and fit.mode == SINGLE_MOVE_MODE
    text = panel.result_label.text()
    lines = text.split("<br>")
    assert f"<b>{SINGLE_MOVE_LABEL}</b>" in lines
    assert any("Not checked in this mode" in x for x in lines)
    assert "nan" not in text.lower()
    for kept in ("<b>Slope:", "Step:", "Return to the start", "Volumes"):
        assert any(x.startswith(kept) for x in lines), kept
    for absent in ("Pixel ruler", "The two rulers", "Scan axis", "Fit residual"):
        assert not any(x.startswith(absent) for x in lines), absent
    assert f"{fit.slope_um_per_deg:.3f} +/- {fit.slope_se_um_per_deg:.3f}" in text
    # acceptable exactly like a full result, and the confirmation says what it is
    assert shown.blockers == []
    assert shown.acceptable
    assert panel.accept_btn.isEnabled()
    asked: list[tuple[str, str]] = []

    def ask(title: str, text: str) -> bool:
        asked.append((title, text))
        return True

    panel._ask = ask  # type: ignore[method-assign]
    assert panel.accept()
    assert SINGLE_MOVE_LABEL in asked[0][1]


def test_a_loaded_single_move_folder_is_labelled_the_same(
    rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(rig, window, made, tmp_path)
    _single(panel)
    shown = _run(rig, panel)
    core = MagicMock()
    core.mda.is_running.return_value = False
    viewer = GalvoCalibrationPanel(mmcore=core, parent=window)
    made.append(viewer)
    assert viewer.load_run_folder(shown.run_dir)
    _wait_until(lambda: not viewer.running and viewer.shown is not None)
    loaded = viewer.shown
    assert loaded is not None and loaded.origin == "folder"
    assert loaded.fit is not None and loaded.fit.mode == SINGLE_MOVE_MODE
    text = viewer.result_label.text()
    assert f"<b>{SINGLE_MOVE_LABEL}</b>" in text.split("<br>")
    assert "nan" not in text.lower()
    assert "Re-analysed from the folder" in text
    assert loaded.blockers == []
    assert viewer.accept_btn.isEnabled()


def test_a_full_result_is_unchanged(
    full_rig: Any, window: QWidget, made: list[GalvoCalibrationPanel], tmp_path: Path
) -> None:
    panel = _panel(full_rig, window, made, tmp_path)
    shown = _run(full_rig, panel)
    assert shown.fit is not None and shown.fit.mode == FULL_MODE
    lines = panel.result_label.text().split("<br>")
    assert SINGLE_MOVE_LABEL not in panel.result_label.text()
    starts = [
        "Status:",
        "<b>Slope:",
        "Step:",
        "Pixel ruler:",
        "The two rulers differ by",
        "Scan axis to stage X",
        "Fit residual rms:",
        "Volumes",
        "Return to the start",
        "Camera:",
    ]
    at = [next(i for i, x in enumerate(lines) if x.startswith(s)) for s in starts]
    assert at == sorted(at)
    assert "axes angle" in lines[at[5]] and "(90 expected)" in lines[at[5]]
    asked: list[tuple[str, str]] = []

    def ask(title: str, text: str) -> bool:
        asked.append((title, text))
        return False

    panel._ask = ask  # type: ignore[method-assign]
    panel.accept_btn.click()
    assert SINGLE_MOVE_LABEL not in asked[0][1]
