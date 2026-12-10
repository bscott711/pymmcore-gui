"""Accepting, reverting and restoring a single-move galvo calibration."""

from __future__ import annotations

import dataclasses
import json
import math
from datetime import datetime
from typing import TYPE_CHECKING

import pytest

from pymmcore_gui._settings import SliceCalibrationV1
from pymmcore_gui.asi_z_stack.slice_calibration import slice_calibration
from pymmcore_gui.galvo_calibration import acceptance
from pymmcore_gui.galvo_calibration.acceptance import (
    METHOD_NAME,
    METHOD_NAME_SINGLE_MOVE,
    accept,
    accept_blockers,
    build_record,
    current_status,
    read_accepted,
    restore_from_file,
    revert_to_nominal,
)
from pymmcore_gui.galvo_calibration.analysis import (
    FULL_MODE,
    SINGLE_MOVE_MODE,
    CalibrationFit,
    ShiftEstimate,
    fit_calibration,
    fit_single_move,
)

if TYPE_CHECKING:
    from pathlib import Path

DEG_PER_PLANE = 0.005
STEP = 0.455


def _shift(dk: float, dv: float = 0.0) -> ShiftEstimate:
    return ShiftEstimate(
        dk=dk,
        du=0.0,
        dv=dv,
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


def _single_fit() -> CalibrationFit:
    """Reference, one 10 um move along the scan axis (Y), a return volume."""
    positions = [(0.0, 0.0), (0.0, 10.0), (0.0, 0.0)]
    shifts = [_shift(10.0 / STEP), _shift(0.0)]
    return fit_single_move(
        positions, shifts, deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5
    )


def _full_fit() -> CalibrationFit:
    positions = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0), (-10.0, 0.0), (0.0, -10.0)]
    shifts = [_shift(y / STEP, x / 0.136) for x, y in positions[1:]]
    return fit_calibration(
        positions, shifts, deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5
    )


def test_the_synthetic_fit_is_a_single_move_fit() -> None:
    fit = _single_fit()
    assert fit.mode == SINGLE_MOVE_MODE
    assert fit.step_um == pytest.approx(STEP, rel=1e-3)
    assert math.isnan(fit.residual_rms_px)  # the NaN fields are really there
    assert math.isnan(fit.axes_orthogonality_deg)


def test_build_record_names_the_single_move_fallback(tmp_path: Path) -> None:
    fit = _single_fit()
    rec = build_record(
        fit, run_dir=tmp_path, sample="beads", when=datetime(2026, 12, 4, 10)
    )
    assert rec.method == METHOD_NAME_SINGLE_MOVE
    assert rec.method != METHOD_NAME
    assert "single-move fallback" in rec.method
    assert "single stage move" in rec.method and "camera pixel" in rec.method
    assert "no axis-angle, orthogonality or stage-scale check" in rec.method
    assert rec.method.endswith("(galvo_calibration)")
    assert type(rec.slope_um_per_deg) is float
    assert rec.slope_um_per_deg == pytest.approx(fit.slope_um_per_deg)
    assert rec.sample == "beads"
    assert rec.raw_data_path == str(tmp_path)


def test_a_full_fit_still_gets_the_full_method(tmp_path: Path) -> None:
    fit = _full_fit()
    assert fit.mode == FULL_MODE
    assert build_record(fit, run_dir=tmp_path, sample="").method == METHOD_NAME


def test_a_completed_single_move_run_has_no_blockers() -> None:
    fit = _single_fit()
    assert not fit.tilt_sign_matters
    assert accept_blockers(fit) == []
    assert accept_blockers(fit, run_status="completed", missing=()) == []
    assert accept_blockers(fit, run_status="failed")  # the run rule still applies


def test_accept_writes_strict_json_with_the_mode(tmp_path: Path) -> None:
    def no_constant(name: str) -> None:
        raise AssertionError(f"non-JSON token {name}")

    fit = _single_fit()
    out = accept(fit, run_dir=tmp_path, sample="beads")
    assert out.ok, out.message
    assert out.record is not None and out.record.method == METHOD_NAME_SINGLE_MOVE
    text = (tmp_path / "accepted.json").read_text()
    assert "NaN" not in text and "Infinity" not in text
    data = json.loads(text, parse_constant=no_constant)
    assert data["fit"]["mode"] == "single_move"
    assert data["fit"]["axes_orthogonality_deg"] is None
    assert data["fit"]["residual_rms_px"] is None
    assert data["fit"]["step_um"] == pytest.approx(fit.step_um)
    assert data["record"]["method"] == METHOD_NAME_SINGLE_MOVE
    assert not list(tmp_path.glob("*.part"))


def test_a_full_fit_summary_says_full(tmp_path: Path) -> None:
    assert accept(_full_fit(), run_dir=tmp_path, sample="").ok
    data = json.loads((tmp_path / "accepted.json").read_text())
    assert data["fit"]["mode"] == "full"
    assert data["record"]["method"] == METHOD_NAME


def test_the_slope_in_use_is_the_fits(tmp_path: Path) -> None:
    fit = _single_fit()
    out = accept(fit, run_dir=tmp_path, sample="beads")
    assert out.ok, out.message
    assert slice_calibration() == out.record
    status = current_status()
    assert not status.is_nominal and status.used_stored
    assert status.slope_um_per_deg == pytest.approx(fit.slope_um_per_deg)
    assert status.method == METHOD_NAME_SINGLE_MOVE
    assert "single-move fallback" in status.describe()


def test_revert_to_nominal_after_a_single_move_accept(tmp_path: Path) -> None:
    accepted = accept(_single_fit(), run_dir=tmp_path, sample="beads")
    assert accepted.ok
    reverted = revert_to_nominal()
    assert reverted.ok, reverted.message
    assert reverted.previous == accepted.record
    assert slice_calibration() == SliceCalibrationV1()
    assert current_status().is_nominal


def test_read_accepted_and_restore_from_file(tmp_path: Path) -> None:
    fit = _single_fit()
    accepted = accept(fit, run_dir=tmp_path, sample="beads")
    assert accepted.ok

    prev = read_accepted(tmp_path)
    assert prev.problems == []
    assert prev.record == accepted.record
    assert prev.record is not None and prev.record.method == METHOD_NAME_SINGLE_MOVE

    assert revert_to_nominal().ok
    restored = restore_from_file(tmp_path)
    assert restored.ok, restored.message
    assert slice_calibration() == accepted.record
    assert slice_calibration().method == METHOD_NAME_SINGLE_MOVE
    assert slice_calibration().slope_um_per_deg == pytest.approx(fit.slope_um_per_deg)

    assert revert_to_nominal().ok
    assert restore_from_file(tmp_path / "accepted.json").ok


def test_an_unknown_method_is_still_refused(tmp_path: Path) -> None:
    assert accept(_single_fit(), run_dir=tmp_path, sample="").ok
    path = tmp_path / "accepted.json"
    data = json.loads(path.read_text())
    data["record"]["method"] = "something else"
    path.write_text(json.dumps(data))
    prev = read_accepted(path)
    assert any("not made by this calibration" in p for p in prev.problems)
    assert revert_to_nominal().ok
    assert not restore_from_file(path).ok
    assert slice_calibration() == SliceCalibrationV1()


def test_the_summary_fields_include_the_mode() -> None:
    assert "mode" in acceptance._FIT_SUMMARY_FIELDS
    fit = dataclasses.replace(_single_fit(), slope_um_per_deg=float("nan"))
    assert any("no finite slope" in b for b in accept_blockers(fit))
