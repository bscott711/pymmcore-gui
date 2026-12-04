"""Accepting a galvo calibration into the slope setting, restoring and reverting."""

from __future__ import annotations

import dataclasses
import json
from datetime import datetime
from typing import TYPE_CHECKING
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

from pymmcore_gui import _settings
from pymmcore_gui._settings import (
    NOMINAL_SLICE_METHOD,
    NOMINAL_SLICE_SLOPE_UM_PER_DEG,
    SettingsV1,
    SliceCalibrationV1,
)
from pymmcore_gui.asi_z_stack.slice_calibration import slice_calibration
from pymmcore_gui.galvo_calibration import acceptance
from pymmcore_gui.galvo_calibration.acceptance import (
    METHOD_NAME,
    accept,
    build_record,
    current_status,
    restore_from_file,
    revert_to_nominal,
)
from pymmcore_gui.galvo_calibration.analysis import (
    CalibrationFit,
    ShiftEstimate,
    fit_calibration,
)

if TYPE_CHECKING:
    from pathlib import Path

DEG_PER_PLANE = 0.005


def _fit(step: float = 0.455) -> CalibrationFit:
    """A fit from exact model shifts (stage X along columns, Y along the scan)."""
    positions = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0), (-10.0, 0.0), (0.0, -10.0)]
    shifts = [
        ShiftEstimate(
            dk=y / step,
            du=0.0,
            dv=x / 0.136,
            se_dk=0.01,
            se_du=0.01,
            se_dv=0.01,
            n_beads=30,
            n_beads_ku=20,
            dk_ku=y / step,
            dk_disagreement=0.0,
            n_ref_beads=30,
            n_moved_beads=30,
            vote_ratio=0.1,
        )
        for x, y in positions[1:]
    ]
    return fit_calibration(
        positions, shifts, deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5
    )


def test_build_record_plain_floats_and_timezone(tmp_path: Path) -> None:
    fit = dataclasses.replace(
        _fit(),
        slope_um_per_deg=np.float64(91.0),
        slope_se_um_per_deg=np.float32(0.25),  # type: ignore[arg-type]
    )
    rec = build_record(
        fit, run_dir=tmp_path, sample="beads", when=datetime(2026, 12, 4, 10)
    )
    assert type(rec.slope_um_per_deg) is float
    assert type(rec.uncertainty_um_per_deg) is float
    assert rec.slope_um_per_deg == 91.0
    assert rec.uncertainty_um_per_deg == 0.25
    assert datetime.fromisoformat(rec.measured_at).tzinfo is not None
    assert rec.method == METHOD_NAME
    assert rec.sample == "beads"
    assert rec.raw_data_path == str(tmp_path)
    assert "slope_um_per_deg" in rec.model_dump(exclude_defaults=True)

    no_se = dataclasses.replace(_fit(), slope_se_um_per_deg=float("nan"))
    assert (
        build_record(no_se, run_dir=tmp_path, sample="").uncertainty_um_per_deg is None
    )


def test_status_nominal_then_measured(tmp_path: Path) -> None:
    status = current_status()
    assert status.is_nominal and status.used_stored
    assert status.slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    assert status.method == NOMINAL_SLICE_METHOD
    assert status.refused_message == ""
    assert "Nominal" in status.describe()

    fit = _fit()
    out = accept(fit, run_dir=tmp_path, sample="beads")
    assert out.ok, out.message
    status = current_status()
    assert not status.is_nominal and status.used_stored
    assert status.slope_um_per_deg == pytest.approx(0.455 / DEG_PER_PLANE)
    assert status.method == METHOD_NAME
    assert status.measured_at
    assert status.raw_data_path == str(tmp_path)
    assert "um/deg" in status.describe()


def test_status_of_a_refused_stored_value(settings: SettingsV1) -> None:
    settings.galvo.slice_calibration = SliceCalibrationV1(
        slope_um_per_deg=1000.0, method="hand edit", measured_at="2026-01-01"
    )
    status = current_status()
    assert status.used_stored is False
    assert status.is_nominal is True
    assert status.slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    assert status.stored_slope == 1000.0
    assert "1000.0" in status.refused_message and "refused" in status.refused_message
    assert status.measured_at == "" and status.method == NOMINAL_SLICE_METHOD
    assert status.describe() == status.refused_message


def test_accept_changes_the_setting_and_writes_accepted_json(tmp_path: Path) -> None:
    fit = _fit()
    out = accept(fit, run_dir=tmp_path, sample="beads")
    assert out.ok, out.message
    assert out.persisted is None  # the settings file is not written under tests
    assert out.record is not None
    assert slice_calibration() == out.record
    assert out.previous == SliceCalibrationV1()
    assert out.accepted_file == tmp_path / "accepted.json"
    data = json.loads((tmp_path / "accepted.json").read_text())
    assert data["format"] == acceptance.ACCEPTED_FORMAT
    assert data["record"] == out.record.model_dump()
    assert data["previous"] == SliceCalibrationV1().model_dump()
    assert data["fit"]["step_um"] == pytest.approx(0.455)
    assert data["fit"]["slope_um_per_deg"] == pytest.approx(91.0)
    assert data["run_dir"] == str(tmp_path)
    assert not list(tmp_path.glob("*.part"))


def test_implausible_slope_is_refused_and_nothing_changes(tmp_path: Path) -> None:
    before = slice_calibration()
    bad = dataclasses.replace(_fit(), slope_um_per_deg=1000.0)
    out = accept(bad, run_dir=tmp_path, sample="beads")
    assert not out.ok
    assert "not plausible" in out.message
    assert slice_calibration() == before
    assert not (tmp_path / "accepted.json").exists()


def test_accept_is_refused_while_an_acquisition_runs(tmp_path: Path) -> None:
    mmc = MagicMock()
    mmc.mda.is_running.return_value = True
    out = accept(_fit(), run_dir=tmp_path, sample="beads", mmc=mmc)
    assert not out.ok
    assert "acquisition is running" in out.message
    assert slice_calibration() == SliceCalibrationV1()
    assert not (tmp_path / "accepted.json").exists()


def test_restore_from_file_and_revert_to_nominal(tmp_path: Path) -> None:
    accepted = accept(_fit(), run_dir=tmp_path, sample="beads")
    assert accepted.ok

    reverted = revert_to_nominal()
    assert reverted.ok, reverted.message
    assert slice_calibration() == SliceCalibrationV1()
    assert reverted.previous == accepted.record
    assert current_status().is_nominal

    restored = restore_from_file(tmp_path)  # the run folder or the file itself
    assert restored.ok, restored.message
    assert slice_calibration() == accepted.record
    assert restore_from_file(tmp_path / "accepted.json").ok


def test_restore_from_a_bad_file_changes_nothing(tmp_path: Path) -> None:
    assert not restore_from_file(tmp_path).ok  # no accepted.json
    (tmp_path / "accepted.json").write_text(json.dumps({"format": "other"}))
    out = restore_from_file(tmp_path)
    assert not out.ok and "Cannot restore" in out.message
    (tmp_path / "accepted.json").write_text(
        json.dumps({"format": acceptance.ACCEPTED_FORMAT, "record": {"method": "x"}})
    )
    assert not restore_from_file(tmp_path).ok
    assert slice_calibration() == SliceCalibrationV1()


def test_settings_file_is_reread_after_accept(tmp_path: Path) -> None:
    """With the settings file really written, accept confirms the block is there.

    Negative control: when the write does not happen, accept says so.
    """
    settings_file = tmp_path / "pmm_settings.json"
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    with (
        patch.object(_settings, "TESTING", False),
        patch.object(_settings, "SETTINGS_FILE_NAME", settings_file),
    ):
        out = accept(_fit(), run_dir=run_dir, sample="beads", file_timeout_s=5.0)
        assert out.ok, out.message
        assert out.persisted is True
        block = json.loads(settings_file.read_text())["galvo"]["slice_calibration"]
        assert block["method"] == METHOD_NAME

        reverted = revert_to_nominal(file_timeout_s=5.0)
        assert reverted.ok and reverted.persisted is True

        with patch.object(SettingsV1, "_write_settings", lambda self: None):
            lost = accept(_fit(0.46), run_dir=run_dir, sample="b", file_timeout_s=0.2)
        assert lost.ok
        assert lost.persisted is False
        assert "settings file" in lost.message and "restore from file" in lost.message
