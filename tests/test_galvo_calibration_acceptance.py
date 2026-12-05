"""Accepting a galvo calibration into the slope setting, restoring and reverting."""

from __future__ import annotations

import dataclasses
import json
import os
from datetime import datetime, timedelta
from pathlib import Path
from typing import TYPE_CHECKING, Any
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
    accept_blockers,
    build_record,
    current_status,
    parse_when,
    read_accepted,
    restore_from_file,
    revert_to_nominal,
)
from pymmcore_gui.galvo_calibration.analysis import (
    CalibrationFit,
    Geometry,
    ShiftEstimate,
    fit_calibration,
)

if TYPE_CHECKING:
    from collections.abc import Callable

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

        # flush hands the text to the settings writer, which calls this function
        with patch.object(_settings, "_write_file_atomic", lambda path, text: None):
            lost = accept(_fit(0.46), run_dir=run_dir, sample="b", file_timeout_s=0.2)
        assert lost.ok
        assert lost.persisted is False
        assert "settings file" in lost.message and "restore from file" in lost.message


# --------------------------------------------------------------------------- #
# what forbids accepting
# --------------------------------------------------------------------------- #


def _tilt_sign_fit() -> CalibrationFit:
    """A fit that depends on the unconfirmed tilt sign (exact model shifts)."""
    pos = np.asarray(
        [(0, 0), (10, 0), (-10, 0), (0, 10), (0, -10), (20, 0), (0, 20), (0, 0)],
        dtype=float,
    )
    # the data have rows against the sweep (the real sign); assume the other one
    g = Geometry(row_sign=1, row_sign_confirmed=False)
    step = 0.455
    tilt = np.tan(np.radians(1.0))
    shifts = []
    for i in range(1, len(pos)):
        x, y = pos[i] - pos[0]
        dz = tilt * y  # the stage plane tilts along the scan
        du = dz / (g.pixel_um * g.sin_theta)
        dk = (y + du * g.pixel_um * g.cos_theta) / step  # rows against the sweep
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
    return fit_calibration(
        pos, shifts, deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5, geometry=g
    )


def test_a_clean_complete_run_has_no_blockers() -> None:
    fit = _fit()
    assert not fit.tilt_sign_matters
    assert accept_blockers(fit) == []
    assert accept_blockers(fit, run_status="completed", missing=()) == []
    assert accept_blockers(fit, run_status="") == []


def test_an_unconfirmed_tilt_sign_blocks_and_names_both_candidates(
    tmp_path: Path,
) -> None:
    fit = _tilt_sign_fit()
    assert fit.tilt_sign_matters
    blockers = accept_blockers(fit)
    assert len(blockers) == 1
    other = fit.step_um_opposite_row_sign / fit.deg_per_plane
    assert f"{fit.slope_um_per_deg:.2f}" in blockers[0]
    assert f"{other:.2f}" in blockers[0]
    assert "not been confirmed" in blockers[0]
    before = slice_calibration()
    out = accept(fit, run_dir=tmp_path, sample="beads")
    assert not out.ok
    assert out.message == " ".join(blockers)
    assert slice_calibration() == before  # nothing changed
    assert not (tmp_path / "accepted.json").exists()
    # the same data with the sign confirmed is no longer blocked
    confirmed = dataclasses.replace(
        fit, geometry=Geometry(row_sign=1, row_sign_confirmed=True)
    )
    confirmed = dataclasses.replace(confirmed, tilt_sign_matters=False)
    assert accept_blockers(confirmed) == []


@pytest.mark.parametrize("slope", [float("nan"), float("inf"), -91.0, 0.0, 1e6, 1.0])
def test_a_slope_that_is_not_finite_or_plausible_blocks(
    slope: float, tmp_path: Path
) -> None:
    bad = dataclasses.replace(_fit(), slope_um_per_deg=slope)
    blockers = accept_blockers(bad)
    assert len(blockers) == 1
    assert "slope" in blockers[0]
    out = accept(bad, run_dir=tmp_path, sample="")
    assert not out.ok and out.message == " ".join(blockers)
    assert slice_calibration() == SliceCalibrationV1()


def test_a_run_that_did_not_complete_or_lacks_parts_blocks(tmp_path: Path) -> None:
    fit = _fit()
    for status in ("failed", "cancelled", "running"):
        blockers = accept_blockers(fit, run_status=status)
        assert len(blockers) == 1 and status in blockers[0]
    blockers = accept_blockers(
        fit, missing=["2 of 6 planned volumes were not measured.", "No result.json."]
    )
    assert len(blockers) == 1
    assert "2 of 6 planned volumes" in blockers[0] and "No result.json" in blockers[0]
    out = accept(
        fit,
        run_dir=tmp_path,
        sample="",
        run_status="cancelled",
        missing=["2 of 6 planned volumes were not measured."],
    )
    assert not out.ok and "cancelled" in out.message and "2 of 6" in out.message
    assert slice_calibration() == SliceCalibrationV1()
    # several reasons are all listed
    bad = dataclasses.replace(fit, slope_um_per_deg=float("nan"))
    assert len(accept_blockers(bad, run_status="failed")) == 2


# --------------------------------------------------------------------------- #
# reading an accepted.json before storing it
# --------------------------------------------------------------------------- #


def _good_file(tmp_path: Path, **record: object) -> dict[str, Any]:
    """The content of a valid accepted.json, with ``record`` fields overridden."""
    rec: dict[str, Any] = {
        "slope_um_per_deg": 91.0,
        "uncertainty_um_per_deg": 0.3,
        "measured_at": "2026-12-04T10:00:00+00:00",
        "method": METHOD_NAME,
        "sample": "beads",
        "raw_data_path": str(tmp_path),
    }
    rec.update(record)
    return {
        "format": acceptance.ACCEPTED_FORMAT,
        "format_version": 1,
        "accepted_at": "2026-12-04T11:00:00+00:00",
        "run_dir": str(tmp_path),
        "record": rec,
    }


def _write(tmp_path: Path, data: dict[str, Any]) -> Path:
    path = tmp_path / "accepted.json"
    path.write_text(json.dumps(data))
    return path


def test_read_accepted_of_a_good_file_and_of_what_accept_wrote(tmp_path: Path) -> None:
    prev = read_accepted(_write(tmp_path, _good_file(tmp_path)))
    assert prev.problems == []
    assert prev.record is not None and prev.record.slope_um_per_deg == 91.0
    assert prev.accepted_at == "2026-12-04T11:00:00+00:00"
    assert prev.run_dir == str(tmp_path)
    assert prev.path == tmp_path / "accepted.json"

    run_dir = tmp_path / "run"
    run_dir.mkdir()
    out = accept(_fit(), run_dir=run_dir, sample="beads")
    assert out.ok
    for target in (run_dir, run_dir / "accepted.json"):  # folder or file
        got = read_accepted(target)
        assert got.problems == [], got.problems
        assert got.record == out.record
        assert got.run_dir == str(run_dir)


@pytest.mark.parametrize(
    ("mutate", "words"),
    [
        # reviewer probe A: typed by hand, a date next year
        (
            lambda d: d["record"].update(
                slope_um_per_deg=250.0, method="typed by hand", measured_at="next year"
            ),
            ("method", "not a date"),
        ),
        # reviewer probe A: another slope key, a newer format
        (
            lambda d: (
                d.update(format_version=99),
                d["record"].update(slope=60, uncertainty=55),
                d["record"].pop("slope_um_per_deg"),
            ),
            ("format version 99", "lacks: slope_um_per_deg"),
        ),
        (lambda d: d.update(format="other"), ("not an accepted galvo calibration",)),
        (lambda d: d.update(format_version="1"), ("unknown format version",)),
        (lambda d: d.pop("format_version"), ("unknown format version", "lacks")),
        (lambda d: d.pop("accepted_at"), ("lacks: accepted_at",)),
        (lambda d: d.pop("record"), ("lacks: record",)),
        (lambda d: d.update(record=[1]), ("holds no record",)),
        (
            lambda d: d["record"].update(method="other method"),
            ("method 'other method'",),
        ),
        (
            lambda d: d["record"].update(slope_um_per_deg=1000.0),
            ("not plausible",),
        ),
        (
            lambda d: d["record"].update(slope_um_per_deg="ninety"),
            ("invalid", "slope_um_per_deg"),
        ),
        (
            lambda d: d["record"].update(measured_at="2999-01-01T00:00:00+00:00"),
            ("in the future",),
        ),
        (
            lambda d: d["record"].update(measured_at="2999-01-01"),
            ("in the future",),
        ),
        # dates the local clock cannot convert: a problem, never an exception
        (
            lambda d: d["record"].update(measured_at="0001-01-01"),
            ("measured date is not a usable date",),
        ),
        (
            lambda d: d["record"].update(measured_at="9999-12-31T23:59:59-12:00"),
            ("measured date is not a usable date",),
        ),
        # the uncertainty is checked with the rule of the store
        (
            lambda d: d["record"].update(uncertainty_um_per_deg=-0.5),
            ("uncertainty -0.5",),
        ),
        (
            lambda d: d["record"].update(uncertainty_um_per_deg=float("nan")),
            ("uncertainty nan",),
        ),
        (
            lambda d: d["record"].pop("measured_at"),
            ("lacks: measured_at",),
        ),
        (
            lambda d: d["record"].update(method=None),
            ("lacks: method",),
        ),
    ],
)
def test_read_accepted_reports_every_problem_of_a_crafted_file(
    tmp_path: Path, mutate: Callable[[dict[str, Any]], object], words: tuple[str, ...]
) -> None:
    data = _good_file(tmp_path)
    mutate(data)
    prev = read_accepted(_write(tmp_path, data))
    text = " ".join(prev.problems)
    assert prev.problems, "a crafted file must have a problem"
    for w in words:
        assert w in text, (w, prev.problems)
    # and restoring it refuses and stores nothing
    out = restore_from_file(tmp_path)
    assert not out.ok
    assert "Cannot restore" in out.message
    assert prev.problems[0] in out.message
    assert slice_calibration() == SliceCalibrationV1()


def test_read_accepted_of_a_missing_or_unreadable_file(tmp_path: Path) -> None:
    prev = read_accepted(tmp_path)  # a folder without accepted.json
    assert prev.record is None and prev.problems
    (tmp_path / "accepted.json").write_text("{not json")
    prev = read_accepted(tmp_path)
    assert prev.record is None and "Cannot read" in prev.problems[0]
    (tmp_path / "accepted.json").write_text("[1, 2]")
    assert read_accepted(tmp_path).problems


def test_a_date_a_few_hours_ahead_is_not_called_the_future(tmp_path: Path) -> None:
    # the rig clock and Argus differ by about an hour
    ahead = (datetime.now().astimezone() + timedelta(hours=2)).isoformat(
        timespec="seconds"
    )
    prev = read_accepted(_write(tmp_path, _good_file(tmp_path, measured_at=ahead)))
    assert prev.problems == []
    # a date-only record and a naive time are dates too
    for when in ("2026-01-01", "2026-12-04T10:00:00", "2026-12-04T10:00:00Z"):
        got = read_accepted(_write(tmp_path, _good_file(tmp_path, measured_at=when)))
        assert got.problems == [], (when, got.problems)


def test_restore_from_file_stores_a_good_file(tmp_path: Path) -> None:
    out = restore_from_file(_write(tmp_path, _good_file(tmp_path)))
    assert out.ok, out.message
    assert slice_calibration().slope_um_per_deg == 91.0
    assert slice_calibration().method == METHOD_NAME


# --------------------------------------------------------------------------- #
# the time of the measurement, a second accept, strict JSON
# --------------------------------------------------------------------------- #


def test_parse_when() -> None:
    got = parse_when("2026-12-04T10:15:00+01:00")
    assert got is not None and got.utcoffset() == timedelta(hours=1)
    z = parse_when("2026-12-04T10:15:00Z")
    assert z is not None and z.utcoffset() == timedelta(0)
    naive = parse_when("2026-12-04T10:15:00")
    assert naive is not None and naive.tzinfo is None
    assert parse_when("2026-12-04") == datetime(2026, 12, 4)
    for bad in ("", "  ", "yesterday", "2026-13-45", None, 3):
        assert parse_when(bad) is None  # type: ignore[arg-type]


def test_accept_records_the_measurement_time_it_is_given(tmp_path: Path) -> None:
    when = parse_when("2026-12-01T09:30:00+00:00")
    out = accept(_fit(), run_dir=tmp_path, sample="beads", when=when)
    assert out.ok and out.record is not None
    assert datetime.fromisoformat(out.record.measured_at) == when
    assert slice_calibration().measured_at == out.record.measured_at
    data = json.loads((tmp_path / "accepted.json").read_text())
    assert data["record"]["measured_at"] == out.record.measured_at
    assert data["accepted_at"] != data["record"]["measured_at"]  # click time apart


def test_a_second_accept_keeps_the_first_accepted_json(tmp_path: Path) -> None:
    first = accept(_fit(0.455), run_dir=tmp_path, sample="a")
    second = accept(_fit(0.46), run_dir=tmp_path, sample="b")
    third = accept(_fit(0.45), run_dir=tmp_path, sample="c")
    assert first.ok and second.ok and third.ok
    names = sorted(p.name for p in tmp_path.glob("accepted*.json"))
    assert names == ["accepted.1.json", "accepted.2.json", "accepted.json"]
    slopes = {
        n: json.loads((tmp_path / n).read_text())["record"]["slope_um_per_deg"]
        for n in names
    }
    assert slopes["accepted.1.json"] == pytest.approx(0.455 / DEG_PER_PLANE)
    assert slopes["accepted.2.json"] == pytest.approx(0.46 / DEG_PER_PLANE)
    assert slopes["accepted.json"] == pytest.approx(0.45 / DEG_PER_PLANE)
    # the archived files still restore
    assert restore_from_file(tmp_path / "accepted.1.json").ok
    assert not list(tmp_path.glob("*.part"))


def _slope_of(path: Path) -> float:
    return float(json.loads(path.read_text())["record"]["slope_um_per_deg"])


def test_a_failed_write_keeps_the_existing_accepted_json(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    assert accept(_fit(0.455), run_dir=tmp_path, sample="a").ok
    before = (tmp_path / "accepted.json").read_text()

    def broken(_fit: object) -> dict[str, object]:
        return {"not_json": object()}  # the write fails before anything is moved

    monkeypatch.setattr(acceptance, "_fit_summary", broken)
    out = accept(_fit(0.46), run_dir=tmp_path, sample="b")
    assert out.ok and "Could not write" in out.message  # the slope is stored anyway
    assert (tmp_path / "accepted.json").read_text() == before
    assert sorted(p.name for p in tmp_path.iterdir()) == ["accepted.json"]
    assert read_accepted(tmp_path).problems == []  # restore-from-folder still reads


def test_a_failed_final_replace_puts_the_old_accepted_json_back(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    assert accept(_fit(0.455), run_dir=tmp_path, sample="a").ok
    before = (tmp_path / "accepted.json").read_text()
    real = os.replace

    def replace(src: Any, dst: Any) -> None:
        if str(src).endswith("accepted.json.part"):
            raise PermissionError("locked")
        real(src, dst)

    monkeypatch.setattr(os, "replace", replace)
    out = accept(_fit(0.46), run_dir=tmp_path, sample="b")
    assert out.ok and "Could not write" in out.message
    monkeypatch.setattr(os, "replace", real)
    # the old file was archived for the move and is back under its own name
    assert (tmp_path / "accepted.json").read_text() == before
    assert sorted(p.name for p in tmp_path.iterdir()) == ["accepted.json"]
    # and the next accept works as usual
    assert accept(_fit(0.45), run_dir=tmp_path, sample="c").ok
    assert _slope_of(tmp_path / "accepted.1.json") == pytest.approx(
        0.455 / DEG_PER_PLANE
    )
    assert _slope_of(tmp_path / "accepted.json") == pytest.approx(0.45 / DEG_PER_PLANE)


def test_accepted_json_names_the_run_dir_absolutely(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    (tmp_path / "rel").mkdir()
    out = accept(_fit(), run_dir="rel", sample="")
    assert out.ok, out.message
    data = json.loads((tmp_path / "rel" / "accepted.json").read_text())
    assert Path(data["run_dir"]).is_absolute()
    assert Path(data["run_dir"]) == tmp_path / "rel"
    assert Path(data["record"]["raw_data_path"]).is_absolute()


def test_accepted_json_is_strict_json(tmp_path: Path) -> None:
    def no_constant(name: str) -> None:
        raise AssertionError(f"non-JSON token {name}")

    fit = dataclasses.replace(
        _fit(), residual_rms_px=float("nan"), slope_se_um_per_deg=float("inf")
    )
    out = accept(fit, run_dir=tmp_path, sample="")
    assert out.ok, out.message
    text = (tmp_path / "accepted.json").read_text()
    assert "NaN" not in text and "Infinity" not in text
    data = json.loads(text, parse_constant=no_constant)
    assert data["fit"]["residual_rms_px"] is None
    assert data["record"]["uncertainty_um_per_deg"] is None
