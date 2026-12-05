"""Run folders of the galvo calibration: atomic files, loading, re-analysis, CLI.

Folders are written by hand from small synthetic experiments (no rig), so
incomplete and damaged folders can be built exactly.
"""

from __future__ import annotations

import json
import math
import os
from datetime import datetime, timezone
from functools import cache
from typing import TYPE_CHECKING, Any

import numpy as np
import pytest

from pymmcore_gui.galvo_calibration import storage
from pymmcore_gui.galvo_calibration.__main__ import main
from pymmcore_gui.galvo_calibration.acceptance import accept_blockers
from pymmcore_gui.galvo_calibration.analysis import (
    DESCENDING_SWEEP_NOTE,
    CalibrationFit,
    Geometry,
    VolumeProjections,
    from_json_dict,
)
from pymmcore_gui.galvo_calibration.synthetic import make_bead_field, simulate_run

if TYPE_CHECKING:
    from pathlib import Path

N_PLANES, ROWS, COLS = 81, 48, 256
TRUE_STEP = 0.455
AMPLITUDE_DEG = 0.4  # 40 um nominal scan at 100 um/deg
OFFSETS = [(0.0, 0.0), (10.0, 0.0), (-10.0, 0.0), (0.0, 10.0), (0.0, -10.0), (0.0, 0.0)]
X0, Y0 = 1000.0, -500.0


@cache
def _experiment(
    tilt_deg: float = 0.0, row_sign: int = -1
) -> tuple[np.ndarray, tuple[VolumeProjections, ...]]:
    """The simulated rig; ``tilt_deg`` is the stage tilt along the scan axis."""
    rng = np.random.default_rng(3)
    field = make_bead_field(
        40,
        n_planes=N_PLANES,
        rows=ROWS,
        cols=COLS,
        true_step_um=TRUE_STEP,
        rng=rng,
        row_sign=row_sign,
    )
    pos, projs = simulate_run(
        field,
        OFFSETS,
        n_planes=N_PLANES,
        rows=ROWS,
        cols=COLS,
        true_step_um=TRUE_STEP,
        rng=rng,
        phi_deg=8.0,
        tilt_deg=tilt_deg,
        tilt_azimuth_deg=90.0,
        row_sign=row_sign,
    )
    return pos, tuple(projs)


def _write_folder(
    run_dir: Path,
    n_volumes: int = len(OFFSETS),
    *,
    status: str = "completed",
    restore: bool = True,
    result: bool = True,
    galvo: dict[str, Any] | None = None,
    tilt_deg: float = 0.0,
    row_sign: int = -1,
) -> Path:
    """A run folder with the first ``n_volumes`` of the synthetic experiment."""
    run_dir.mkdir(parents=True, exist_ok=True)
    pos, projs = _experiment(tilt_deg, row_sign)
    volumes = []
    for i in range(n_volumes):
        name = storage.projection_file_name(i, "Camera 1/A")
        projs[i].save(run_dir / name)
        target = (X0 + pos[i][0], Y0 + pos[i][1])
        volumes.append(
            storage.VolumeEntry(
                index=i,
                offset_um=(float(pos[i][0]), float(pos[i][1])),
                commanded_um=target,
                readback_um=target,
                files={"Camera 1/A": name},
                frames={"Camera 1/A": N_PLANES},
                time="2026-12-04T10:00:00+00:00",
            ).to_json()
        )
    storage.write_json_atomic(
        run_dir / storage.RUN_FILE,
        {
            "format": storage.RUN_FORMAT,
            "format_version": storage.FORMAT_VERSION,
            "plan": {"nominal_step_um": 0.5, "num_slices": N_PLANES},
            "planned_offsets_um": [list(o) for o in OFFSETS],
            "status": status,
            "galvo_record": (
                {"amplitude_deg": AMPLITUDE_DEG, "num_slices": N_PLANES}
                if galvo is None
                else galvo
            ),
            "volumes": volumes,
            "restore": [{"step": "stage", "ok": True, "detail": ""}] if restore else [],
        },
    )
    if result:
        storage.write_json_atomic(run_dir / storage.RESULT_FILE, {"status": status})
    return run_dir


# --------------------------------------------------------------------------- #
# files
# --------------------------------------------------------------------------- #


def test_atomic_write_replaces_and_leaves_no_part(tmp_path: Path) -> None:
    path = tmp_path / "run.json"
    storage.write_json_atomic(path, {"a": 1})
    storage.write_json_atomic(path, {"a": 2, "nan": float("nan")})
    assert sorted(p.name for p in tmp_path.iterdir()) == ["run.json"]
    data = storage.read_json(path)
    assert data["a"] == 2
    assert data["nan"] is None  # strict JSON: a non-finite number is null


def test_atomic_write_failure_keeps_the_previous_file(tmp_path: Path) -> None:
    path = tmp_path / "run.json"
    storage.write_json_atomic(path, {"a": 1})
    with pytest.raises(TypeError):
        storage.write_json_atomic(path, {"a": object()})
    assert storage.read_json(path) == {"a": 1}
    assert sorted(p.name for p in tmp_path.iterdir()) == ["run.json"]


def _no_constant(name: str) -> None:
    raise AssertionError(f"non-JSON token {name} in a file")


def test_written_json_never_holds_nan_or_infinity_tokens(tmp_path: Path) -> None:
    path = tmp_path / "x.json"
    storage.write_json_atomic(
        path,
        {
            "a": float("nan"),
            "b": [float("inf"), -float("inf"), 1.5],
            "c": {"d": (float("nan"), 2)},
            "e": np.float64("nan"),
        },
    )
    text = path.read_text()
    assert "NaN" not in text and "Infinity" not in text
    data = json.loads(text, parse_constant=_no_constant)
    assert data == {"a": None, "b": [None, None, 1.5], "c": {"d": [None, 2]}, "e": None}


class _ReplaceFails:
    """``os.replace`` that raises ``PermissionError`` for the first ``n`` calls."""

    def __init__(self, n: float) -> None:
        self.n = n
        self.calls = 0
        self.real = os.replace

    def __call__(self, src: Any, dst: Any) -> None:
        self.calls += 1
        if self.calls <= self.n:
            raise PermissionError(13, "the file is in use", str(dst))
        self.real(src, dst)


def test_atomic_write_retries_a_locked_destination(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "run.json"
    storage.write_json_atomic(path, {"a": 1})
    flaky = _ReplaceFails(2)
    monkeypatch.setattr(os, "replace", flaky)
    pauses: list[float] = []
    storage.write_json_atomic(path, {"a": 2}, sleep=pauses.append)
    assert flaky.calls == 3  # failed twice, then worked
    assert len(pauses) == 2 and all(0 < p < 5 for p in pauses)
    assert storage.read_json(path) == {"a": 2}
    assert sorted(p.name for p in tmp_path.iterdir()) == ["run.json"]


def test_atomic_write_gives_up_and_cleans_up(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "run.json"
    storage.write_json_atomic(path, {"a": 1})
    always = _ReplaceFails(math.inf)
    monkeypatch.setattr(os, "replace", always)
    pauses: list[float] = []
    with pytest.raises(PermissionError):
        storage.write_json_atomic(path, {"a": 2}, sleep=pauses.append)
    assert always.calls == storage.REPLACE_ATTEMPTS == 5
    assert len(pauses) == 4  # no pause after the last attempt
    monkeypatch.undo()
    assert storage.read_json(path) == {"a": 1}  # the old file is intact
    assert sorted(p.name for p in tmp_path.iterdir()) == ["run.json"]  # no .part


def test_names_are_filename_safe_and_folders_unique(tmp_path: Path) -> None:
    assert storage.safe_label("Camera 1/A:B") == "Camera_1_A_B"
    assert storage.projection_file_name(3, "Cam-1.x") == "vol_03_Cam-1.x.npz"
    when = datetime(2026, 12, 4, 9, 8, 7, tzinfo=timezone.utc)
    first = storage.new_run_dir(tmp_path / "out", when)
    second = storage.new_run_dir(tmp_path / "out", when)
    assert first.name == "20261204-090807"
    assert second.name == "20261204-090807-2"
    assert first.is_dir() and second.is_dir()


def test_volume_entry_json_round_trip() -> None:
    entry = storage.VolumeEntry(
        index=2,
        offset_um=(-10.0, 0.0),
        commanded_um=(990.0, -500.0),
        readback_um=(990.04, -500.03),
        files={"Camera-1": "vol_02_Camera-1.npz"},
        frames={"Camera-1": 81},
        time="t",
    )
    again = storage.VolumeEntry.from_json(json.loads(json.dumps(entry.to_json())))
    assert again == entry
    with pytest.raises(storage.RunFolderError):
        storage.VolumeEntry.from_json({"index": 1})


def test_parse_time_and_last_volume_time() -> None:
    assert storage.parse_time("2026-12-04T10:00:00+01:00") is not None
    assert storage.parse_time("2026-12-04T10:00:00Z") is not None
    assert storage.parse_time("2026-12-04") is not None
    for bad in ("", "   ", "next year", None, 5):
        assert storage.parse_time(bad) is None
    vols = [
        storage.VolumeEntry(i, (0.0, 0.0), (0.0, 0.0), (0.0, 0.0), {"c": "f"}, {}, t)
        for i, t in enumerate(["2026-12-04T10:00:00+00:00", "2026-12-04T10:05:00Z", ""])
    ]
    got = storage.last_volume_time(
        vols, "c"
    )  # the last one has no time: the one before
    assert got and datetime.fromisoformat(got).tzinfo is not None
    assert datetime.fromisoformat(got) == datetime(
        2026, 12, 4, 10, 5, tzinfo=timezone.utc
    )
    assert storage.last_volume_time(vols, "other") == ""
    assert storage.last_volume_time([], "") == ""
    naive = [
        storage.VolumeEntry(
            0, (0.0, 0.0), (0.0, 0.0), (0.0, 0.0), {}, {}, "2026-12-04T10:00:00"
        )
    ]
    assert datetime.fromisoformat(storage.last_volume_time(naive)).tzinfo is not None


def test_result_json_round_trips_the_fit(tmp_path: Path) -> None:
    run_dir = _write_folder(tmp_path / "run")
    res = storage.analyze_run_folder(run_dir)
    assert res.fit is not None
    outcome = storage.AnalysisOutcome(
        camera=res.camera, fit=res.fit, per_camera=dict(res.per_camera)
    )
    data = json.loads(json.dumps(storage.result_json(outcome, status="completed")))
    again = from_json_dict(CalibrationFit, data["fit"])
    assert again.step_um == res.fit.step_um
    assert again.warnings == res.fit.warnings
    assert data["camera"] == "Camera 1/A"
    json.dumps(storage.result_json(outcome, status="completed"), allow_nan=False)


def test_bead_counts_reach_the_analysis_and_result_json(tmp_path: Path) -> None:
    """``reference_beads`` and ``matched_beads`` (for the panel) are carried."""
    run_dir = _write_folder(tmp_path / "run")
    res = storage.analyze_run_folder(run_dir)
    assert res.fit is not None
    cam = "Camera 1/A"
    assert res.reference_beads[cam] > 0
    assert len(res.matched_beads[cam]) == len(OFFSETS) - 1  # the later volumes
    assert all(0 < n <= res.reference_beads[cam] for n in res.matched_beads[cam])
    assert res.fit.n_volumes == len(OFFSETS)

    outcome = storage.AnalysisOutcome(
        camera=res.camera,
        fit=res.fit,
        per_camera=dict(res.per_camera),
        reference_beads=dict(res.reference_beads),
        matched_beads=dict(res.matched_beads),
    )
    data = json.loads(json.dumps(storage.result_json(outcome, status="completed")))
    assert data["reference_beads"] == res.reference_beads
    assert data["matched_beads"] == res.matched_beads

    # a camera that did not fit has no counts
    bad = storage.AnalysisOutcome(error="nothing")
    again = json.loads(json.dumps(storage.result_json(bad, status="failed")))
    assert again["matched_beads"] == {}


# --------------------------------------------------------------------------- #
# loading and re-analysis
# --------------------------------------------------------------------------- #


def test_load_run_refuses_what_is_not_a_run(tmp_path: Path) -> None:
    with pytest.raises(storage.RunFolderError):
        storage.load_run(tmp_path)
    storage.write_json_atomic(tmp_path / "run.json", {"format": "other"})
    with pytest.raises(storage.RunFolderError, match="not a galvo calibration"):
        storage.load_run(tmp_path)
    storage.write_json_atomic(
        tmp_path / "run.json", {"format": storage.RUN_FORMAT, "format_version": 99}
    )
    with pytest.raises(storage.RunFolderError, match="format version"):
        storage.load_run(tmp_path)
    res = storage.analyze_run_folder(tmp_path)
    assert res.status == "failed"
    assert "format version" in res.error


def _blockers(res: storage.RunAnalysis) -> list[str]:
    assert res.fit is not None
    return accept_blockers(res.fit, run_status=res.run_status, missing=res.missing)


def _galvo(
    amplitude: float = AMPLITUDE_DEG, step: float | None = 0.5
) -> dict[str, Any]:
    """The engine's ``galvo_scan`` record (signed amplitude and requested step)."""
    rec: dict[str, Any] = {"amplitude_deg": amplitude, "num_slices": N_PLANES}
    if step is not None:
        rec["nominal_step_um"] = step
    return rec


def test_an_ascending_sweep_uses_the_confirmed_default_and_notes_a_large_correction(
    tmp_path: Path,
) -> None:
    # the real rig: rows against the sweep; the stage plane tilted 1 deg along it
    run_dir = _write_folder(tmp_path / "run", galvo=_galvo(), tilt_deg=1.0, row_sign=-1)
    res = storage.analyze_run_folder(run_dir)
    assert res.fit is not None, res.error
    assert (res.fit.geometry.row_sign, res.fit.geometry.row_sign_confirmed) == (
        -1,
        True,
    )
    assert res.fit.step_um == pytest.approx(TRUE_STEP, rel=0.002)
    assert not res.fit.tilt_sign_matters
    assert _blockers(res) == []
    assert DESCENDING_SWEEP_NOTE not in res.warnings
    assert any("level the sample" in w for w in res.warnings)  # informational


@pytest.mark.parametrize(
    "galvo",
    [
        _galvo(-AMPLITUDE_DEG, -0.5),
        _galvo(-AMPLITUDE_DEG, None),
        _galvo(AMPLITUDE_DEG, -0.5),
    ],
    ids=["both-negative", "amplitude-only", "step-only"],
)
def test_a_descending_sweep_is_analysed_with_the_unconfirmed_other_sign(
    tmp_path: Path, galvo: dict[str, Any]
) -> None:
    # a descending sweep: rows run with it (+1 in the simulated rig)
    run_dir = _write_folder(tmp_path / "run", galvo=galvo, tilt_deg=1.0, row_sign=1)
    res = storage.analyze_run_folder(run_dir)
    assert res.fit is not None, res.error
    geom = res.fit.geometry
    assert (geom.row_sign, geom.row_sign_confirmed) == (1, False)
    assert res.warnings[0] == DESCENDING_SWEEP_NOTE
    assert res.fit.tilt_sign_matters  # the tilt makes the unconfirmed sign matter
    assert res.deg_per_plane == pytest.approx(AMPLITUDE_DEG / (N_PLANES - 1))
    blockers = _blockers(res)
    assert len(blockers) == 1
    assert "not been confirmed" in blockers[0]


def test_a_descending_sweep_without_a_tilt_is_noted_but_not_blocked(
    tmp_path: Path,
) -> None:
    run_dir = _write_folder(tmp_path / "run", galvo=_galvo(-AMPLITUDE_DEG, -0.5))
    res = storage.analyze_run_folder(run_dir)
    assert res.fit is not None, res.error
    assert res.warnings[0] == DESCENDING_SWEEP_NOTE
    assert not res.fit.tilt_sign_matters
    assert _blockers(res) == []


def test_an_explicit_geometry_wins_over_the_sweep_of_the_record(
    tmp_path: Path,
) -> None:
    run_dir = _write_folder(
        tmp_path / "run", galvo=_galvo(-AMPLITUDE_DEG, -0.5), tilt_deg=1.0, row_sign=-1
    )
    res = storage.analyze_run_folder(run_dir, geometry=Geometry())
    assert res.fit is not None, res.error
    assert res.fit.geometry == Geometry()
    assert DESCENDING_SWEEP_NOTE not in res.warnings
    assert res.fit.step_um == pytest.approx(TRUE_STEP, rel=0.002)


def test_analyze_projections_takes_the_sweep_from_the_record() -> None:
    pos, projs = _experiment(1.0, 1)
    readbacks = [(float(a), float(b)) for a, b in pos]
    kwargs: dict[str, Any] = {"deg_per_plane": 0.005, "nominal_step_um": 0.5}
    plain = storage.analyze_projections(readbacks, {"A": list(projs)}, **kwargs)
    assert plain.fit is not None
    assert plain.fit.geometry.row_sign == -1  # no record: the default
    up = storage.analyze_projections(
        readbacks, {"A": list(projs)}, galvo_record=_galvo(), **kwargs
    )
    assert up.fit is not None
    assert up.fit.geometry.row_sign == -1
    down = storage.analyze_projections(
        readbacks, {"A": list(projs)}, galvo_record=_galvo(-0.4, -0.5), **kwargs
    )
    assert down.fit is not None
    assert (down.fit.geometry.row_sign, down.fit.geometry.row_sign_confirmed) == (
        1,
        False,
    )
    assert down.fit.step_um == pytest.approx(TRUE_STEP, rel=0.002)  # the right sign
    assert plain.fit.step_um != pytest.approx(TRUE_STEP, rel=0.01)  # the wrong one


def test_complete_folder_reanalyses_to_the_true_step(tmp_path: Path) -> None:
    run_dir = _write_folder(tmp_path / "run")
    stored = storage.load_run(run_dir / "run.json")
    assert len(stored.volumes) == len(OFFSETS)
    assert stored.result == {"status": "completed"}
    res = storage.analyze_run_folder(run_dir)
    assert res.status == "completed", res.error
    assert res.fit is not None
    assert res.fit.step_um == pytest.approx(TRUE_STEP, rel=0.005)
    assert res.measured_at == "2026-12-04T10:00:00+00:00"  # the last volume's time
    assert res.deg_per_plane == pytest.approx(AMPLITUDE_DEG / (N_PLANES - 1))
    assert res.fit.slope_um_per_deg == pytest.approx(
        TRUE_STEP / res.deg_per_plane, rel=0.005
    )
    assert res.missing == []


def test_incomplete_folder_is_reanalysed_and_says_what_is_missing(
    tmp_path: Path,
) -> None:
    # interrupted after 4 of 6 volumes: no result, no restore report
    run_dir = _write_folder(
        tmp_path / "run", 4, status="running", restore=False, result=False
    )
    res = storage.analyze_run_folder(run_dir)
    assert res.status == "completed", res.error
    assert res.fit is not None
    assert res.fit.n_volumes == 4
    assert res.fit.step_um == pytest.approx(TRUE_STEP, rel=0.01)
    text = " ".join(res.missing)
    assert "2 of 6 planned volumes were not measured" in text
    assert "never finished" in text
    assert "no result.json" in text
    assert "no restore report" in text


def test_measured_at_is_the_time_of_the_last_volume_used(tmp_path: Path) -> None:
    run_dir = _write_folder(tmp_path / "run")
    run = storage.read_json(run_dir / "run.json")
    for i, vol in enumerate(run["volumes"]):
        vol["time"] = f"2026-12-04T10:0{i}:00+00:00"
    storage.write_json_atomic(run_dir / "run.json", run)
    res = storage.analyze_run_folder(run_dir)
    assert res.measured_at == "2026-12-04T10:05:00+00:00"
    # the last volume's file is lost: the last volume that was used counts
    (run_dir / storage.projection_file_name(5, "Camera 1/A")).unlink()
    res = storage.analyze_run_folder(run_dir)
    assert res.fit is not None and res.fit.n_volumes == len(OFFSETS) - 1
    assert res.measured_at == "2026-12-04T10:04:00+00:00"
    # a folder without times, or a failed analysis, has none
    for vol in run["volumes"]:
        vol["time"] = ""
    storage.write_json_atomic(run_dir / "run.json", run)
    assert storage.analyze_run_folder(run_dir).measured_at == ""
    assert storage.analyze_run_folder(tmp_path / "nothing").measured_at == ""


def test_folder_with_a_lost_file_uses_the_rest(tmp_path: Path) -> None:
    run_dir = _write_folder(tmp_path / "run")
    (run_dir / storage.projection_file_name(4, "Camera 1/A")).unlink()
    res = storage.analyze_run_folder(run_dir)
    assert res.status == "completed", res.error
    assert res.fit is not None and res.fit.n_volumes == len(OFFSETS) - 1
    assert any("vol_04" in m and "missing" in m for m in res.missing)


@pytest.mark.parametrize(
    ("n_volumes", "galvo", "words"),
    [
        (2, None, "at least 3"),
        (3, None, "collinear"),  # reference, +X, -X: one stage axis only
        (6, {"num_slices": N_PLANES}, "galvo step in degrees"),
    ],
)
def test_folder_that_cannot_give_a_fit_says_why(
    tmp_path: Path, n_volumes: int, galvo: dict[str, Any] | None, words: str
) -> None:
    run_dir = _write_folder(tmp_path / "run", n_volumes, galvo=galvo)
    res = storage.analyze_run_folder(run_dir)
    assert res.status == "failed"
    assert res.fit is None
    assert words in res.error


def test_camera_choice_and_forced_camera(tmp_path: Path) -> None:
    pos, projs = _experiment()
    blank = VolumeProjections(
        kv=np.full_like(projs[0].kv, 100.0), ku=np.full_like(projs[0].ku, 100.0)
    )
    readbacks = [(float(a), float(b)) for a, b in pos]
    data = {"A": list(projs), "B": [blank] * len(projs)}
    auto = storage.analyze_projections(
        readbacks, data, deg_per_plane=0.005, nominal_step_um=0.5
    )
    assert auto.camera == "A"
    assert isinstance(auto.per_camera["B"], str)
    forced = storage.analyze_projections(
        readbacks, data, deg_per_plane=0.005, nominal_step_um=0.5, camera="B"
    )
    assert forced.fit is None and "B" in forced.error
    unknown = storage.analyze_projections(
        readbacks, data, deg_per_plane=0.005, nominal_step_um=0.5, camera="C"
    )
    assert "no data" in unknown.error
    bad = storage.analyze_projections(
        readbacks, data, deg_per_plane=float("nan"), nominal_step_um=0.5
    )
    assert bad.fit is None and "not usable" in bad.error


# --------------------------------------------------------------------------- #
# command line
# --------------------------------------------------------------------------- #


def test_cli_prints_text_and_json(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    run_dir = _write_folder(tmp_path / "run", 4, status="running", result=False)
    assert main([str(run_dir)]) == 0
    text = capsys.readouterr().out
    for words in ("Step:", "Slope:", "Pixel cross-check", "Angles:", "Residuals:"):
        assert words in text
    assert "Missing: 2 of 6 planned volumes" in text

    assert main([str(run_dir), "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["status"] == "completed"
    assert data["fit"]["step_um"] == pytest.approx(TRUE_STEP, rel=0.01)
    assert data["missing"]

    empty = tmp_path / "empty"
    empty.mkdir()
    assert main([str(empty)]) == 1
    assert "No calibration" in capsys.readouterr().out


def test_cli_json_is_strict(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    # four volumes: no repeated position, so the drift check has no value (NaN)
    run_dir = _write_folder(tmp_path / "run", 4, status="running", result=False)
    assert main([str(run_dir), "--json"]) == 0
    text = capsys.readouterr().out
    assert "NaN" not in text and "Infinity" not in text
    data = json.loads(text, parse_constant=_no_constant)
    assert data["fit"]["repeat_position_disagreement"] is None
    assert data["measured_at"]
    # the failed analysis of an empty folder is strict JSON too
    empty = tmp_path / "empty"
    empty.mkdir()
    assert main([str(empty), "--json"]) == 1
    failed = json.loads(capsys.readouterr().out, parse_constant=_no_constant)
    assert failed["fit"] is None and failed["deg_per_plane"] is None
