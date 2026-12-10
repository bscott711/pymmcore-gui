"""The single-move mode of the galvo slice calibration.

Reference volume, ONE volume after a stage move along the scan axis (stage X on
this rig: ``phi_deg=90`` in the synthetic model) and a return to the start; the
step comes from the single-axis estimator and is labelled as the fallback. Covers
the plan, the analysis, the run folders and the sequence on the fake rig.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from functools import cache
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np
import pytest

from pymmcore_gui.galvo_calibration import storage
from pymmcore_gui.galvo_calibration.analysis import (
    CALIBRATION_MODES,
    FULL_MODE,
    SINGLE_MOVE_MIN_PLANES,
    SINGLE_MOVE_MODE,
    SINGLE_MOVE_NOTE,
    CalibrationError,
    CalibrationFit,
    Geometry,
    ShiftEstimate,
    VolumeProjections,
    estimate_shift,
    estimate_step_single_axis,
    fit_single_move,
    from_json_dict,
    to_json_dict,
)
from pymmcore_gui.galvo_calibration.sequence import (
    CalibrationPlan,
    CalibrationRun,
    CalibrationSequence,
)
from pymmcore_gui.galvo_calibration.synthetic import make_bead_field, simulate_run

if TYPE_CHECKING:
    from collections.abc import Iterator

    from numpy.typing import NDArray

N_PLANES, ROWS, COLS = 96, 64, 384
TRUE_STEP = 0.455
DEG_PER_PLANE = 0.0045
POSITIONS = ((0.0, 0.0), (10.0, 0.0), (0.0, 0.0))


# --------------------------------------------------------------------------- #
# synthetic data
# --------------------------------------------------------------------------- #


@cache
def _experiment(
    positions: tuple[tuple[float, float], ...] = POSITIONS,
    phi: float = 90.0,
    tilt: float = 0.0,
    seed: int = 1,
) -> tuple[NDArray[np.float64], tuple[VolumeProjections, ...]]:
    """Render and reduce one run; ``phi=90`` makes stage X the scan axis."""
    rng = np.random.default_rng(seed)
    field = make_bead_field(
        40, n_planes=N_PLANES, rows=ROWS, cols=COLS, true_step_um=TRUE_STEP, rng=rng
    )
    pos, projs = simulate_run(
        field,
        positions,
        n_planes=N_PLANES,
        rows=ROWS,
        cols=COLS,
        true_step_um=TRUE_STEP,
        rng=rng,
        phi_deg=phi,
        tilt_deg=tilt,
        tilt_azimuth_deg=0.0,
    )
    return pos, tuple(projs)


def _shifts(projs: tuple[VolumeProjections, ...]) -> list[ShiftEstimate]:
    return [estimate_shift(projs[0], p) for p in projs[1:]]


def _fit(
    positions: tuple[tuple[float, float], ...] = POSITIONS,
    *,
    phi: float = 90.0,
    tilt: float = 0.0,
    **kwargs: Any,
) -> CalibrationFit:
    pos, projs = _experiment(positions, phi, tilt)
    return fit_single_move(
        pos,
        _shifts(projs),
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        **kwargs,
    )


def _model_shift(dk: float, du: float = 0.0, dv: float = 0.0) -> ShiftEstimate:
    return ShiftEstimate(
        dk=dk,
        du=du,
        dv=dv,
        se_dk=0.02,
        se_du=0.02,
        se_dv=0.02,
        n_beads=30,
        n_beads_ku=15,
        dk_ku=dk,
        dk_disagreement=0.0,
        n_ref_beads=40,
        n_moved_beads=40,
        vote_ratio=0.1,
    )


# --------------------------------------------------------------------------- #
# plan
# --------------------------------------------------------------------------- #


def _plan(out_dir: Path, **kwargs: Any) -> CalibrationPlan:
    """81 planes at 0.5 um (a 40 um scan): moves up to 10 um (25 %) are allowed."""
    base: dict[str, Any] = {
        "laser_config": "561nm",
        "laser_group": "Lasers",
        "out_dir": out_dir,
        "num_slices": 81,
        "nominal_step_um": 0.5,
        "exposure_ms": 20.0,
        "move_distances_um": (10.0,),
        "settle_s": 0.25,
        "mode": SINGLE_MOVE_MODE,
    }
    base.update(kwargs)
    return CalibrationPlan(**base)


def test_modes_constants() -> None:
    assert (FULL_MODE, SINGLE_MOVE_MODE) == ("full", "single_move")
    assert CALIBRATION_MODES == (FULL_MODE, SINGLE_MOVE_MODE)
    assert SINGLE_MOVE_MIN_PLANES == 10.0
    assert "single-move" in SINGLE_MOVE_NOTE


def test_single_plan_with_one_distance_is_valid(tmp_path: Path) -> None:
    assert _plan(tmp_path).validate() == []
    assert _plan(tmp_path, move_axis="y").validate() == []
    assert _plan(tmp_path, move_distances_um=(5.0,)).validate() == []


@pytest.mark.parametrize(
    ("kwargs", "words"),
    [
        ({"move_distances_um": (5.0, 10.0)}, "exactly one"),
        ({"move_distances_um": ()}, "exactly one"),
        ({"move_distances_um": (0.0,)}, "above 0"),
        ({"move_distances_um": (-5.0,)}, "above 0"),
        ({"move_distances_um": (60.0,), "num_slices": 1001}, "above the limit"),
        ({"move_distances_um": (11.0,)}, "25 %"),
        ({"move_axis": "z"}, "move axis"),
        ({"mode": "triple"}, "mode"),
    ],
)
def test_single_plan_refuses(
    tmp_path: Path, kwargs: dict[str, Any], words: str
) -> None:
    problems = _plan(tmp_path, **kwargs).validate()
    assert problems
    assert any(words in p for p in problems), problems


def test_full_mode_is_unchanged(tmp_path: Path) -> None:
    full = _plan(tmp_path, mode=FULL_MODE, move_distances_um=(5.0, 10.0))
    assert full.validate() == []
    assert full.notes() == []
    assert len(full.stage_offsets()) == 10
    # a move_axis that means nothing in the full mode is not a problem
    assert _plan(tmp_path, mode=FULL_MODE, move_axis="z").validate() == []
    problems = _plan(tmp_path, mode=FULL_MODE, move_distances_um=(0.0,)).validate()
    assert any("above 0" in p for p in problems)
    default = CalibrationPlan(laser_config="a", laser_group="b", out_dir=tmp_path)
    assert default.mode == FULL_MODE
    assert default.move_axis == "x"


def test_single_stage_offsets_for_x_and_y(tmp_path: Path) -> None:
    assert _plan(tmp_path).stage_offsets() == [(0.0, 0.0), (10.0, 0.0), (0.0, 0.0)]
    assert _plan(tmp_path, move_axis="y", move_distances_um=(7.0,)).stage_offsets() == [
        (0.0, 0.0),
        (0.0, 7.0),
        (0.0, 0.0),
    ]


def test_notes_warn_for_a_short_move_only(tmp_path: Path) -> None:
    short = _plan(tmp_path, move_distances_um=(1.0,)).notes()
    assert len(short) == 1
    assert "1 um" in short[0]
    assert "2 planes" in short[0]
    assert "5 %" in short[0]
    assert "10 um or more" in short[0]
    assert _plan(tmp_path, move_distances_um=(10.0,)).notes() == []
    assert _plan(tmp_path, move_distances_um=(5.0,)).notes() == []  # 10 planes
    assert _plan(tmp_path, move_distances_um=(1.0,), mode=FULL_MODE).notes() == []


def test_to_json_has_mode_and_axis(tmp_path: Path) -> None:
    d = _plan(tmp_path, move_axis="y").to_json()
    assert d["mode"] == SINGLE_MOVE_MODE
    assert d["move_axis"] == "y"
    json.dumps(d)
    assert CalibrationPlan("a", "b", tmp_path).to_json()["mode"] == FULL_MODE


# --------------------------------------------------------------------------- #
# analysis
# --------------------------------------------------------------------------- #


def _tol(fit: CalibrationFit) -> float:
    """The larger of 0.2 % of the true step and 3 standard errors (the data give
    errors of 0.01 % without tilt and 0.13 % at 3 deg, standard errors 0.03 %)."""
    return max(0.002 * TRUE_STEP, 3 * fit.step_se_um)


@pytest.mark.parametrize("tilt", [0.0, 1.0])
def test_fit_recovers_the_step(tilt: float) -> None:
    fit = _fit(tilt=tilt)
    assert fit.mode == SINGLE_MOVE_MODE
    assert abs(fit.step_um - TRUE_STEP) <= _tol(fit), (fit.step_um, fit.step_se_um)
    assert fit.slope_um_per_deg == pytest.approx(fit.step_um / DEG_PER_PLANE)
    assert fit.slope_se_um_per_deg == pytest.approx(fit.step_se_um / DEG_PER_PLANE)
    assert fit.ratio_to_nominal == pytest.approx(fit.step_um / 0.5)
    assert fit.ratio_se == pytest.approx(fit.step_se_um / 0.5)
    assert 0 < fit.step_se_um < 0.01 * fit.step_um
    assert fit.nominal_consistent is False  # 0.455 against 0.5
    assert fit.tilt_correction_applied is True
    assert (fit.n_volumes, fit.n_moves) == (3, 2)
    assert fit.stage_xy_um == ((0.0, 0.0), (10.0, 0.0), (0.0, 0.0))
    assert fit.repeat_position_disagreement < 0.1
    assert fit.step_um_opposite_row_sign > 0
    assert fit.step_um_no_tilt_correction > 0
    if tilt:
        assert fit.stage_tilt_deg == pytest.approx(tilt, abs=0.1)
        assert fit.row_drift_per_um > 0.1
        # the correction matters here (it removes a percent-level shear)...
        assert fit.step_um_no_tilt_correction != pytest.approx(fit.step_um, rel=0.002)
        # ...and the sign is confirmed, so it is not a "matters" flag
        assert fit.tilt_sign_matters is False
    else:
        assert fit.step_um_no_tilt_correction == pytest.approx(fit.step_um, rel=0.002)


def test_fit_is_labelled_and_leaves_the_cross_checks_nan() -> None:
    fit = _fit()
    assert fit.warnings[0] == SINGLE_MOVE_NOTE
    for name in (
        "pixel_um_measured",
        "pixel_um_measured_se",
        "step_um_pixel_ref",
        "step_se_um_pixel_ref",
        "slope_um_per_deg_pixel_ref",
        "slope_se_um_per_deg_pixel_ref",
        "scan_axis_to_stage_x_deg",
        "stage_rotation_deg",
        "axes_orthogonality_deg",
        "residual_rms_planes",
        "residual_rms_px",
    ):
        assert math.isnan(getattr(fit, name)), name
    assert fit.stage_handedness == 0
    assert all(math.isnan(v) for v in fit.reduced_chi2)
    assert len(fit.residuals) == 3
    assert all(all(math.isnan(v) for v in r) for r in fit.residuals)
    assert all(math.isnan(v) for row in fit.matrix for v in row)
    assert fit.geometry == Geometry()
    assert fit.nominal_step_um == 0.5
    assert fit.deg_per_plane == DEG_PER_PLANE


def test_fit_agrees_with_the_single_axis_estimator() -> None:
    pos, projs = _experiment()
    shifts = _shifts(projs)
    fit = fit_single_move(pos, shifts, deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5)
    ref = estimate_step_single_axis(10.0, shifts[0], nominal_step_um=0.5)
    assert fit.step_um == pytest.approx(ref.step_um, rel=1e-12)


def test_the_read_back_distance_is_used() -> None:
    pos, projs = _experiment()
    shifts = _shifts(projs)
    kw: dict[str, Any] = {"deg_per_plane": DEG_PER_PLANE, "nominal_step_um": 0.5}
    base = fit_single_move(pos, shifts, **kw)
    scaled = fit_single_move(pos * 1.03, shifts, **kw)
    assert scaled.step_um == pytest.approx(1.03 * base.step_um, rel=1e-3)


def test_move_along_a_non_scan_axis_is_refused() -> None:
    # phi=0: stage X runs along the columns, the beads do not move through planes
    with pytest.raises(CalibrationError, match="did not run through the light sheet"):
        _fit(phi=0.0)


def test_two_moved_volumes_are_refused() -> None:
    positions = ((0.0, 0.0), (10.0, 0.0), (-10.0, 0.0), (0.0, 0.0))
    with pytest.raises(CalibrationError, match="one moved volume"):
        _fit(positions)


def test_no_move_is_refused() -> None:
    with pytest.raises(CalibrationError, match="did not move"):
        _fit(((0.0, 0.0), (0.2, 0.0), (0.0, 0.0)))
    with pytest.raises(CalibrationError, match="at least 2"):
        fit_single_move(
            [(0.0, 0.0)], [], deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5
        )
    with pytest.raises(CalibrationError, match="shifts"):
        fit_single_move(POSITIONS, [], deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5)


def test_without_a_return_volume_the_drift_is_unchecked() -> None:
    fit = _fit(((0.0, 0.0), (10.0, 0.0)))
    assert math.isnan(fit.repeat_position_disagreement)
    assert fit.n_volumes == 2
    assert any("drift between volumes was not checked" in w for w in fit.warnings)
    assert abs(fit.step_um - TRUE_STEP) <= _tol(fit)
    with_return = _fit()
    assert not any("not checked" in w for w in with_return.warnings)


def test_a_short_move_warns_about_localisation() -> None:
    # 2 um at 0.455 um per plane is about 4.4 planes
    fit = _fit(((0.0, 0.0), (2.0, 0.0), (0.0, 0.0)))
    assert any("only 4." in w and "planes" in w for w in fit.warnings)
    assert not any("only" in w for w in _fit().warnings)


def test_a_move_mostly_off_the_scan_axis_warns() -> None:
    d = 10.0
    p = Geometry().pixel_um
    # 10 um: 4 um along the scan, the rest along the columns
    shift = _model_shift(dk=4.0 / TRUE_STEP, dv=math.sqrt(d**2 - 4.0**2) / p)
    fit = fit_single_move(
        [(0.0, 0.0), (d, 0.0)],
        [shift],
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
    )
    assert fit.step_um == pytest.approx(TRUE_STEP, rel=1e-6)
    assert any("along the scan axis" in w for w in fit.warnings)


def test_an_unconfirmed_sign_is_flagged_when_it_matters() -> None:
    pos, projs = _experiment(tilt=3.0)
    unconfirmed = Geometry(row_sign_confirmed=False)
    fit = fit_single_move(
        pos,
        _shifts(projs),
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        geometry=unconfirmed,
    )
    assert fit.tilt_sign_effect_rel > 0.005
    assert fit.tilt_sign_matters is True
    assert any("has not been confirmed" in w for w in fit.warnings)
    assert fit.tilt_sign_effect_rel == pytest.approx(
        abs(fit.step_um_opposite_row_sign - fit.step_um) / fit.step_um
    )
    confirmed = fit_single_move(
        pos, _shifts(projs), deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5
    )
    assert confirmed.tilt_sign_matters is False


def test_nan_shift_errors_count_as_one_pixel() -> None:
    s = _model_shift(dk=22.0)
    nan_se = ShiftEstimate(**{**s.__dict__, "se_dk": math.nan})
    kw: dict[str, Any] = {"deg_per_plane": DEG_PER_PLANE, "nominal_step_um": 0.5}
    good = fit_single_move([(0, 0), (10, 0)], [s], **kw)
    bad = fit_single_move([(0, 0), (10, 0)], [nan_se], **kw)
    assert bad.step_se_um > 10 * good.step_se_um
    assert any("statistical uncertainty" in w for w in bad.warnings)


def test_result_survives_json() -> None:
    fit = _fit(tilt=1.0)
    d = to_json_dict(fit)
    json.dumps(d, allow_nan=False)  # NaN is written as null
    assert d["mode"] == SINGLE_MOVE_MODE
    back = from_json_dict(CalibrationFit, json.loads(json.dumps(d)))
    assert isinstance(back, CalibrationFit)
    assert back.mode == SINGLE_MOVE_MODE
    assert back.step_um == pytest.approx(fit.step_um)
    assert math.isnan(back.pixel_um_measured)
    assert math.isnan(back.matrix[0][0])
    assert back.warnings == fit.warnings
    assert back.geometry == fit.geometry


def test_an_old_result_without_mode_loads_as_full() -> None:
    d = to_json_dict(_fit())
    del d["mode"]
    old = from_json_dict(CalibrationFit, d)
    assert old.mode == FULL_MODE


# --------------------------------------------------------------------------- #
# storage
# --------------------------------------------------------------------------- #

X0, Y0 = 1000.0, -500.0
AMPLITUDE_DEG = 0.4


def _write_folder(
    run_dir: Path, n_volumes: int = 3, *, mode: str | None = SINGLE_MOVE_MODE
) -> Path:
    """A run folder written the way the sequence writes one (single-move plan)."""
    run_dir.mkdir(parents=True, exist_ok=True)
    pos, projs = _experiment()
    volumes = []
    for i in range(n_volumes):
        name = storage.projection_file_name(i, "Camera-1")
        projs[i].save(run_dir / name)
        target = (X0 + pos[i][0], Y0 + pos[i][1])
        volumes.append(
            storage.VolumeEntry(
                index=i,
                offset_um=(float(pos[i][0]), float(pos[i][1])),
                commanded_um=target,
                readback_um=target,
                files={"Camera-1": name},
                frames={"Camera-1": N_PLANES},
                time="2026-12-04T10:00:00+00:00",
            ).to_json()
        )
    plan: dict[str, Any] = {"nominal_step_um": 0.5, "num_slices": N_PLANES}
    if mode is not None:
        plan["mode"] = mode
        plan["move_axis"] = "x"
    storage.write_json_atomic(
        run_dir / storage.RUN_FILE,
        {
            "format": storage.RUN_FORMAT,
            "format_version": storage.FORMAT_VERSION,
            "plan": plan,
            "planned_offsets_um": [list(o) for o in POSITIONS],
            "status": "completed",
            "galvo_record": {
                "amplitude_deg": AMPLITUDE_DEG,
                "num_slices": N_PLANES,
            },
            "volumes": volumes,
            "restore": [{"step": "stage", "ok": True, "detail": ""}],
        },
    )
    storage.write_json_atomic(run_dir / storage.RESULT_FILE, {"status": "completed"})
    return run_dir


def _projections() -> dict[str, list[VolumeProjections | None]]:
    _, projs = _experiment()
    return {"Camera-1": list(projs)}


def _readbacks() -> list[tuple[float, float]]:
    pos, _ = _experiment()
    return [(float(a), float(b)) for a, b in pos]


def test_analyze_projections_single_move() -> None:
    out = storage.analyze_projections(
        _readbacks(),
        _projections(),
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        mode=SINGLE_MOVE_MODE,
    )
    assert out.error == ""
    assert out.fit is not None
    assert out.fit.mode == SINGLE_MOVE_MODE
    assert abs(out.fit.step_um - TRUE_STEP) <= _tol(out.fit)
    assert out.matched_beads["Camera-1"][0] >= 10
    # the full mode cannot use a run along one axis: the same data fail there
    full = storage.analyze_projections(
        _readbacks(),
        _projections(),
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
    )
    assert full.fit is None
    assert "collinear" in str(full.per_camera["Camera-1"])


def test_analyze_projections_two_volumes_and_unknown_mode() -> None:
    two = storage.analyze_projections(
        _readbacks()[:2],
        {"Camera-1": _projections()["Camera-1"][:2]},
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        mode=SINGLE_MOVE_MODE,
    )
    assert two.fit is not None
    assert two.fit.n_volumes == 2
    one = storage.analyze_projections(
        _readbacks()[:1],
        {"Camera-1": _projections()["Camera-1"][:1]},
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        mode=SINGLE_MOVE_MODE,
    )
    assert one.fit is None
    assert "at least 2" in str(one.per_camera["Camera-1"])
    bad = storage.analyze_projections(
        _readbacks(),
        _projections(),
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        mode="bogus",
    )
    assert bad.fit is None
    assert "bogus" in bad.error


def test_analyze_run_folder_follows_the_stored_mode(tmp_path: Path) -> None:
    run_dir = _write_folder(tmp_path / "run")
    res = storage.analyze_run_folder(run_dir)
    assert res.status == "completed", res.error
    assert res.fit is not None
    assert res.fit.mode == SINGLE_MOVE_MODE
    assert abs(res.fit.step_um - TRUE_STEP) <= _tol(res.fit)
    assert res.warnings[0] == SINGLE_MOVE_NOTE
    # two volumes are enough for the single move
    two = storage.analyze_run_folder(_write_folder(tmp_path / "two", n_volumes=2))
    assert two.status == "completed", two.error
    # the report of the command line says so
    from pymmcore_gui.galvo_calibration.__main__ import format_text

    text = format_text(res)
    assert "single move" in text
    assert "nan" not in text.lower()


def test_a_folder_without_a_mode_still_gets_the_full_fit(tmp_path: Path) -> None:
    run_dir = _write_folder(tmp_path / "old", mode=None)
    res = storage.analyze_run_folder(run_dir)
    # three volumes on one line: the full fit is the one that refuses (collinear)
    assert res.status == "failed"
    assert "collinear" in str(res.per_camera["Camera-1"])
    short = storage.analyze_run_folder(_write_folder(tmp_path / "old2", 2, mode=None))
    assert short.status == "failed"
    assert "at least 3" in short.error


def test_result_json_carries_the_mode(tmp_path: Path) -> None:
    out = storage.analyze_projections(
        _readbacks(),
        _projections(),
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        mode=SINGLE_MOVE_MODE,
    )
    doc = storage.result_json(out, status="completed")
    assert doc["fit"]["mode"] == SINGLE_MOVE_MODE
    assert doc["per_camera"]["Camera-1"]["fit"]["mode"] == SINGLE_MOVE_MODE
    json.dumps(doc, allow_nan=False)


# --------------------------------------------------------------------------- #
# sequence on the fake rig
# --------------------------------------------------------------------------- #


def _load_fakes() -> Any:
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


@pytest.fixture
def rig() -> Iterator[Any]:
    with fakes.FakeRig(phi_deg=90.0) as r:  # stage X is the scan axis
        yield r


def _run(rig: Any, plan: CalibrationPlan) -> CalibrationRun:
    seq = CalibrationSequence(
        rig.core,
        plan,
        lasers_off=rig.lasers_off,
        sleep=lambda s: None,
        volume_timeout_s=30.0,
        poll_s=0.01,
        join_timeout_s=10.0,
    )
    result = seq.run()
    rig.join_threads()
    return result


def _xy_commands(rig: Any) -> list[tuple[float, float]]:
    return [(e[1], e[2]) for e in rig.core.log if e[0] == "setXYPosition"]


def test_single_run_moves_only_along_x_and_restores(rig: Any, tmp_path: Path) -> None:
    result = _run(rig, _plan(tmp_path))
    assert result.status == "completed", result.error
    assert _xy_commands(rig) == [
        (XY0[0] + 10.0, XY0[1]),
        (XY0[0], XY0[1]),
        (XY0[0], XY0[1]),  # the restore
    ]
    assert all(y == XY0[1] for _, y in _xy_commands(rig))
    assert [v.offset_um for v in result.volumes] == [
        (0.0, 0.0),
        (10.0, 0.0),
        (0.0, 0.0),
    ]
    assert rig.restored() == []
    assert result.restored_ok, result.restore
    assert result.fit is not None
    assert result.fit.mode == SINGLE_MOVE_MODE
    assert abs(result.fit.step_um - 0.455) <= max(
        0.002 * 0.455, 3 * result.fit.step_se_um
    )
    assert result.warnings[0] == SINGLE_MOVE_NOTE
    assert result.run_dir is not None
    run = json.loads((result.run_dir / "run.json").read_text())
    assert run["plan"]["mode"] == SINGLE_MOVE_MODE
    assert run["planned_offsets_um"] == [[0.0, 0.0], [10.0, 0.0], [0.0, 0.0]]
    assert len(run["volumes"]) == 3
    saved = json.loads((result.run_dir / "result.json").read_text())
    assert saved["fit"]["mode"] == SINGLE_MOVE_MODE
    # re-analysis of the folder gives the same single-move fit
    again = storage.analyze_run_folder(result.run_dir)
    assert again.fit is not None
    assert again.fit.mode == SINGLE_MOVE_MODE
    assert again.fit.step_um == pytest.approx(result.fit.step_um, rel=1e-9)


def test_single_run_on_y_never_changes_x(rig: Any, tmp_path: Path) -> None:
    result = _run(rig, _plan(tmp_path, move_axis="y"))
    # stage Y is not the scan axis here: the analysis refuses, the rig is restored
    assert result.status == "failed"
    assert "did not run through the light sheet" in str(
        next(iter(result.per_camera.values()))
    )
    assert all(x == XY0[0] for x, _ in _xy_commands(rig))
    assert rig.restored() == []


def test_a_failure_mid_run_restores_the_stage_and_galvo(
    rig: Any, tmp_path: Path
) -> None:
    rig.fail_at = (1, 30)  # the camera pool dies in the moved volume
    result = _run(rig, _plan(tmp_path))
    assert result.status == "failed"
    assert "errored" in result.error
    assert len(result.volumes) == 1
    assert all(y == XY0[1] for _, y in _xy_commands(rig))
    assert rig.restored() == []
    assert result.restored_ok, result.restore


def test_a_stage_move_that_raises_restores_too(rig: Any, tmp_path: Path) -> None:
    rig.xy_fail = lambda x, y: abs(x - (XY0[0] + 10.0)) < 1e-6
    result = _run(rig, _plan(tmp_path))
    assert result.status == "failed"
    assert "stage move" in result.error
    assert rig.restored() == []
    assert all(y == XY0[1] for _, y in _xy_commands(rig))
