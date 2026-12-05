"""Tests of the galvo slice-step analysis on synthetic oblique-plane bead volumes.

Volumes are small (96 planes x 64 rows x 384 columns) and rendered from beads in
sample coordinates through the real geometry, so the true step, stage angle,
mirror, tilt and stage scale are known.
"""

from __future__ import annotations

import json
import math
from functools import cache
from typing import TYPE_CHECKING

import numpy as np
import pytest

from pymmcore_gui.galvo_calibration import analysis, synthetic
from pymmcore_gui.galvo_calibration.acceptance import accept_blockers
from pymmcore_gui.galvo_calibration.analysis import (
    TILT_NOTE_REL,
    CalibrationError,
    CalibrationFit,
    Geometry,
    ProjectionAccumulator,
    ShiftEstimate,
    VolumeProjections,
    estimate_shift,
    estimate_step_single_axis,
    find_beads,
    fit_calibration,
    from_json_dict,
    geometry_for_sweep,
    reduce_volume,
    strict_json,
    to_json_dict,
)
from pymmcore_gui.galvo_calibration.synthetic import (
    make_bead_field,
    render_volume,
    simulate_run,
    stage_displacement,
)

if TYPE_CHECKING:
    from collections.abc import Sequence

    from numpy.typing import NDArray

N_PLANES, ROWS, COLS = 96, 64, 384
GEOM = Geometry()
DEG_PER_PLANE = 0.0045
# reference, +/-10 and +/-20 um on X and on Y, and a return to the origin
POSITIONS: tuple[tuple[float, float], ...] = (
    (0, 0),
    (10, 0),
    (-10, 0),
    (0, 10),
    (0, -10),
    (20, 0),
    (-20, 0),
    (0, 20),
    (0, -20),
    (0, 0),
)


@cache
def _experiment(
    true_step: float = 0.455,
    phi: float = 12.0,
    mirror: bool = False,
    tilt: float = 0.0,
    kind: str = "coverslip",
    coverslip_tilt: float = 0.0,
    scale: float = 1.0,
    n_beads: int = 40,
    seed: int = 1,
    row_sign: int = -1,
    tilt_azimuth: float = 30.0,
) -> tuple[NDArray[np.float64], tuple[ShiftEstimate, ...]]:
    """Render, reduce and measure one experiment (cached: the data are read-only)."""
    rng = np.random.default_rng(seed)
    field = make_bead_field(
        n_beads,
        n_planes=N_PLANES,
        rows=ROWS,
        cols=COLS,
        true_step_um=true_step,
        rng=rng,
        kind=kind,
        coverslip_tilt_deg=coverslip_tilt,
        row_sign=row_sign,
    )
    pos, projs = simulate_run(
        field,
        POSITIONS,
        n_planes=N_PLANES,
        rows=ROWS,
        cols=COLS,
        true_step_um=true_step,
        rng=rng,
        phi_deg=phi,
        mirror=mirror,
        tilt_deg=tilt,
        tilt_azimuth_deg=tilt_azimuth,
        stage_scale=scale,
        row_sign=row_sign,
    )
    shifts = tuple(estimate_shift(projs[0], p) for p in projs[1:])
    return pos, shifts


def _fit(
    exp: tuple[NDArray[np.float64], tuple[ShiftEstimate, ...]],
    nominal: float = 0.5,
    **kwargs: object,
) -> CalibrationFit:
    pos, shifts = exp
    return fit_calibration(
        pos,
        shifts,
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=nominal,
        **kwargs,  # type: ignore[arg-type]
    )


def _model_shifts(
    positions: Sequence[Sequence[float]] | NDArray[np.float64],
    step: float,
    *,
    phi: float = 0.0,
    mirror: bool = False,
    tilt: float = 0.0,
    offsets: dict[int, tuple[float, float, float]] | None = None,
    row_sign: int = -1,
) -> list[ShiftEstimate]:
    """Exact bead shifts from the geometry (no rendering), for algebra tests."""
    pos = np.asarray(positions, dtype=float)
    out = []
    for i in range(1, len(pos)):
        d = stage_displacement(
            pos[i] - pos[0], phi_deg=phi, mirror=mirror, tilt_deg=tilt
        )
        dv = d[0] / GEOM.pixel_um
        du = d[2] / (GEOM.pixel_um * GEOM.sin_theta)
        dk = (d[1] - row_sign * du * GEOM.pixel_um * GEOM.cos_theta) / step
        if offsets and i in offsets:
            dk, du, dv = (a + b for a, b in zip((dk, du, dv), offsets[i], strict=True))
        out.append(
            ShiftEstimate(
                dk=dk,
                du=du,
                dv=dv,
                se_dk=0.01,
                se_du=0.01,
                se_dv=0.01,
                n_beads=30,
                n_beads_ku=15,
                dk_ku=dk,
                dk_disagreement=0.0,
                n_ref_beads=40,
                n_moved_beads=40,
                vote_ratio=0.1,
            )
        )
    return out


# --------------------------------------------------------------------------- #
# recovery of the step
# --------------------------------------------------------------------------- #


def test_recovery_step_and_slope_with_rotated_stage() -> None:
    fit = _fit(_experiment())
    assert fit.step_um == pytest.approx(0.455, rel=0.005)
    assert abs(fit.step_um - 0.455) <= 4 * fit.step_se_um
    assert fit.slope_um_per_deg == pytest.approx(fit.step_um / DEG_PER_PLANE)
    assert fit.slope_um_per_deg == pytest.approx(0.455 / DEG_PER_PLANE, rel=0.005)
    assert fit.stage_rotation_deg == pytest.approx(12.0, abs=0.2)
    assert fit.scan_axis_to_stage_x_deg == pytest.approx(78.0, abs=0.2)
    assert fit.axes_orthogonality_deg == pytest.approx(90.0, abs=0.2)
    assert fit.stage_handedness == 1
    assert fit.n_moves == 9
    assert fit.n_volumes == 10
    # the return to the origin is a drift check and it reads zero here
    assert fit.repeat_position_disagreement < 0.1


def test_wrong_nominal_step_is_detected() -> None:
    """True step 9 % below the nominal: flagged. True step == nominal: not flagged."""
    wrong = _fit(_experiment(true_step=0.455), nominal=0.5)
    assert wrong.ratio_to_nominal == pytest.approx(0.91, abs=0.01)
    assert wrong.nominal_consistent is False

    same = _fit(_experiment(true_step=0.5), nominal=0.5)
    assert same.ratio_to_nominal == pytest.approx(1.0, abs=0.01)
    assert same.nominal_consistent is True


@pytest.mark.parametrize("phi", [25.0])
def test_naive_one_axis_estimate_is_biased_by_the_stage_angle(phi: float) -> None:
    pos, shifts = _experiment(phi=phi)
    # first move: +10 um along stage X only
    naive = 10.0 / abs(shifts[0].dk)
    assert abs(naive - 0.455) / 0.455 > 0.05
    assert naive == pytest.approx(0.455 / math.sin(math.radians(phi)), rel=0.01)
    fit = _fit((pos, shifts))
    assert fit.step_um == pytest.approx(0.455, rel=0.005)
    assert fit.stage_rotation_deg == pytest.approx(phi, abs=0.2)


def test_single_axis_fallback_is_labelled_and_unbiased_by_angle() -> None:
    _, shifts = _experiment(phi=25.0)
    est = estimate_step_single_axis(10.0, shifts[0], nominal_step_um=0.5)
    assert "single-axis fallback" in est.method
    assert est.step_um == pytest.approx(0.455, rel=0.01)
    assert est.ratio_to_nominal == pytest.approx(0.91, abs=0.01)


def test_mirrored_stage_axis() -> None:
    fit = _fit(_experiment(mirror=True, phi=12.0))
    assert fit.stage_handedness == -1
    assert fit.step_um == pytest.approx(0.455, rel=0.005)
    assert fit.axes_orthogonality_deg == pytest.approx(90.0, abs=0.2)


def test_tilted_stage_plane_needs_the_tilt_correction() -> None:
    exp = _experiment(tilt=1.5)
    _, shifts = exp
    assert max(abs(s.du) for s in shifts) > 2.0  # the tilt really shows in rows
    fixed = _fit(exp)
    assert fixed.step_um == pytest.approx(0.455, rel=0.005)
    assert fixed.stage_tilt_deg == pytest.approx(1.5, abs=0.15)
    assert fixed.tilt_correction_applied

    raw = _fit(exp, apply_tilt_correction=False)
    assert abs(raw.step_um - 0.455) / 0.455 > 0.005  # without it the step is off
    assert not raw.tilt_correction_applied


# --------------------------------------------------------------------------- #
# the sign of the tilt correction (camera rows against the galvo sweep)
# --------------------------------------------------------------------------- #

TRUTH = 0.455


def _rel(step: float) -> float:
    return step / TRUTH - 1.0


def test_tilt_sign_wrong_assumption_is_flagged_and_both_candidates_reported() -> None:
    # rows run against the sweep, the stage plane is tilted 1 deg along the scan
    exp = _experiment(row_sign=-1, tilt=1.0, tilt_azimuth=90.0, phi=0.0)
    wrong = _fit(exp, geometry=Geometry(row_sign=1, row_sign_confirmed=False))
    assert abs(_rel(wrong.step_um)) == pytest.approx(0.02, abs=0.006)  # about 2 %
    assert wrong.tilt_sign_matters
    assert wrong.tilt_sign_effect_rel == pytest.approx(0.02, abs=0.006)
    # the other candidate is the right answer
    assert abs(_rel(wrong.step_um_opposite_row_sign)) < 0.002
    # the uncorrected step sits in between
    assert abs(_rel(wrong.step_um_no_tilt_correction)) < abs(_rel(wrong.step_um))
    text = " ".join(wrong.warnings)
    assert "has not been confirmed" in text
    assert "reduce the tilt" in text.lower()
    cands = (
        wrong.slope_um_per_deg,
        wrong.step_um_opposite_row_sign / wrong.deg_per_plane,
    )
    for slope in cands:
        assert f"{slope:.2f}" in text
    assert "um/deg" in text


def test_tilt_sign_right_assumption_is_right_but_still_flagged_until_confirmed() -> (
    None
):
    exp = _experiment(row_sign=-1, tilt=1.0, tilt_azimuth=90.0, phi=0.0)
    right = _fit(exp, geometry=Geometry(row_sign=-1, row_sign_confirmed=False))
    assert abs(_rel(right.step_um)) < 0.002
    assert right.tilt_sign_matters  # nobody has said the sign is the right one
    assert abs(_rel(right.step_um_opposite_row_sign)) == pytest.approx(0.02, abs=0.006)
    confirmed = _fit(exp)  # the default geometry is the confirmed sign
    assert abs(_rel(confirmed.step_um)) < 0.002
    assert not confirmed.tilt_sign_matters
    assert not any("confirmed" in w for w in confirmed.warnings)
    assert confirmed.step_um_opposite_row_sign == right.step_um_opposite_row_sign


@pytest.mark.parametrize("row_sign", [1, -1])
def test_tilt_sign_does_not_matter_without_a_tilt(row_sign: int) -> None:
    exp = _experiment(row_sign=-1, tilt=0.0, tilt_azimuth=90.0, phi=0.0)
    fit = _fit(exp, geometry=Geometry(row_sign=row_sign, row_sign_confirmed=False))
    assert not fit.tilt_sign_matters
    assert fit.tilt_sign_effect_rel < 0.005
    assert abs(_rel(fit.step_um)) < 0.002
    assert not any("confirmed" in w for w in fit.warnings)


def test_tilt_sign_flag_threshold_follows_the_uncertainty() -> None:
    # a tilt so small that the two signs differ by less than half a percent
    pos = np.asarray(POSITIONS, dtype=float)
    unconfirmed = Geometry(row_sign_confirmed=False)
    shifts = _model_shifts(pos, TRUTH, tilt=0.2, row_sign=-1)
    fit = fit_calibration(
        pos,
        shifts,
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        geometry=unconfirmed,
    )
    assert fit.tilt_sign_effect_rel < 0.005
    assert not fit.tilt_sign_matters
    big = _model_shifts(pos, TRUTH, tilt=1.0, row_sign=-1)
    assert fit_calibration(
        pos,
        big,
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
        geometry=unconfirmed,
    ).tilt_sign_matters


def test_default_geometry_on_the_default_simulated_rig_recovers_the_truth() -> None:
    """The simulated rig matches the real one (rows against the sweep): the
    defaults of the analysis are right at a 1 deg stage tilt, and Accept is open."""
    exp = _experiment(tilt=1.0, tilt_azimuth=90.0, phi=0.0)  # all defaults otherwise
    fit = _fit(exp)
    assert fit.geometry == Geometry()
    assert abs(_rel(fit.step_um)) < 0.002
    assert not fit.tilt_sign_matters
    assert accept_blockers(fit) == []
    # the wrong sign would be about 2 % off: this is what the default protects from
    wrong = _fit(exp, geometry=Geometry(row_sign=1))
    assert abs(_rel(wrong.step_um)) == pytest.approx(0.02, abs=0.006)


def test_a_large_tilt_correction_adds_one_informational_warning() -> None:
    fit = _fit(_experiment(tilt=1.0, tilt_azimuth=90.0, phi=0.0))
    corr = abs(fit.step_um - fit.step_um_no_tilt_correction) / fit.step_um
    assert corr > TILT_NOTE_REL
    notes = [w for w in fit.warnings if "level the sample" in w]
    assert len(notes) == 1
    assert f"{fit.stage_tilt_deg:.2f} deg" in notes[0]
    assert f"{100 * corr:.2f} %" in notes[0]
    assert "independent of this correction" in notes[0]
    # the other row direction is named even though the sign counts as confirmed
    other = fit.step_um_opposite_row_sign / fit.deg_per_plane
    assert (
        f"If this camera were mounted mirrored the result would be {other:.2f} um/deg"
        in notes[0]
    )
    assert f"{other:.2f}" != f"{fit.slope_um_per_deg:.2f}"
    assert accept_blockers(fit) == []  # it never blocks Accept
    # a level stage: no note
    level = _fit(_experiment(tilt=0.0, tilt_azimuth=90.0, phi=0.0))
    assert not any("level the sample" in w for w in level.warnings)
    # an unconfirmed sign gets the blocking sentence instead of the note
    unconfirmed = _fit(
        _experiment(tilt=1.0, tilt_azimuth=90.0, phi=0.0),
        geometry=Geometry(row_sign_confirmed=False),
    )
    assert not any("level the sample to make" in w for w in unconfirmed.warnings)
    assert unconfirmed.tilt_sign_matters


@pytest.mark.parametrize(
    ("step", "amplitude"),
    [(0.5, 0.4), (None, None), (None, 0.4), (0.5, None), (0.0, 0.0), (math.nan, 1.0)],
)
def test_geometry_for_an_ascending_or_unknown_sweep_is_the_default(
    step: float | None, amplitude: float | None
) -> None:
    geom = geometry_for_sweep(signed_step_um=step, amplitude_deg=amplitude)
    assert geom == Geometry()
    assert (geom.row_sign, geom.row_sign_confirmed) == (-1, True)


@pytest.mark.parametrize(
    ("step", "amplitude"),
    [(-0.5, -0.4), (-0.5, None), (None, -0.4), (0.5, -0.4), (-0.5, 0.4)],
)
def test_geometry_for_a_descending_sweep_is_the_unconfirmed_other_sign(
    step: float | None, amplitude: float | None
) -> None:
    geom = geometry_for_sweep(signed_step_um=step, amplitude_deg=amplitude)
    assert (geom.row_sign, geom.row_sign_confirmed) == (1, False)
    assert (geom.pixel_um, geom.theta_deg) == (Geometry().pixel_um, 60.0)


def test_geometry_for_sweep_keeps_the_pixel_and_angle_of_the_base() -> None:
    base = Geometry(pixel_um=0.2, theta_deg=45.0)
    assert geometry_for_sweep(signed_step_um=0.5, amplitude_deg=0.4, base=base) is base
    got = geometry_for_sweep(signed_step_um=-0.5, amplitude_deg=-0.4, base=base)
    assert got == Geometry(
        pixel_um=0.2, theta_deg=45.0, row_sign=1, row_sign_confirmed=False
    )


def test_geometry_row_sign_is_plus_or_minus_one() -> None:
    assert Geometry().row_sign == -1  # decision D05: the production direction
    assert Geometry().row_sign_confirmed
    assert Geometry(row_sign=1).row_sign == 1
    for bad in (0, 2, -2):
        with pytest.raises(ValueError, match="row_sign"):
            Geometry(row_sign=bad)


def test_single_axis_fallback_uses_the_row_sign() -> None:
    _, shifts = _experiment(row_sign=-1, tilt=1.5, tilt_azimuth=0.0, phi=25.0)
    right = estimate_step_single_axis(
        10.0, shifts[0], nominal_step_um=0.5, geometry=Geometry(row_sign=-1)
    )
    assert right.step_um == pytest.approx(TRUTH, rel=0.01)
    wrong = estimate_step_single_axis(
        10.0, shifts[0], nominal_step_um=0.5, geometry=Geometry(row_sign=1)
    )
    assert abs(_rel(wrong.step_um)) > 0.03


@pytest.mark.parametrize(
    ("kind", "coverslip_tilt"),
    [("coverslip", 0.0), ("coverslip", 0.4), ("depth", 0.0)],
)
def test_bead_field_kinds(kind: str, coverslip_tilt: float) -> None:
    fit = _fit(_experiment(kind=kind, coverslip_tilt=coverslip_tilt, seed=3))
    assert fit.step_um == pytest.approx(0.455, rel=0.005)
    assert abs(fit.step_um - 0.455) <= 4 * fit.step_se_um


def test_pixel_cross_check_and_stage_scale_error() -> None:
    base = _fit(_experiment())
    assert base.pixel_um_measured == pytest.approx(0.136, rel=0.01)

    # the stage really moves 2 % more than it reads back
    scaled = _fit(_experiment(scale=1.02))
    # the stage-ruler step shifts by the scale error ...
    assert scaled.step_um == pytest.approx(0.455 / 1.02, rel=0.005)
    # ... the camera-pixel version does not see it ...
    assert scaled.step_um_pixel_ref == pytest.approx(0.455, rel=0.005)
    # ... and the measured pixel is where the error shows
    assert scaled.pixel_um_measured == pytest.approx(0.136 / 1.02, rel=0.005)
    assert scaled.slope_um_per_deg_pixel_ref == pytest.approx(
        0.455 / DEG_PER_PLANE, rel=0.005
    )


def test_large_stage_scale_error_warns() -> None:
    fit = _fit(_experiment(scale=1.06))
    assert any("camera pixel" in w for w in fit.warnings)
    assert not any("camera pixel" in w for w in _fit(_experiment()).warnings)


@pytest.mark.parametrize("mirror", [False, True])
@pytest.mark.parametrize("phi", [0.0, 12.0, 45.0, -30.0])
def test_exact_model_recovers_everything(phi: float, mirror: bool) -> None:
    pos = np.array(POSITIONS, dtype=float)
    shifts = _model_shifts(pos, 0.455, phi=phi, mirror=mirror, tilt=1.0)
    fit = fit_calibration(pos, shifts, deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5)
    assert fit.step_um == pytest.approx(0.455, rel=1e-6)
    assert fit.pixel_um_measured == pytest.approx(0.136, rel=1e-6)
    assert fit.step_um_pixel_ref == pytest.approx(0.455, rel=1e-6)
    assert fit.axes_orthogonality_deg == pytest.approx(90.0, abs=1e-4)
    assert fit.residual_rms_px < 1e-8
    assert fit.stage_tilt_deg == pytest.approx(1.0, abs=0.02)


# --------------------------------------------------------------------------- #
# refusals and validation
# --------------------------------------------------------------------------- #


def test_collinear_moves_are_refused() -> None:
    line = [(0, 0), (10, 0), (-10, 0), (20, 0), (0, 0)]
    with pytest.raises(CalibrationError, match="collinear"):
        fit_calibration(
            line,
            _model_shifts(line, 0.455, phi=12.0),
            deg_per_plane=DEG_PER_PLANE,
            nominal_step_um=0.5,
        )
    diag = [(0, 0), (10, 10), (-10, -10), (20, 20)]
    with pytest.raises(CalibrationError, match="collinear"):
        fit_calibration(
            diag,
            _model_shifts(diag, 0.455),
            deg_per_plane=DEG_PER_PLANE,
            nominal_step_um=0.5,
        )


def test_too_few_volumes_or_mismatched_shifts_are_refused() -> None:
    two = [(0, 0), (10, 0)]
    with pytest.raises(CalibrationError, match="at least 3"):
        fit_calibration(
            two,
            _model_shifts(two, 0.455),
            deg_per_plane=DEG_PER_PLANE,
            nominal_step_um=0.5,
        )
    three = [(0, 0), (10, 0), (0, 10)]
    with pytest.raises(CalibrationError, match="shifts"):
        fit_calibration(
            three,
            _model_shifts(three, 0.455)[:1],
            deg_per_plane=DEG_PER_PLANE,
            nominal_step_um=0.5,
        )


def test_too_few_beads_are_refused() -> None:
    rng = np.random.default_rng(5)
    sparse = make_bead_field(
        3, n_planes=N_PLANES, rows=ROWS, cols=COLS, true_step_um=0.455, rng=rng
    )
    _, projs = simulate_run(
        sparse,
        [(0, 0), (3, 0)],
        n_planes=N_PLANES,
        rows=ROWS,
        cols=COLS,
        true_step_um=0.455,
        rng=rng,
    )
    with pytest.raises(CalibrationError, match="few beads|matched"):
        estimate_shift(projs[0], projs[1])
    empty = VolumeProjections(
        kv=np.full((N_PLANES, COLS), 100, np.float32),
        ku=np.full((N_PLANES, ROWS), 100, np.float32),
    )
    with pytest.raises(CalibrationError, match="few beads"):
        estimate_shift(empty, empty)


def test_drift_between_repeated_positions_warns() -> None:
    pos = list(POSITIONS)
    shifts = _model_shifts(pos, 0.455, offsets={9: (0.0, 0.0, 1.5)})
    fit = fit_calibration(pos, shifts, deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5)
    assert fit.repeat_position_disagreement == pytest.approx(1.5)
    assert any("return to the same stage position" in w for w in fit.warnings)


def test_scatter_beyond_bead_error_widens_the_uncertainty_and_warns() -> None:
    pos = np.array(POSITIONS, dtype=float)
    rng = np.random.default_rng(2)
    off = {i: tuple(rng.normal(0.0, 0.8, 3)) for i in range(1, len(pos))}
    clean = fit_calibration(
        pos,
        _model_shifts(pos, 0.455, phi=12.0),
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
    )
    noisy = fit_calibration(
        pos,
        _model_shifts(pos, 0.455, phi=12.0, offsets=off),  # type: ignore[arg-type]
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
    )
    assert noisy.step_se_um > 10 * clean.step_se_um
    assert any("scatter" in w for w in noisy.warnings)
    assert not clean.warnings


# --------------------------------------------------------------------------- #
# projections
# --------------------------------------------------------------------------- #


def test_accumulator_equals_reduce_volume_in_any_order() -> None:
    rng = np.random.default_rng(0)
    vol = rng.integers(0, 4000, size=(12, 20, 30), dtype=np.uint16)
    ref = reduce_volume(vol)
    acc = ProjectionAccumulator(12, 20, 30)
    for k in rng.permutation(12):
        acc.add_plane(int(k), vol[k])
    got = acc.result()
    assert got.kv.dtype == np.float32
    assert got.kv.shape == (12, 30)
    assert got.ku.shape == (12, 20)
    np.testing.assert_array_equal(got.kv, ref.kv)
    np.testing.assert_array_equal(got.ku, ref.ku)
    np.testing.assert_array_equal(ref.kv, vol.max(axis=1).astype(np.float32))
    np.testing.assert_array_equal(ref.ku, vol.max(axis=2).astype(np.float32))


def test_accumulator_errors() -> None:
    acc = ProjectionAccumulator(3, 4, 5)
    acc.add_plane(0, np.zeros((4, 5), np.uint16))
    acc.add_plane(2, np.zeros((4, 5), np.uint16))
    with pytest.raises(CalibrationError, match="missing: 1"):
        acc.result()
    with pytest.raises(CalibrationError, match="already"):
        acc.add_plane(0, np.zeros((4, 5), np.uint16))
    with pytest.raises(CalibrationError, match="outside"):
        acc.add_plane(3, np.zeros((4, 5), np.uint16))
    with pytest.raises(CalibrationError, match="shape"):
        acc.add_plane(1, np.zeros((5, 4), np.uint16))
    assert acc.n_added == 2


def test_projections_save_and_load(tmp_path) -> None:  # type: ignore[no-untyped-def]
    vol = np.arange(2 * 3 * 4, dtype=np.uint16).reshape(2, 3, 4)
    proj = reduce_volume(vol)
    proj.save(tmp_path / "p.npz")
    back = VolumeProjections.load(tmp_path / "p.npz")
    np.testing.assert_array_equal(back.kv, proj.kv)
    np.testing.assert_array_equal(back.ku, proj.ku)


# --------------------------------------------------------------------------- #
# bead finding and shift estimation
# --------------------------------------------------------------------------- #


def _blob_image(
    centres: Sequence[tuple[float, float]], amp: float, seed: int = 0
) -> NDArray[np.float32]:
    rng = np.random.default_rng(seed)
    img = 100.0 + 1.5 * rng.standard_normal((60, 200))
    yy, xx = np.mgrid[0:60, 0:200]
    for cy, cx in centres:
        img += amp * np.exp(-0.5 * ((yy - cy) ** 2 + (xx - cx) ** 2) / 1.8**2)
    return img.astype(np.float32)


def test_find_beads_subpixel_centres() -> None:
    truth = [(20.3, 50.7), (35.9, 120.2), (12.5, 170.45)]
    beads = find_beads(_blob_image(truth, 200.0))
    assert len(beads) == 3
    got = sorted((float(r[0]), float(r[1])) for r in beads.pos)
    for (gy, gx), (ty, tx) in zip(got, sorted(truth), strict=True):
        assert gy == pytest.approx(ty, abs=0.05)
        assert gx == pytest.approx(tx, abs=0.05)
    assert beads.background == pytest.approx(100.0, abs=0.5)
    assert np.all(beads.snr > 20)


def test_find_beads_rejects_saturated_and_edge_peaks() -> None:
    img = _blob_image([(30.0, 100.0), (30.0, 60.0), (1.0, 150.0)], 200.0)
    img[30, 60] = 4095  # saturated pixel in the second bead
    beads = find_beads(img)
    assert len(beads) == 1  # one good bead; the saturated and the edge one dropped
    assert beads.pos[0] == pytest.approx([30.0, 100.0], abs=0.1)
    # negative control: with the guards off both come back
    loose = find_beads(img, saturation_level=None, edge_margin=0)
    assert len(loose) == 3


def test_find_beads_flat_image_gives_nothing() -> None:
    assert len(find_beads(np.full((40, 40), 100, np.uint16))) == 0


def test_large_shift_of_thirty_plus_planes_is_found() -> None:
    rng = np.random.default_rng(11)
    step = 0.455
    field = make_bead_field(
        60, n_planes=N_PLANES, rows=ROWS, cols=COLS, true_step_um=step, rng=rng
    )
    # phi = 0: stage Y is the scan axis, 17 um = about 37 planes, no column shift
    _, projs = simulate_run(
        field,
        [(0, 0), (0, 17.0)],
        n_planes=N_PLANES,
        rows=ROWS,
        cols=COLS,
        true_step_um=step,
        rng=rng,
    )
    est = estimate_shift(projs[0], projs[1])
    assert est.dk == pytest.approx(17.0 / step, abs=0.05)
    assert est.dk > 30
    assert est.dv == pytest.approx(0.0, abs=0.05)
    assert est.du == pytest.approx(0.0, abs=0.1)
    assert abs(est.dk_disagreement) < 0.2
    # and a large column shift (stage X, 20 um = 147 px) together with planes
    _, projs2 = simulate_run(
        field,
        [(0, 0), (20.0, 9.0)],
        n_planes=N_PLANES,
        rows=ROWS,
        cols=COLS,
        true_step_um=step,
        rng=rng,
    )
    est2 = estimate_shift(projs2[0], projs2[1])
    assert est2.dv == pytest.approx(20.0 / 0.136, abs=0.05)
    assert est2.dk == pytest.approx(9.0 / step, abs=0.05)


def test_rendered_bead_lands_where_the_geometry_says() -> None:
    rng = np.random.default_rng(0)
    # bead at plane 40, row 20, column 30
    z = 20 * 0.136 * GEOM.sin_theta
    # the simulated rig has row_sign -1: y = -u p cos(theta) + k step
    y = 40 * 0.455 - 20 * 0.136 * GEOM.cos_theta
    field = synthetic.BeadField(
        xyz_um=np.array([[30 * 0.136, y, z]]), amplitude=np.array([500.0])
    )
    vol = render_volume(
        field, n_planes=N_PLANES, rows=ROWS, cols=COLS, true_step_um=0.455, rng=rng
    )
    k, u, v = np.unravel_index(int(np.argmax(vol)), vol.shape)
    assert (int(k), int(u), int(v)) == (40, 20, 30)
    assert vol.dtype == np.uint16


def test_stage_displacement_is_an_orthonormal_map_with_tilt() -> None:
    d = stage_displacement((10.0, 0.0), phi_deg=30.0)
    assert d[0] == pytest.approx(10 * math.cos(math.radians(30)))
    assert d[1] == pytest.approx(10 * math.sin(math.radians(30)))
    assert d[2] == 0
    m = stage_displacement((0.0, 10.0), phi_deg=0.0, mirror=True)
    assert m[1] == pytest.approx(-10.0)
    t = stage_displacement((10.0, 0.0), tilt_deg=2.0, tilt_azimuth_deg=0.0)
    assert t[2] == pytest.approx(10 * math.tan(math.radians(2.0)))


# --------------------------------------------------------------------------- #
# uncertainty honesty and the JSON round trip
# --------------------------------------------------------------------------- #


def test_reported_uncertainty_is_honest_over_seeds() -> None:
    truth = 0.455
    z = []
    for seed in range(20):
        fit = _fit(_experiment(seed=100 + seed, phi=5.0))
        z.append((fit.step_um - truth) / fit.step_se_um)
    sd = float(np.std(z))
    # about 1 when the error estimate is right; wide bounds for 20 seeds
    assert 0.4 < sd < 2.5, f"z-score SD {sd:.2f}"
    assert abs(float(np.mean(z))) < 1.0


def test_json_round_trip() -> None:
    pos, shifts = _experiment()
    fit = _fit((pos, shifts))
    text = json.dumps(to_json_dict(fit))
    back = from_json_dict(CalibrationFit, json.loads(text))
    assert back == fit
    assert isinstance(back.warnings, tuple)
    assert isinstance(back.geometry, Geometry)

    s_text = json.dumps([to_json_dict(s) for s in shifts])
    s_back = [from_json_dict(ShiftEstimate, d) for d in json.loads(s_text)]
    assert s_back == list(shifts)
    # a run folder can be re-analysed offline from the stored shifts
    again = fit_calibration(
        pos, s_back, deg_per_plane=DEG_PER_PLANE, nominal_step_um=0.5
    )
    assert again == fit


def test_json_is_strict_and_reads_back_nan() -> None:
    pos, shifts = _experiment()
    fit = _fit((pos, shifts), geometry=Geometry(row_sign=-1))
    # three volumes only: reduced chi2 and the drift check have no value
    few = fit_calibration(
        pos[[0, 1, 3]],
        (shifts[0], shifts[2]),
        deg_per_plane=DEG_PER_PLANE,
        nominal_step_um=0.5,
    )
    assert any(math.isnan(v) for v in few.reduced_chi2)
    for f in (fit, few):
        text = json.dumps(to_json_dict(f), allow_nan=False)
        assert "NaN" not in text and "Infinity" not in text
        back = from_json_dict(CalibrationFit, json.loads(text))
        assert back.geometry.row_sign == f.geometry.row_sign
        assert back.step_um == f.step_um
        assert all(
            (a == b) or (math.isnan(a) and math.isnan(b))
            for a, b in zip(back.reduced_chi2, f.reduced_chi2, strict=True)
        )
    assert math.isnan(
        from_json_dict(
            CalibrationFit, json.loads(json.dumps(to_json_dict(few)))
        ).reduced_chi2[0]
    )
    assert strict_json({"a": float("inf"), "b": [float("nan"), 1.0], "c": (2,)}) == {
        "a": None,
        "b": [None, 1.0],
        "c": [2],
    }


def test_a_fit_written_before_the_tilt_sign_fields_still_loads() -> None:
    pos, shifts = _experiment()
    fit = _fit((pos, shifts))
    old = to_json_dict(fit)
    for key in (
        "step_um_no_tilt_correction",
        "step_um_opposite_row_sign",
        "tilt_sign_effect_rel",
        "tilt_sign_matters",
    ):
        del old[key]
    del old["geometry"]["row_sign"]
    del old["geometry"]["row_sign_confirmed"]
    back = from_json_dict(CalibrationFit, old)
    assert math.isnan(back.step_um_no_tilt_correction)
    assert math.isnan(back.step_um_opposite_row_sign)
    assert math.isnan(back.tilt_sign_effect_rel)
    assert back.tilt_sign_matters is False
    assert back.geometry == Geometry()
    assert back.step_um == fit.step_um
    # a record missing a required field is still an error
    del old["step_um"]
    with pytest.raises(KeyError):
        from_json_dict(CalibrationFit, old)


def test_module_has_no_qt_or_scipy_dependency() -> None:
    src = (analysis.__file__ or "") + (synthetic.__file__ or "")
    assert src
    for path in (analysis.__file__, synthetic.__file__):
        assert path is not None
        with open(path, encoding="utf-8") as fh:
            text = fh.read()
        for banned in ("scipy", "pymmcore_gui._qt", "PyQt", "PySide", "pymmcore_plus"):
            assert f"import {banned}" not in text
            assert f"from {banned}" not in text
