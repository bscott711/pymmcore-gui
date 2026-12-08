"""The pixel-ruler arithmetic: phase correlation, measurement, summary."""

from __future__ import annotations

import math

import numpy as np
import pytest

from pymmcore_gui.pixel_ruler.analysis import (
    LOW_CONFIDENCE,
    Measurement,
    ShiftResult,
    measure,
    percent_difference,
    phase_correlate,
    shift_from_clicks,
    summary,
)

SHAPE = (768, 2048)  # (rows, columns)


def _scene(seed: int = 1, n: int = 5000) -> np.ndarray:
    """Bead positions (x, y, amplitude) over an area wider than any frame."""
    rng = np.random.default_rng(seed)
    x = rng.uniform(-1200, SHAPE[1] + 1200, n)
    y = rng.uniform(-300, SHAPE[0] + 300, n)
    amp = rng.uniform(300, 3000, n)
    return np.stack([x, y, amp], axis=1)


def _render(
    beads: np.ndarray, dx: float = 0.0, dy: float = 0.0, sigma: float = 2.0
) -> np.ndarray:
    """Frame holding every bead moved by (dx, dy); exact sub-pixel, no wrap."""
    h, w = SHAPE
    img = np.full(SHAPE, 100.0)
    r = 8
    gx = np.arange(-r, r + 1)
    for x, y, a in beads:
        x += dx
        y += dy
        ix, iy = round(x), round(y)
        if ix < -r or ix >= w + r or iy < -r or iy >= h + r:
            continue
        px = np.exp(-((ix + gx - x) ** 2) / (2 * sigma**2))
        py = np.exp(-((iy + gx - y) ** 2) / (2 * sigma**2))
        x0, x1 = max(ix - r, 0), min(ix + r + 1, w)
        y0, y1 = max(iy - r, 0), min(iy + r + 1, h)
        if x0 >= x1 or y0 >= y1:
            continue
        img[y0:y1, x0:x1] += (
            a
            * np.outer(py, px)[
                y0 - (iy - r) : y1 - (iy - r), x0 - (ix - r) : x1 - (ix - r)
            ]
        )
    return img


@pytest.fixture(scope="module")
def beads() -> np.ndarray:
    return _scene()


@pytest.fixture(scope="module")
def frame_a(beads: np.ndarray) -> np.ndarray:
    return _render(beads)


def _within(value: float | None, expected: float, rel: float) -> bool:
    return value is not None and abs(value - expected) <= rel * expected


def test_integer_shift_735_px_is_136_nm(beads: np.ndarray, frame_a: np.ndarray) -> None:
    b = _render(beads, 735.0, 0.0)
    res = phase_correlate(frame_a, b)
    assert res.dx_px == pytest.approx(735.0, abs=0.2)
    assert res.dy_px == pytest.approx(0.0, abs=0.2)
    m = measure((1000.0, 500.0), (1100.0, 500.0), res)
    assert m.stage_axis == "X"
    assert m.image_axis == "columns (x)"
    assert _within(m.nm_per_px_axis, 136.0, 0.002)
    assert _within(m.nm_per_px_total, 136.0, 0.002)
    assert m.warnings == []


def test_subpixel_large_shift_819_6_px_is_122_nm(
    beads: np.ndarray, frame_a: np.ndarray
) -> None:
    b = _render(beads, 819.6, 0.0)
    res = phase_correlate(frame_a, b)
    assert res.dx_px == pytest.approx(819.6, abs=0.2)
    m = measure((0.0, 0.0), (100.0, 0.0), res)
    assert _within(m.nm_per_px_axis, 100000 / 819.6, 0.002)
    assert _within(m.nm_per_px_axis, 122.0, 0.003)


def test_small_subpixel_shift_both_axes(beads: np.ndarray, frame_a: np.ndarray) -> None:
    b = _render(beads, 3.37, -1.62)
    res = phase_correlate(frame_a, b)
    assert res.dx_px == pytest.approx(3.37, abs=0.1)
    assert res.dy_px == pytest.approx(-1.62, abs=0.1)


def test_negative_shift_and_no_window(beads: np.ndarray, frame_a: np.ndarray) -> None:
    b = _render(beads, -400.25, 0.0)
    for window in (True, False):
        res = phase_correlate(frame_a, b, window=window)
        assert res.dx_px == pytest.approx(-400.25, abs=0.2)


def test_noisy_frames(beads: np.ndarray, frame_a: np.ndarray) -> None:
    rng = np.random.default_rng(5)
    b = _render(beads, 735.4, 0.7)
    na = frame_a + rng.normal(0, 150, frame_a.shape)
    nb = b + rng.normal(0, 150, b.shape)
    res = phase_correlate(na, nb)
    assert res.dx_px == pytest.approx(735.4, abs=0.5)
    assert res.dy_px == pytest.approx(0.7, abs=0.5)
    m = measure((0.0, 0.0), (100.0, 0.0), res)
    assert _within(m.nm_per_px_axis, 100000 / 735.4, 0.005)
    assert res.confidence > LOW_CONFIDENCE


def test_y_axis_case_reports_rows(beads: np.ndarray, frame_a: np.ndarray) -> None:
    b = _render(beads, 0.0, 400.0)
    res = phase_correlate(frame_a, b)
    assert res.dy_px == pytest.approx(400.0, abs=0.2)
    m = measure((10.0, 20.0), (10.0, 70.0), res)
    assert m.stage_axis == "Y"
    assert m.image_axis == "rows (y)"
    assert _within(m.nm_per_px_axis, 50000 / 400.0, 0.002)
    assert any("rows" in w for w in m.warnings)


def test_stage_y_moving_columns_pairs_the_image_axis() -> None:
    m = measure((0.0, 0.0), (0.0, 100.0), (735.0, 0.0))
    assert m.stage_axis == "Y"
    assert m.image_axis == "columns (x)"
    assert m.nm_per_px_axis == pytest.approx(100000 / 735.0)


def test_diagonal_shift_and_stage_move() -> None:
    m = measure((0.0, 0.0), (60.0, 80.0), (300.0, 400.0))
    assert m.stage_axis == "XY"
    assert m.image_axis == "diagonal"
    assert m.nm_per_px_total == pytest.approx(100000 / 500.0)
    assert m.nm_per_px_axis is None
    assert m.angle_deg is not None
    assert abs(m.angle_deg) == pytest.approx(math.degrees(math.atan2(300, 400)))
    assert any("both stage axes" in w for w in m.warnings)
    assert any("off the nearest image axis" in w for w in m.warnings)


def test_small_angle_is_reported_but_not_diagonal() -> None:
    m = measure((0.0, 0.0), (100.0, 0.0), (1545.1, 19.0))
    assert m.image_axis == "columns (x)"
    assert m.angle_deg == pytest.approx(math.degrees(math.atan2(19, 1545.1)))
    swapped = measure((0.0, 0.0), (0.0, 100.0), (19.0, 1545.1))
    assert swapped.image_axis == "rows (y)"
    assert swapped.nm_per_px_axis == pytest.approx(100000 / 1545.1)


def test_degenerate_input_never_raises() -> None:
    zero_shift = measure((0.0, 0.0), (100.0, 0.0), (0.0, 0.0))
    assert zero_shift.nm_per_px_total is None
    assert zero_shift.nm_per_px_axis is None
    assert zero_shift.image_axis is None
    assert any("image shift" in w for w in zero_shift.warnings)

    zero_move = measure((5.0, 5.0), (5.0, 5.0), (700.0, 0.0))
    assert zero_move.nm_per_px_total is None
    assert zero_move.nm_per_px_axis is None
    assert zero_move.stage_axis is None
    assert any("stage move" in w for w in zero_move.warnings)

    small = measure((0.0, 0.0), (0.5, 0.0), (3.0, 0.0))
    assert any("stage move" in w for w in small.warnings)
    nan = measure((0.0, 0.0), (float("nan"), 0.0), (3.0, 0.0))
    assert nan.nm_per_px_total is None
    assert nan.warnings
    assert isinstance(nan, Measurement)


def test_low_confidence_warns() -> None:
    m = measure((0.0, 0.0), (100.0, 0.0), ShiftResult(700.0, 0.0, 1.2))
    assert any("confidence" in w for w in m.warnings)
    ok = measure((0.0, 0.0), (100.0, 0.0), ShiftResult(700.0, 0.0, 30.0))
    assert not any("confidence" in w for w in ok.warnings)


def test_blank_and_mismatched_frames() -> None:
    blank = np.full((64, 64), 7.0)
    assert phase_correlate(blank, blank) == ShiftResult(0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="shapes differ"):
        phase_correlate(np.zeros((8, 8)), np.zeros((8, 9)))
    with pytest.raises(ValueError, match="2-D"):
        phase_correlate(np.zeros(8), np.zeros(8))


def test_manual_mode_clicks() -> None:
    assert shift_from_clicks((494.5, 1871.5), (475.5, 326.5)) == (-19.0, -1545.0)
    dx, dy = shift_from_clicks((100.0, 200.0), (835.0, 200.0))
    m = measure((0.0, 0.0), (100.0, 0.0), (dx, dy))
    assert m.nm_per_px_axis == pytest.approx(100000 / 735.0)
    assert m.stage_axis == "X"
    assert m.image_axis == "columns (x)"


def test_percent_difference() -> None:
    assert percent_difference(136.0, 0.136) == pytest.approx(0.0)
    assert percent_difference(122.0, 0.136) == pytest.approx(-10.294117647)
    assert percent_difference(150.0, 0.1) == pytest.approx(50.0)
    assert math.isnan(percent_difference(100.0, 0.0))


def test_summary() -> None:
    n, mean, std, lo, hi = summary([130.0, 134.0, 138.0])
    assert (n, mean, lo, hi) == (3, 134.0, 130.0, 138.0)
    assert std == pytest.approx(4.0)
    n1, mean1, std1, *_ = summary([5.0])
    assert (n1, mean1) == (1, 5.0)
    assert math.isnan(std1)
    assert summary([])[0] == 0
