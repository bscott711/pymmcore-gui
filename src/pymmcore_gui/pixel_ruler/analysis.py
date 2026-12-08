"""The pixel-size arithmetic of the stage ruler: image shift, stage move, nm per pixel.

Pure numpy and stdlib: no scipy, no Qt, no hardware. The GUI side is in
:mod:`.panel`.

Conventions
-----------
Images are ``(row, column)`` arrays. A shift is ``(dx, dy)`` with ``x`` the column
and ``y`` the row: a feature at ``(x, y)`` in frame A is at ``(x + dx, y + dy)`` in
frame B. The stage move is ``B - A`` of the recorded ``(X, Y)`` positions in um. The
pixel size is the stage displacement over the image shift of the axis that carries
the shift, ``nm/px = |displacement um| * 1000 / |shift px|``; no angle or oblique
factor is applied (a column shift of an OPM raw frame needs none, see
``docs/pixel-ruler.md``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from collections.abc import Sequence

__all__ = [
    "LOW_CONFIDENCE",
    "MIN_SHIFT_PX",
    "MIN_STAGE_MOVE_UM",
    "Measurement",
    "ShiftResult",
    "measure",
    "percent_difference",
    "phase_correlate",
    "shift_from_clicks",
    "summary",
]

MIN_STAGE_MOVE_UM = 1.0
"""A stage move below this is flagged: the position readout resolution matters."""
MIN_SHIFT_PX = 2.0
"""An image shift below this is flagged: the sub-pixel error dominates the ratio."""
LOW_CONFIDENCE = 3.0
"""A phase correlation peak under this many times the next peak is flagged."""
AXIS_TOLERANCE_DEG = 5.0
"""A shift farther than this from an image axis is called diagonal."""
OTHER_AXIS_FRACTION = 0.05
"""The other stage axis may move this fraction of the move: still one axis."""
_MIN_OVERLAP_PX = 32
_EXCLUDE_PX = 6
_CANDIDATES = 4
_WHITEN_EPS = 1e-2
"""Spectrum bins weaker than this fraction of the strongest are not whitened (noise)."""


@dataclass(frozen=True)
class ShiftResult:
    """Sub-pixel shift of frame B relative to frame A, with the peak confidence.

    ``confidence`` is the height of the correlation peak divided by the highest
    value of the correlation surface at least six pixels away from it: about 1
    means no distinct peak (blank, repetitive or unrelated frames), tens mean a
    clear one. :data:`LOW_CONFIDENCE` is the flag threshold.
    """

    dx_px: float
    dy_px: float
    confidence: float


def _prepare(img: np.ndarray, window: bool) -> np.ndarray:
    a = np.asarray(img, dtype=np.float64)
    a = a - a.mean()
    if window:
        a = a * np.outer(np.hanning(a.shape[0]), np.hanning(a.shape[1]))
    return np.asarray(a)


def _cross_power(a: np.ndarray, b: np.ndarray, window: bool) -> np.ndarray | None:
    """Normalised cross-power spectrum of B against A, or ``None`` for a blank image."""
    fa = np.fft.fft2(_prepare(a, window))
    fb = np.fft.fft2(_prepare(b, window))
    r = fb * np.conj(fa)
    mag = np.abs(r)
    top = float(mag.max())
    if not math.isfinite(top) or top <= 0.0:
        return None
    return np.asarray(r / (mag + _WHITEN_EPS * top))


def _peaks(r: np.ndarray, count: int) -> list[tuple[int, int]]:
    """Return the *count* highest, mutually distinct integer shifts ``(dy, dx)`` of *r*.

    The correlation is circular, so a lag also stands for the shift one frame length
    away (400 px and -368 px are one lag on 768 rows): every peak is returned with its
    aliases, for the caller to tell apart by the image content.
    """
    c = np.fft.ifft2(r).real
    ny, nx = c.shape
    flat = c.ravel()
    top = np.argpartition(flat, -min(count * 40, flat.size))[
        -min(count * 40, flat.size) :
    ]
    out: list[tuple[int, int]] = []
    for idx in top[np.argsort(flat[top])[::-1]]:
        iy, ix = divmod(int(idx), nx)
        dy = iy - ny if iy > ny // 2 else iy
        dx = ix - nx if ix > nx // 2 else ix
        if all(max(abs(dy - py), abs(dx - px)) > _EXCLUDE_PX for py, px in out):
            out.append((dy, dx))
            if len(out) == count:
                break
    both: list[tuple[int, int]] = []
    for dy, dx in out:
        for ay in (dy, dy + ny if dy < 0 else dy - ny):
            for ax in (dx, dx + nx if dx < 0 else dx - nx):
                both.append((ay, ax))
    return both


def _integer_confidence(r: np.ndarray) -> tuple[int, int, float]:
    """Return ``(dy, dx, confidence)`` of the highest peak of the surface of *r*."""
    c = np.fft.ifft2(r).real
    ny, nx = c.shape
    iy, ix = np.unravel_index(int(np.argmax(c)), c.shape)
    peak = float(c[iy, ix])
    yy = np.minimum(np.abs(np.arange(ny) - iy), ny - np.abs(np.arange(ny) - iy))
    xx = np.minimum(np.abs(np.arange(nx) - ix), nx - np.abs(np.arange(nx) - ix))
    far = (yy[:, None] > _EXCLUDE_PX) | (xx[None, :] > _EXCLUDE_PX)
    second = float(c[far].max()) if far.any() else 0.0
    conf = peak / second if second > 1e-12 else (math.inf if peak > 0 else 0.0)
    dy = int(iy) - ny if iy > ny // 2 else int(iy)
    dx = int(ix) - nx if ix > nx // 2 else int(ix)
    return dy, dx, min(conf, 1e6)


def _overlap(
    a: np.ndarray, b: np.ndarray, dy: int, dx: int
) -> tuple[np.ndarray, np.ndarray] | None:
    """Return the parts of *a* and *b* showing the same sample at ``(dy, dx)``."""
    h, w = a.shape
    y0, y1 = max(0, -dy), min(h, h - dy)
    x0, x1 = max(0, -dx), min(w, w - dx)
    if y1 - y0 < _MIN_OVERLAP_PX or x1 - x0 < _MIN_OVERLAP_PX:
        return None
    return a[y0:y1, x0:x1], b[y0 + dy : y1 + dy, x0 + dx : x1 + dx]


def _pearson(u: np.ndarray, v: np.ndarray) -> float:
    u = u - u.mean()
    v = v - v.mean()
    den = math.sqrt(float((u * u).sum()) * float((v * v).sum()))
    return float((u * v).sum()) / den if den > 0.0 else -1.0


def _upsampled_peak(
    r: np.ndarray, dy0: int, dx0: int, upsample: int
) -> tuple[float, float]:
    """Refine the peak of spectrum *r* near ``(dy0, dx0)`` with a matrix-product DFT.

    Evaluates the correlation surface on a grid of ``1/upsample`` px spacing over
    +-1.5 px around the integer peak, takes its maximum, and moves it to the vertex
    of a parabola through the maximum and its two neighbours on each axis.
    """
    ny, nx = r.shape
    n = round(3 * upsample) + 1
    off = (np.arange(n) - (n - 1) / 2) / upsample
    ys = dy0 + off
    xs = dx0 + off
    ky = np.exp(2j * np.pi * ys[:, None] * np.fft.fftfreq(ny)[None, :])
    kx = np.exp(2j * np.pi * xs[:, None] * np.fft.fftfreq(nx)[None, :])
    c = (ky @ r @ kx.T).real
    iy, ix = np.unravel_index(int(np.argmax(c)), c.shape)

    def vertex(m1: float, m0: float, p1: float) -> float:
        den = m1 - 2.0 * m0 + p1
        return 0.0 if den == 0.0 else 0.5 * (m1 - p1) / den

    sy = vertex(c[iy - 1, ix], c[iy, ix], c[iy + 1, ix]) if 0 < iy < n - 1 else 0.0
    sx = vertex(c[iy, ix - 1], c[iy, ix], c[iy, ix + 1]) if 0 < ix < n - 1 else 0.0
    return float(ys[iy] + sy / upsample), float(xs[ix] + sx / upsample)


def phase_correlate(
    a: np.ndarray, b: np.ndarray, *, upsample: int = 20, window: bool = True
) -> ShiftResult:
    """Return the sub-pixel shift of *b* relative to *a* by phase correlation.

    A feature at ``(x, y)`` (column, row) in *a* is at ``(x + dx, y + dy)`` in *b*.
    Both frames must be 2-D with the same shape (``ValueError`` otherwise).

    Three steps. (1) The whole frames are correlated (once Hann-windowed when
    *window*, once without, since a taper weakens a large move) and the four highest
    integer shifts of each are kept, with their wrap-around aliases (the correlation
    is circular: 400 px and -368 px are one lag on 768 rows). (2) Each candidate
    is scored by the Pearson correlation of the two frames' overlap at that shift,
    so a wrapped-around alias or an edge streak, which have no matching content,
    loses to the real shift; this keeps several hundred pixels of a 2048 px frame
    (100 um at 122-136 nm is 735-820 px) accurate. (3) Both frames are cropped to
    that overlap, correlated again (windowed when *window*) and refined to
    ``1/upsample`` px with a matrix-product DFT and a parabolic vertex;
    ``confidence`` comes from this last correlation. If
    the overlap is under 32 px on an axis the whole-frame correlation is refined
    instead. Accuracy needs structure in the overlap (beads, cells); a feature
    present in only one frame, or a repetitive pattern, shows as a low
    ``confidence``. A blank frame returns ``(0, 0)`` with confidence 0.
    """
    a = np.asarray(a)
    b = np.asarray(b)
    if a.ndim != 2 or b.ndim != 2:
        raise ValueError("phase_correlate needs two 2-D frames")
    if a.shape != b.shape:
        raise ValueError(f"frame shapes differ: {a.shape} and {b.shape}")
    upsample = max(int(upsample), 1)

    af = np.asarray(a, dtype=np.float64)
    bf = np.asarray(b, dtype=np.float64)
    maybe = [_cross_power(a, b, w) for w in ((True, False) if window else (False,))]
    spectra = [r for r in maybe if r is not None]
    if not spectra:
        return ShiftResult(0.0, 0.0, 0.0)

    # candidates from every spectrum, checked against the images themselves: a wrong
    # alias (the frame wraps around) or an edge streak has no matching content
    best: tuple[float, int, int] | None = None
    for r in spectra:
        for dy, dx in _peaks(r, _CANDIDATES):
            ov = _overlap(af, bf, dy, dx)
            score = _pearson(*ov) if ov is not None else -1.0
            if best is None or score > best[0]:
                best = (score, dy, dx)
    assert best is not None
    _, dy0, dx0 = best

    ov = _overlap(af, bf, dy0, dx0)
    if ov is not None:
        r2 = _cross_power(ov[0], ov[1], window)
        if r2 is None:
            return ShiftResult(float(dx0), float(dy0), 0.0)
        ry, rx, conf = _integer_confidence(r2)
        fy, fx = _upsampled_peak(r2, ry, rx, upsample)
        return ShiftResult(dx0 + fx, dy0 + fy, conf)
    r = spectra[0]
    _, _, conf = _integer_confidence(r)
    fy, fx = _upsampled_peak(r, dy0, dx0, upsample)
    return ShiftResult(fx, fy, conf)


def shift_from_clicks(
    a_xy: tuple[float, float], b_xy: tuple[float, float]
) -> tuple[float, float]:
    """Return ``(dx, dy)`` of a feature clicked at *a_xy* in A and *b_xy* in B."""
    return float(b_xy[0]) - float(a_xy[0]), float(b_xy[1]) - float(a_xy[1])


@dataclass(frozen=True)
class Measurement:
    """One stage-ruler measurement: the stage move, the image shift and the ratio.

    ``stage_axis`` is the axis the stage moved (``"X"``, ``"Y"``, or ``"XY"`` when
    the other axis moved 5 % or more of the move; ``None`` for no move).
    ``image_axis`` is ``"columns (x)"`` or ``"rows (y)"`` when the shift lies within
    5 degrees of it, else ``"diagonal"`` (``None`` for no shift). ``angle_deg`` is the
    signed angle of the shift vector away from the image axis it is closer to
    (positive turns from columns toward rows, or from rows toward columns).
    ``nm_per_px_axis`` is the stage displacement along the one moved axis over the
    shift along the image axis that carries it (``None`` unless both are single);
    ``nm_per_px_total`` uses the vector lengths. Values that cannot be formed are
    ``None`` and ``warnings`` says why.
    """

    stage_dx_um: float
    stage_dy_um: float
    shift_x_px: float
    shift_y_px: float
    stage_axis: str | None
    image_axis: str | None
    nm_per_px_total: float | None
    nm_per_px_axis: float | None
    angle_deg: float | None
    confidence: float | None = None
    warnings: list[str] = field(default_factory=list)

    @property
    def nm_per_px(self) -> float | None:
        """The value to list and average: along the axis if defined, else the total."""
        if self.nm_per_px_axis is not None:
            return self.nm_per_px_axis
        return self.nm_per_px_total


def measure(
    stage_a_um: tuple[float, float],
    stage_b_um: tuple[float, float],
    shift: ShiftResult | tuple[float, float],
) -> Measurement:
    """Combine two stage positions and an image shift into a :class:`Measurement`.

    *shift* is a :class:`ShiftResult` (the confidence is checked) or ``(dx, dy)``.
    Never raises on degenerate input: a zero move or shift gives ``None`` values and
    a warning.
    """
    if isinstance(shift, ShiftResult):
        sx, sy, conf = shift.dx_px, shift.dy_px, shift.confidence
    else:
        sx, sy = float(shift[0]), float(shift[1])
        conf = None
    sdx = float(stage_b_um[0]) - float(stage_a_um[0])
    sdy = float(stage_b_um[1]) - float(stage_a_um[1])
    warnings: list[str] = []
    if not all(math.isfinite(v) for v in (sdx, sdy, sx, sy)):
        return Measurement(
            sdx, sdy, sx, sy, None, None, None, None, None, conf,
            ["a stage position or shift is not a finite number"],
        )  # fmt: skip

    move = math.hypot(sdx, sdy)
    mag = math.hypot(sx, sy)

    stage_axis: str | None = None
    if move > 0.0:
        if abs(sdy) < OTHER_AXIS_FRACTION * move:
            stage_axis = "X"
        elif abs(sdx) < OTHER_AXIS_FRACTION * move:
            stage_axis = "Y"
        else:
            stage_axis = "XY"
    if move < MIN_STAGE_MOVE_UM:
        warnings.append(
            f"stage move {move:.3g} um is under {MIN_STAGE_MOVE_UM:g} um: "
            "move farther for a usable ratio"
        )
    if mag < MIN_SHIFT_PX:
        warnings.append(
            f"image shift {mag:.3g} px is under {MIN_SHIFT_PX:g} px: "
            "no usable ratio (did the image move?)"
        )
    if conf is not None and conf < LOW_CONFIDENCE:
        warnings.append(
            f"low correlation confidence ({conf:.2g}): the shift may be wrong; "
            "check that both frames show the same features"
        )
    if stage_axis == "XY":
        warnings.append("both stage axes moved: move one axis at a time")

    image_axis: str | None = None
    angle: float | None = None
    paired: str | None = None  # 'x' or 'y'
    if mag > 0.0:
        if abs(sx) >= abs(sy):
            on, angle = (
                "x",
                math.degrees(math.atan2(sy * math.copysign(1.0, sx), abs(sx))),
            )
        else:
            on, angle = (
                "y",
                math.degrees(math.atan2(sx * math.copysign(1.0, sy), abs(sy))),
            )
        if abs(angle) > AXIS_TOLERANCE_DEG:
            image_axis = "diagonal"
            warnings.append(
                f"the shift is {abs(angle):.1f} deg off the nearest image axis "
                f"(over {AXIS_TOLERANCE_DEG:g}): the per-axis value is not given, "
                "read the total"
            )
        else:
            paired = on
            image_axis = "columns (x)" if on == "x" else "rows (y)"
            if on == "y":
                warnings.append(
                    "the shift is along image rows: in OPM only a height change "
                    "does that, so it is not the in-plane pixel size; in EPI rows "
                    "are a normal ruler axis"
                )

    total: float | None = None
    if move > 0.0 and mag > 0.0:
        total = move * 1000.0 / mag
    per_axis: float | None = None
    if paired is not None and stage_axis in ("X", "Y"):
        disp = abs(sdx) if stage_axis == "X" else abs(sdy)
        carried = abs(sx) if paired == "x" else abs(sy)
        if carried > 0.0:
            per_axis = disp * 1000.0 / carried
    return Measurement(
        sdx, sdy, sx, sy, stage_axis, image_axis, total, per_axis, angle, conf, warnings
    )


def percent_difference(measured_nm: float, configured_um: float) -> float:
    """Return ``(measured - configured) / configured * 100``; NaN if no size."""
    configured_nm = configured_um * 1000.0
    if not configured_nm > 0.0 or not math.isfinite(configured_nm):
        return math.nan
    return (measured_nm - configured_nm) / configured_nm * 100.0


def summary(values_nm: Sequence[float]) -> tuple[int, float, float, float, float]:
    """Return ``(n, mean, sample std, min, max)``; NaN where undefined."""
    v = np.asarray(list(values_nm), dtype=np.float64)
    n = int(v.size)
    if n == 0:
        return 0, math.nan, math.nan, math.nan, math.nan
    std = float(v.std(ddof=1)) if n > 1 else math.nan
    return n, float(v.mean()), std, float(v.min()), float(v.max())
