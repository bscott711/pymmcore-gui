"""Offline analysis of bead volumes for the galvo slice-step calibration.

Pure numpy and stdlib: no Qt, no pymmcore, no scipy.

Geometry
--------
A raw voxel ``(k, u, v)`` (plane index, camera row, camera column) of an oblique
plane microscope maps to the sample as::

    x = v * p
    y = u * p * cos(theta) + k * step
    z = u * p * sin(theta)

with ``p`` the camera pixel in the sample, ``theta`` the light-sheet angle and
``step`` the true galvo step per plane (the unknown). When the XY stage moves the
sample by a lab vector ``D = (Dx, Dy, Dz)``, every bead image shifts by::

    dv = Dx / p
    du = Dz / (p * sin(theta))
    dk = (Dy - du * p * cos(theta)) / step

Method
------
The two stage axes are used as the ruler (they are orthonormal in their own
plane whatever their angle ``phi`` to the sample axes). From a reference volume
and volumes after known stage moves, :func:`estimate_shift` measures the bead
pattern shift ``(dk, du, dv)`` and :func:`fit_calibration` fits, by weighted
least squares with an intercept, the matrix ``M`` in
``(dk, du, dv) = M @ (X, Y) + c`` using the stage positions *read back*. A small
stage-plane tilt (``Dz != 0``) leaks into ``dk`` through ``du``; it is removed by
``m_k' = m_k + s (p cos(theta) / step) * m_u`` (fixed point) with ``s`` the
:attr:`Geometry.row_sign` (``-1``: camera rows and galvo sweep run opposite ways, the
production rig with an ascending sweep).
The sign is a rig fact; :func:`fit_calibration` also derives the result with the
opposite sign and flags a result that depends on it. With the 2 x 2 matrix
``[[m_k'], [m_v]]`` (rows k' and v, columns X and Y)::

    step    = |m_v| / |det|        (um per plane, stage as ruler)
    p_meas  = |m_k'| / |det|       (pixel in the sample, stage as ruler)

and the same step with the camera pixel as ruler is ``step * p / p_meas``: the
stage scale cancels there. The slice slope is ``step / deg_per_plane``.

The single-move fallback, :func:`fit_single_move`, uses one stage move of known
length along the scan axis and the camera pixel (as
:func:`estimate_step_single_axis` does); it is labelled as such and measures
none of the cross-checks.

Volumes are reduced per plane to two max projections (``kv``: planes x columns,
``ku``: planes x rows) on which beads are found and matched; see
:class:`ProjectionAccumulator`.

Uncertainties are statistical only (bead localisation, stage readback scatter as
seen in the fit residuals). They exclude the stage's own scale error, which
moves ``step`` one for one; the pixel cross-check is how that error is seen.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, NamedTuple

import numpy as np

if TYPE_CHECKING:
    from collections.abc import Sequence
    from pathlib import Path

    from numpy.typing import NDArray

__all__ = [
    "CALIBRATION_MODES",
    "DESCENDING_SWEEP_NOTE",
    "FULL_MODE",
    "SINGLE_MOVE_MIN_PLANES",
    "SINGLE_MOVE_MODE",
    "SINGLE_MOVE_NOTE",
    "TILT_NOTE_REL",
    "BeadList",
    "CalibrationError",
    "CalibrationFit",
    "Geometry",
    "ProjectionAccumulator",
    "ShiftEstimate",
    "SingleAxisEstimate",
    "VolumeProjections",
    "estimate_shift",
    "estimate_step_single_axis",
    "find_beads",
    "fit_calibration",
    "fit_single_move",
    "from_json_dict",
    "geometry_for_sweep",
    "reduce_volume",
    "strict_json",
    "sweep_is_descending",
    "to_json_dict",
]


class CalibrationError(ValueError):
    """The data cannot give a calibration (too few beads, collinear moves, ...)."""


@dataclass(frozen=True)
class Geometry:
    """Oblique-plane geometry: camera pixel in the sample and sheet angle.

    ``row_sign`` is ``+1`` when camera rows and the galvo sweep run the same way
    (``y = u p cos(theta) + k step``) and ``-1`` when they run opposite ways
    (``y = -u p cos(theta) + k step``). It only enters the tilt correction.
    The default ``-1``, confirmed, is the production deskew direction (it
    renders every channel unsheared) and agrees with a check on raw volumes; it
    holds for the default ascending sweep. A descending sweep, or a camera
    mounted mirrored against the others, has the other sign: see
    :func:`geometry_for_sweep`. ``row_sign_confirmed`` is True once the sign has
    been checked on the microscope; a result that depends on an unconfirmed sign
    is flagged.
    """

    pixel_um: float = 0.136
    theta_deg: float = 60.0
    row_sign: int = -1
    row_sign_confirmed: bool = True

    def __post_init__(self) -> None:
        """Check the row sign."""
        if self.row_sign not in (1, -1):
            raise ValueError(f"row_sign must be +1 or -1, got {self.row_sign!r}")

    @property
    def cos_theta(self) -> float:
        """Cosine of the light-sheet angle."""
        return math.cos(math.radians(self.theta_deg))

    @property
    def sin_theta(self) -> float:
        """Sine of the light-sheet angle."""
        return math.sin(math.radians(self.theta_deg))


def sweep_is_descending(
    *, signed_step_um: float | None, amplitude_deg: float | None
) -> bool:
    """True when the record of a run shows a descending sweep.

    Descending means a negative signed step or a negative amplitude; a missing
    or non-finite value says nothing (the sweep is then taken as ascending).
    """
    return any(
        v is not None and math.isfinite(v) and v < 0
        for v in (signed_step_um, amplitude_deg)
    )


#: Said (first of the fit's warnings) when the record shows a descending sweep.
DESCENDING_SWEEP_NOTE = (
    "The galvo sweep of this run was descending (negative step or amplitude), the "
    "reverse of the direction the sign of the tilt correction was established for: "
    "the opposite sign is assumed and is not confirmed."
)


def geometry_for_sweep(
    *,
    signed_step_um: float | None,
    amplitude_deg: float | None,
    base: Geometry | None = None,
) -> Geometry:
    """The geometry to analyse a run with, from the sweep direction of its record.

    An ascending or unknown sweep returns ``base`` (default :class:`Geometry`: the
    confirmed sign). A descending sweep (negative signed step or amplitude)
    reverses the direction the confirmed sign was established for, so it returns
    ``base`` with ``row_sign=+1`` and ``row_sign_confirmed=False``: a result that
    depends on the tilt correction is then flagged and cannot be accepted.
    """
    geom = base or Geometry()
    if sweep_is_descending(signed_step_um=signed_step_um, amplitude_deg=amplitude_deg):
        return dataclasses.replace(geom, row_sign=1, row_sign_confirmed=False)
    return geom


# --------------------------------------------------------------------------- #
# Projections
# --------------------------------------------------------------------------- #


@dataclass(frozen=True, eq=False)
class VolumeProjections:
    """The two max projections of a volume ``(planes, rows, cols)``.

    ``kv`` (planes, cols) is the max over rows, ``ku`` (planes, rows) the max over
    columns. Both float32.
    """

    kv: NDArray[np.float32]
    ku: NDArray[np.float32]

    def __post_init__(self) -> None:
        """Check the shapes."""
        if self.kv.ndim != 2 or self.ku.ndim != 2:
            raise CalibrationError("projections must be 2-D arrays")
        if self.kv.shape[0] != self.ku.shape[0]:
            raise CalibrationError("kv and ku must have the same number of planes")

    @property
    def n_planes(self) -> int:
        """Number of planes."""
        return int(self.kv.shape[0])

    @property
    def n_cols(self) -> int:
        """Camera columns."""
        return int(self.kv.shape[1])

    @property
    def n_rows(self) -> int:
        """Camera rows."""
        return int(self.ku.shape[1])

    def save(self, path: str | Path) -> None:
        """Write both projections to an ``.npz`` file."""
        np.savez_compressed(path, kv=self.kv, ku=self.ku)

    @classmethod
    def load(cls, path: str | Path) -> VolumeProjections:
        """Read projections written by :meth:`save`."""
        with np.load(path) as z:
            return cls(kv=np.asarray(z["kv"]), ku=np.asarray(z["ku"]))


class ProjectionAccumulator:
    """Build :class:`VolumeProjections` plane by plane, without keeping frames.

    Planes arrive one at a time, in any order, each exactly once. ``add_plane``
    costs two max reductions over the frame (a few milliseconds for a 2400 x 2400
    uint16 frame), so it can run per camera frame.
    """

    def __init__(self, n_planes: int, rows: int, cols: int) -> None:
        if n_planes < 1 or rows < 1 or cols < 1:
            raise CalibrationError("n_planes, rows and cols must be positive")
        self.n_planes = int(n_planes)
        self.rows = int(rows)
        self.cols = int(cols)
        self._kv = np.zeros((self.n_planes, self.cols), dtype=np.float32)
        self._ku = np.zeros((self.n_planes, self.rows), dtype=np.float32)
        self._seen = np.zeros(self.n_planes, dtype=bool)

    @property
    def n_added(self) -> int:
        """How many planes have been added."""
        return int(self._seen.sum())

    def add_plane(self, k: int, image2d: NDArray[Any]) -> None:
        """Add plane ``k`` (a ``(rows, cols)`` frame); each plane exactly once."""
        k = int(k)
        if not 0 <= k < self.n_planes:
            raise CalibrationError(f"plane index {k} outside 0..{self.n_planes - 1}")
        if self._seen[k]:
            raise CalibrationError(f"plane {k} was already added")
        img = np.asarray(image2d)
        if img.shape != (self.rows, self.cols):
            raise CalibrationError(
                f"plane {k} has shape {img.shape}, expected {(self.rows, self.cols)}"
            )
        self._kv[k] = img.max(axis=0)
        self._ku[k] = img.max(axis=1)
        self._seen[k] = True

    def result(self) -> VolumeProjections:
        """Return the projections; an error if any plane is missing."""
        if not self._seen.all():
            missing = np.flatnonzero(~self._seen)
            shown = ", ".join(str(int(m)) for m in missing[:8])
            more = " ..." if missing.size > 8 else ""
            raise CalibrationError(
                f"{missing.size} of {self.n_planes} planes missing: {shown}{more}"
            )
        return VolumeProjections(kv=self._kv.copy(), ku=self._ku.copy())


def reduce_volume(volume_kuv: NDArray[Any]) -> VolumeProjections:
    """Max projections of a whole ``(planes, rows, cols)`` volume.

    Identical to feeding the planes to :class:`ProjectionAccumulator`.
    """
    vol = np.asarray(volume_kuv)
    if vol.ndim != 3:
        raise CalibrationError("volume must be 3-D (planes, rows, cols)")
    return VolumeProjections(
        kv=vol.max(axis=1).astype(np.float32),
        ku=vol.max(axis=2).astype(np.float32),
    )


# --------------------------------------------------------------------------- #
# Bead finding
# --------------------------------------------------------------------------- #


@dataclass(frozen=True, eq=False)
class BeadList:
    """Beads found in one 2-D image, strongest first.

    ``pos`` is ``(n, 2)`` in array index order (axis 0, axis 1) with sub-pixel
    centres. ``amplitude`` is the raw peak above the image background (for a max
    projection that background already contains the upward bias of the maximum of
    many noise samples). ``snr`` is ``amplitude / noise_sigma``, the sigma being
    the robust (MAD) noise of the same image.
    """

    pos: NDArray[np.float64]
    amplitude: NDArray[np.float64]
    snr: NDArray[np.float64]
    background: float
    noise_sigma: float

    def __len__(self) -> int:
        """Number of beads."""
        return int(self.pos.shape[0])


def _gauss_kernel(sigma: float) -> NDArray[np.float64]:
    r = max(1, math.ceil(3.0 * sigma))
    x = np.arange(-r, r + 1, dtype=np.float64)
    w = np.exp(-0.5 * (x / sigma) ** 2)
    return np.asarray(w / w.sum(), dtype=np.float64)


def _smooth(img: NDArray[np.float32], sigma: float) -> NDArray[np.float32]:
    """Separable Gaussian smoothing with edge replication."""
    if sigma <= 0:
        return img
    kern = _gauss_kernel(sigma)
    r = kern.size // 2
    out = img
    for axis in (0, 1):
        pad = [(0, 0), (0, 0)]
        pad[axis] = (r, r)
        padded = np.pad(out, pad, mode="edge")
        n = out.shape[axis]
        acc = np.zeros(out.shape, dtype=np.float32)
        for i, w in enumerate(kern):
            sl = [slice(None), slice(None)]
            sl[axis] = slice(i, i + n)
            acc += np.float32(w) * padded[tuple(sl)]
        out = acc
    return out


def _robust_bg_sigma(img: NDArray[np.float32]) -> tuple[float, float]:
    bg = float(np.median(img))
    sigma = 1.4826 * float(np.median(np.abs(img - bg)))
    return bg, sigma


def _local_maxima(sm: NDArray[np.float32]) -> NDArray[np.bool_]:
    p = np.pad(sm, 1, mode="constant", constant_values=-np.inf)
    h, w = sm.shape
    is_max = np.ones(sm.shape, dtype=bool)
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            if di == 0 and dj == 0:
                continue
            is_max &= sm >= p[1 + di : 1 + di + h, 1 + dj : 1 + dj + w]
    return is_max


def _suppress(pts: NDArray[np.int64], min_sep: float) -> NDArray[np.bool_]:
    """Greedy non-maximum suppression; ``pts`` are sorted strongest first."""
    n = pts.shape[0]
    keep = np.zeros(n, dtype=bool)
    gone = np.zeros(n, dtype=bool)
    fpts = pts.astype(np.float64)
    for i in range(n):
        if gone[i]:
            continue
        keep[i] = True
        d2 = ((fpts - fpts[i]) ** 2).sum(axis=1)
        gone |= d2 < min_sep**2
    return keep


def find_beads(
    image2d: NDArray[Any],
    *,
    smooth_sigma: float = 1.0,
    threshold_sigma: float = 8.0,
    min_separation_px: float = 4.0,
    window_radius: int = 4,
    window_sigma: float = 2.0,
    edge_margin: int = 4,
    saturation_level: float | None = 4095.0,
    min_amplitude: float = 0.0,
    max_beads: int = 2000,
) -> BeadList:
    """Find bright, roughly Gaussian blobs in a 2-D image (normally a projection).

    The background is the median of the image itself and the noise its MAD sigma
    (robust, and correct for a max projection, whose background is biased upward
    by the maximum over many noise samples). Detection is on the image smoothed
    with a Gaussian of ``smooth_sigma``: local maxima more than ``threshold_sigma``
    robust sigmas (of the smoothed image) above its median, thinned by greedy
    non-maximum suppression with ``min_separation_px``. Peaks closer than
    ``edge_margin`` to the border and peaks whose raw 3 x 3 neighbourhood reaches
    ``saturation_level`` (None disables) are rejected. The centre is refined by an
    iterated Gaussian-weighted centroid (``window_sigma``, half-width
    ``window_radius``) of the background-subtracted raw image, which is close to
    unbiased for a Gaussian blob.

    Returns at most ``max_beads`` beads, strongest first. A flat or empty image
    gives an empty list.
    """
    img = np.asarray(image2d, dtype=np.float32)
    if img.ndim != 2:
        raise CalibrationError("find_beads needs a 2-D image")
    bg, sigma = _robust_bg_sigma(img)
    empty = BeadList(
        pos=np.zeros((0, 2)),
        amplitude=np.zeros(0),
        snr=np.zeros(0),
        background=bg,
        noise_sigma=sigma,
    )
    if sigma <= 0 or min(img.shape) < 2 * edge_margin + 3:
        return empty

    sm = _smooth(img, smooth_sigma)
    sm_bg, sm_sigma = _robust_bg_sigma(sm)
    if sm_sigma <= 0:
        return empty
    cand = _local_maxima(sm) & (sm > sm_bg + threshold_sigma * sm_sigma)
    em = max(int(edge_margin), 0)
    cand[:em, :] = False
    cand[img.shape[0] - em :, :] = False
    cand[:, :em] = False
    cand[:, img.shape[1] - em :] = False
    pts = np.argwhere(cand)
    if pts.shape[0] == 0:
        return empty
    order = np.argsort(-sm[pts[:, 0], pts[:, 1]], kind="stable")
    pts = pts[order][: 4 * max_beads]
    pts = pts[_suppress(pts, min_separation_px)]

    # raw 3x3 peak: amplitude and saturation test
    padded = np.pad(img, 1, mode="edge")
    patch = np.stack(
        [
            padded[1 + di + pts[:, 0], 1 + dj + pts[:, 1]]
            for di in (-1, 0, 1)
            for dj in (-1, 0, 1)
        ]
    )
    raw_peak = patch.max(axis=0).astype(np.float64)
    ok = raw_peak - bg >= min_amplitude
    if saturation_level is not None:
        ok &= raw_peak < saturation_level
    pts, raw_peak = pts[ok][:max_beads], raw_peak[ok][:max_beads]
    if pts.shape[0] == 0:
        return empty

    centres = _refine_centroids(img - np.float32(bg), pts, window_radius, window_sigma)
    # drop peaks whose centroid ran away from the maximum (blend or noise)
    near = np.abs(centres - pts).max(axis=1) <= max(2.0, 0.6 * window_radius)
    centres, raw_peak = centres[near], raw_peak[near]
    amp = raw_peak - bg
    return BeadList(
        pos=centres,
        amplitude=amp,
        snr=amp / sigma,
        background=bg,
        noise_sigma=sigma,
    )


def _refine_centroids(
    data: NDArray[np.float32],
    pts: NDArray[np.int64],
    radius: int,
    wsigma: float,
    n_iter: int = 6,
) -> NDArray[np.float64]:
    """Iterated Gaussian-weighted centroid of ``data`` around integer ``pts``."""
    r = int(radius)
    padded = np.pad(data, r, mode="constant", constant_values=0.0)
    off = np.arange(-r, r + 1)
    c = pts.astype(np.float64)
    for _ in range(n_iter):
        c0 = np.rint(c).astype(np.int64)
        rows = c0[:, 0, None] + off[None, :]  # (n, w) image coords
        cols = c0[:, 1, None] + off[None, :]
        patch = padded[(rows + r)[:, :, None], (cols + r)[:, None, :]]
        patch = np.clip(patch, 0.0, None).astype(np.float64)
        gr = np.exp(-0.5 * ((rows - c[:, 0, None]) / wsigma) ** 2)
        gc = np.exp(-0.5 * ((cols - c[:, 1, None]) / wsigma) ** 2)
        w = patch * gr[:, :, None] * gc[:, None, :]
        tot = w.sum(axis=(1, 2))
        good = tot > 0
        safe = np.where(good, tot, 1.0)
        new0 = (w.sum(axis=2) * rows).sum(axis=1) / safe
        new1 = (w.sum(axis=1) * cols).sum(axis=1) / safe
        c = np.where(good[:, None], np.stack([new0, new1], axis=1), c)
    return c


# --------------------------------------------------------------------------- #
# Shift estimation
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class ShiftEstimate:
    """Bead-pattern shift of a moved volume against the reference.

    ``dk`` (planes), ``du`` (camera rows) and ``dv`` (camera columns) are the
    shifts of the bead images, positive when the pattern moves to larger indices.
    ``dk`` and ``dv`` come from the ``kv`` projection, ``du`` from ``ku`` with the
    plane shift tied to the ``kv`` result. ``dk_ku`` is the plane shift measured
    independently in ``ku`` and ``dk_disagreement = dk_ku - dk``. The standard
    errors come from the scatter of the matched bead pairs. ``vote_ratio`` is the
    runner-up over the winning vote count of the coarse search (near 1 means the
    coarse match was ambiguous).
    """

    dk: float
    du: float
    dv: float
    se_dk: float
    se_du: float
    se_dv: float
    n_beads: int
    n_beads_ku: int
    dk_ku: float
    dk_disagreement: float
    n_ref_beads: int
    n_moved_beads: int
    vote_ratio: float


def _vote_shift(
    ref: NDArray[np.float64],
    mov: NDArray[np.float64],
    *,
    bin_px: float,
    lo: Sequence[float] | None = None,
    hi: Sequence[float] | None = None,
) -> tuple[NDArray[np.float64], int, int]:
    """Coarse 2-D shift by voting on all bead-pair differences.

    Returns the median difference of the pairs in the winning 3 x 3 bin block, its
    vote count and the best vote count outside the winner's neighbourhood.
    """
    d: NDArray[np.float64] = (mov[None, :, :] - ref[:, None, :]).reshape(-1, 2)
    if lo is not None and hi is not None:
        keep = np.all((d >= np.asarray(lo)) & (d <= np.asarray(hi)), axis=1)
        d = np.asarray(d[keep])
    if d.shape[0] == 0:
        raise CalibrationError("no bead pair is within the allowed shift range")
    origin = d.min(axis=0)
    idx = np.floor((d - origin) / bin_px).astype(np.int64) + 1
    shape = idx.max(axis=0) + 2
    if int(shape[0]) * int(shape[1]) > 60_000_000:
        raise CalibrationError("shift search range too wide for the vote histogram")
    hist = np.bincount(
        idx[:, 0] * shape[1] + idx[:, 1], minlength=int(shape[0] * shape[1])
    ).reshape(shape)
    box = np.zeros_like(hist)
    h, w = hist.shape
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            box[1:-1, 1:-1] += hist[1 + di : h - 1 + di, 1 + dj : w - 1 + dj]
    p0, p1 = (int(a) for a in np.unravel_index(int(np.argmax(box)), box.shape))
    votes = int(box[p0, p1])
    rest = box.copy()
    rest[max(p0 - 3, 0) : p0 + 4, max(p1 - 3, 0) : p1 + 4] = 0
    second = int(rest.max())
    sel = (np.abs(idx[:, 0] - p0) <= 1) & (np.abs(idx[:, 1] - p1) <= 1)
    return np.median(d[sel], axis=0), votes, second


def _match_mutual(
    ref: NDArray[np.float64],
    mov: NDArray[np.float64],
    shift: NDArray[np.float64],
    tol: float,
) -> tuple[NDArray[np.intp], NDArray[np.intp]]:
    """Mutual nearest neighbours of ``ref + shift`` in ``mov`` within ``tol``."""
    if ref.shape[0] == 0 or mov.shape[0] == 0:
        return np.zeros(0, dtype=np.intp), np.zeros(0, dtype=np.intp)
    d2 = (((ref + shift)[:, None, :] - mov[None, :, :]) ** 2).sum(axis=2)
    j_of_i = np.argmin(d2, axis=1)
    i_of_j = np.argmin(d2, axis=0)
    ii = np.arange(ref.shape[0])
    ok = (i_of_j[j_of_i] == ii) & (d2[ii, j_of_i] <= tol**2)
    return ii[ok], j_of_i[ok]


def _robust_mean(
    diffs: NDArray[np.float64],
    weights: NDArray[np.float64],
    *,
    n_sigma: float = 4.0,
    floor_px: float = 0.25,
    n_iter: int = 4,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.bool_]]:
    """Weighted mean with outlier rejection and a sandwich standard error."""
    centre = np.median(diffs, axis=0)
    inl = np.ones(diffs.shape[0], dtype=bool)
    for _ in range(n_iter):
        res = diffs - centre
        sig = np.maximum(1.4826 * np.median(np.abs(res), axis=0), 0.05)
        cut = np.maximum(n_sigma * sig, floor_px)
        inl = np.all(np.abs(res) <= cut, axis=1)
        if inl.sum() < 1:
            break
        w = weights[inl]
        centre = (diffs[inl] * w[:, None]).sum(axis=0) / w.sum()
    n = int(inl.sum())
    if n < 2:
        return centre, np.full(2, np.nan), inl
    w = weights[inl]
    res = diffs[inl] - centre
    var = ((w[:, None] * res) ** 2).sum(axis=0) / w.sum() ** 2 * n / (n - 1)
    return centre, np.sqrt(var), inl


def _pair_weights(
    ref: BeadList, mov: BeadList, i: NDArray[np.intp], j: NDArray[np.intp]
) -> NDArray[np.float64]:
    """Inverse-variance style weights (variance ~ 1/snr^2), capped for balance."""
    sr = np.maximum(ref.snr[i], 1.0)
    sm = np.maximum(mov.snr[j], 1.0)
    w = 1.0 / (1.0 / sr**2 + 1.0 / sm**2)
    if w.size:
        w = np.minimum(w, 4.0 * float(np.median(w)))
    return w


class _Match(NamedTuple):
    shift: NDArray[np.float64]
    se: NDArray[np.float64]
    n: int


def _match_refine(
    ref: BeadList,
    mov: BeadList,
    shift0: NDArray[np.float64],
    *,
    tol: float,
    n_pass: int = 3,
) -> _Match:
    shift: NDArray[np.float64] = np.asarray(shift0, dtype=np.float64)
    se: NDArray[np.float64] = np.full(2, np.nan)
    n = 0
    for p in range(n_pass):
        t = tol if p == 0 else max(0.6 * tol, 1.0)
        i, j = _match_mutual(ref.pos, mov.pos, shift, t)
        if i.size < 2:
            return _Match(shift, se, int(i.size))
        diffs = mov.pos[j] - ref.pos[i]
        shift, se, inl = _robust_mean(diffs, _pair_weights(ref, mov, i, j))
        n = int(inl.sum())
    return _Match(shift, se, n)


_FINDER_KEYS = frozenset(
    {
        "smooth_sigma",
        "threshold_sigma",
        "min_separation_px",
        "window_radius",
        "window_sigma",
        "edge_margin",
        "saturation_level",
        "min_amplitude",
        "max_beads",
    }
)


def estimate_shift(
    ref: VolumeProjections,
    moved: VolumeProjections,
    *,
    max_shift: tuple[float, float, float] | None = None,
    match_tol_px: float = 2.0,
    min_matched: int = 5,
    min_matched_ku: int = 3,
    max_vote_beads: int = 400,
    **finder_options: Any,
) -> ShiftEstimate:
    """Shift of the bead pattern of ``moved`` against ``ref``.

    Beads are found in the ``kv`` projections and matched by a coarse vote on all
    pair differences (tolerant of beads entering and leaving the field, and of
    shifts of tens of planes or pixels), then refined from mutual nearest-neighbour
    pairs by an inverse-variance weighted mean with outlier rejection. ``du`` comes
    from the ``ku`` projections with the plane shift tied to the ``kv`` result; the
    plane shift measured in ``ku`` itself is returned as a consistency check.

    ``max_shift`` optionally bounds ``|dk|, |du|, |dv|`` for the coarse search.
    ``finder_options`` are passed to :func:`find_beads`.

    Raises
    ------
    CalibrationError
        When fewer than ``min_matched`` (``kv``) or ``min_matched_ku`` (``ku``)
        bead pairs match.
    """
    bad = set(finder_options) - _FINDER_KEYS
    if bad:
        raise TypeError(f"unknown find_beads options: {sorted(bad)}")
    rkv = find_beads(ref.kv, **finder_options)
    mkv = find_beads(moved.kv, **finder_options)
    rku = find_beads(ref.ku, **finder_options)
    mku = find_beads(moved.ku, **finder_options)
    if min(len(rkv), len(mkv)) < min_matched:
        raise CalibrationError(
            f"too few beads in the kv projection (reference {len(rkv)}, "
            f"moved {len(mkv)}, need {min_matched})"
        )

    def top(b: BeadList) -> NDArray[np.float64]:
        return b.pos[:max_vote_beads]

    lo = hi = None
    if max_shift is not None:
        lo = (-max_shift[0], -max_shift[2])
        hi = (max_shift[0], max_shift[2])
    coarse, votes, second = _vote_shift(
        top(rkv), top(mkv), bin_px=match_tol_px, lo=lo, hi=hi
    )
    kv = _match_refine(rkv, mkv, coarse, tol=match_tol_px)
    if kv.n < min_matched or not np.all(np.isfinite(kv.se)):
        raise CalibrationError(
            f"only {kv.n} beads matched between the volumes in kv "
            f"(need {min_matched}); the volumes may not overlap or hold too few beads"
        )
    dk, dv = float(kv.shift[0]), float(kv.shift[1])

    if min(len(rku), len(mku)) < min_matched_ku:
        raise CalibrationError(
            f"too few beads in the ku projection (reference {len(rku)}, "
            f"moved {len(mku)}, need {min_matched_ku})"
        )
    k_win = max(3.0, match_tol_px + 1.0)
    lo_u = (dk - k_win, -np.inf)
    hi_u = (dk + k_win, np.inf)
    coarse_u, _, _ = _vote_shift(
        top(rku), top(mku), bin_px=match_tol_px, lo=lo_u, hi=hi_u
    )
    ku = _match_refine(rku, mku, np.array([dk, float(coarse_u[1])]), tol=match_tol_px)
    if ku.n < min_matched_ku or not np.all(np.isfinite(ku.se)):
        raise CalibrationError(
            f"only {ku.n} beads matched between the volumes in ku "
            f"(need {min_matched_ku})"
        )
    du = float(ku.shift[1])
    dk_ku = float(ku.shift[0])
    return ShiftEstimate(
        dk=dk,
        du=du,
        dv=dv,
        se_dk=float(kv.se[0]),
        se_du=float(ku.se[1]),
        se_dv=float(kv.se[1]),
        n_beads=kv.n,
        n_beads_ku=ku.n,
        dk_ku=dk_ku,
        dk_disagreement=dk_ku - dk,
        n_ref_beads=len(rkv),
        n_moved_beads=len(mkv),
        vote_ratio=float(second) / float(max(votes, 1)),
    )


# --------------------------------------------------------------------------- #
# Single-axis fallback
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class SingleAxisEstimate:
    """Result of the single-axis fallback (see :func:`estimate_step_single_axis`)."""

    step_um: float
    ratio_to_nominal: float
    method: str = (
        "single-axis fallback: one stage move, needs the camera pixel size, "
        "no check of axis angle, orthogonality or stage scale"
    )


def estimate_step_single_axis(
    distance_um: float,
    shift: ShiftEstimate,
    *,
    nominal_step_um: float,
    geometry: Geometry = Geometry(),  # noqa: B008
) -> SingleAxisEstimate:
    """Step from one stage move of known length (a labelled fallback).

    ``D**2 = Dx**2 + Dy**2 + Dz**2`` with ``Dx = p dv`` and ``Dz = p sin(theta) du``
    measured from the bead shift gives ``|Dy|``, and then
    ``step = (Dy - p cos(theta) du) / dk``. This needs the camera pixel ``p`` and
    a single move; it does not use the stage-axis angle, so the plain ``D / dk``
    bias does not arise, but it carries none of the cross-checks of
    :func:`fit_calibration`. ``nominal_step_um`` only fixes the sign of ``Dy``.
    """
    step = _single_axis_step(
        distance_um,
        shift.dk,
        shift.du,
        shift.dv,
        nominal_step_um=nominal_step_um,
        geometry=geometry,
    )
    return SingleAxisEstimate(step_um=step, ratio_to_nominal=step / nominal_step_um)


def _single_axis_step(
    distance_um: float,
    dk: float,
    du: float,
    dv: float,
    *,
    nominal_step_um: float,
    geometry: Geometry,
    tilt_fix: bool = True,
) -> float:
    """Step per plane from one move of length ``distance_um`` (shared helper).

    ``tilt_fix`` False leaves the tilt shear ``row_sign p cos(theta) du`` out of
    ``dk``.
    """
    p = geometry.pixel_um
    dx = p * dv
    dz = p * geometry.sin_theta * du
    dy_mag = math.sqrt(max(distance_um**2 - dx**2 - dz**2, 0.0))
    shear = geometry.row_sign * p * geometry.cos_theta * du if tilt_fix else 0.0
    sign = 1.0 if dk * nominal_step_um + shear >= 0 else -1.0
    if dk == 0:
        raise CalibrationError("zero plane shift: the move was not along the scan")
    return abs((sign * dy_mag - shear) / dk)


# --------------------------------------------------------------------------- #
# The calibration fit
# --------------------------------------------------------------------------- #


#: Calibration modes: the full fit (moves along stage X and Y) and the fallback from
#: one stage move (:func:`fit_single_move`).
FULL_MODE = "full"
SINGLE_MOVE_MODE = "single_move"
CALIBRATION_MODES = (FULL_MODE, SINGLE_MOVE_MODE)
#: A single move that shifts the beads by fewer planes than this is flagged (bead
#: localisation, about 0.1 plane, then costs a percent or more).
SINGLE_MOVE_MIN_PLANES = 10.0
#: Said (first of the fit's warnings) by every single-move result.
SINGLE_MOVE_NOTE = (
    "This is the single-move fallback: one stage move of known length and the "
    "camera pixel size give the step. It does not check the angle of the scan axis, "
    "the orthogonality of the stage axes or the stage scale; the full mode, with "
    "moves along stage X and Y, does."
)


@dataclass(frozen=True)
class CalibrationFit:
    """Result of :func:`fit_calibration`.

    ``step_um`` is the galvo step per plane in the sample, ``slope_um_per_deg``
    the sample shift of the light sheet per degree of galvo angle
    (``step_um / deg_per_plane``), both with the stage as ruler. The ``_pixel_ref``
    versions use the camera pixel as ruler (the stage scale cancels). All ``_se``
    values are statistical only and exclude the stage's own scale error.

    ``pixel_um_measured`` is the camera pixel as seen by the stage ruler; against
    the real pixel it is the cross-check of the stage scale (a stage that moves
    ``s`` times more than read back gives ``p / s``). ``axes_orthogonality_deg`` is
    the angle between the measured k and v axes in the sample (90 expected).
    ``scan_axis_to_stage_x_deg`` is the angle between the scan axis and the stage X
    axis (0 to 90) and ``stage_rotation_deg`` the signed deviation of the scan axis
    from stage Y. ``row_drift_per_um`` is the camera-row shift per um of stage
    move (the stage-plane tilt) and ``stage_tilt_deg`` the equivalent tilt angle.
    ``matrix`` is the fitted ``M`` (rows k, u, v; columns X, Y) before the tilt
    correction. ``step_um_no_tilt_correction`` and ``step_um_opposite_row_sign``
    are the step without the correction and with the opposite
    :attr:`Geometry.row_sign`; ``tilt_sign_effect_rel`` is the relative difference
    of the opposite-sign step and ``tilt_sign_matters`` is true when it exceeds
    ``max(3 se / step, 0.5 %)`` while the sign is not confirmed. The four default to
    NaN / False for a result written before they existed. ``residuals`` are per
    volume (reference first) in (planes, rows, columns). ``nominal_consistent`` is
    ``|step - nominal| <= max(k * se, floor * nominal)`` with ``k`` and ``floor`` the
    arguments of :func:`fit_calibration`.

    ``mode`` is :data:`FULL_MODE` for :func:`fit_calibration` and
    :data:`SINGLE_MOVE_MODE` for :func:`fit_single_move`, the fallback from one
    stage move: it measures none of the cross-check fields (they are NaN, the
    matrix is NaN, ``stage_handedness`` is 0) and its first warning is
    :data:`SINGLE_MOVE_NOTE`. A result written before the field existed has the
    full mode.
    """

    step_um: float
    step_se_um: float
    slope_um_per_deg: float
    slope_se_um_per_deg: float
    pixel_um_measured: float
    pixel_um_measured_se: float
    step_um_pixel_ref: float
    step_se_um_pixel_ref: float
    slope_um_per_deg_pixel_ref: float
    slope_se_um_per_deg_pixel_ref: float
    scan_axis_to_stage_x_deg: float
    stage_rotation_deg: float
    axes_orthogonality_deg: float
    stage_handedness: int
    row_drift_per_um: float
    stage_tilt_deg: float
    residual_rms_planes: float
    residual_rms_px: float
    residuals: tuple[tuple[float, float, float], ...]
    reduced_chi2: tuple[float, float, float]
    repeat_position_disagreement: float
    n_moves: int
    n_volumes: int
    ratio_to_nominal: float
    ratio_se: float
    nominal_step_um: float
    deg_per_plane: float
    nominal_consistent: bool
    tilt_correction_applied: bool
    matrix: tuple[tuple[float, float], tuple[float, float], tuple[float, float]]
    stage_xy_um: tuple[tuple[float, float], ...]
    geometry: Geometry
    warnings: tuple[str, ...]
    step_um_no_tilt_correction: float = math.nan
    step_um_opposite_row_sign: float = math.nan
    tilt_sign_effect_rel: float = math.nan
    tilt_sign_matters: bool = False
    mode: str = FULL_MODE


class _Derived(NamedTuple):
    step: float
    p_meas: float
    step_pixel_ref: float
    scan_x_deg: float
    rotation_deg: float
    orth_deg: float
    handedness: int


def _derive(m: NDArray[np.float64], geom: Geometry, tilt_fix: bool) -> _Derived:
    mk, mu, mv = m[0], m[1], m[2]
    mk_c = mk.copy()
    step = float("nan")
    for _ in range(6):
        det = mv[0] * mk_c[1] - mv[1] * mk_c[0]
        if abs(det) < 1e-12:
            raise CalibrationError("the fitted axes are degenerate (zero determinant)")
        step = float(np.linalg.norm(mv) / abs(det))
        if not tilt_fix:
            break
        mk_c = mk + geom.row_sign * (geom.pixel_um * geom.cos_theta / step) * mu
    det = mv[0] * mk_c[1] - mv[1] * mk_c[0]
    if abs(det) < 1e-12:
        raise CalibrationError("the fitted axes are degenerate (zero determinant)")
    step = float(np.linalg.norm(mv) / abs(det))
    p_meas = float(np.linalg.norm(mk_c) / abs(det))
    ek = mk_c / np.linalg.norm(mk_c)  # scan axis in stage coordinates
    cos_orth = float(np.dot(mk_c, mv) / (np.linalg.norm(mk_c) * np.linalg.norm(mv)))
    return _Derived(
        step=step,
        p_meas=p_meas,
        step_pixel_ref=step * geom.pixel_um / p_meas,
        scan_x_deg=math.degrees(math.acos(min(abs(float(ek[0])), 1.0))),
        rotation_deg=_wrap90(math.degrees(math.atan2(float(ek[0]), float(ek[1])))),
        orth_deg=math.degrees(math.acos(min(abs(cos_orth), 1.0))),
        handedness=1 if det > 0 else -1,
    )


def _wrap90(angle_deg: float) -> float:
    """Wrap an axis angle (sign of the axis does not matter) into (-90, 90]."""
    a = (angle_deg + 90.0) % 180.0 - 90.0
    return 90.0 if a == -90.0 else a


def _wls(
    design: NDArray[np.float64],
    y: NDArray[np.float64],
    w: NDArray[np.float64],
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64], float, int]:
    """Weighted least squares; returns beta, cov (unscaled), residuals, chi2, dof."""
    sw = np.sqrt(w)
    a = design * sw[:, None]
    beta, *_ = np.linalg.lstsq(a, y * sw, rcond=None)
    cov = np.linalg.inv(a.T @ a)
    res = y - design @ beta
    chi2 = float(np.sum(w * res**2))
    return (
        np.asarray(beta, dtype=np.float64),
        np.asarray(cov, dtype=np.float64),
        np.asarray(res, dtype=np.float64),
        chi2,
        design.shape[0] - design.shape[1],
    )


#: Above this relative change of the step (0.005 = 0.5 %) by the tilt correction
#: alone, a confirmed-sign result carries an informational warning.
TILT_NOTE_REL = 0.005


def fit_calibration(
    stage_xy_um: NDArray[Any] | Sequence[Sequence[float]],
    shifts: Sequence[ShiftEstimate],
    *,
    deg_per_plane: float,
    nominal_step_um: float,
    geometry: Geometry = Geometry(),  # noqa: B008
    apply_tilt_correction: bool = True,
    consistency_sigma: float = 3.0,
    consistency_floor_rel: float = 0.005,
    min_axis_ratio: float = 0.1,
    shift_floor_px: float = 0.005,
    repeat_tol_um: float = 0.5,
    min_beads_warn: int = 10,
    chi2_warn: float = 4.0,
    pixel_warn_rel: float = 0.03,
    orth_warn_deg: float = 2.0,
    residual_warn_px: float = 0.3,
    se_warn_rel: float = 0.01,
) -> CalibrationFit:
    """Fit the slice step and slope from bead shifts at known stage positions.

    ``stage_xy_um`` is ``(n, 2)``: the stage positions *read back* for the
    reference volume (row 0) and each moved volume; ``shifts`` has ``n - 1``
    entries, the shift of volume ``i + 1`` against the reference. Repeated
    positions (a return to the origin) are allowed and give a drift check.

    The model is ``(dk, du, dv) = M @ (X - X0, Y - Y0) + c`` per volume, fitted by
    weighted least squares with an intercept; the reference is a data point with
    zero shift and the median shift error. Weights are ``1 / (se**2 +
    shift_floor_px**2)``. The covariance is the weighted-fit covariance times
    ``max(1, chi2 / dof)`` per component (so scatter beyond the bead error, such
    as stage readback noise, widens it) and is propagated to the results through a
    numerical Jacobian of the whole derivation, including the tilt correction.
    **Uncertainties are statistical only and exclude the stage's own scale error.**
    With exactly three volumes the fit has no redundancy and the scale is 1.

    ``nominal_consistent`` is true when ``|step - nominal| <= max(k * se, f *
    nominal)`` with ``k = consistency_sigma`` and ``f = consistency_floor_rel``.

    The tilt correction assumes the sign ``geometry.row_sign``. The fit also derives
    the step without the correction and with the opposite sign
    (``step_um_no_tilt_correction``, ``step_um_opposite_row_sign``);
    ``tilt_sign_matters`` is true when the sign is not confirmed
    (``geometry.row_sign_confirmed``) and the two signs differ by more than
    ``max(3 se / step, 0.5 %)``, which comes with a warning naming both
    candidates. With a confirmed sign, a tilt correction that changes the step by
    more than :data:`TILT_NOTE_REL` only adds an informational warning.

    Raises
    ------
    CalibrationError
        Fewer than three volumes, repeated positions only, or collinear stage
        moves (the two-axis fit is undetermined; do not use a single-axis number
        in its place without :func:`estimate_step_single_axis` and its label).
    """
    pos = np.asarray(stage_xy_um, dtype=np.float64)
    if pos.ndim != 2 or pos.shape[1] != 2:
        raise CalibrationError("stage_xy_um must have shape (n, 2)")
    n = pos.shape[0]
    if len(shifts) != n - 1:
        raise CalibrationError(
            f"{n} stage positions need {n - 1} shifts, got {len(shifts)}"
        )
    if n < 3:
        raise CalibrationError("need at least 3 volumes (reference and 2 moves)")
    rel = pos - pos[0]
    sv = np.linalg.svd(rel - rel.mean(axis=0), compute_uv=False)
    if sv[0] <= 0 or sv[1] < min_axis_ratio * sv[0]:
        raise CalibrationError(
            "the stage moves are collinear (or all at one position): the two-axis "
            "fit needs moves along two different directions"
        )

    y = np.zeros((n, 3))
    se = np.zeros((n, 3))
    for i, s in enumerate(shifts, start=1):
        y[i] = (s.dk, s.du, s.dv)
        se[i] = (s.se_dk, s.se_du, s.se_dv)
    eff = np.sqrt(np.nan_to_num(se[1:], nan=1.0) ** 2 + shift_floor_px**2)
    se[1:] = eff
    se[0] = np.median(eff, axis=0)
    w_all = 1.0 / se**2
    design = np.column_stack([rel, np.ones(n)])

    betas = []
    covs = []
    resid = np.zeros((n, 3))
    chi2_red = []
    dof_all = n - 3
    for j in range(3):
        beta, cov, res, chi2, dof = _wls(design, y[:, j], w_all[:, j])
        scale = max(1.0, chi2 / dof) if dof >= 1 else 1.0
        betas.append(beta)
        covs.append(cov[:2, :2] * scale)
        resid[:, j] = res
        chi2_red.append(chi2 / dof if dof >= 1 else float("nan"))
    m = np.array([b[:2] for b in betas])  # rows k, u, v; columns X, Y

    d0 = _derive(m, geometry, apply_tilt_correction)
    # the same step without the tilt correction and with the opposite row sign
    step_raw = _derive(m, geometry, False).step
    opposite = dataclasses.replace(geometry, row_sign=-geometry.row_sign)
    step_opp = _derive(m, opposite, apply_tilt_correction).step
    sign_effect = abs(step_opp - d0.step) / d0.step

    # numerical Jacobian of (step, step_pixel_ref, p_meas) w.r.t. the 6 entries of M
    cov6 = np.zeros((6, 6))
    for j in range(3):
        cov6[2 * j : 2 * j + 2, 2 * j : 2 * j + 2] = covs[j]
    h = 1e-5 * float(np.max(np.abs(m)))
    jac = np.zeros((3, 6))
    flat = m.ravel()
    for c in range(6):
        up = flat.copy()
        dn = flat.copy()
        up[c] += h
        dn[c] -= h
        a = _derive(up.reshape(3, 2), geometry, apply_tilt_correction)
        b = _derive(dn.reshape(3, 2), geometry, apply_tilt_correction)
        jac[:, c] = (
            np.array([a.step, a.step_pixel_ref, a.p_meas])
            - np.array([b.step, b.step_pixel_ref, b.p_meas])
        ) / (2.0 * h)
    var = np.einsum("ic,cd,id->i", jac, cov6, jac)
    se_step, se_step_pix, se_p = (float(v) for v in np.sqrt(np.maximum(var, 0.0)))

    sign_matters = bool(
        not geometry.row_sign_confirmed
        and sign_effect > max(3.0 * se_step / d0.step, 0.005)
    )
    tol = max(consistency_sigma * se_step, consistency_floor_rel * nominal_step_um)
    consistent = abs(d0.step - nominal_step_um) <= tol

    # tilt of the stage plane: row shift per um of stage move
    drift = float(np.linalg.norm(m[1]))
    tilt_deg = math.degrees(math.atan(drift * geometry.pixel_um * geometry.sin_theta))

    # drift check from repeated stage positions (the reference counts)
    disagree = float("nan")
    for i in range(n):
        for j in range(i + 1, n):
            if np.linalg.norm(pos[i] - pos[j]) <= repeat_tol_um:
                dd = float(np.max(np.abs(y[i] - y[j])))
                disagree = dd if math.isnan(disagree) else max(disagree, dd)

    if dof_all >= 1:
        rms_k = math.sqrt(float(np.sum(resid[:, 0] ** 2)) / dof_all)
        rms_px = math.sqrt(float(np.sum(resid[:, 1:] ** 2)) / (2 * dof_all))
    else:
        rms_k = rms_px = float("nan")

    warns: list[str] = []
    if dof_all < 1:
        warns.append(
            "Only three volumes: the fit has no redundancy, so the uncertainty "
            "cannot see scatter beyond the bead error."
        )
    low = [i for i, s in enumerate(shifts, start=1) if s.n_beads < min_beads_warn]
    if low:
        warns.append(
            f"Few matched beads (under {min_beads_warn}) in volume(s) "
            + ", ".join(str(i) for i in low)
            + "; those shifts are poorly determined."
        )
    big = [
        f"{name} {v:.1f}"
        for name, v in zip(("dk", "du", "dv"), chi2_red, strict=True)
        if v == v and v > chi2_warn
    ]
    if big:
        warns.append(
            "The shifts scatter around the fitted plane by more than the bead "
            f"error allows (reduced chi2: {', '.join(big)}); suspect stage "
            "readback, backlash, drift or a bad bead match. The uncertainty was "
            "widened accordingly."
        )
    if rms_px == rms_px and (rms_k > residual_warn_px or rms_px > residual_warn_px):
        warns.append(
            f"Large fit residual (rms {rms_k:.2f} planes, {rms_px:.2f} px); the "
            "result is unreliable."
        )
    p_off = d0.p_meas / geometry.pixel_um - 1.0
    if abs(p_off) > pixel_warn_rel:
        warns.append(
            f"The camera pixel measured with the stage ruler is {100 * p_off:+.1f} % "
            f"off {geometry.pixel_um} um: a stage scale error, a wrong pixel size "
            "or a bad fit. The step from the stage ruler is unreliable by about "
            "that amount; step_um_pixel_ref is not affected by the stage scale."
        )
    if abs(d0.orth_deg - 90.0) > orth_warn_deg:
        warns.append(
            f"The measured scan and column axes are {d0.orth_deg:.1f} deg apart in "
            "the sample (90 expected): the stage axes are not orthogonal or the "
            "bead matching is wrong."
        )
    dis = [
        i
        for i, s in enumerate(shifts, start=1)
        if abs(s.dk_disagreement) > max(0.3, 4.0 * s.se_dk)
    ]
    if dis:
        warns.append(
            "The plane shift from the kv and ku projections disagrees in volume(s) "
            + ", ".join(str(i) for i in dis)
            + "."
        )
    amb = [i for i, s in enumerate(shifts, start=1) if s.vote_ratio > 0.6]
    if amb:
        warns.append(
            "The coarse bead match was ambiguous (runner-up vote above 60 % of the "
            "winner) in volume(s) " + ", ".join(str(i) for i in amb) + "."
        )
    if disagree == disagree and disagree > residual_warn_px:
        warns.append(
            f"A return to the same stage position shifts the pattern by "
            f"{disagree:.2f} (planes or px): drift or backlash between volumes."
        )
    if tilt_deg > 2.0:
        warns.append(
            f"The stage plane is tilted by about {tilt_deg:.1f} deg against the "
            "image plane; the tilt correction was applied "
            f"({'yes' if apply_tilt_correction else 'no'})."
        )
    if sign_matters:
        warns.append(
            "The stage plane is tilted along the scan axis and the result depends "
            "on a sign that has not been confirmed on this microscope (whether the "
            "camera rows run the same way as the galvo sweep). The two candidates "
            f"are {d0.step / float(deg_per_plane):.2f} and "
            f"{step_opp / float(deg_per_plane):.2f} um/deg. Reduce the tilt (level "
            "the sample) or confirm the sign."
        )
    correction_rel = abs(d0.step - step_raw) / d0.step
    if geometry.row_sign_confirmed and correction_rel > TILT_NOTE_REL:
        warns.append(
            f"For information: the stage plane is tilted by {tilt_deg:.2f} deg and "
            f"the tilt correction changes the step by {100 * correction_rel:.2f} %; "
            "level the sample to make the result independent of this correction. "
            "If this camera were mounted mirrored the result would be "
            f"{step_opp / float(deg_per_plane):.2f} um/deg."
        )
    if se_step > se_warn_rel * d0.step:
        warns.append(
            f"The statistical uncertainty of the step is {100 * se_step / d0.step:.1f}"
            f" % (above {100 * se_warn_rel:.0f} %): use larger moves or more beads."
        )

    deg = float(deg_per_plane)
    return CalibrationFit(
        step_um=d0.step,
        step_se_um=se_step,
        slope_um_per_deg=d0.step / deg,
        slope_se_um_per_deg=se_step / deg,
        pixel_um_measured=d0.p_meas,
        pixel_um_measured_se=se_p,
        step_um_pixel_ref=d0.step_pixel_ref,
        step_se_um_pixel_ref=se_step_pix,
        slope_um_per_deg_pixel_ref=d0.step_pixel_ref / deg,
        slope_se_um_per_deg_pixel_ref=se_step_pix / deg,
        scan_axis_to_stage_x_deg=d0.scan_x_deg,
        stage_rotation_deg=d0.rotation_deg,
        axes_orthogonality_deg=d0.orth_deg,
        stage_handedness=d0.handedness,
        row_drift_per_um=drift,
        stage_tilt_deg=tilt_deg,
        residual_rms_planes=rms_k,
        residual_rms_px=rms_px,
        residuals=tuple((float(r[0]), float(r[1]), float(r[2])) for r in resid),
        reduced_chi2=(chi2_red[0], chi2_red[1], chi2_red[2]),
        repeat_position_disagreement=disagree,
        n_moves=n - 1,
        n_volumes=n,
        ratio_to_nominal=d0.step / nominal_step_um,
        ratio_se=se_step / nominal_step_um,
        nominal_step_um=float(nominal_step_um),
        deg_per_plane=deg,
        nominal_consistent=bool(consistent),
        tilt_correction_applied=bool(apply_tilt_correction),
        matrix=(
            (float(m[0, 0]), float(m[0, 1])),
            (float(m[1, 0]), float(m[1, 1])),
            (float(m[2, 0]), float(m[2, 1])),
        ),
        stage_xy_um=tuple((float(a), float(b)) for a, b in pos),
        geometry=geometry,
        warnings=tuple(warns),
        step_um_no_tilt_correction=step_raw,
        step_um_opposite_row_sign=step_opp,
        tilt_sign_effect_rel=sign_effect,
        tilt_sign_matters=sign_matters,
    )


def fit_single_move(
    stage_xy_um: NDArray[Any] | Sequence[Sequence[float]],
    shifts: Sequence[ShiftEstimate],
    *,
    deg_per_plane: float,
    nominal_step_um: float,
    geometry: Geometry = Geometry(),  # noqa: B008
    shift_floor_px: float = 0.005,
    repeat_tol_um: float = 0.5,
    consistency_sigma: float = 3.0,
    consistency_floor_rel: float = 0.005,
    min_planes: float = SINGLE_MOVE_MIN_PLANES,
    min_scan_fraction: float = 0.5,
    min_beads_warn: int = 10,
    residual_warn_px: float = 0.3,
    se_warn_rel: float = 0.01,
) -> CalibrationFit:
    """Fit the slice step and slope from ONE stage move (the labelled fallback).

    The volumes are the reference (row 0), one volume after a stage move of known
    length along the scan axis and, optionally, volumes back at the start. The step
    is that of :func:`estimate_step_single_axis` (``D**2 = Dx**2 + Dy**2 + Dz**2``
    gives ``|Dy|``, then ``step = (Dy - s p cos(theta) du) / dk``) with ``D`` the
    distance *read back* of the moved volume. It needs the camera pixel and does
    not check the scan-axis angle, the orthogonality of the stage axes or the stage
    scale, which the full mode (:func:`fit_calibration`) does: the result says so
    (:data:`SINGLE_MOVE_NOTE`, ``mode``) and the fields only the full mode
    measures are NaN.

    **The uncertainty is statistical only**: the shift errors of the moved volume
    (each widened by ``shift_floor_px``) propagated through the step by central
    differences. It excludes the stage scale, which moves the step one for one.

    Parameters
    ----------
    stage_xy_um : array_like
        ``(n, 2)`` stage positions *read back* in um, the reference first, ``n >= 2``.
    shifts : sequence of ShiftEstimate
        ``n - 1`` entries, the shift of volume ``i + 1`` against the reference.
    deg_per_plane : float
        Galvo angle per plane (deg); the slope is ``step / deg_per_plane``.
    nominal_step_um : float
        Nominal step (um per plane): fixes the sign of ``Dy`` and the ratio.
    geometry : Geometry, optional
        Camera pixel, sheet angle and row sign.
    shift_floor_px : float, optional
        Error added in quadrature to every shift error (planes or pixels).
    repeat_tol_um : float, optional
        A volume within this distance of the reference counts as a return to it.
    consistency_sigma, consistency_floor_rel : float, optional
        ``nominal_consistent`` is ``|step - nominal| <= max(k se, f nominal)``.
    min_planes : float, optional
        Warn when the move shifts the beads by fewer planes than this.
    min_scan_fraction : float, optional
        Warn when less of the move than this was along the scan axis.
    min_beads_warn : int, optional
        Warn when the moved volume matched fewer beads than this.
    residual_warn_px : float, optional
        Warn when a return volume differs from the reference by more than this.
    se_warn_rel : float, optional
        Warn when the relative statistical error of the step exceeds this.

    Returns
    -------
    CalibrationFit
        With ``mode == SINGLE_MOVE_MODE``.

    Raises
    ------
    CalibrationError
        Fewer than two volumes, no move, more than one moved volume, or a move that
        did not shift the beads by at least one plane (it was not along the scan
        axis).
    """
    pos = np.asarray(stage_xy_um, dtype=np.float64)
    if pos.ndim != 2 or pos.shape[1] != 2:
        raise CalibrationError("stage_xy_um must have shape (n, 2)")
    n = pos.shape[0]
    if len(shifts) != n - 1:
        raise CalibrationError(
            f"{n} stage positions need {n - 1} shifts, got {len(shifts)}"
        )
    if n < 2:
        raise CalibrationError("need at least 2 volumes (reference and the move)")
    dist = np.linalg.norm(pos - pos[0], axis=1)
    j = int(np.argmax(dist))
    d_um = float(dist[j])
    if d_um <= repeat_tol_um:
        raise CalibrationError(
            f"the stage did not move (the farthest volume is {d_um:.2f} um from the "
            f"reference, at most {repeat_tol_um:g} um counts as no move)"
        )
    for i in range(1, n):
        if i != j and dist[i] > repeat_tol_um:
            raise CalibrationError(
                "a single-move run has one moved volume and the others back at the "
                f"start, but volume {i} is {float(dist[i]):.2f} um from the "
                f"reference (more than {repeat_tol_um:g} um) as well as volume {j}"
            )

    s = shifts[j - 1]
    dk, du, dv = float(s.dk), float(s.du), float(s.dv)
    if abs(dk) < 1.0:
        raise CalibrationError(
            f"the move of {d_um:.1f} um shifted the beads by only {abs(dk):.2f} "
            "planes: it did not run through the light sheet, so the move axis is "
            "not the scan axis"
        )

    def step_of(
        a: float, b: float, c: float, geom: Geometry = geometry, fix: bool = True
    ) -> float:
        return _single_axis_step(
            d_um, a, b, c, nominal_step_um=nominal_step_um, geometry=geom, tilt_fix=fix
        )

    step = step_of(dk, du, dv)
    step_raw = step_of(dk, du, dv, fix=False)
    opposite = dataclasses.replace(geometry, row_sign=-geometry.row_sign)
    step_opp = step_of(dk, du, dv, geom=opposite)
    sign_effect = abs(step_opp - step) / step

    errs = np.sqrt(
        np.nan_to_num(np.array([s.se_dk, s.se_du, s.se_dv], dtype=np.float64), nan=1.0)
        ** 2
        + shift_floor_px**2
    )
    var = 0.0
    x0 = (dk, du, dv)
    h = 1e-3
    for c in range(3):
        up = [x0[0], x0[1], x0[2]]
        dn = [x0[0], x0[1], x0[2]]
        up[c] += h
        dn[c] -= h
        grad = (step_of(up[0], up[1], up[2]) - step_of(dn[0], dn[1], dn[2])) / (2.0 * h)
        var += (grad * float(errs[c])) ** 2
    se_step = math.sqrt(var)

    sign_matters = bool(
        not geometry.row_sign_confirmed
        and sign_effect > max(3.0 * se_step / step, 0.005)
    )
    tol = max(consistency_sigma * se_step, consistency_floor_rel * nominal_step_um)
    consistent = abs(step - nominal_step_um) <= tol

    # tilt of the stage plane: row shift per um of stage move
    drift = abs(du) / d_um
    tilt_deg = math.degrees(math.atan(drift * geometry.pixel_um * geometry.sin_theta))
    # the part of the move along the scan axis (the rest went along the columns, the
    # rows or the light sheet's depth)
    dy_fraction = (
        math.sqrt(
            max(
                d_um**2
                - (geometry.pixel_um * dv) ** 2
                - (geometry.pixel_um * geometry.sin_theta * du) ** 2,
                0.0,
            )
        )
        / d_um
    )

    # drift check from volumes at the start position (the reference counts)
    y = np.zeros((n, 3))
    for i, sh in enumerate(shifts, start=1):
        y[i] = (sh.dk, sh.du, sh.dv)
    disagree = float("nan")
    for a in range(n):
        for b in range(a + 1, n):
            if np.linalg.norm(pos[a] - pos[b]) <= repeat_tol_um:
                dd = float(np.max(np.abs(y[a] - y[b])))
                disagree = dd if math.isnan(disagree) else max(disagree, dd)

    warns: list[str] = [SINGLE_MOVE_NOTE]
    if abs(dk) < min_planes:
        warns.append(
            f"The move shifted the beads by only {abs(dk):.1f} planes; bead "
            f"localisation then costs about {100 * 0.1 / abs(dk):.0f} % of the "
            "step. Use a larger move."
        )
    if dy_fraction < min_scan_fraction:
        warns.append(
            f"Only {100 * dy_fraction:.0f} % of the move was along the scan axis "
            "(the rest shifted the beads along the columns or the rows)."
        )
    if s.n_beads < min_beads_warn:
        warns.append(
            f"Few matched beads (under {min_beads_warn}) in volume {j}; its shift "
            "is poorly determined."
        )
    if abs(s.dk_disagreement) > max(0.3, 4.0 * s.se_dk):
        warns.append(
            f"The plane shift from the kv and ku projections disagrees in volume {j}."
        )
    if s.vote_ratio > 0.6:
        warns.append(
            "The coarse bead match was ambiguous (runner-up vote above 60 % of the "
            f"winner) in volume {j}."
        )
    if disagree != disagree:
        warns.append(
            "There is no volume back at the start position: drift between volumes "
            "was not checked."
        )
    elif disagree > residual_warn_px:
        warns.append(
            f"A return to the same stage position shifts the pattern by "
            f"{disagree:.2f} (planes or px): drift or backlash between volumes."
        )
    if tilt_deg > 2.0:
        warns.append(
            f"The stage plane is tilted by about {tilt_deg:.1f} deg against the "
            "image plane; the tilt correction was applied (yes)."
        )
    if sign_matters:
        warns.append(
            "The stage plane is tilted along the scan axis and the result depends "
            "on a sign that has not been confirmed on this microscope (whether the "
            "camera rows run the same way as the galvo sweep). The two candidates "
            f"are {step / float(deg_per_plane):.2f} and "
            f"{step_opp / float(deg_per_plane):.2f} um/deg. Reduce the tilt (level "
            "the sample) or confirm the sign."
        )
    if se_step > se_warn_rel * step:
        warns.append(
            f"The statistical uncertainty of the step is {100 * se_step / step:.1f}"
            f" % (above {100 * se_warn_rel:.0f} %): use a larger move or more beads."
        )

    deg = float(deg_per_plane)
    nan = math.nan
    return CalibrationFit(
        step_um=step,
        step_se_um=se_step,
        slope_um_per_deg=step / deg,
        slope_se_um_per_deg=se_step / deg,
        pixel_um_measured=nan,
        pixel_um_measured_se=nan,
        step_um_pixel_ref=nan,
        step_se_um_pixel_ref=nan,
        slope_um_per_deg_pixel_ref=nan,
        slope_se_um_per_deg_pixel_ref=nan,
        scan_axis_to_stage_x_deg=nan,
        stage_rotation_deg=nan,
        axes_orthogonality_deg=nan,
        stage_handedness=0,
        row_drift_per_um=drift,
        stage_tilt_deg=tilt_deg,
        residual_rms_planes=nan,
        residual_rms_px=nan,
        residuals=tuple((nan, nan, nan) for _ in range(n)),
        reduced_chi2=(nan, nan, nan),
        repeat_position_disagreement=disagree,
        n_moves=n - 1,
        n_volumes=n,
        ratio_to_nominal=step / nominal_step_um,
        ratio_se=se_step / nominal_step_um,
        nominal_step_um=float(nominal_step_um),
        deg_per_plane=deg,
        nominal_consistent=bool(consistent),
        tilt_correction_applied=True,
        matrix=((nan, nan), (nan, nan), (nan, nan)),
        stage_xy_um=tuple((float(a), float(b)) for a, b in pos),
        geometry=geometry,
        warnings=tuple(warns),
        step_um_no_tilt_correction=step_raw,
        step_um_opposite_row_sign=step_opp,
        tilt_sign_effect_rel=sign_effect,
        tilt_sign_matters=sign_matters,
        mode=SINGLE_MOVE_MODE,
    )


# --------------------------------------------------------------------------- #
# JSON helpers
# --------------------------------------------------------------------------- #


def _jsonable(obj: Any) -> Any:
    if isinstance(obj, np.ndarray):
        return _jsonable(obj.tolist())
    if isinstance(obj, tuple | list):
        return [_jsonable(v) for v in obj]
    if isinstance(obj, np.bool_ | bool):
        return bool(obj)
    if isinstance(obj, np.integer | int):
        return int(obj)
    if isinstance(obj, np.floating | float):
        return float(obj)
    if dataclasses.is_dataclass(obj):
        return {
            f.name: _jsonable(getattr(obj, f.name)) for f in dataclasses.fields(obj)
        }
    return obj


def strict_json(obj: Any) -> Any:
    """Copy of a JSON-ready structure with every non-finite float replaced by None.

    ``json.dumps(..., allow_nan=False)`` accepts the result: no ``NaN`` or
    ``Infinity`` token ever reaches a file (they are not JSON; jq, MATLAB and
    JavaScript cannot read them). Dicts, lists and tuples are walked; numpy
    scalars and arrays are converted.
    """
    if isinstance(obj, dict):
        return {k: strict_json(v) for k, v in obj.items()}
    if isinstance(obj, np.ndarray):
        return strict_json(obj.tolist())
    if isinstance(obj, tuple | list):
        return [strict_json(v) for v in obj]
    if isinstance(obj, np.floating):
        obj = float(obj)
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    return obj


def to_json_dict(obj: Any) -> dict[str, Any]:
    """Plain dict (floats, ints, strings, lists) of a result dataclass.

    Works for :class:`ShiftEstimate`, :class:`CalibrationFit`, :class:`Geometry`
    and :class:`SingleAxisEstimate`; ``json.dumps(..., allow_nan=False)`` accepts
    the result: NaN and infinities are written as ``None`` (``null``), and
    :func:`from_json_dict` reads them back as NaN.
    """
    d = strict_json(_jsonable(obj))
    if not isinstance(d, dict):
        raise TypeError(f"cannot convert {type(obj).__name__} to a JSON dict")
    return d


def _tuplify(v: Any) -> Any:
    """Lists to tuples; ``None`` (a written NaN) back to NaN."""
    if isinstance(v, list):
        return tuple(_tuplify(x) for x in v)
    if v is None:
        return math.nan
    return v


def from_json_dict(cls: type, data: dict[str, Any]) -> Any:
    """Rebuild a result dataclass written by :func:`to_json_dict`.

    A field absent from ``data`` takes the dataclass default (a file written before
    the field existed still loads); ``null`` reads back as NaN.
    """
    if not dataclasses.is_dataclass(cls):
        raise TypeError(f"{cls!r} is not a dataclass")
    kwargs: dict[str, Any] = {}
    for f in dataclasses.fields(cls):
        if f.name not in data and (
            f.default is not dataclasses.MISSING
            or f.default_factory is not dataclasses.MISSING
        ):
            continue
        v = data[f.name]
        if f.name == "geometry":
            v = Geometry(**v)
        else:
            v = _tuplify(v)
        kwargs[f.name] = v
    return cls(**kwargs)
