"""Synthetic oblique-plane bead volumes for tests and estimator studies.

A bead sits at a sample position ``(x, y, z)`` (um). With the camera pixel ``p``,
light-sheet angle ``theta`` and true galvo step ``step`` the raw voxel of that
bead is ``v = x / p``, ``u = z / (p sin(theta))``,
``k = (y - s u p cos(theta)) / step`` (see the analysis module) with ``s`` the
``row_sign`` argument: ``+1`` when camera rows and the galvo sweep run the same
way, ``-1`` (the default, as on the real rig) when they run opposite ways. It
describes the simulated rig and is independent of ``Geometry.row_sign``, the
sign the analysis assumes.
Moving the stage displaces every bead by a lab vector built from the stage move
by :func:`stage_displacement` (rotation ``phi`` against the sample axes, optional
mirror, tilt of the stage plane).

:func:`make_bead_field` makes bead positions (coverslip beads or beads spread in
depth), :func:`render_volume` renders a ``uint16`` volume ``(planes, rows, cols)``
with Gaussian beads in local windows, background and read noise, and
:func:`simulate_run` renders a whole reference-plus-moves experiment and reduces
each volume to its projections.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from pymmcore_gui.galvo_calibration.analysis import (
    Geometry,
    ProjectionAccumulator,
    VolumeProjections,
)

if TYPE_CHECKING:
    from collections.abc import Sequence

    from numpy.typing import NDArray

__all__ = [
    "FWHM_PX",
    "BeadField",
    "make_bead_field",
    "render_volume",
    "sample_amplitudes",
    "simulate_run",
    "stage_displacement",
]

#: Bead FWHM in (planes, rows, columns), measured on the July bead volume.
FWHM_PX: tuple[float, float, float] = (4.2, 5.4, 4.2)
_FWHM_TO_SIGMA = 1.0 / (2.0 * math.sqrt(2.0 * math.log(2.0)))


@dataclass(frozen=True, eq=False)
class BeadField:
    """Bead positions ``xyz_um`` (n, 3) in sample coordinates and peak ADU."""

    xyz_um: NDArray[np.float64]
    amplitude: NDArray[np.float64]


def sample_amplitudes(
    n: int,
    rng: np.random.Generator,
    *,
    median: float = 270.0,
    sigma_log: float = 0.68,
    low: float = 40.0,
    high: float = 3300.0,
) -> NDArray[np.float64]:
    """Bead peak heights above background (ADU), log-normal.

    The defaults reproduce the measured 5/50/95 percentiles of about 113/270/1020
    ADU of the July bead volume, clipped to ``[low, high]``.
    """
    amp = median * np.exp(sigma_log * rng.standard_normal(n))
    return np.clip(amp, low, high)


def make_bead_field(
    n_in_view: int,
    *,
    n_planes: int,
    rows: int,
    cols: int,
    true_step_um: float,
    rng: np.random.Generator,
    geometry: Geometry = Geometry(),  # noqa: B008
    kind: str = "coverslip",
    margin_um: float = 30.0,
    coverslip_sd_um: float = 1.0,
    coverslip_tilt_deg: float = 0.0,
    tilt_azimuth_deg: float = 20.0,
    depth_margin_px: float = 10.0,
    amplitudes: NDArray[np.float64] | None = None,
    row_sign: int = -1,
) -> BeadField:
    """Random beads, about ``n_in_view`` of them inside the reference volume.

    The field is generated over the volume plus ``margin_um`` on each side in x
    and y so that stage moves bring beads in as well as out. ``kind`` is
    ``"coverslip"`` (all beads at one depth ``z0`` mid-way down the rows, with
    Gaussian spread ``coverslip_sd_um`` and an optional tilt of the coverslip
    against the image plane, ``coverslip_tilt_deg`` toward ``tilt_azimuth_deg``)
    or ``"depth"`` (beads spread uniformly over all rows).
    """
    p = geometry.pixel_um
    s_t, c_t = geometry.sin_theta, geometry.cos_theta
    width = cols * p
    length = n_planes * true_step_um
    area_ext = (width + 2 * margin_um) * (length + 2 * margin_um)
    n_total = max(1, round(n_in_view * area_ext / (width * length)))
    # generate in (x, k, u) space, convert to sample coordinates
    x = rng.uniform(-margin_um, width + margin_um, n_total)
    k = rng.uniform(
        -margin_um / true_step_um, n_planes + margin_um / true_step_um, n_total
    )
    if kind == "coverslip":
        z0 = 0.5 * rows * p * s_t
        z = z0 + coverslip_sd_um * rng.standard_normal(n_total)
        if coverslip_tilt_deg:
            az = math.radians(tilt_azimuth_deg)
            yc = 0.5 * length
            y_rough = k * true_step_um
            z = z + math.tan(math.radians(coverslip_tilt_deg)) * (
                math.cos(az) * (x - 0.5 * width) + math.sin(az) * (y_rough - yc)
            )
    elif kind == "depth":
        u = rng.uniform(-depth_margin_px, rows + depth_margin_px, n_total)
        z = u * p * s_t
    else:
        raise ValueError(f"unknown bead field kind: {kind!r}")
    u_bead = z / (p * s_t)
    y = k * true_step_um + row_sign * u_bead * p * c_t
    amp = sample_amplitudes(n_total, rng) if amplitudes is None else amplitudes
    return BeadField(xyz_um=np.column_stack([x, y, z]), amplitude=np.asarray(amp))


def stage_displacement(
    stage_xy_um: Sequence[float],
    *,
    phi_deg: float = 0.0,
    mirror: bool = False,
    tilt_deg: float = 0.0,
    tilt_azimuth_deg: float = 30.0,
) -> NDArray[np.float64]:
    """Lab displacement ``(Dx, Dy, Dz)`` of the sample for a stage move ``(X, Y)``.

    The stage axes are orthonormal; they are rotated by ``phi_deg`` against the
    sample ``(x, y)`` axes (``y`` is the scan axis), optionally with the stage Y
    axis mirrored, and the stage plane is tilted by ``tilt_deg`` against the x-y
    plane toward ``tilt_azimuth_deg`` (in the stage frame), which gives a ``Dz``.
    """
    sx = float(stage_xy_um[0])
    sy = float(stage_xy_um[1])
    sy_m = -sy if mirror else sy
    phi = math.radians(phi_deg)
    dx = math.cos(phi) * sx - math.sin(phi) * sy_m
    dy = math.sin(phi) * sx + math.cos(phi) * sy_m
    az = math.radians(tilt_azimuth_deg)
    dz = math.tan(math.radians(tilt_deg)) * (math.cos(az) * sx + math.sin(az) * sy)
    return np.array([dx, dy, dz])


def render_volume(
    field: BeadField,
    *,
    n_planes: int,
    rows: int,
    cols: int,
    true_step_um: float,
    rng: np.random.Generator,
    displacement_um: Sequence[float] | NDArray[np.float64] = (0.0, 0.0, 0.0),
    geometry: Geometry = Geometry(),  # noqa: B008
    fwhm_px: tuple[float, float, float] = FWHM_PX,
    background: float = 100.0,
    noise_sigma: float = 4.45,
    adu_per_photon: float | None = None,
    saturation: float = 4095.0,
    row_sign: int = -1,
) -> NDArray[np.uint16]:
    """Render a ``(n_planes, rows, cols)`` uint16 volume of the bead field.

    ``displacement_um`` is the lab displacement of the sample (see
    :func:`stage_displacement`; this is the actual motion, not the read back).
    Each bead is a Gaussian of the given FWHM (planes, rows, columns) added in a
    local window of 4 sigma half-width. ``adu_per_photon`` set adds Poisson shot
    noise on the bead signal; Gaussian read noise ``noise_sigma`` and the
    ``background`` offset are always added, and the result is clipped to
    ``[0, saturation]``.
    """
    p = geometry.pixel_um
    s_t, c_t = geometry.sin_theta, geometry.cos_theta
    sig = np.array(fwhm_px) * _FWHM_TO_SIGMA
    half = np.ceil(4.0 * sig).astype(int)
    xyz = np.asarray(field.xyz_um) + np.asarray(displacement_um, dtype=np.float64)
    v_c = xyz[:, 0] / p
    u_c = xyz[:, 2] / (p * s_t)
    k_c = (xyz[:, 1] - row_sign * u_c * p * c_t) / true_step_um
    sig_vol: NDArray[np.float32] = np.zeros((n_planes, rows, cols), dtype=np.float32)
    shape = (n_planes, rows, cols)
    for kc, uc, vc, a in zip(k_c, u_c, v_c, field.amplitude, strict=True):
        ranges = []
        for c, h, n in zip((kc, uc, vc), half, shape, strict=True):
            lo = max(math.floor(c) - int(h), 0)
            hi = min(math.floor(c) + int(h) + 2, n)
            ranges.append((lo, hi))
        if any(hi <= lo for lo, hi in ranges):
            continue
        axes = [
            np.exp(-0.5 * ((np.arange(lo, hi) - c) / s) ** 2)
            for (lo, hi), c, s in zip(ranges, (kc, uc, vc), sig, strict=True)
        ]
        win = (
            float(a)
            * axes[0][:, None, None]
            * axes[1][None, :, None]
            * axes[2][None, None, :]
        )
        (k0, k1), (u0, u1), (v0, v1) = ranges
        sig_vol[k0:k1, u0:u1, v0:v1] += win.astype(np.float32)
    if adu_per_photon is not None:
        sig_vol = (
            rng.poisson(np.maximum(sig_vol, 0.0) / adu_per_photon) * adu_per_photon
        ).astype(np.float32)
    vol = sig_vol + np.float32(background)
    vol += np.float32(noise_sigma) * rng.standard_normal(shape, dtype=np.float32)
    out: NDArray[np.uint16] = np.clip(np.rint(vol), 0, saturation).astype(np.uint16)
    return out


def simulate_run(
    field: BeadField,
    stage_positions_um: Sequence[Sequence[float]],
    *,
    n_planes: int,
    rows: int,
    cols: int,
    true_step_um: float,
    rng: np.random.Generator,
    phi_deg: float = 0.0,
    mirror: bool = False,
    tilt_deg: float = 0.0,
    tilt_azimuth_deg: float = 30.0,
    stage_scale: float = 1.0,
    readback_sigma_um: float = 0.0,
    geometry: Geometry = Geometry(),  # noqa: B008
    row_sign: int = -1,
    **render_kwargs: float | None,
) -> tuple[NDArray[np.float64], list[VolumeProjections]]:
    """Render a reference-plus-moves experiment and reduce each volume.

    ``stage_positions_um`` are the commanded positions (the first is the
    reference). The stage really moves ``stage_scale`` times the commanded
    displacement from the reference, plus Gaussian noise ``readback_sigma_um`` per
    axis; the analysis sees the commanded positions as the read back, so both are
    errors of the ruler. Returns ``(commanded_positions, projections)``.
    """
    pos = np.asarray(stage_positions_um, dtype=np.float64)
    projs: list[VolumeProjections] = []
    for i in range(pos.shape[0]):
        rel = (pos[i] - pos[0]) * stage_scale
        if i > 0 and readback_sigma_um > 0:
            rel = rel + readback_sigma_um * rng.standard_normal(2)
        disp = stage_displacement(
            rel,
            phi_deg=phi_deg,
            mirror=mirror,
            tilt_deg=tilt_deg,
            tilt_azimuth_deg=tilt_azimuth_deg,
        )
        vol = render_volume(
            field,
            n_planes=n_planes,
            rows=rows,
            cols=cols,
            true_step_um=true_step_um,
            rng=rng,
            displacement_um=disp,
            geometry=geometry,
            row_sign=row_sign,
            **render_kwargs,  # type: ignore[arg-type]
        )
        acc = ProjectionAccumulator(n_planes, rows, cols)
        for k in range(n_planes):
            acc.add_plane(k, vol[k])
        projs.append(acc.result())
    return pos, projs
