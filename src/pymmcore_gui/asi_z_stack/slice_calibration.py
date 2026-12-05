"""The galvo slice slope (um of sample z per degree of mirror angle).

One persisted setting, ``Settings.galvo.slice_calibration``, holds the slope and
where it came from. Every use (the engine, the Stage Control galvo group, the
Live offset log) reads it through :func:`slice_slope_um_per_deg` (or, to keep the
slope and its provenance from one read, :func:`effective_slope` on a record from
:func:`slice_calibration`) at the moment it needs it, so an accepted calibration
takes effect without a restart. The default is the nominal slope, marked
"nominal, never measured".

A slope is valid only if it is plausible (see
:func:`~pymmcore_gui._settings.plausible_slice_slope`: a real number, finite,
within ``SLICE_SLOPE_PLAUSIBLE_FACTOR`` of the nominal one). A stored slope that
is not degrades to the nominal one at use, with a warning; saving one is refused.
"""

from __future__ import annotations

import logging
import math
import numbers
from typing import Any

from pymmcore_gui._settings import (
    NOMINAL_SLICE_METHOD,
    NOMINAL_SLICE_SLOPE_UM_PER_DEG,
    SLICE_SLOPE_PLAUSIBLE_FACTOR,
    Settings,
    SliceCalibrationV1,
    plausible_slice_slope,
)

logger = logging.getLogger(__name__)

UNKNOWN_SLICE_METHOD = "unknown (slope set without provenance)"
"""Method reported for a stored slope other than the nominal one that carries
the nominal method (a hand-edited file): it is used, but was never measured
as far as the record knows, and is not nominal either."""

# Bad stored slopes already warned about, so a bad value logs once, not on
# every read.
_WARNED: set[str] = set()


def valid_uncertainty(value: Any) -> float | None:
    """Return *value* as a float if it is a usable uncertainty, else None.

    Usable: a real number (not ``bool``), finite and >= 0. Never raises.
    """
    if not isinstance(value, numbers.Real) or isinstance(value, bool):
        return None
    try:
        unc = float(value)
    except (OverflowError, ValueError, TypeError):
        return None
    return unc if math.isfinite(unc) and unc >= 0 else None


def effective_slope(cal: SliceCalibrationV1) -> tuple[float, bool]:
    """Return the slope to use for *cal* and whether its stored value was used.

    A pure function of *cal* (it reads no setting), so a slope and the provenance
    recorded with it can come from the same record.

    Parameters
    ----------
    cal : SliceCalibrationV1
        The calibration record.

    Returns
    -------
    tuple[float, bool]
        ``(slope, used_stored)``: the stored slope and True if it is plausible;
        else the nominal slope and False (with a warning, once per bad value,
        naming the stored value).
    """
    value = cal.slope_um_per_deg
    slope = plausible_slice_slope(value)
    if slope is not None:
        return slope, True
    key = repr(value)
    if key not in _WARNED:
        _WARNED.add(key)
        logger.warning(
            "Stored galvo slice slope %r is not a finite number within %gx of "
            "the nominal slope; using the nominal %s um/deg",
            value,
            SLICE_SLOPE_PLAUSIBLE_FACTOR,
            NOMINAL_SLICE_SLOPE_UM_PER_DEG,
        )
    return NOMINAL_SLICE_SLOPE_UM_PER_DEG, False


def _contradicts_nominal_method(cal: SliceCalibrationV1) -> bool:
    """True if *cal* has the nominal method but a slope other than the nominal one."""
    return (
        cal.method == NOMINAL_SLICE_METHOD
        and plausible_slice_slope(cal.slope_um_per_deg)
        != NOMINAL_SLICE_SLOPE_UM_PER_DEG
    )


def reported_method(cal: SliceCalibrationV1, used_stored: bool) -> str:
    """Return the method to report with the :func:`effective_slope` of *cal*.

    Parameters
    ----------
    cal : SliceCalibrationV1
        The calibration record the slope came from.
    used_stored : bool
        The second value of :func:`effective_slope` of *cal*.

    Returns
    -------
    str
        The nominal method if the stored slope was not used;
        ``UNKNOWN_SLICE_METHOD`` if a slope other than the nominal one carries
        the nominal method; else the stored method.
    """
    if not used_stored:
        return NOMINAL_SLICE_METHOD
    if _contradicts_nominal_method(cal):
        return UNKNOWN_SLICE_METHOD
    return cal.method


def slice_slope_um_per_deg() -> float:
    """Return the galvo slice slope in um per degree.

    Returns
    -------
    float
        The stored slope; the nominal slope (with a warning, once per bad value)
        if the stored value is not plausible (see :func:`effective_slope`).
    """
    return effective_slope(Settings.instance().galvo.slice_calibration)[0]


def slice_calibration() -> SliceCalibrationV1:
    """Return a copy of the stored slice calibration record."""
    return Settings.instance().galvo.slice_calibration.model_copy()


def is_nominal() -> bool:
    """Return True if the slope in use is the nominal one, never measured."""
    cal = Settings.instance().galvo.slice_calibration
    slope, used_stored = effective_slope(cal)
    return not used_stored or (
        cal.method == NOMINAL_SLICE_METHOD and slope == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    )


def _describe(cal: SliceCalibrationV1) -> str:
    unc = (
        ""
        if cal.uncertainty_um_per_deg is None
        else f" +/- {cal.uncertainty_um_per_deg}"
    )
    return (
        f"{cal.slope_um_per_deg}{unc} um/deg ({cal.method}; "
        f"measured_at={cal.measured_at or 'never'})"
    )


def _is_valid(cal: SliceCalibrationV1) -> bool:
    unc = cal.uncertainty_um_per_deg
    if unc is not None and valid_uncertainty(unc) is None:
        return False
    if plausible_slice_slope(cal.slope_um_per_deg) is None:
        return False
    return not _contradicts_nominal_method(cal)


def save_slice_calibration(cal: SliceCalibrationV1) -> bool:
    """Store *cal* as the slice calibration and write the settings file.

    Never raises. A record with a slope that is not plausible (a real number,
    finite, within ``SLICE_SLOPE_PLAUSIBLE_FACTOR`` of the nominal slope), an
    uncertainty that is neither ``None`` nor a finite number >= 0, or a slope
    other than the nominal one with the nominal method, is refused and nothing
    changes. The slope and uncertainty are stored as plain floats (a numpy
    scalar could not be written to the settings file).

    Parameters
    ----------
    cal : SliceCalibrationV1
        The record to store.

    Returns
    -------
    bool
        True if it was stored.
    """
    try:
        if not _is_valid(cal):
            logger.warning("Not saving an invalid galvo slice calibration: %r", cal)
            return False
        new = cal.model_copy(
            update={
                "slope_um_per_deg": plausible_slice_slope(cal.slope_um_per_deg),
                "uncertainty_um_per_deg": valid_uncertainty(cal.uncertainty_um_per_deg),
            }
        )
        settings = Settings.instance()
        old = settings.galvo.slice_calibration
        settings.galvo.slice_calibration = new
        settings.flush()
        logger.info(
            "Galvo slice calibration changed: %s -> %s", _describe(old), _describe(new)
        )
        return True
    except Exception as e:
        logger.warning("Could not save the galvo slice calibration: %r", e)
        return False


def reset_slice_calibration() -> bool:
    """Put the nominal, never measured, slice calibration back.

    Returns
    -------
    bool
        True if it was stored.
    """
    return save_slice_calibration(SliceCalibrationV1())
