"""Accept a galvo calibration into the persisted slope setting, and undo it.

Everything goes through :mod:`pymmcore_gui.asi_z_stack.slice_calibration`
(``save_slice_calibration``, which refuses an implausible slope and changes
nothing then). :func:`accept` also writes ``accepted.json`` into the run folder
(the new record, the one it replaced and the fit summary), so the calibration
can be put back with :func:`restore_from_file` if an older version of the GUI or
a damaged settings file drops it. When the settings file is really written (not
under tests or ``MMGUI_NO_SETTINGS``), the file is re-read after the save to
confirm the record is there.

No Qt. Nothing here raises: every outcome is an :class:`AcceptOutcome`. The
caller (the panel) refuses while an acquisition runs if it does not pass the
core, and refreshes every galvo control after a change.
"""

from __future__ import annotations

import json
import logging
import os
import time
import warnings
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import TYPE_CHECKING, Any

import pymmcore_gui
from pymmcore_gui import _settings
from pymmcore_gui._settings import (
    NOMINAL_SLICE_METHOD,
    NOMINAL_SLICE_SLOPE_UM_PER_DEG,
    SLICE_SLOPE_PLAUSIBLE_FACTOR,
    SliceCalibrationV1,
)
from pymmcore_gui.asi_z_stack.slice_calibration import (
    effective_slope,
    reported_method,
    save_slice_calibration,
    slice_calibration,
    valid_uncertainty,
)
from pymmcore_gui.galvo_calibration import storage

if TYPE_CHECKING:
    from pymmcore_plus import CMMCorePlus

    from pymmcore_gui.galvo_calibration.analysis import CalibrationFit

__all__ = [
    "ACCEPTED_FORMAT",
    "METHOD_NAME",
    "AcceptOutcome",
    "CalibrationStatus",
    "accept",
    "build_record",
    "current_status",
    "restore_from_file",
    "revert_to_nominal",
]

logger = logging.getLogger(__name__)

#: ``method`` of a record made by this calibration.
METHOD_NAME = "stage-referenced bead shift, two stage axes (galvo_calibration)"
ACCEPTED_FORMAT = "galvo-calibration-accepted"
#: How long to wait for the settings file to show the new record.
SETTINGS_FILE_TIMEOUT_S = 5.0

#: Fit fields copied into ``accepted.json`` as its summary.
_FIT_SUMMARY_FIELDS = (
    "step_um",
    "step_se_um",
    "slope_um_per_deg",
    "slope_se_um_per_deg",
    "step_um_pixel_ref",
    "slope_um_per_deg_pixel_ref",
    "pixel_um_measured",
    "ratio_to_nominal",
    "nominal_step_um",
    "deg_per_plane",
    "nominal_consistent",
    "scan_axis_to_stage_x_deg",
    "axes_orthogonality_deg",
    "residual_rms_planes",
    "residual_rms_px",
    "n_volumes",
    "warnings",
)


# --------------------------------------------------------------------------- #
# status
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class CalibrationStatus:
    """The slope in use and where it came from, for display.

    ``slope_um_per_deg`` is the slope every acquisition uses now
    (``effective_slope`` of the stored record). Provenance (``method`` beyond
    the nominal one, ``measured_at``, ``uncertainty_um_per_deg``, ``sample``,
    ``raw_data_path``) is filled only when the stored value is the one in use.
    ``refused_message`` is a plain sentence when a stored value was refused and
    the nominal slope is in use instead, else ``""``.
    """

    slope_um_per_deg: float
    used_stored: bool
    is_nominal: bool
    method: str
    measured_at: str
    uncertainty_um_per_deg: float | None
    sample: str
    raw_data_path: str
    stored_slope: Any
    refused_message: str

    def describe(self) -> str:
        """One line for the panel."""
        if self.refused_message:
            return self.refused_message
        if self.is_nominal:
            return f"Nominal slope {self.slope_um_per_deg:g} um/deg, never measured."
        unc = (
            ""
            if self.uncertainty_um_per_deg is None
            else f" +/- {self.uncertainty_um_per_deg:.3g}"
        )
        when = f", measured {self.measured_at}" if self.measured_at else ""
        return f"Slope {self.slope_um_per_deg:.4g}{unc} um/deg ({self.method}{when})."


def current_status() -> CalibrationStatus:
    """The slope in use now, from one read of the stored record."""
    cal = slice_calibration()
    slope, used_stored = effective_slope(cal)
    nominal = not used_stored or (
        cal.method == NOMINAL_SLICE_METHOD and slope == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    )
    refused = ""
    if not used_stored:
        refused = (
            f"The stored slope {cal.slope_um_per_deg!r} um/deg was refused (not a "
            f"finite number within {SLICE_SLOPE_PLAUSIBLE_FACTOR:g}x of the nominal "
            f"{NOMINAL_SLICE_SLOPE_UM_PER_DEG:g} um/deg); the nominal slope is in "
            "use. Revert to nominal to clear it, or accept a new calibration."
        )
    return CalibrationStatus(
        slope_um_per_deg=slope,
        used_stored=used_stored,
        is_nominal=nominal,
        method=reported_method(cal, used_stored),
        measured_at=cal.measured_at if used_stored else "",
        uncertainty_um_per_deg=(
            valid_uncertainty(cal.uncertainty_um_per_deg) if used_stored else None
        ),
        sample=cal.sample if used_stored else "",
        raw_data_path=cal.raw_data_path if used_stored else "",
        stored_slope=cal.slope_um_per_deg,
        refused_message=refused,
    )


# --------------------------------------------------------------------------- #
# records
# --------------------------------------------------------------------------- #


def build_record(
    fit: CalibrationFit,
    *,
    run_dir: str | Path,
    sample: str,
    when: datetime | None = None,
) -> SliceCalibrationV1:
    """The settings record of ``fit`` (stage-ruler slope), with provenance.

    Plain floats; the slope is always given; ``raw_data_path`` is the absolute
    run folder; ``measured_at`` is ISO 8601 with the timezone (``when``, default
    now; a naive ``when`` is taken as local time); the uncertainty is None
    unless it is a finite number >= 0.
    """
    when = datetime.now().astimezone() if when is None else when.astimezone()
    unc = valid_uncertainty(float(fit.slope_se_um_per_deg))
    return SliceCalibrationV1(
        slope_um_per_deg=float(fit.slope_um_per_deg),
        uncertainty_um_per_deg=unc,
        measured_at=when.isoformat(timespec="seconds"),
        method=METHOD_NAME,
        sample=str(sample),
        raw_data_path=str(Path(run_dir).absolute()),
    )


@dataclass(frozen=True)
class AcceptOutcome:
    """What an accept, restore or revert did.

    ``ok`` is True when the record is stored and in use now (checked in
    memory). ``persisted`` is True when the settings file was re-read and holds
    it, False when it did not within the timeout (``message`` says what to do),
    None when the file is not written (tests, ``MMGUI_NO_SETTINGS``) or nothing
    was stored. ``accepted_file`` is the ``accepted.json`` written, if any.
    """

    ok: bool
    message: str
    record: SliceCalibrationV1 | None = None
    previous: SliceCalibrationV1 | None = None
    persisted: bool | None = None
    accepted_file: Path | None = None


def _fit_summary(fit: CalibrationFit) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for name in _FIT_SUMMARY_FIELDS:
        value = getattr(fit, name)
        out[name] = list(value) if isinstance(value, tuple) else value
    out["camera_pixel_um"] = float(fit.geometry.pixel_um)
    out["sheet_angle_deg"] = float(fit.geometry.theta_deg)
    return out


def _mda_running(mmc: CMMCorePlus | None) -> bool:
    if mmc is None:
        return False
    try:
        return bool(mmc.mda.is_running())
    except Exception:
        return False


def _same(a: SliceCalibrationV1, b: SliceCalibrationV1) -> bool:
    return a.model_dump() == b.model_dump()


def _file_writes_enabled() -> bool:
    return not (_settings.TESTING or os.getenv("MMGUI_NO_SETTINGS"))


def _file_holds(record: SliceCalibrationV1, timeout_s: float) -> bool:
    """Re-read the settings file until it holds ``record`` (or the timeout)."""
    path = _settings.SETTINGS_FILE_NAME
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            block = (data.get("galvo") or {}).get("slice_calibration")
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                stored = (
                    SliceCalibrationV1()
                    if block is None
                    else SliceCalibrationV1.model_validate(block)
                )
            if _same(stored, record):
                return True
        except Exception as e:  # partly written, missing, unreadable: retry
            logger.debug("Settings file not readable yet: %r", e)
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.05)


def _store(
    record: SliceCalibrationV1,
    *,
    what: str,
    mmc: CMMCorePlus | None,
    file_timeout_s: float,
) -> AcceptOutcome:
    """Save ``record``, check it in memory and, if written, in the file."""
    if _mda_running(mmc):
        return AcceptOutcome(
            False, f"Not {what}: an acquisition is running. Try again after it."
        )
    previous = slice_calibration()
    if not save_slice_calibration(record):
        return AcceptOutcome(
            False,
            f"Not {what}: the slope {record.slope_um_per_deg!r} um/deg is not "
            f"plausible (a finite number within {SLICE_SLOPE_PLAUSIBLE_FACTOR:g}x of "
            f"the nominal {NOMINAL_SLICE_SLOPE_UM_PER_DEG:g} um/deg) or the record "
            "is invalid. Nothing was changed.",
            previous=previous,
        )
    now = slice_calibration()
    if not _same(now, record):
        return AcceptOutcome(
            False,
            f"The setting after saving is {now!r}, not the record that was saved; "
            "check the log.",
            record=record,
            previous=previous,
        )
    persisted: bool | None = None
    message = f"{what.capitalize()}: slope {record.slope_um_per_deg:.6g} um/deg."
    if _file_writes_enabled():
        persisted = _file_holds(record, file_timeout_s)
        if not persisted:
            message += (
                f" The settings file {_settings.SETTINGS_FILE_NAME} does not show it "
                f"after {file_timeout_s:g} s: it is in use now but may be lost at the "
                "next start. Use 'restore from file' after a restart if it is."
            )
    return AcceptOutcome(
        True, message, record=record, previous=previous, persisted=persisted
    )


# --------------------------------------------------------------------------- #
# accept, restore, revert
# --------------------------------------------------------------------------- #


def accept(
    fit: CalibrationFit,
    *,
    run_dir: str | Path,
    sample: str,
    mmc: CMMCorePlus | None = None,
    when: datetime | None = None,
    file_timeout_s: float = SETTINGS_FILE_TIMEOUT_S,
) -> AcceptOutcome:
    """Store the slope of ``fit`` as the slice calibration. Never raises.

    Refused while an acquisition runs (only checked if ``mmc`` is given) and
    for an implausible slope; nothing changes then. On success writes
    ``accepted.json`` into ``run_dir`` with the new record, the previous one and
    the fit summary.
    """
    try:
        record = build_record(fit, run_dir=run_dir, sample=sample, when=when)
    except Exception as e:
        return AcceptOutcome(False, f"Not accepted: the result cannot be stored ({e}).")
    out = _store(record, what="accepted", mmc=mmc, file_timeout_s=file_timeout_s)
    if not out.ok:
        return out
    path = Path(run_dir) / storage.ACCEPTED_FILE
    try:
        storage.write_json_atomic(
            path,
            {
                "format": ACCEPTED_FORMAT,
                "format_version": storage.FORMAT_VERSION,
                "accepted_at": datetime.now()
                .astimezone()
                .isoformat(timespec="seconds"),
                "software": {"pymmcore_gui": pymmcore_gui.__version__},
                "run_dir": str(run_dir),
                "record": record.model_dump(),
                "previous": None if out.previous is None else out.previous.model_dump(),
                "fit": _fit_summary(fit),
            },
        )
    except Exception as e:
        return AcceptOutcome(
            True,
            out.message + f" Could not write {path}: {e}; keep the run folder.",
            record=out.record,
            previous=out.previous,
            persisted=out.persisted,
        )
    return AcceptOutcome(
        True,
        out.message,
        record=out.record,
        previous=out.previous,
        persisted=out.persisted,
        accepted_file=path,
    )


def restore_from_file(
    path: str | Path,
    *,
    mmc: CMMCorePlus | None = None,
    file_timeout_s: float = SETTINGS_FILE_TIMEOUT_S,
) -> AcceptOutcome:
    """Store again the record of an ``accepted.json`` (or of its run folder).

    The recovery when an older GUI version or a damaged settings file dropped
    the calibration. Never raises.
    """
    path = Path(path)
    if path.is_dir():
        path = path / storage.ACCEPTED_FILE
    try:
        data = storage.read_json(path)
        if data.get("format") != ACCEPTED_FORMAT:
            raise ValueError("not an accepted galvo calibration")
        raw = data["record"]
        if not isinstance(raw, dict) or raw.get("slope_um_per_deg") is None:
            raise ValueError("the file holds no slope")
        record = SliceCalibrationV1.model_validate(raw)
    except Exception as e:
        return AcceptOutcome(False, f"Cannot restore from {path}: {e}")
    return _store(record, what="restored", mmc=mmc, file_timeout_s=file_timeout_s)


def revert_to_nominal(
    *,
    mmc: CMMCorePlus | None = None,
    file_timeout_s: float = SETTINGS_FILE_TIMEOUT_S,
) -> AcceptOutcome:
    """Put the nominal, never measured, calibration back. Never raises."""
    return _store(
        SliceCalibrationV1(),
        what="reverted to nominal",
        mmc=mmc,
        file_timeout_s=file_timeout_s,
    )
