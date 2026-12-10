"""Accept a galvo calibration into the persisted slope setting, and undo it.

Everything goes through :mod:`pymmcore_gui.asi_z_stack.slice_calibration`
(``save_slice_calibration``, which refuses an implausible slope and changes
nothing then). :func:`accept` also writes ``accepted.json`` into the run folder
(the new record, the one it replaced and the fit summary), so the calibration
can be put back with :func:`restore_from_file` if an older version of the GUI or
a damaged settings file drops it. When the settings file is really written (not
under tests or ``MMGUI_NO_SETTINGS``), the file is re-read after the save to
confirm the record is there.

Before anything is stored, :func:`accept_blockers` lists the reasons that forbid
accepting a result (a tilt sign that is not confirmed, a slope that is not
plausible, a run that did not complete); the panel shows them and :func:`accept`
refuses while any is left. :func:`read_accepted` reads and checks an
``accepted.json`` (``restore_from_file`` stores nothing it reports a problem
with). The ``measured_at`` of an accepted record is the time of the last volume
used (``when``; the panel passes it from the run, see :func:`parse_when`), not the
time of the click.

No Qt. Nothing here raises: every outcome is an :class:`AcceptOutcome`. The
caller (the panel) refuses while an acquisition runs if it does not pass the
core, and refreshes every galvo control after a change.
"""

from __future__ import annotations

import json
import logging
import math
import os
import time
import warnings
from dataclasses import dataclass, field
from datetime import datetime, timedelta
from pathlib import Path
from typing import TYPE_CHECKING, Any

from pydantic import ValidationError

import pymmcore_gui
from pymmcore_gui import _settings
from pymmcore_gui._settings import (
    NOMINAL_SLICE_METHOD,
    NOMINAL_SLICE_SLOPE_UM_PER_DEG,
    SLICE_SLOPE_PLAUSIBLE_FACTOR,
    SliceCalibrationV1,
    plausible_slice_slope,
)
from pymmcore_gui.asi_z_stack.slice_calibration import (
    effective_slope,
    reported_method,
    save_slice_calibration,
    slice_calibration,
    valid_uncertainty,
)
from pymmcore_gui.galvo_calibration import storage
from pymmcore_gui.galvo_calibration.analysis import SINGLE_MOVE_MODE

if TYPE_CHECKING:
    from collections.abc import Sequence

    from pymmcore_plus import CMMCorePlus

    from pymmcore_gui.galvo_calibration.analysis import CalibrationFit

__all__ = [
    "ACCEPTED_FORMAT",
    "METHOD_NAME",
    "METHOD_NAME_SINGLE_MOVE",
    "AcceptOutcome",
    "AcceptedPreview",
    "CalibrationStatus",
    "accept",
    "accept_blockers",
    "build_record",
    "current_status",
    "parse_when",
    "read_accepted",
    "restore_from_file",
    "revert_to_nominal",
]

logger = logging.getLogger(__name__)

#: ``method`` of a record made by this calibration.
METHOD_NAME = "stage-referenced bead shift, two stage axes (galvo_calibration)"
#: ``method`` of a record made by the single-move fallback.
METHOD_NAME_SINGLE_MOVE = (
    "stage-referenced bead shift, single stage move with the camera pixel as "
    "second ruler, single-move fallback: no axis-angle, orthogonality or "
    "stage-scale check (galvo_calibration)"
)
#: Every ``method`` this calibration writes (and :func:`read_accepted` accepts).
_METHODS = (METHOD_NAME, METHOD_NAME_SINGLE_MOVE)
ACCEPTED_FORMAT = "galvo-calibration-accepted"
#: How long to wait for the settings file to show the new record.
SETTINGS_FILE_TIMEOUT_S = 5.0
#: A record dated further ahead of the clock than this is refused as not real
#: (the rig clock and Argus differ by about an hour).
FUTURE_TOLERANCE = timedelta(days=1)
#: Keys an ``accepted.json`` must have, and the keys of its record.
_REQUIRED_KEYS = ("format", "format_version", "accepted_at", "record")
_REQUIRED_RECORD_KEYS = ("slope_um_per_deg", "method", "measured_at")

#: Fit fields copied into ``accepted.json`` as its summary.
_FIT_SUMMARY_FIELDS = (
    "mode",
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
    "step_um_opposite_row_sign",
    "tilt_sign_matters",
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


def parse_when(text: str) -> datetime | None:
    """A timestamp as written in ``run.json`` or a record, or None if unreadable.

    ISO 8601 (``2026-12-04T10:15:00+01:00``, a trailing ``Z`` and a date alone are
    accepted); the result keeps the timezone it was written with and is naive when
    it had none. None for an empty or unparsable text. Never raises.
    """
    return storage.parse_time(text)


def build_record(
    fit: CalibrationFit,
    *,
    run_dir: str | Path,
    sample: str,
    when: datetime | None = None,
) -> SliceCalibrationV1:
    """The settings record of ``fit`` (stage-ruler slope), with provenance.

    ``method`` is :data:`METHOD_NAME_SINGLE_MOVE` for a single-move fit
    (``fit.mode``) and :data:`METHOD_NAME` otherwise. Plain floats; the slope is
    always given; ``raw_data_path`` is the absolute run folder; ``measured_at``
    is ISO 8601 with the timezone (``when``, default now; a naive ``when`` is
    taken as local time); the uncertainty is None unless it is a finite number
    >= 0. Pass the time the data were measured (``CalibrationRun.measured_at`` /
    ``RunAnalysis.measured_at``, through :func:`parse_when`), not the time of
    the click.
    """
    when = datetime.now().astimezone() if when is None else when.astimezone()
    unc = valid_uncertainty(float(fit.slope_se_um_per_deg))
    return SliceCalibrationV1(
        slope_um_per_deg=float(fit.slope_um_per_deg),
        uncertainty_um_per_deg=unc,
        measured_at=when.isoformat(timespec="seconds"),
        method=(
            METHOD_NAME_SINGLE_MOVE if fit.mode == SINGLE_MOVE_MODE else METHOD_NAME
        ),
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


def accept_blockers(
    fit: CalibrationFit,
    *,
    run_status: str = "completed",
    missing: Sequence[str] = (),
) -> list[str]:
    """Reasons that forbid accepting ``fit``, as plain sentences (empty: none).

    - the result depends on a tilt sign that has not been confirmed
      (``fit.tilt_sign_matters``), with both candidate slopes;
    - the slope is not a finite, plausible number (what ``save_slice_calibration``
      would refuse anyway);
    - the run did not complete (``run_status`` is set and is not
      ``"completed"``: failed, cancelled or interrupted);
    - the run folder lacks something its plan needs (``missing`` is not empty:
      the sentences of ``RunAnalysis.missing``).

    A fresh, complete run passes the defaults. Reads nothing but its arguments.
    """
    out: list[str] = []
    if fit.tilt_sign_matters:
        step_opp = float(fit.step_um_opposite_row_sign)
        other = step_opp / float(fit.deg_per_plane)
        out.append(
            "The result depends on a sign that has not been confirmed on this "
            "microscope (whether camera rows and the galvo sweep run the same way, "
            "which matters because the stage plane is tilted along the scan axis): "
            f"the candidates are {fit.slope_um_per_deg:.2f} and {other:.2f} um/deg. "
            "Level the sample and measure again, or confirm the sign, before "
            "accepting."
        )
    slope = fit.slope_um_per_deg
    if plausible_slice_slope(slope) is None:
        try:
            finite = math.isfinite(float(slope))
        except (TypeError, ValueError, OverflowError):
            finite = False
        if finite:
            out.append(
                f"The slope {float(slope):.6g} um/deg is not plausible (a finite "
                f"number within {SLICE_SLOPE_PLAUSIBLE_FACTOR:g}x of the nominal "
                f"{NOMINAL_SLICE_SLOPE_UM_PER_DEG:g} um/deg)."
            )
        else:
            out.append(f"The fit gave no finite slope (got {slope!r} um/deg).")
    if run_status and run_status != "completed":
        out.append(
            f"The run ended as '{run_status}', not 'completed'; only a completed "
            "run can be accepted."
        )
    if missing:
        out.append("The run folder is incomplete: " + " ".join(missing))
    return out


def _fit_summary(fit: CalibrationFit) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for name in _FIT_SUMMARY_FIELDS:
        value = getattr(fit, name)
        out[name] = list(value) if isinstance(value, tuple) else value
    out["camera_pixel_um"] = float(fit.geometry.pixel_um)
    out["sheet_angle_deg"] = float(fit.geometry.theta_deg)
    out["row_sign"] = int(fit.geometry.row_sign)
    out["row_sign_confirmed"] = bool(fit.geometry.row_sign_confirmed)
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
    run_status: str = "completed",
    missing: Sequence[str] = (),
    file_timeout_s: float = SETTINGS_FILE_TIMEOUT_S,
) -> AcceptOutcome:
    """Store the slope of ``fit`` as the slice calibration. Never raises.

    Refused (nothing changes, ``message`` is the sentences of
    :func:`accept_blockers`) while any blocker is left, while an acquisition runs
    (only checked if ``mmc`` is given) and for an implausible slope. ``when`` is
    the time the data were measured and becomes ``measured_at``: the caller must
    pass it (``CalibrationRun.measured_at`` or ``RunAnalysis.measured_at`` through
    :func:`parse_when`); without it the time of the call is recorded.
    ``run_status`` and ``missing`` are passed to :func:`accept_blockers`.

    On success writes ``accepted.json`` into ``run_dir`` with the new record, the
    previous one and the fit summary; an ``accepted.json`` already there is first
    moved to ``accepted.<n>.json`` (first free ``n``), never overwritten.
    """
    blockers = accept_blockers(fit, run_status=run_status, missing=missing)
    if blockers:
        return AcceptOutcome(False, " ".join(blockers))
    try:
        record = build_record(fit, run_dir=run_dir, sample=sample, when=when)
    except Exception as e:
        return AcceptOutcome(False, f"Not accepted: the result cannot be stored ({e}).")
    out = _store(record, what="accepted", mmc=mmc, file_timeout_s=file_timeout_s)
    if not out.ok:
        return out
    path = Path(run_dir).absolute() / storage.ACCEPTED_FILE
    archived: list[Path] = []

    def archive() -> None:
        moved = _archive_existing(path)
        if moved is not None:
            archived.append(moved)

    try:
        # the new content is written to its .part first; the old file is moved
        # aside only when the new one is ready to go in
        storage.write_json_atomic(
            path,
            {
                "format": ACCEPTED_FORMAT,
                "format_version": storage.FORMAT_VERSION,
                "accepted_at": datetime.now()
                .astimezone()
                .isoformat(timespec="seconds"),
                "software": {"pymmcore_gui": pymmcore_gui.__version__},
                "run_dir": str(path.parent),
                "record": record.model_dump(),
                "previous": None if out.previous is None else out.previous.model_dump(),
                "fit": _fit_summary(fit),
            },
            before_replace=archive,
        )
    except Exception as e:
        _put_back(path, archived)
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


def _archive_existing(path: Path) -> Path | None:
    """Move an existing ``accepted.json`` to ``accepted.<n>.json`` (first free n).

    Returns the new name, or None if there was nothing to move.
    """
    if not path.exists():
        return None
    stem, suffix = path.stem, path.suffix
    for n in range(1, 10000):
        target = path.with_name(f"{stem}.{n}{suffix}")
        if not target.exists():
            os.replace(path, target)
            return target
    raise FileExistsError(f"no free name for the previous {path.name}")


def _put_back(path: Path, archived: Sequence[Path]) -> None:
    """After a failed write, move the archived file back if ``path`` is gone."""
    if not archived or path.exists():
        return
    try:
        os.replace(archived[0], path)
    except OSError:
        logger.warning("Could not move %s back to %s", archived[0], path)


@dataclass
class AcceptedPreview:
    """An ``accepted.json`` read and checked, for display and for restoring.

    ``record`` is the stored record (None if the file holds none that loads),
    ``accepted_at`` and ``run_dir`` are as written (``""`` if absent), ``path`` is
    the file read. ``problems`` are plain sentences; the record may only be stored
    when there are none.
    """

    record: SliceCalibrationV1 | None
    accepted_at: str
    run_dir: str
    problems: list[str] = field(default_factory=list)
    path: Path = Path()


def read_accepted(path: str | Path) -> AcceptedPreview:
    """Read an ``accepted.json`` (or the run folder holding it) and check it.

    Never raises. Problems are reported when the file cannot be read, is not an
    accepted galvo calibration, has an unknown or newer ``format_version``, lacks a
    required key (``format``, ``format_version``, ``accepted_at``, ``record`` and,
    in the record, ``slope_um_per_deg``, ``method``, ``measured_at``), was not made
    by :data:`METHOD_NAME` or :data:`METHOD_NAME_SINGLE_MOVE`, has a slope that is
    not plausible, or has a ``measured_at`` that is not a usable date or lies in
    the future, or an uncertainty that is neither absent nor a finite number >= 0.
    """
    file = Path(path)
    if file.is_dir():
        file = file / storage.ACCEPTED_FILE
    prev = AcceptedPreview(record=None, accepted_at="", run_dir="", path=file)
    try:
        data = storage.read_json(file)
    except Exception as e:
        prev.problems.append(f"Cannot read {file}: {e}.")
        return prev
    probs = prev.problems
    prev.accepted_at = str(data.get("accepted_at") or "")
    prev.run_dir = str(data.get("run_dir") or "")
    if data.get("format") != ACCEPTED_FORMAT:
        probs.append("The file is not an accepted galvo calibration.")
    version = data.get("format_version")
    if isinstance(version, bool) or not isinstance(version, int):
        probs.append(f"The file has an unknown format version ({version!r}).")
    elif version > storage.FORMAT_VERSION:
        probs.append(
            f"The file has format version {version}, newer than the "
            f"{storage.FORMAT_VERSION} this software reads."
        )
    absent = [k for k in _REQUIRED_KEYS if k not in data]
    if absent:
        probs.append("The file lacks: " + ", ".join(absent) + ".")
    raw = data.get("record")
    if "record" in data and not isinstance(raw, dict):
        probs.append("The file holds no record.")
        return prev
    if not isinstance(raw, dict):
        return prev
    absent = [k for k in _REQUIRED_RECORD_KEYS if raw.get(k) is None]
    if absent:
        probs.append("The record lacks: " + ", ".join(absent) + ".")
    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            rec = SliceCalibrationV1.model_validate(raw)
    except ValidationError as e:
        names = ", ".join(
            sorted({".".join(str(p) for p in err["loc"]) for err in e.errors()})
        )
        probs.append(f"The record is invalid: wrong value in {names}.")
        return prev
    except Exception as e:
        probs.append(f"The record is invalid ({e}).")
        return prev
    prev.record = rec
    if raw.get("method") is not None and rec.method not in _METHODS:
        probs.append(
            f"The record was not made by this calibration (method {rec.method!r})."
        )
    if raw.get("slope_um_per_deg") is not None and (
        plausible_slice_slope(raw.get("slope_um_per_deg")) is None
    ):
        probs.append(
            f"The slope {raw.get('slope_um_per_deg')!r} um/deg is not plausible (a "
            f"finite number within {SLICE_SLOPE_PLAUSIBLE_FACTOR:g}x of the nominal "
            f"{NOMINAL_SLICE_SLOPE_UM_PER_DEG:g} um/deg)."
        )
    if raw.get("measured_at") is not None:
        when = parse_when(rec.measured_at)
        if when is None:
            probs.append(f"The measurement time {rec.measured_at!r} is not a date.")
        else:
            try:
                future = when.astimezone() > datetime.now().astimezone() + (
                    FUTURE_TOLERANCE
                )
            except (ValueError, OverflowError, OSError):
                # a date outside what the local clock can convert (year 1, 9999)
                probs.append("The measured date is not a usable date.")
            else:
                if future:
                    probs.append(
                        f"The measurement time {rec.measured_at!r} is in the future."
                    )
    unc = rec.uncertainty_um_per_deg
    if unc is not None and valid_uncertainty(unc) is None:
        probs.append(
            f"The uncertainty {unc!r} um/deg is not usable (a finite number, 0 or "
            "more)."
        )
    return prev


def restore_from_file(
    path: str | Path,
    *,
    mmc: CMMCorePlus | None = None,
    file_timeout_s: float = SETTINGS_FILE_TIMEOUT_S,
) -> AcceptOutcome:
    """Store again the record of an ``accepted.json`` (or of its run folder).

    The recovery when an older GUI version or a damaged settings file dropped
    the calibration. The file is checked with :func:`read_accepted` first; with any
    problem nothing is stored and ``message`` lists them. Never raises.
    """
    try:
        prev = read_accepted(path)
    except Exception as e:
        return AcceptOutcome(False, f"Cannot restore from {path}: {e}")
    if prev.problems or prev.record is None:
        problems = prev.problems or ["The file holds no record."]
        return AcceptOutcome(
            False, f"Cannot restore from {prev.path}: " + " ".join(problems)
        )
    return _store(prev.record, what="restored", mmc=mmc, file_timeout_s=file_timeout_s)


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
