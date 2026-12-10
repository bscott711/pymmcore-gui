"""Run folders of the galvo slice calibration: layout, I/O and re-analysis.

One measurement is one folder ``<out_dir>/<YYYYMMDD-HHMMSS>`` holding:

- ``run.json``: the plan, the software version, the start state of the rig, the
  stage positions read back for every volume, the engine's ``galvo_scan``
  record, the status and the restore report. Rewritten atomically (``.part``
  then :func:`os.replace`) after every volume, so a crash keeps what was
  measured.
- ``vol_<NN>_<camera>.npz``: the two max projections of volume ``NN`` from that
  camera (:meth:`~.analysis.VolumeProjections.save`); the camera label is made
  filename-safe.
- ``result.json``: the fit of every camera (:func:`~.analysis.to_json_dict`) or
  why it failed, and the camera chosen.
- ``accepted.json``: written only when a result is accepted into the settings
  (see :mod:`.acceptance`).

:func:`analyze_run_folder` recomputes the result from the stored projections and
read-back positions alone, so a folder copied from the rig can be re-analysed on
any machine; it also works on an incomplete folder (at least three volumes) and
says what is missing. Pure numpy and stdlib: no Qt, no pymmcore.
"""

from __future__ import annotations

import dataclasses
import json
import logging
import math
import os
import re
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import TYPE_CHECKING, Any

from pymmcore_gui.galvo_calibration.analysis import (
    CALIBRATION_MODES,
    DESCENDING_SWEEP_NOTE,
    FULL_MODE,
    SINGLE_MOVE_MODE,
    CalibrationError,
    CalibrationFit,
    Geometry,
    VolumeProjections,
    estimate_shift,
    find_beads,
    fit_calibration,
    fit_single_move,
    geometry_for_sweep,
    strict_json,
    sweep_is_descending,
    to_json_dict,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping, Sequence

__all__ = [
    "ACCEPTED_FILE",
    "FORMAT_VERSION",
    "MIN_VOLUMES",
    "MIN_VOLUMES_SINGLE_MOVE",
    "RESULT_FILE",
    "RUN_FILE",
    "RUN_FORMAT",
    "AnalysisOutcome",
    "RunAnalysis",
    "RunFolderError",
    "StoredRun",
    "VolumeEntry",
    "analyze_projections",
    "analyze_run_folder",
    "deg_per_plane_of",
    "last_volume_time",
    "load_run",
    "new_run_dir",
    "parse_time",
    "projection_file_name",
    "read_json",
    "result_json",
    "safe_label",
    "write_json_atomic",
]

RUN_FORMAT = "galvo-calibration-run"
FORMAT_VERSION = 1
RUN_FILE = "run.json"
RESULT_FILE = "result.json"
ACCEPTED_FILE = "accepted.json"
PART_SUFFIX = ".part"
#: Attempts at the final rename of an atomic write, and the pause between them
#: (on Windows a virus scanner or an editor can hold the destination briefly).
REPLACE_ATTEMPTS = 5
REPLACE_DELAY_S = 0.1

logger = logging.getLogger(__name__)

#: Fewest volumes a fit can use (reference and two moves).
MIN_VOLUMES = 3
#: Fewest volumes of a single-move fit (the reference and the moved volume).
MIN_VOLUMES_SINGLE_MOVE = 2


class RunFolderError(ValueError):
    """A run folder or one of its files cannot be read."""


# --------------------------------------------------------------------------- #
# names and atomic files
# --------------------------------------------------------------------------- #


def safe_label(label: str) -> str:
    """``label`` with every character other than ``A-Za-z0-9._-`` replaced by ``_``."""
    return re.sub(r"[^A-Za-z0-9._-]", "_", label) or "_"


def projection_file_name(index: int, camera: str) -> str:
    """File name of the projections of volume ``index`` from ``camera``."""
    return f"vol_{index:02d}_{safe_label(camera)}.npz"


def new_run_dir(out_dir: str | Path, when: datetime) -> Path:
    """Create and return ``out_dir/<YYYYMMDD-HHMMSS>`` (``-2``, ``-3``... if taken).

    The returned path is absolute (it is recorded as the raw data path).
    """
    base = Path(out_dir).absolute()
    base.mkdir(parents=True, exist_ok=True)
    stem = when.strftime("%Y%m%d-%H%M%S")
    for n in range(1, 1000):
        path = base / (stem if n == 1 else f"{stem}-{n}")
        try:
            path.mkdir()
        except FileExistsError:
            continue
        return path
    raise FileExistsError(f"no free run folder name for {stem} in {base}")


def write_json_atomic(
    path: str | Path,
    data: Mapping[str, Any],
    *,
    attempts: int = REPLACE_ATTEMPTS,
    delay_s: float = REPLACE_DELAY_S,
    sleep: Callable[[float], None] = time.sleep,
    before_replace: Callable[[], None] | None = None,
) -> None:
    """Write ``data`` as JSON to ``path`` through ``<path>.part`` and a rename.

    A reader sees either the previous file or the new one, never a torn file.
    The output is strict JSON: NaN and infinities are written as ``null``
    (:func:`~.analysis.strict_json`), never as ``NaN`` / ``Infinity`` tokens.
    The final rename is tried up to ``attempts`` times with ``delay_s`` between
    them when the operating system refuses it (:class:`OSError`, e.g. a locked
    destination on Windows); after the last failure the ``.part`` file is removed
    and the error is raised. ``before_replace`` is called once, after the new
    content is complete in the ``.part`` file and before the first rename (for
    moving the old file aside only when the new one is ready); if it raises, the
    ``.part`` file is removed and the error is raised.
    """
    path = Path(path)
    part = path.with_name(path.name + PART_SUFFIX)
    text = json.dumps(strict_json(data), indent=2, allow_nan=False)
    try:
        with open(part, "w", encoding="utf-8") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        if before_replace is not None:
            before_replace()
        for attempt in range(1, max(1, attempts) + 1):
            try:
                os.replace(part, path)
                return
            except OSError as e:
                if attempt >= max(1, attempts):
                    raise
                logger.debug("Replacing %s failed (%r); retrying", path, e)
                sleep(delay_s)
    except BaseException:
        try:
            part.unlink()
        except OSError:
            pass
        raise


def parse_time(text: object) -> datetime | None:
    """An ISO 8601 timestamp, or None if it is empty or not one. Never raises.

    A trailing ``Z`` and a date alone are accepted. The timezone written is kept;
    the result is naive when none was written.
    """
    if not isinstance(text, str):
        return None
    value = text.strip()
    if not value:
        return None
    if value[-1] in "zZ":
        value = value[:-1] + "+00:00"
    try:
        return datetime.fromisoformat(value)
    except ValueError:
        return None


def _iso_local(text: str) -> str:
    """``text`` as ISO 8601 with a timezone (naive taken as local), "" if unreadable."""
    when = parse_time(text)
    if when is None:
        return ""
    if when.tzinfo is None:
        when = when.astimezone()
    return when.isoformat(timespec="seconds")


def last_volume_time(volumes: Sequence[VolumeEntry], camera: str = "") -> str:
    """Time of the last volume that has data for ``camera`` (any if ``""``).

    ISO 8601 with a timezone, ``""`` if no such volume has a readable time.
    """
    for vol in sorted(volumes, key=lambda v: v.index, reverse=True):
        if camera and camera not in vol.files:
            continue
        got = _iso_local(vol.time)
        if got:
            return got
    return ""


def read_json(path: str | Path) -> dict[str, Any]:
    """Read a JSON object; :class:`RunFolderError` if missing or not an object."""
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        raise RunFolderError(f"cannot read {path}: {e}") from e
    if not isinstance(data, dict):
        raise RunFolderError(f"{path} does not hold a JSON object")
    return data


# --------------------------------------------------------------------------- #
# volume entries
# --------------------------------------------------------------------------- #


@dataclass
class VolumeEntry:
    """One measured volume as recorded in ``run.json``.

    ``offset_um`` is the commanded offset from the start position,
    ``commanded_um`` the absolute target and ``readback_um`` where the stage
    read back after the move and settle (the value the analysis uses). ``files``
    maps each camera to its projection file in the run folder, ``frames`` to
    the planes it delivered.
    """

    index: int
    offset_um: tuple[float, float]
    commanded_um: tuple[float, float]
    readback_um: tuple[float, float]
    files: dict[str, str] = field(default_factory=dict)
    frames: dict[str, int] = field(default_factory=dict)
    time: str = ""

    def to_json(self) -> dict[str, Any]:
        """Plain dict for ``run.json``."""
        return {
            "index": self.index,
            "offset_um": list(self.offset_um),
            "commanded_um": list(self.commanded_um),
            "readback_um": list(self.readback_um),
            "files": dict(self.files),
            "frames": dict(self.frames),
            "time": self.time,
        }

    @classmethod
    def from_json(cls, data: Mapping[str, Any]) -> VolumeEntry:
        """Rebuild from :meth:`to_json`; :class:`RunFolderError` if malformed."""
        try:
            return cls(
                index=int(data["index"]),
                offset_um=_pair(data["offset_um"]),
                commanded_um=_pair(data["commanded_um"]),
                readback_um=_pair(data["readback_um"]),
                files={str(k): str(v) for k, v in dict(data.get("files", {})).items()},
                frames={
                    str(k): int(v) for k, v in dict(data.get("frames", {})).items()
                },
                time=str(data.get("time", "")),
            )
        except (KeyError, TypeError, ValueError) as e:
            raise RunFolderError(f"malformed volume entry {data!r}: {e}") from e


def _pair(value: Any) -> tuple[float, float]:
    a, b = value
    return float(a), float(b)


# --------------------------------------------------------------------------- #
# analysis shared by the live sequence and the offline re-analysis
# --------------------------------------------------------------------------- #


@dataclass
class AnalysisOutcome:
    """Fits of every camera and the one chosen.

    ``per_camera`` maps each camera to its :class:`~.analysis.CalibrationFit` or
    to the reason it failed. ``camera`` and ``fit`` are the chosen camera and its
    fit (``""`` and None if no camera gave one; ``error`` then says why).
    ``reference_beads`` is the bead count of each camera's reference ``kv``
    projection (the automatic choice takes the most); ``matched_beads`` the
    beads matched in each later volume of a camera that fitted, in volume order.
    """

    camera: str = ""
    fit: CalibrationFit | None = None
    per_camera: dict[str, CalibrationFit | str] = field(default_factory=dict)
    reference_beads: dict[str, int] = field(default_factory=dict)
    matched_beads: dict[str, list[int]] = field(default_factory=dict)
    error: str = ""
    deg_per_plane: float = float("nan")
    nominal_step_um: float = float("nan")


def _finite_or_none(value: Any) -> float | None:
    """``float(value)`` if it is a finite number, else None."""
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    return out if math.isfinite(out) else None


def analyze_projections(
    readbacks_um: Sequence[tuple[float, float]],
    projections: Mapping[str, Sequence[VolumeProjections | None]],
    *,
    deg_per_plane: float,
    nominal_step_um: float,
    camera: str | None = None,
    geometry: Geometry | None = None,
    galvo_record: Mapping[str, Any] | None = None,
    mode: str = FULL_MODE,
) -> AnalysisOutcome:
    """Fit every camera and choose one.

    ``projections[camera][i]`` is volume ``i`` (aligned with ``readbacks_um``,
    volume 0 the reference) or None if that volume has no data for the camera
    (its read back is then skipped for that camera). Per camera, every later
    volume is measured against the reference with
    :func:`~.analysis.estimate_shift` and the read-back positions and shifts are
    fitted with :func:`~.analysis.fit_calibration` (``mode`` ``"full"``, at least
    :data:`MIN_VOLUMES` volumes) or :func:`~.analysis.fit_single_move` (``mode``
    ``"single_move"``, at least :data:`MIN_VOLUMES_SINGLE_MOVE`); any other mode is
    an error of the outcome.

    ``camera`` forces the choice; otherwise the camera whose reference
    projection holds the most beads among those whose fit succeeded is chosen.
    A :class:`~.analysis.CalibrationError` of one camera is recorded, not fatal,
    if another camera succeeds. Never raises for bad data.

    Without an explicit ``geometry`` the geometry follows the sweep direction of
    ``galvo_record`` (:func:`~.analysis.geometry_for_sweep`, from its signed
    ``nominal_step_um`` and ``amplitude_deg``); a descending sweep is analysed
    with an unconfirmed row sign and every fit then carries
    :data:`~.analysis.DESCENDING_SWEEP_NOTE` as its first warning.
    """
    descending = False
    if geometry is None and galvo_record:
        step = _finite_or_none(galvo_record.get("nominal_step_um"))
        amplitude = _finite_or_none(galvo_record.get("amplitude_deg"))
        descending = sweep_is_descending(signed_step_um=step, amplitude_deg=amplitude)
        geom = geometry_for_sweep(signed_step_um=step, amplitude_deg=amplitude)
    else:
        geom = geometry or Geometry()
    out = AnalysisOutcome(
        deg_per_plane=float(deg_per_plane), nominal_step_um=float(nominal_step_um)
    )
    if mode not in CALIBRATION_MODES:
        out.error = (
            f"Unknown calibration mode {mode!r} (expected "
            f"{', '.join(CALIBRATION_MODES)})."
        )
        return out
    if not (math.isfinite(deg_per_plane) and deg_per_plane > 0):
        out.error = f"The galvo step in degrees ({deg_per_plane!r}) is not usable."
        return out
    for cam in sorted(projections):
        vols = list(projections[cam])
        try:
            fit, matched = _fit_camera(
                readbacks_um,
                vols,
                deg_per_plane=deg_per_plane,
                nominal_step_um=nominal_step_um,
                geometry=geom,
                mode=mode,
            )
            if descending:
                fit = dataclasses.replace(
                    fit, warnings=(DESCENDING_SWEEP_NOTE, *fit.warnings)
                )
            out.per_camera[cam] = fit
            ref = vols[0]
            assert ref is not None
            out.reference_beads[cam] = len(find_beads(ref.kv))
            out.matched_beads[cam] = matched
        except CalibrationError as e:
            out.per_camera[cam] = str(e)
        except Exception as e:  # numerical trouble is a failed fit, not a crash
            out.per_camera[cam] = f"unexpected analysis error: {e!r}"

    fits = {c: f for c, f in out.per_camera.items() if isinstance(f, CalibrationFit)}
    if camera:
        got = out.per_camera.get(camera)
        if got is None:
            out.error = f"Camera {camera!r} has no data in this run."
        elif isinstance(got, str):
            out.error = f"Camera {camera}: {got}"
        else:
            out.camera, out.fit = camera, got
        return out
    if fits:
        best = max(fits, key=lambda c: (out.reference_beads.get(c, 0), c))
        out.camera, out.fit = best, fits[best]
        return out
    if not out.per_camera:
        out.error = "No camera data to analyse."
    else:
        out.error = "No camera gave a calibration: " + "; ".join(
            f"{c}: {m}" for c, m in out.per_camera.items()
        )
    return out


def _fit_camera(
    readbacks_um: Sequence[tuple[float, float]],
    vols: list[VolumeProjections | None],
    *,
    deg_per_plane: float,
    nominal_step_um: float,
    geometry: Geometry,
    mode: str = FULL_MODE,
) -> tuple[CalibrationFit, list[int]]:
    """The fit of one camera and the beads matched in each later volume."""
    if not vols or vols[0] is None:
        raise CalibrationError("no reference volume")
    if len(vols) != len(readbacks_um):
        raise CalibrationError(
            f"{len(vols)} volumes but {len(readbacks_um)} stage positions"
        )
    ref = vols[0]
    used = [i for i, v in enumerate(vols) if v is not None]
    single = mode == SINGLE_MOVE_MODE
    need = MIN_VOLUMES_SINGLE_MOVE if single else MIN_VOLUMES
    if len(used) < need:
        raise CalibrationError(
            f"only {len(used)} volumes with data (need at least {need})"
        )
    shifts = []
    for i in used[1:]:
        moved = vols[i]
        assert moved is not None
        try:
            shifts.append(estimate_shift(ref, moved))
        except CalibrationError as e:
            raise CalibrationError(f"volume {i}: {e}") from e
    positions = [readbacks_um[i] for i in used]
    if single:
        fit = fit_single_move(
            positions,
            shifts,
            deg_per_plane=deg_per_plane,
            nominal_step_um=nominal_step_um,
            geometry=geometry,
        )
    else:
        fit = fit_calibration(
            positions,
            shifts,
            deg_per_plane=deg_per_plane,
            nominal_step_um=nominal_step_um,
            geometry=geometry,
        )
    return fit, [int(s.n_beads) for s in shifts]


def result_json(
    outcome: AnalysisOutcome, *, status: str, error: str = ""
) -> dict[str, Any]:
    """The ``result.json`` content of ``outcome`` (strict JSON: no NaN)."""
    per_camera: dict[str, Any] = {}
    for cam, got in outcome.per_camera.items():
        if isinstance(got, CalibrationFit):
            per_camera[cam] = {"fit": to_json_dict(got)}
        else:
            per_camera[cam] = {"error": got}
    out: dict[str, Any] = {
        "format": RUN_FORMAT + "-result",
        "format_version": FORMAT_VERSION,
        "status": status,
        "error": error or outcome.error,
        "camera": outcome.camera,
        "deg_per_plane": outcome.deg_per_plane,
        "nominal_step_um": outcome.nominal_step_um,
        "reference_beads": dict(outcome.reference_beads),
        "matched_beads": {c: list(n) for c, n in outcome.matched_beads.items()},
        "fit": None if outcome.fit is None else to_json_dict(outcome.fit),
        "per_camera": per_camera,
    }
    strict: dict[str, Any] = strict_json(out)
    return strict


# --------------------------------------------------------------------------- #
# loading and re-analysis
# --------------------------------------------------------------------------- #


@dataclass
class StoredRun:
    """A run folder as read from disk: ``run.json`` and, if any, ``result.json``."""

    run_dir: Path
    run: dict[str, Any]
    result: dict[str, Any] | None
    volumes: list[VolumeEntry]

    @property
    def plan(self) -> dict[str, Any]:
        """The plan as stored (a plain dict)."""
        plan = self.run.get("plan")
        return plan if isinstance(plan, dict) else {}

    @property
    def galvo_record(self) -> dict[str, Any]:
        """The engine's ``galvo_scan`` record of the run (empty if none)."""
        rec = self.run.get("galvo_record")
        return rec if isinstance(rec, dict) else {}


def load_run(path: str | Path) -> StoredRun:
    """Read a run folder (or its ``run.json``).

    Raises
    ------
    RunFolderError
        If ``run.json`` is missing, unreadable or not a calibration run.
    """
    path = Path(path)
    run_dir = path.parent if path.name == RUN_FILE else path
    run = read_json(run_dir / RUN_FILE)
    if run.get("format") != RUN_FORMAT:
        raise RunFolderError(f"{run_dir / RUN_FILE} is not a galvo calibration run")
    version = run.get("format_version")
    if not isinstance(version, int) or version > FORMAT_VERSION:
        raise RunFolderError(
            f"{run_dir / RUN_FILE} has format version {version!r}; this software "
            f"reads up to {FORMAT_VERSION}"
        )
    raw_volumes = run.get("volumes", [])
    if not isinstance(raw_volumes, list):
        raise RunFolderError(f"{run_dir / RUN_FILE}: 'volumes' is not a list")
    volumes = [VolumeEntry.from_json(v) for v in raw_volumes]
    result: dict[str, Any] | None = None
    if (run_dir / RESULT_FILE).exists():
        try:
            result = read_json(run_dir / RESULT_FILE)
        except RunFolderError:
            result = None
    return StoredRun(run_dir=run_dir, run=run, result=result, volumes=volumes)


@dataclass
class RunAnalysis:
    """Result of :func:`analyze_run_folder`.

    ``status`` is ``"completed"`` when a fit was obtained, else ``"failed"`` with
    ``error`` saying why. ``missing`` lists, in plain sentences, what the folder
    lacks against its plan (volumes not measured, files absent, no result or
    restore report); ``run_status`` is the status stored in ``run.json``.
    ``reference_beads`` and ``matched_beads`` are as in :class:`AnalysisOutcome`.
    ``measured_at`` is the time of the last volume used by the chosen camera (ISO
    8601 with the timezone, ``""`` if unknown): pass it as ``when`` when accepting.
    """

    run_dir: Path
    status: str = "failed"
    error: str = ""
    camera: str = ""
    fit: CalibrationFit | None = None
    per_camera: dict[str, CalibrationFit | str] = field(default_factory=dict)
    volumes: list[VolumeEntry] = field(default_factory=list)
    galvo_record: dict[str, Any] = field(default_factory=dict)
    deg_per_plane: float = float("nan")
    nominal_step_um: float = float("nan")
    run_status: str = ""
    missing: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    reference_beads: dict[str, int] = field(default_factory=dict)
    matched_beads: dict[str, list[int]] = field(default_factory=dict)
    measured_at: str = ""


def deg_per_plane_of(galvo_record: Mapping[str, Any]) -> float:
    """``|amplitude_deg| / (num_slices - 1)`` of a ``galvo_scan`` record.

    :class:`~.analysis.CalibrationError` if the record lacks either value.
    """
    try:
        amplitude = float(galvo_record["amplitude_deg"])
        n = int(galvo_record["num_slices"])
    except (KeyError, TypeError, ValueError) as e:
        raise CalibrationError(
            "the galvo_scan record lacks a usable amplitude or slice count"
        ) from e
    if n < 2 or not math.isfinite(amplitude) or amplitude == 0:
        raise CalibrationError(
            f"the galvo_scan record has amplitude {amplitude} deg over {n} slices"
        )
    return abs(amplitude) / (n - 1)


def analyze_run_folder(
    path: str | Path,
    *,
    camera: str | None = None,
    geometry: Geometry | None = None,
) -> RunAnalysis:
    """Recompute the calibration of a run folder from its files alone.

    Uses only the stored projections, the read-back stage positions and the
    galvo record in ``run.json`` (nothing from the rig or the settings). The fit
    follows the ``mode`` of the stored plan (a plan without one is the full mode).
    Works on an incomplete folder with at least three volumes (two for the
    single-move mode) and lists what is missing. Never raises for bad data:
    problems are in ``error`` / ``missing``. ``camera`` forces the camera
    (default: the one with the most reference beads among those that fit).
    """
    run_dir = Path(path)
    if run_dir.name == RUN_FILE:
        run_dir = run_dir.parent
    out = RunAnalysis(run_dir=run_dir)
    try:
        stored = load_run(run_dir)
    except RunFolderError as e:
        out.error = str(e)
        return out
    out.volumes = stored.volumes
    out.galvo_record = stored.galvo_record
    out.run_status = str(stored.run.get("status", ""))
    out.missing = _missing(stored)

    plan = stored.plan
    try:
        out.nominal_step_um = float(plan["nominal_step_um"])
    except (KeyError, TypeError, ValueError):
        out.error = "run.json has no nominal step in its plan."
        return out
    try:
        out.deg_per_plane = deg_per_plane_of(stored.galvo_record)
    except CalibrationError as e:
        out.error = f"The galvo step in degrees is unknown: {e}."
        return out
    mode = plan.get("mode", FULL_MODE)  # a run written before the mode existed: full
    need = MIN_VOLUMES_SINGLE_MOVE if mode == SINGLE_MOVE_MODE else MIN_VOLUMES
    if len(stored.volumes) < need:
        out.error = (
            f"Only {len(stored.volumes)} volume(s) recorded; at least "
            f"{need} are needed."
        )
        return out

    cameras = sorted({c for v in stored.volumes for c in v.files})
    projections: dict[str, list[VolumeProjections | None]] = {c: [] for c in cameras}
    unreadable: set[tuple[int, str]] = set()
    for vol in stored.volumes:
        for cam in cameras:
            name = vol.files.get(cam)
            proj: VolumeProjections | None = None
            if name:
                try:
                    proj = VolumeProjections.load(run_dir / name)
                except Exception as e:
                    unreadable.add((vol.index, cam))
                    out.missing.append(
                        f"Volume {vol.index} of {cam}: {name} unreadable ({e})."
                    )
            projections[cam].append(proj)
    readbacks = [v.readback_um for v in stored.volumes]
    outcome = analyze_projections(
        readbacks,
        projections,
        deg_per_plane=out.deg_per_plane,
        nominal_step_um=out.nominal_step_um,
        camera=camera,
        geometry=geometry,
        galvo_record=stored.galvo_record,
        mode=mode,
    )
    out.per_camera = outcome.per_camera
    out.camera = outcome.camera
    out.fit = outcome.fit
    out.error = outcome.error
    out.reference_beads = dict(outcome.reference_beads)
    out.matched_beads = dict(outcome.matched_beads)
    out.status = "completed" if outcome.fit is not None else "failed"
    if outcome.fit is not None:
        out.warnings.extend(outcome.fit.warnings)
        out.measured_at = last_volume_time(
            [v for v in stored.volumes if (v.index, outcome.camera) not in unreadable],
            outcome.camera,
        )
    return out


def _missing(stored: StoredRun) -> list[str]:
    """What a run folder lacks against its own plan, in plain sentences."""
    notes: list[str] = []
    planned = stored.run.get("planned_offsets_um")
    n_planned = len(planned) if isinstance(planned, list) else None
    n_done = len(stored.volumes)
    if n_planned is not None and n_done < n_planned:
        notes.append(
            f"{n_planned - n_done} of {n_planned} planned volumes were not measured."
        )
    for vol in stored.volumes:
        if not vol.files:
            notes.append(f"Volume {vol.index} has no projection files.")
        for cam, name in vol.files.items():
            if not (stored.run_dir / name).exists():
                notes.append(f"Volume {vol.index} of {cam}: {name} is missing.")
    status = str(stored.run.get("status", ""))
    if status == "running":
        notes.append("The run never finished (status 'running'): it was interrupted.")
    elif status and status != "completed":
        notes.append(f"The run ended as '{status}'.")
    if stored.result is None:
        notes.append("There is no result.json.")
    if not stored.run.get("restore"):
        notes.append("There is no restore report: the rig may not have been restored.")
    return notes
