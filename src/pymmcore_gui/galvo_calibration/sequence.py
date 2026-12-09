"""The galvo slice calibration sequence: drive the rig, measure, always restore.

:class:`CalibrationSequence` takes a reference bead volume and volumes after XY
stage moves (read back after every move), reduces each frame to projections as
it arrives, saves a run folder (see :mod:`.storage`), fits the slice step and
slope (see :mod:`.analysis`) and in every case puts the rig back: lasers off,
stage, galvo offset and position, laser preset, autoshutter.

Every volume is an ordinary ``useq.MDASequence`` run with ``mmc.run_mda`` through
the registered ``ASISPIMEngine``, with no metadata and no output path, so the
Argus stream skips it and nothing is saved as science data. The engine's own
teardown restores the galvo sweep and switches the lasers off after each
volume; this sequence does not rely on it.

No Qt here: :meth:`CalibrationSequence.run` blocks and is meant for a worker
thread; :meth:`CalibrationSequence.cancel` may be called from any thread.
Nothing here writes Settings.
"""

from __future__ import annotations

import importlib
import logging
import math
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import TYPE_CHECKING, Any, NamedTuple

import useq

import pymmcore_gui
from pymmcore_gui.asi_z_stack import asi_controller
from pymmcore_gui.asi_z_stack.common import HardwareConstants
from pymmcore_gui.asi_z_stack.engine import ASISPIMEngine
from pymmcore_gui.asi_z_stack.galvo_position import (
    SLICE_OFFSET_PROP,
    move_galvo_slice,
    read_galvo_position,
)
from pymmcore_gui.galvo_calibration import storage
from pymmcore_gui.galvo_calibration.analysis import (
    CALIBRATION_MODES,
    FULL_MODE,
    SINGLE_MOVE_MIN_PLANES,
    SINGLE_MOVE_MODE,
    CalibrationError,
    CalibrationFit,
    ProjectionAccumulator,
    VolumeProjections,
)

if TYPE_CHECKING:
    from collections.abc import Callable
    from pathlib import Path

    from numpy.typing import NDArray
    from pymmcore_plus import CMMCorePlus

__all__ = [
    "DEFAULT_JOIN_TIMEOUT_S",
    "FOREIGN_SENTENCE",
    "FOREIGN_STEP",
    "HARD_MOVE_LIMIT_UM",
    "RESTORE_MARGIN_S",
    "WORST_CASE_STOP_S",
    "CalibrationPlan",
    "CalibrationRun",
    "CalibrationSequence",
    "Progress",
    "RestoreStep",
    "check_ready",
    "opm_mode_problem",
]

logger = logging.getLogger(__name__)

#: No plan may move the stage further than this from its start position (um).
HARD_MOVE_LIMIT_UM = 100.0
#: The largest move may be at most this fraction of the scan length.
MAX_MOVE_FRACTION_OF_SCAN = 0.25
#: Fewest planes per volume.
MIN_SLICES = 21
#: A stage read back further than this from the target (um), or than
#: :data:`STAGE_MISS_FRACTION` of the move, fails the run.
STAGE_MISS_FLOOR_UM = 0.5
STAGE_MISS_FRACTION = 0.10
#: A stage restore that reads back further than this from the start (um) is
#: reported as not restored.
RESTORE_TOLERANCE_UM = 1.0
#: Galvo position tolerance of the restore (deg), as in ``galvo_position``.
GALVO_TOLERANCE_DEG = 0.01
#: Default longest join of the MDA thread (s): once after a volume timed out or
#: was cancelled, and once more in the restore step that stops a volume.
DEFAULT_JOIN_TIMEOUT_S = 30.0
#: Allowance (s) for the rest of the restore after those joins (stage and galvo
#: moves with their waits, laser preset, autoshutter).
RESTORE_MARGIN_S = 30.0
#: The longest a stop (cancel, restore) can take when a volume does not end when
#: asked to: two joins and the restore margin. Whoever waits for the sequence to
#: stop (the panel on close) must wait longer than this.
WORST_CASE_STOP_S = 2 * DEFAULT_JOIN_TIMEOUT_S + RESTORE_MARGIN_S
#: Step name and sentence of a restore that ran while someone else's acquisition
#: was running.
FOREIGN_STEP = "foreign_acquisition"
FOREIGN_SENTENCE = (
    "another acquisition was running while the calibration put the rig back: "
    "lasers were switched off and the stage and galvo were moved under it; "
    "discard that acquisition"
)
EPI_MODE_MESSAGE = "EPI mode is active; switch to OPM first."


def _now() -> datetime:
    return datetime.now().astimezone()


def _iso(when: datetime) -> str:
    return when.isoformat(timespec="seconds")


# --------------------------------------------------------------------------- #
# plan
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class CalibrationPlan:
    """What to measure.

    ``num_slices`` planes per volume at the nominal step ``nominal_step_um``.
    ``mode`` ``"full"`` (the default): a reference volume and, for every distance
    in ``move_distances_um``, volumes after moves of ``+d`` and ``-d`` along stage
    X and stage Y, then a return to the start (see :meth:`stage_offsets`).
    ``mode`` ``"single_move"`` (the fallback): a reference volume, ONE volume
    after a move of ``+d`` along ``move_axis`` (``"x"``, the scan axis of this
    rig, or ``"y"``) and a return to the start; ``move_distances_um`` then holds
    exactly one distance and the result is the labelled single-move fit.
    ``camera`` None chooses the camera automatically (the one whose reference
    volume holds the most beads among those that fit). ``max_move_um`` caps every
    move (and is itself capped by :data:`HARD_MOVE_LIMIT_UM`).
    """

    laser_config: str
    laser_group: str
    out_dir: Path
    num_slices: int = 161
    nominal_step_um: float = 0.5
    exposure_ms: float = 20.0
    move_distances_um: tuple[float, ...] = (10.0, 20.0)
    settle_s: float = 0.5
    sample: str = ""
    camera: str | None = None
    max_move_um: float = 50.0
    mode: str = FULL_MODE
    move_axis: str = "x"

    @property
    def scan_length_um(self) -> float:
        """Nominal length of the scan, ``(num_slices - 1) * nominal_step_um``."""
        return (self.num_slices - 1) * self.nominal_step_um

    def validate(self) -> list[str]:
        """Problems that forbid this plan, as plain sentences (empty if none)."""
        problems: list[str] = []
        if not self.laser_config:
            problems.append("No laser preset is set.")
        if not self.laser_group:
            problems.append("No laser config group is set.")
        if not isinstance(self.num_slices, int) or self.num_slices < MIN_SLICES:
            problems.append(
                f"At least {MIN_SLICES} planes per volume are needed "
                f"(the plan has {self.num_slices})."
            )
        if not _positive(self.nominal_step_um):
            problems.append(
                f"The nominal step must be above 0 um (got {self.nominal_step_um})."
            )
        if not _positive(self.exposure_ms):
            problems.append(
                f"The exposure must be above 0 ms (got {self.exposure_ms})."
            )
        if not (math.isfinite(self.settle_s) and self.settle_s >= 0):
            problems.append(
                f"The settle time must be 0 s or more (got {self.settle_s})."
            )
        if not _positive(self.max_move_um) or self.max_move_um > HARD_MOVE_LIMIT_UM:
            problems.append(
                f"The move limit must be above 0 and at most {HARD_MOVE_LIMIT_UM:g} um "
                f"(got {self.max_move_um})."
            )
        if self.mode not in CALIBRATION_MODES:
            problems.append(
                f"The calibration mode must be one of {', '.join(CALIBRATION_MODES)} "
                f"(got {self.mode!r})."
            )
        if self.mode == SINGLE_MOVE_MODE:
            if self.move_axis not in ("x", "y"):
                problems.append(
                    f"The move axis must be 'x' or 'y' (got {self.move_axis!r})."
                )
            if len(self.move_distances_um) != 1:
                problems.append(
                    "The single-move mode needs exactly one stage move distance "
                    f"(the plan has {len(self.move_distances_um)})."
                )
        if not self.move_distances_um:
            problems.append("No stage move distance is set.")
        for d in self.move_distances_um:
            if not _positive(d):
                problems.append(f"A move distance must be above 0 um (got {d}).")
            elif d > self.max_move_um or d > HARD_MOVE_LIMIT_UM:
                problems.append(
                    f"The move of {d:g} um is above the limit of "
                    f"{min(self.max_move_um, HARD_MOVE_LIMIT_UM):g} um."
                )
        good = [d for d in self.move_distances_um if _positive(d)]
        scan = self.scan_length_um
        if good and _positive(scan) and max(good) > MAX_MOVE_FRACTION_OF_SCAN * scan:
            problems.append(
                f"The largest move ({max(good):g} um) is more than "
                f"{100 * MAX_MOVE_FRACTION_OF_SCAN:.0f} % of the scan length "
                f"({scan:g} um): the beads would leave the volume. Use smaller "
                "moves or more planes."
            )
        return problems

    def notes(self) -> list[str]:
        """Advice that does not forbid the plan, as plain sentences (empty if none).

        Only the single-move mode has any: a move that shifts the beads by fewer
        than :data:`~.analysis.SINGLE_MOVE_MIN_PLANES` planes at the nominal step
        (bead localisation, about 0.1 plane, then costs that fraction of the step).
        """
        notes: list[str] = []
        if (
            self.mode == SINGLE_MOVE_MODE
            and len(self.move_distances_um) == 1
            and _positive(self.move_distances_um[0])
            and _positive(self.nominal_step_um)
        ):
            d = float(self.move_distances_um[0])
            planes = d / self.nominal_step_um
            if planes < SINGLE_MOVE_MIN_PLANES:
                min_um = 2 * SINGLE_MOVE_MIN_PLANES * self.nominal_step_um
                notes.append(
                    f"The move of {d:g} um shifts the beads by only about "
                    f"{planes:.0f} planes at the nominal {self.nominal_step_um:g} um "
                    f"step; bead localisation then adds roughly {10 / planes:.0f} % "
                    f"error. {min_um:g} um or more is better."
                )
        return notes

    def stage_offsets(self) -> list[tuple[float, float]]:
        """Stage offsets from the start, in order: reference, the moves, return."""
        if self.mode == SINGLE_MOVE_MODE:
            d = float(self.move_distances_um[0])
            move = (0.0, d) if self.move_axis == "y" else (d, 0.0)
            return [(0.0, 0.0), move, (0.0, 0.0)]
        offsets = [(0.0, 0.0)]
        for d in self.move_distances_um:
            d = float(d)
            offsets += [(d, 0.0), (-d, 0.0), (0.0, d), (0.0, -d)]
        offsets.append((0.0, 0.0))
        return offsets

    def to_json(self) -> dict[str, Any]:
        """Plain dict for ``run.json``."""
        return {
            "laser_config": self.laser_config,
            "laser_group": self.laser_group,
            "out_dir": str(self.out_dir),
            "num_slices": self.num_slices,
            "nominal_step_um": self.nominal_step_um,
            "exposure_ms": self.exposure_ms,
            "move_distances_um": [float(d) for d in self.move_distances_um],
            "settle_s": self.settle_s,
            "sample": self.sample,
            "camera": self.camera,
            "max_move_um": self.max_move_um,
            "mode": self.mode,
            "move_axis": self.move_axis,
        }


def _positive(value: float) -> bool:
    try:
        return math.isfinite(value) and value > 0
    except TypeError:
        return False


def opm_mode_problem() -> str | None:
    """A sentence if the scope is in EPI mode, else None.

    Reads the mode of ``pymmcore_gui.epi._mode`` (``current_mode()`` against
    ``ScopeMode.EPI``) when that module exists. None when it cannot be imported
    (a build without the EPI mode: always the light-sheet engine) and, with a
    debug log, when it fails in any other way.
    """
    try:
        mode = importlib.import_module("pymmcore_gui.epi._mode")
    except ImportError:
        return None
    except Exception as e:
        logger.debug("Could not import the EPI mode module: %r", e)
        return None
    try:
        if mode.current_mode() is mode.ScopeMode.EPI:
            return EPI_MODE_MESSAGE
    except Exception as e:
        logger.debug("Could not read the scope mode: %r", e)
    return None


def _engine_problem(mmc: CMMCorePlus) -> str | None:
    """A sentence if the engine now installed is not the light-sheet engine.

    The engine is read from ``mmc.mda.engine`` on every call: switching the scope
    mode installs a new engine object.
    """
    if isinstance(mmc.mda.engine, ASISPIMEngine):
        return None
    return (
        "The acquisition engine is not the light-sheet engine (the ASI SPIM engine): "
        "the rig configuration is not loaded or the OPM mode is not active."
    )


def _hw_for(mmc: CMMCorePlus, hw: HardwareConstants | None) -> HardwareConstants:
    if hw is not None:
        return hw
    engine = getattr(getattr(mmc, "mda", None), "engine", None)
    if isinstance(engine, ASISPIMEngine):
        return engine.hw
    return HardwareConstants()


def check_ready(
    mmc: CMMCorePlus, plan: CalibrationPlan, *, hw: HardwareConstants | None = None
) -> list[str]:
    """Problems that forbid starting ``plan`` now (empty if none).

    Only reads: the plan, whether an MDA runs, the scope mode, the engine type,
    the XY stage, the laser preset and the galvo device. Changes no hardware
    state.
    """
    problems = list(plan.validate())

    def check(what: str, fn: Callable[[], str | None]) -> None:
        try:
            msg = fn()
        except Exception as e:
            msg = f"Could not check {what}: {e}"
        if msg:
            problems.append(msg)

    check(
        "whether an acquisition runs",
        lambda: "An acquisition is running." if mmc.mda.is_running() else None,
    )
    mode_problem = opm_mode_problem()
    if mode_problem:
        problems.append(mode_problem)  # the engine is the EPI one then: say why
    else:
        check("the acquisition engine", lambda: _engine_problem(mmc))
    check(
        "the XY stage",
        lambda: None if mmc.getXYStageDevice() else "No XY stage is loaded.",
    )

    def preset() -> str | None:
        if plan.laser_group not in mmc.getAvailableConfigGroups():
            return f"There is no config group {plan.laser_group!r}."
        if plan.laser_config not in mmc.getAvailableConfigs(plan.laser_group):
            return f"{plan.laser_config!r} is not a preset of {plan.laser_group!r}."
        return None

    if plan.laser_config and plan.laser_group:
        check("the laser preset", preset)
    galvo = _hw_for(mmc, hw).galvo_a_label
    check(
        "the galvo",
        lambda: None
        if galvo in mmc.getLoadedDevices()
        else f"The galvo {galvo!r} is not loaded.",
    )
    return problems


# --------------------------------------------------------------------------- #
# results
# --------------------------------------------------------------------------- #


class RestoreStep(NamedTuple):
    """Outcome of one restore step: its name, whether it worked, and what."""

    step: str
    ok: bool
    detail: str


@dataclass(frozen=True)
class Progress:
    """What the sequence is doing: ``volumes_done`` of ``volumes_total``."""

    message: str
    volumes_done: int
    volumes_total: int


@dataclass
class CalibrationRun:
    """Result of :meth:`CalibrationSequence.run`.

    ``status`` is ``"completed"`` (a fit was obtained), ``"cancelled"`` or
    ``"failed"`` (``error`` says why). ``fit`` is the chosen camera's fit;
    ``per_camera`` maps every camera to its fit or the reason it failed.
    ``restore`` lists every restore step in order; ``restored_ok`` is True only
    if all of them worked. ``measured_at`` is the time of the last volume used
    (ISO 8601 with the timezone, ``""`` until a fit exists): pass it as ``when``
    when accepting. ``reference_beads`` and ``matched_beads`` are the
    bead counts of :class:`~.storage.AnalysisOutcome`.
    """

    plan: CalibrationPlan
    run_dir: Path | None = None
    status: str = "running"
    error: str = ""
    fit: CalibrationFit | None = None
    camera: str = ""
    per_camera: dict[str, CalibrationFit | str] = field(default_factory=dict)
    volumes: list[storage.VolumeEntry] = field(default_factory=list)
    galvo_record: dict[str, Any] = field(default_factory=dict)
    restore: list[RestoreStep] = field(default_factory=list)
    restored_ok: bool = True
    started_at: str = ""
    finished_at: str = ""
    warnings: list[str] = field(default_factory=list)
    reference_beads: dict[str, int] = field(default_factory=dict)
    matched_beads: dict[str, list[int]] = field(default_factory=dict)
    measured_at: str = ""


@dataclass
class _StartState:
    """What the rig looked like before the sequence touched it (None: unknown)."""

    xy_stage: str = ""
    xy_um: tuple[float, float] | None = None
    galvo_label: str = ""
    galvo_offset: str | None = None
    galvo_position: tuple[float, float] | None = None
    laser_preset: str | None = None
    autoshutter: bool | None = None

    def to_json(self) -> dict[str, Any]:
        return {
            "xy_stage": self.xy_stage,
            "xy_um": None if self.xy_um is None else list(self.xy_um),
            "galvo_label": self.galvo_label,
            "galvo_offset_deg": self.galvo_offset,
            "galvo_position_deg": (
                None if self.galvo_position is None else list(self.galvo_position)
            ),
            "laser_preset": self.laser_preset,
            "autoshutter": self.autoshutter,
        }


class _Failure(Exception):
    """An operational failure that ends the measurement (status ``failed``)."""


class _Cancelled(Exception):
    """The user cancelled (status ``cancelled``)."""


# --------------------------------------------------------------------------- #
# the frame collector
# --------------------------------------------------------------------------- #


class _VolumeCollector:
    """Output handler for one volume: projections per camera, frame counts.

    Runs on the runner's relay thread. ``frameReady`` never raises: the first
    error is kept and fails the volume afterwards.
    """

    def __init__(self, n_planes: int) -> None:
        self.n_planes = n_planes
        self.accumulators: dict[str, ProjectionAccumulator] = {}
        self.counts: dict[str, int] = {}
        self.galvo_record: dict[str, Any] | None = None
        self.error = ""
        self.started = False
        self.finished = False
        self.canceled = False

    def sequenceStarted(self, sequence: Any, meta: Any) -> None:
        self.started = True
        try:
            rec = meta["extra"]["galvo_scan"]
            if isinstance(rec, dict):
                self.galvo_record = dict(rec)
        except Exception:
            self.galvo_record = None

    def frameReady(self, img: NDArray[Any], event: useq.MDAEvent, meta: Any) -> None:
        try:
            camera = str(meta["camera_device"])
            k = int(event.index["z"])
            acc = self.accumulators.get(camera)
            if acc is None:
                rows, cols = img.shape[-2], img.shape[-1]
                acc = ProjectionAccumulator(self.n_planes, rows, cols)
                self.accumulators[camera] = acc
            acc.add_plane(k, img)
            self.counts[camera] = self.counts.get(camera, 0) + 1
        except Exception as e:
            if not self.error:
                self.error = f"{type(e).__name__}: {e}"

    def sequenceCanceled(self, sequence: Any) -> None:
        self.canceled = True

    def sequenceFinished(self, sequence: Any) -> None:
        self.finished = True


def _default_lasers_off() -> None:
    asi_controller.close_all_lasers()


# --------------------------------------------------------------------------- #
# the sequence
# --------------------------------------------------------------------------- #


class CalibrationSequence:
    """Run a calibration plan on the rig (blocking; for a worker thread).

    Parameters
    ----------
    mmc : CMMCorePlus
        The core, with the ``ASISPIMEngine`` registered.
    plan : CalibrationPlan
        What to measure.
    hw : HardwareConstants | None
        Device labels; default: the registered engine's.
    lasers_off : Callable[[], None] | None
        Switches every laser off; default ``asi_controller.close_all_lasers``.
    sleep : Callable[[float], None]
        Used for the settle wait after each stage move.
    clock : Callable[[], datetime]
        Timezone-aware now, for the run folder name and timestamps.
    on_progress : Callable[[Progress], None] | None
        Called (on the worker thread) at every step; its errors are logged.
    volume_timeout_s : float | None
        Longest wait for one volume; default from the plane count and exposure.
    """

    def __init__(
        self,
        mmc: CMMCorePlus,
        plan: CalibrationPlan,
        *,
        hw: HardwareConstants | None = None,
        lasers_off: Callable[[], None] | None = None,
        sleep: Callable[[float], None] = time.sleep,
        clock: Callable[[], datetime] = _now,
        on_progress: Callable[[Progress], None] | None = None,
        volume_timeout_s: float | None = None,
        poll_s: float = 0.05,
        join_timeout_s: float = DEFAULT_JOIN_TIMEOUT_S,
    ) -> None:
        self._mmc = mmc
        self.plan = plan
        self._hw_arg = hw
        self._lasers_off = lasers_off or _default_lasers_off
        self._sleep = sleep
        self._clock = clock
        self._on_progress = on_progress
        self._volume_timeout_s = volume_timeout_s
        self._poll_s = poll_s
        self._join_timeout_s = join_timeout_s
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None

    # -- control -------------------------------------------------------------
    def cancel(self) -> None:
        """Ask the sequence to stop (thread-safe, idempotent).

        Checked between steps; a running volume is cancelled through the MDA
        runner. The restore runs as after any other ending.
        """
        self._cancel.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            try:
                self._mmc.mda.cancel()
            except Exception as e:
                logger.warning("Could not cancel the calibration volume: %r", e)

    @property
    def cancel_requested(self) -> bool:
        """True once :meth:`cancel` was called."""
        return self._cancel.is_set()

    # -- run -----------------------------------------------------------------
    def run(self) -> CalibrationRun:
        """Measure, analyse, save and restore. Blocking.

        Never raises for operational failures (hardware errors, too few
        frames, no fit, cancel): they are in the returned run. The restore
        runs whenever the rig was touched, whatever happened.
        """
        plan = self.plan
        result = CalibrationRun(plan=plan, started_at=_iso(self._clock()))
        problems = check_ready(self._mmc, plan, hw=self._hw_arg)
        if problems:
            result.status = "failed"
            result.error = " ".join(problems)
            result.finished_at = _iso(self._clock())
            return result
        try:
            result.run_dir = storage.new_run_dir(plan.out_dir, self._clock())
        except OSError as e:
            result.status = "failed"
            result.error = f"Could not create the run folder in {plan.out_dir}: {e}"
            result.finished_at = _iso(self._clock())
            return result

        state = _StartState()
        try:
            self._remember(state, result)
            self._save_run(result, state)
            projections = self._measure(result, state)
            self._analyse(result, projections)
        except _Cancelled as e:
            result.status = "cancelled"
            result.error = str(e)
        except _Failure as e:
            result.status = "failed"
            result.error = str(e)
        except Exception as e:
            logger.exception("Galvo calibration failed unexpectedly")
            result.status = "failed"
            result.error = f"Unexpected error: {e!r}"
        finally:
            result.restore = self._restore(state)
            result.restored_ok = all(s.ok for s in result.restore)
            if not result.restored_ok:
                bad = "; ".join(
                    f"{s.step}: {s.detail}" for s in result.restore if not s.ok
                )
                result.warnings.append(f"The rig was not fully restored ({bad}).")
            result.finished_at = _iso(self._clock())
            try:
                self._save_run(result, state)
            except Exception as e:
                logger.warning("Could not write the final run.json: %r", e)
                result.warnings.append(
                    f"Could not write the final run.json ({e}): the folder still "
                    "says the run is not finished, so it cannot be accepted after "
                    "it is loaded again."
                )
        logger.info(
            "Galvo calibration %s%s; restored_ok=%s; folder %s",
            result.status,
            f" ({result.error})" if result.error else "",
            result.restored_ok,
            result.run_dir,
        )
        return result

    # -- steps ---------------------------------------------------------------
    def _progress(self, message: str, done: int, total: int) -> None:
        logger.info("Galvo calibration: %s", message)
        if self._on_progress is None:
            return
        try:
            self._on_progress(Progress(message, done, total))
        except Exception as e:
            logger.warning("Progress callback failed: %r", e)

    def _check_cancel(self, where: str) -> None:
        if self._cancel.is_set():
            raise _Cancelled(f"Cancelled {where}.")

    def _check_scope(self, where: str) -> None:
        """Fail if the scope was switched to EPI or lost its light-sheet engine.

        Checked before every stage move and every volume: the mode can be
        switched between two volumes, and the switch installs a new engine.
        """
        problem = opm_mode_problem() or _engine_problem(self._mmc)
        if problem:
            logger.warning("Calibration stopped %s: %s", where, problem)
            raise _Failure(problem)

    def _remember(self, state: _StartState, result: CalibrationRun) -> None:
        """Read the start state; every value that cannot be read stays None."""
        mmc = self._mmc
        plan = self.plan
        hw = _hw_for(mmc, self._hw_arg)
        state.galvo_label = hw.galvo_a_label

        def read(what: str, fn: Callable[[], Any]) -> Any:
            try:
                return fn()
            except Exception as e:
                result.warnings.append(f"Could not read the start {what}: {e}")
                return None

        state.autoshutter = read("autoshutter", lambda: bool(mmc.getAutoShutter()))
        state.laser_preset = read(
            "laser preset", lambda: str(mmc.getCurrentConfig(plan.laser_group))
        )
        state.galvo_offset = read(
            "galvo offset",
            lambda: str(mmc.getProperty(state.galvo_label, SLICE_OFFSET_PROP)),
        )
        state.galvo_position = read_galvo_position(mmc, state.galvo_label)
        if state.galvo_position is None:
            result.warnings.append("Could not read the start galvo position.")
        try:
            state.xy_stage = str(mmc.getXYStageDevice())
            x, y = mmc.getXYPosition()
            state.xy_um = (float(x), float(y))
        except Exception as e:
            raise _Failure(f"Could not read the stage position: {e}") from e

    def _measure(
        self, result: CalibrationRun, state: _StartState
    ) -> dict[str, list[VolumeProjections]]:
        """Move, read back and take one volume per stage offset."""
        plan = self.plan
        assert state.xy_um is not None
        x0, y0 = state.xy_um
        offsets = plan.stage_offsets()
        total = len(offsets)
        projections: dict[str, list[VolumeProjections]] = {}
        previous = (x0, y0)
        for i, (dx, dy) in enumerate(offsets):
            self._check_cancel(f"before volume {i + 1} of {total}")
            self._check_scope(f"before volume {i + 1} of {total}")
            target = (x0 + dx, y0 + dy)
            if i == 0:
                readback = (x0, y0)
            else:
                self._progress(
                    f"Moving the stage to offset ({dx:+g}, {dy:+g}) um", i, total
                )
                readback = self._move(target, previous, (dx, dy))
            previous = readback
            self._check_scope(f"before volume {i + 1} of {total}")
            self._progress(f"Volume {i + 1} of {total}", i, total)
            entry, vol_proj = self._volume(i, (dx, dy), target, readback, result)
            for cam, proj in vol_proj.items():
                projections.setdefault(cam, []).append(proj)
            if result.run_dir is not None:
                for cam, proj in vol_proj.items():
                    proj.save(result.run_dir / entry.files[cam])
            result.volumes.append(entry)
            try:
                self._save_run(result, state)
            except Exception as e:  # a locked run.json must not end the measurement
                logger.warning("Could not update run.json after volume %d: %r", i, e)
                result.warnings.append(
                    f"Could not update run.json after volume {i + 1} ({e}); the "
                    "measurement continues and run.json is rewritten at the end."
                )
        self._progress("All volumes taken; analysing", total, total)
        return projections

    def _move(
        self,
        target: tuple[float, float],
        previous: tuple[float, float],
        offset: tuple[float, float],
    ) -> tuple[float, float]:
        mmc = self._mmc
        dx, dy = offset
        try:
            mmc.setXYPosition(*target)
            mmc.waitForDevice(mmc.getXYStageDevice())
        except Exception as e:
            raise _Failure(
                f"The stage move to offset ({dx:+g}, {dy:+g}) um failed: {e}"
            ) from e
        self._sleep(self.plan.settle_s)
        self._check_cancel("after a stage move")
        try:
            x, y = mmc.getXYPosition()
            readback = (float(x), float(y))
        except Exception as e:
            raise _Failure(f"Could not read the stage back: {e}") from e
        miss = math.hypot(readback[0] - target[0], readback[1] - target[1])
        move = math.hypot(target[0] - previous[0], target[1] - previous[1])
        tol = max(STAGE_MISS_FLOOR_UM, STAGE_MISS_FRACTION * move)
        if not miss <= tol:
            raise _Failure(
                f"The stage did not reach offset ({dx:+g}, {dy:+g}) um: it reads "
                f"({readback[0]:.2f}, {readback[1]:.2f}), {miss:.2f} um from the "
                f"target (allowed {tol:.2f} um)."
            )
        return readback

    def _mda_sequence(self) -> useq.MDASequence:
        plan = self.plan
        return useq.MDASequence(
            channels=(
                useq.Channel(
                    config=plan.laser_config,
                    group=plan.laser_group,
                    exposure=plan.exposure_ms,
                ),
            ),
            z_plan=useq.ZRangeAround(
                range=plan.scan_length_um, step=plan.nominal_step_um
            ),
        )

    def _timeout_s(self) -> float:
        if self._volume_timeout_s is not None:
            return self._volume_timeout_s
        per_plane_s = self.plan.exposure_ms / 1000.0 + 0.05
        return max(60.0, 3.0 * self.plan.num_slices * per_plane_s + 30.0)

    def _volume(
        self,
        index: int,
        offset: tuple[float, float],
        target: tuple[float, float],
        readback: tuple[float, float],
        result: CalibrationRun,
    ) -> tuple[storage.VolumeEntry, dict[str, VolumeProjections]]:
        """Take one volume through the MDA runner and check it."""
        mmc = self._mmc
        plan = self.plan
        n = plan.num_slices
        label = f"volume {index + 1}"
        seq = self._mda_sequence()
        if seq.z_plan is None or seq.z_plan.num_positions() != n:
            raise _Failure(f"The z plan does not give {n} planes.")
        collector = _VolumeCollector(n)
        try:
            thread = mmc.run_mda(seq, output=collector)
        except Exception as e:
            if self._foreign_running():
                raise _Failure(
                    f"Could not start {label}: another acquisition is running "
                    "(it was not started by the calibration), so the calibration "
                    "stops. Do not start an acquisition while a calibration runs."
                ) from e
            raise _Failure(f"Could not start {label}: {e}") from e
        self._thread = thread
        timed_out = self._wait(thread)
        if thread.is_alive():
            raise _Failure(f"The acquisition of {label} did not stop.")
        self._thread = None
        self._check_cancel(f"during {label}")
        if timed_out:
            raise _Failure(
                f"{label.capitalize()} did not finish within {self._timeout_s():g} s."
            )

        status = getattr(mmc.mda, "status", None)
        reason = getattr(status, "finish_reason", None)
        if reason is not None:
            reason_text = str(getattr(reason, "value", reason)).lower()
            if reason_text != "completed":
                raise _Failure(
                    f"The acquisition of {label} ended as '{reason_text}' "
                    "(see the log for the cause)."
                )
        if collector.error:
            raise _Failure(f"Frame handling failed in {label}: {collector.error}")
        if not collector.counts:
            raise _Failure(f"No camera delivered a frame in {label}.")
        expected_cams = set(result.volumes[0].files) if result.volumes else None
        if expected_cams is not None and set(collector.counts) != expected_cams:
            raise _Failure(
                f"{label.capitalize()} came from cameras {sorted(collector.counts)}, "
                f"the reference from {sorted(expected_cams)}."
            )
        short = {c: k for c, k in collector.counts.items() if k != n}
        if short:
            got = ", ".join(f"{c} {k}" for c, k in sorted(short.items()))
            raise _Failure(
                f"In {label} a camera delivered other than {n} planes ({got})."
            )

        rec = collector.galvo_record
        if rec is None:
            raise _Failure(
                f"The engine did not report its galvo sweep for {label} "
                "(no galvo_scan record)."
            )
        if rec.get("num_slices") != n:
            raise _Failure(
                f"The galvo swept {rec.get('num_slices')} slices in {label}, not {n}."
            )
        try:
            storage.deg_per_plane_of(rec)
        except CalibrationError as e:
            raise _Failure(f"Unusable galvo record in {label}: {e}") from e
        if not result.galvo_record:
            result.galvo_record = dict(rec)
        elif rec.get("amplitude_deg") != result.galvo_record.get("amplitude_deg"):
            raise _Failure(
                f"The galvo amplitude changed between volumes "
                f"({result.galvo_record.get('amplitude_deg')} then "
                f"{rec.get('amplitude_deg')} deg): the slope setting changed "
                "during the run."
            )
        try:
            preset = mmc.getCurrentConfig(plan.laser_group)
        except Exception as e:
            raise _Failure(f"Could not read the laser preset: {e}") from e
        if preset != plan.laser_config:
            raise _Failure(
                f"The laser preset {plan.laser_config!r} was not applied in {label} "
                f"({plan.laser_group!r} reads {preset!r})."
            )

        projections: dict[str, VolumeProjections] = {}
        for cam, acc in collector.accumulators.items():
            try:
                projections[cam] = acc.result()
            except CalibrationError as e:
                raise _Failure(f"{label.capitalize()} of {cam}: {e}") from e
        entry = storage.VolumeEntry(
            index=index,
            offset_um=offset,
            commanded_um=target,
            readback_um=readback,
            files={c: storage.projection_file_name(index, c) for c in projections},
            frames=dict(collector.counts),
            time=_iso(self._clock()),
        )
        return entry, projections

    def _wait(self, thread: threading.Thread) -> bool:
        """Join the MDA thread, passing a cancel on; True if it timed out.

        A cancel is passed on once and the thread gets one join (the join
        timeout) to end; if it is still alive the caller reports it and the
        restore looks again. The wait never runs on to the volume's own timeout.
        """
        deadline = time.monotonic() + self._timeout_s()
        while True:
            thread.join(self._poll_s)
            if not thread.is_alive():
                return False
            if self._cancel.is_set():
                self._mmc.mda.cancel()
                thread.join(self._join_timeout_s)
                return False
            if time.monotonic() > deadline:
                logger.warning("Calibration volume timed out; cancelling it")
                self._mmc.mda.cancel()
                thread.join(self._join_timeout_s)
                return True

    def _analyse(
        self, result: CalibrationRun, projections: dict[str, list[VolumeProjections]]
    ) -> None:
        plan = self.plan
        deg_per_plane = storage.deg_per_plane_of(result.galvo_record)
        readbacks = [v.readback_um for v in result.volumes]
        outcome = storage.analyze_projections(
            readbacks,
            dict(projections),
            deg_per_plane=deg_per_plane,
            nominal_step_um=plan.nominal_step_um,
            camera=plan.camera,
            galvo_record=result.galvo_record,
            mode=plan.mode,
        )
        result.per_camera = outcome.per_camera
        result.camera = outcome.camera
        result.fit = outcome.fit
        result.reference_beads = dict(outcome.reference_beads)
        result.matched_beads = dict(outcome.matched_beads)
        if outcome.fit is not None:
            result.status = "completed"
            result.measured_at = storage.last_volume_time(
                result.volumes, outcome.camera
            )
            result.warnings.extend(outcome.fit.warnings)
        else:
            result.status = "failed"
            result.error = outcome.error
        if result.run_dir is not None:
            storage.write_json_atomic(
                result.run_dir / storage.RESULT_FILE,
                storage.result_json(outcome, status=result.status),
            )

    # -- restore ---------------------------------------------------------------
    def _restore(self, state: _StartState) -> list[RestoreStep]:
        """Put the rig back; each step guarded, all reported, in a fixed order."""
        steps: list[RestoreStep] = []

        def step(name: str, fn: Callable[[], tuple[bool, str]]) -> None:
            try:
                ok, detail = fn()
            except Exception as e:
                ok, detail = False, f"{type(e).__name__}: {e}"
            if not ok:
                logger.warning("Calibration restore step %s failed: %s", name, detail)
            steps.append(RestoreStep(name, ok, detail))

        step("acquisition", self._restore_mda)
        foreign = self._foreign_running()
        step("lasers_off", self._restore_lasers)
        step("stage", lambda: self._restore_stage(state))
        step("galvo_offset", lambda: self._restore_galvo_offset(state))
        step("galvo_position", lambda: self._restore_galvo_position(state))
        step("laser_preset", lambda: self._restore_preset(state))
        step("autoshutter", lambda: self._restore_autoshutter(state))
        if foreign or self._foreign_running():
            logger.warning("Calibration restore ran under another acquisition")
            steps.append(RestoreStep(FOREIGN_STEP, False, FOREIGN_SENTENCE))
        return steps

    def _foreign_running(self) -> bool:
        """True if an MDA runs that is not this sequence's own volume."""
        try:
            running = bool(self._mmc.mda.is_running())
        except Exception:
            return False
        thread = self._thread
        return running and (thread is None or not thread.is_alive())

    def _restore_mda(self) -> tuple[bool, str]:
        thread = self._thread
        if thread is None or not thread.is_alive():
            return True, "no calibration volume running"
        self._mmc.mda.cancel()
        thread.join(self._join_timeout_s)
        if thread.is_alive():
            return False, f"the volume did not stop within {self._join_timeout_s:g} s"
        self._thread = None
        return True, "cancelled the running volume"

    def _restore_lasers(self) -> tuple[bool, str]:
        self._lasers_off()
        return True, "all lasers off"

    def _restore_stage(self, state: _StartState) -> tuple[bool, str]:
        if state.xy_um is None:
            return False, "start position unknown"
        mmc = self._mmc
        x0, y0 = state.xy_um
        mmc.setXYPosition(x0, y0)
        mmc.waitForDevice(state.xy_stage or mmc.getXYStageDevice())
        x, y = mmc.getXYPosition()
        residual = math.hypot(float(x) - x0, float(y) - y0)
        ok = residual <= RESTORE_TOLERANCE_UM
        return ok, (
            f"back at ({float(x):.2f}, {float(y):.2f}), {residual:.2f} um from the "
            f"start ({x0:.2f}, {y0:.2f})"
        )

    def _restore_galvo_offset(self, state: _StartState) -> tuple[bool, str]:
        if state.galvo_offset is None:
            return False, "start offset unknown"
        self._mmc.setProperty(state.galvo_label, SLICE_OFFSET_PROP, state.galvo_offset)
        return True, f"{SLICE_OFFSET_PROP} = {state.galvo_offset}"

    def _restore_galvo_position(self, state: _StartState) -> tuple[bool, str]:
        if state.galvo_position is None:
            return False, "start position unknown"
        y0 = state.galvo_position[1]
        got = move_galvo_slice(self._mmc, state.galvo_label, y0)
        if got is None:
            return False, f"move to y={y0:.4f} deg failed or unreadable"
        ok = abs(got[1] - y0) <= GALVO_TOLERANCE_DEG
        return ok, f"y = {got[1]:.4f} deg (start {y0:.4f})"

    def _restore_preset(self, state: _StartState) -> tuple[bool, str]:
        group = self.plan.laser_group
        if not state.laser_preset:
            return True, "no preset was active at the start; left as is"
        mmc = self._mmc
        if mmc.getCurrentConfig(group) == state.laser_preset:
            return True, f"{group} = {state.laser_preset} (unchanged)"
        mmc.setConfig(group, state.laser_preset)
        now = mmc.getCurrentConfig(group)
        return (
            now == state.laser_preset,
            f"{group} = {now} (start {state.laser_preset})",
        )

    def _restore_autoshutter(self, state: _StartState) -> tuple[bool, str]:
        if state.autoshutter is None:
            return False, "start value unknown"
        self._mmc.setAutoShutter(state.autoshutter)
        return True, f"autoshutter {'on' if state.autoshutter else 'off'}"

    # -- run.json --------------------------------------------------------------
    def _save_run(self, result: CalibrationRun, state: _StartState) -> None:
        if result.run_dir is None:
            return
        data = {
            "format": storage.RUN_FORMAT,
            "format_version": storage.FORMAT_VERSION,
            "software": {"pymmcore_gui": pymmcore_gui.__version__},
            "plan": self.plan.to_json(),
            "planned_offsets_um": [list(o) for o in self.plan.stage_offsets()],
            "started_at": result.started_at,
            "finished_at": result.finished_at,
            "status": result.status,
            "error": result.error,
            "start_state": state.to_json(),
            "galvo_record": dict(result.galvo_record),
            "volumes": [v.to_json() for v in result.volumes],
            "restore": [s._asdict() for s in result.restore],
            "restored_ok": result.restored_ok if result.restore else None,
            "warnings": list(result.warnings),
        }
        storage.write_json_atomic(result.run_dir / storage.RUN_FILE, data)
