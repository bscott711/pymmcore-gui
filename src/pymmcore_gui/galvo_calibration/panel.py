"""Dock panel of the galvo slice calibration.

A thin layer over the Qt-free modules: it collects the parameters of a
:class:`~.sequence.CalibrationPlan`, runs :class:`~.sequence.CalibrationSequence`
on one worker thread, shows the result with its uncertainty, the fit residual
and the restore report, and stores the slope only when the user confirms
(:mod:`.acceptance`). Nothing is ever accepted automatically.

The worker reports through a small relay ``QObject`` whose signals reach the
panel queued on the GUI thread. Every slot of such a report is a decorated Qt
slot (``@Slot``), never a plain Python callable: PyQt6 connects a plain callable
through a proxy object, and ``signal.disconnect(<Connection>)`` on any thread
disables, for good and silently, a proxy another thread is connecting at that
moment. pymmcore-plus disconnects that way on the MDA thread at the end of
every run with an output handler (Qt signaler), so a plain connection made
while an acquisition ends could never deliver. A decorated slot of a ``QObject``
has no proxy.

The panel cancels a running sequence and waits for its worker (bounded) when it
is closed, deleted, or the main window closes
(see :class:`~.plugin.CloseGuard`); the sequence restores the rig itself.
"""

from __future__ import annotations

import html
import logging
import math
import re
import threading
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import TYPE_CHECKING, Any, Protocol

from pymmcore_plus import CMMCorePlus

from pymmcore_gui._qt.QtCore import QObject, Qt, Signal, Slot
from pymmcore_gui._qt.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)
from pymmcore_gui._settings import NOMINAL_SLICE_SLOPE_UM_PER_DEG
from pymmcore_gui.asi_z_stack.common import HardwareConstants
from pymmcore_gui.asi_z_stack.engine import ASISPIMEngine
from pymmcore_gui.galvo_calibration import acceptance, storage
from pymmcore_gui.galvo_calibration.analysis import (
    FULL_MODE,
    SINGLE_MOVE_MODE,
    SINGLE_MOVE_NOTE,
)
from pymmcore_gui.galvo_calibration.sequence import (
    FOREIGN_STEP,
    MIN_SLICES,
    WORST_CASE_STOP_S,
    CalibrationPlan,
    CalibrationRun,
    CalibrationSequence,
    Progress,
    RestoreStep,
    check_ready,
    opm_mode_problem,
)
from pymmcore_gui.widgets._galvo_control import GalvoControlWidget

if TYPE_CHECKING:
    from collections.abc import Callable

    from pymmcore_gui._qt.QtGui import QCloseEvent, QShowEvent
    from pymmcore_gui.galvo_calibration.analysis import CalibrationFit

__all__ = [
    "CLOSE_WAIT_S",
    "DEFAULT_OUT_DIR",
    "SINGLE_MOVE_LABEL",
    "GalvoCalibrationPanel",
    "compare_sentence",
    "describe_in_use",
    "describe_status",
    "parse_distances",
]

logger = logging.getLogger(__name__)

#: Slack (s) on top of the sequence's worst-case stop.
_CLOSE_SLACK_S = 5.0
#: Longest wait for the worker (cancel, then restore) on close or delete (s):
#: longer than the worst case of the sequence's own stop, so the window never
#: closes (and the devices unload) before the stage and galvo were put back.
CLOSE_WAIT_S = WORST_CASE_STOP_S + _CLOSE_SLACK_S
#: Default parent folder of the run folders.
DEFAULT_OUT_DIR = Path.home() / "galvo_calibration"
#: Above this relative difference (%) between the stage and pixel rulers the
#: result asks the user to look before accepting.
RULER_LOOK_PCT = 1.0
#: What agreement of the two rulers does and does not show (always next to them).
RULER_SCOPE_SENTENCE = (
    "Agreement of the stage-referenced and the pixel-referenced result rules out "
    "only a scale error common to both stage axes."
)

_DEFAULTS = CalibrationPlan(laser_config="", laser_group="", out_dir=DEFAULT_OUT_DIR)
#: Default move (um) of the single-move mode.
_SINGLE_MOVE_DEFAULT_UM = 10.0
#: Headline of a single-move result, and what it does not measure.
SINGLE_MOVE_LABEL = "Single-move result (fallback)"
_SINGLE_MOVE_ABSENT = (
    "Not checked in this mode (the full mode does): the angle of the scan axis to "
    "stage X, the orthogonality of the stage axes and the stage scale."
)

#: What a failed restore step means for the rig, in plain words.
_RESTORE_FAILED = {
    "acquisition": "The calibration volume could not be stopped",
    "lasers_off": "The lasers could not be switched off",
    "stage": "The stage could not be put back",
    "galvo_offset": "The galvo offset could not be put back",
    "galvo_position": "The galvo could not be put back",
    "laser_preset": "The laser preset could not be put back",
    "autoshutter": "The autoshutter could not be put back",
}
_RESTORE_FAILED_FALLBACK = "A step of putting the rig back failed"


def _check_rig_line(step: RestoreStep) -> str:
    """The prominent line for a restore step that failed (rich text)."""
    e = html.escape
    if step.step == FOREIGN_STEP:
        # the detail is already a full sentence about what happened to whom
        detail = step.detail[:1].upper() + step.detail[1:]
        return f"<b>CHECK THE RIG: {e(detail)}.</b>"
    what = _RESTORE_FAILED.get(step.step, f"{_RESTORE_FAILED_FALLBACK} ({step.step})")
    return f"<b>CHECK THE RIG: {e(what)} ({e(step.detail)}).</b>"


class _SequenceLike(Protocol):
    def run(self) -> CalibrationRun: ...
    def cancel(self) -> None: ...


def _default_sequence(
    mmc: CMMCorePlus, plan: CalibrationPlan, on_progress: Callable[[Progress], None]
) -> _SequenceLike:
    return CalibrationSequence(mmc, plan, on_progress=on_progress)


# --------------------------------------------------------------------------- #
# the worker
# --------------------------------------------------------------------------- #


class _Relay(QObject):
    """Carries the worker's reports to the GUI thread (queued signals)."""

    progress = Signal(str, int, int)
    done = Signal(object)


class _MdaRelay(QObject):
    """Turns the runner's start/finish events into a signal on the GUI thread.

    The events come from the MDA thread, and with the plain ``psygnal`` backend
    a connected callback runs on the emitting thread: ``notify`` only emits
    ``changed``, which reaches the panel queued.
    """

    changed = Signal()

    @Slot()
    def notify(self, *_: Any) -> None:
        """Runner callback (any thread)."""
        try:
            self.changed.emit()
        except RuntimeError:  # the panel (and this relay) is gone
            logger.debug("MDA state change not delivered", exc_info=True)


class _Job:
    """One worker thread running ``fn``.

    Its result (or exception) goes to ``relay.done``; ``cancel`` is called by
    :meth:`stop` before the join. The relay must not take part in a reference
    cycle: the cyclic collector may run on any thread, and a ``QObject`` freed
    off the GUI thread can deadlock it. The panel drops the job on the GUI
    thread, after the join.
    """

    def __init__(
        self,
        fn: Callable[[], Any],
        *,
        name: str,
        cancel: Callable[[], None] | None = None,
        relay: _Relay | None = None,
    ) -> None:
        self.relay = relay or _Relay()
        self._fn = fn
        self._cancel = cancel
        self.thread = threading.Thread(target=self._target, name=name, daemon=True)

    def _target(self) -> None:
        result: Any
        try:
            result = self._fn()
        except Exception as e:
            logger.exception("Galvo calibration worker failed")
            result = e
        try:
            self.relay.done.emit(result)
        except RuntimeError:  # the relay is gone (application closing)
            logger.debug("Galvo calibration result not delivered", exc_info=True)

    def start(self) -> None:
        self.thread.start()

    def alive(self) -> bool:
        return self.thread.is_alive()

    def stop(self, timeout_s: float) -> bool:
        """Cancel (if possible) and wait up to ``timeout_s``; True if it ended."""
        if self.alive() and self._cancel is not None:
            try:
                self._cancel()
            except Exception:
                logger.exception("Could not cancel the galvo calibration")
        self.thread.join(timeout_s)
        if self.thread.is_alive():
            logger.warning(
                "The galvo calibration worker did not end within %g s", timeout_s
            )
            return False
        return True


class _StopOnDestroy:
    """Stops a job when the panel is destroyed (holds no reference to it)."""

    def __init__(self, job: _Job, timeout_s: float) -> None:
        self.job = job
        self.timeout_s = timeout_s

    def __call__(self, *_: Any) -> None:
        if self.job.alive():
            self.job.stop(self.timeout_s)


# --------------------------------------------------------------------------- #
# what the result view shows
# --------------------------------------------------------------------------- #


@dataclass
class _Shown:
    """A result from a run or from a re-analysed run folder."""

    origin: str  # "run" or "folder"
    status: str
    error: str
    fit: CalibrationFit | None
    camera: str
    run_dir: Path | None
    sample: str
    n_volumes: int
    warnings: list[str] = field(default_factory=list)
    restore: list[RestoreStep] | None = None
    missing: list[str] = field(default_factory=list)
    reference_beads: dict[str, int] = field(default_factory=dict)
    matched_beads: dict[str, list[int]] = field(default_factory=dict)
    stored_status: str = ""
    measured_at: str = ""

    @property
    def blockers(self) -> list[str]:
        """Why this result cannot be accepted (empty: it can).

        See :func:`~.acceptance.accept_blockers`; empty too when there is no fit.
        """
        if self.fit is None:
            return []
        run_status = self.stored_status if self.origin == "folder" else self.status
        return acceptance.accept_blockers(
            self.fit, run_status=run_status, missing=self.missing
        )

    @property
    def acceptable(self) -> bool:
        """A fit and a run folder to record, and nothing that forbids accepting."""
        if self.fit is None or self.run_dir is None:
            return False
        return not self.blockers


def _from_run(run: CalibrationRun) -> _Shown:
    return _Shown(
        origin="run",
        status=run.status,
        error=run.error,
        fit=run.fit,
        camera=run.camera,
        run_dir=run.run_dir,
        sample=run.plan.sample,
        n_volumes=len(run.volumes),
        warnings=list(run.warnings),
        restore=list(run.restore),
        reference_beads=dict(run.reference_beads),
        matched_beads=dict(run.matched_beads),
        measured_at=run.measured_at,
    )


def _load_folder(path: Path) -> _Shown:
    """Re-analyse ``path`` and read its sample and restore report (worker)."""
    res = storage.analyze_run_folder(path)
    sample = ""
    restore: list[RestoreStep] | None = None
    try:
        stored = storage.load_run(res.run_dir)
        sample = str(stored.plan.get("sample", ""))
        raw = stored.run.get("restore")
        if isinstance(raw, list) and raw:
            restore = [
                RestoreStep(str(s["step"]), bool(s["ok"]), str(s.get("detail", "")))
                for s in raw
                if isinstance(s, dict)
            ]
    except (storage.RunFolderError, KeyError, TypeError):
        pass
    return _Shown(
        origin="folder",
        status=res.status,
        error=res.error,
        fit=res.fit,
        camera=res.camera,
        run_dir=res.run_dir,
        sample=sample,
        n_volumes=len(res.volumes),
        warnings=list(res.warnings),
        restore=restore,
        missing=list(res.missing),
        reference_beads=dict(res.reference_beads),
        matched_beads=dict(res.matched_beads),
        stored_status=res.run_status,
        measured_at=res.measured_at,
    )


def _num(value: float, fmt: str) -> str:
    try:
        return format(value, fmt) if math.isfinite(value) else "n/a"
    except (TypeError, ValueError):
        return "n/a"


def describe_in_use(status: acceptance.CalibrationStatus) -> str:
    """The slope in use and where it comes from (one line)."""
    head = f"{status.slope_um_per_deg:.3f}"
    if status.refused_message:
        return f"{head} um/deg (nominal). {status.refused_message}"
    if status.is_nominal:
        return f"{head} um/deg (nominal, never measured)"
    unc = (
        ""
        if status.uncertainty_um_per_deg is None
        else f" +/- {status.uncertainty_um_per_deg:.3f}"
    )
    when = f", measured {status.measured_at[:10]}" if status.measured_at else ""
    return f"{head}{unc} um/deg{when}, {status.method}"


def describe_status(status: acceptance.CalibrationStatus) -> str:
    """The panel's status line."""
    return f"Slice slope in use: {describe_in_use(status)}"


def compare_sentence(measured: float, status: acceptance.CalibrationStatus) -> str:
    """How the measured slope compares with the one in use."""
    used = status.slope_um_per_deg
    if not (math.isfinite(measured) and measured > 0):
        return "The measured slope is not usable."
    pct = (used / measured - 1.0) * 100.0
    if abs(pct) < 0.005:
        effect = "would sweep the same galvo angle"
    else:
        word = "more" if pct > 0 else "less"
        effect = f"would sweep {abs(pct):.2f} % {word} galvo angle"
    method = "nominal" if status.is_nominal else status.method
    return (
        f"Measured {measured:.3f} um/deg; in use {used:.3f} um/deg ({method}): "
        f"acquisitions at the measured slope {effect} for the same requested range."
    )


def parse_distances(text: str) -> tuple[float, ...]:
    """Comma- (or space-) separated distances in um; ValueError if unreadable."""
    parts = [p for p in re.split(r"[,;\s]+", text.strip()) if p]
    if not parts:
        raise ValueError("no move distance given")
    out = []
    for p in parts:
        try:
            out.append(float(p))
        except ValueError:
            raise ValueError(f"cannot read {p!r} as a distance") from None
    return tuple(out)


# --------------------------------------------------------------------------- #
# the panel
# --------------------------------------------------------------------------- #


class GalvoCalibrationPanel(QWidget):
    """Measure the galvo slice slope, show the result, accept it on request.

    Parameters
    ----------
    mmcore : CMMCorePlus | None
        The core (default: the global instance).
    parent : QWidget | None
        The main window (galvo controls under it are refreshed after a change).
    sequence_factory : Callable | None
        ``(mmc, plan, on_progress) -> sequence``; builds the sequence of a plan
        (default: :class:`CalibrationSequence`). For tests.
    close_wait_s : float
        Longest wait for a running worker on close or delete.
    """

    def __init__(
        self,
        mmcore: CMMCorePlus | None = None,
        parent: QWidget | None = None,
        *,
        sequence_factory: Callable[
            [CMMCorePlus, CalibrationPlan, Callable[[Progress], None]], _SequenceLike
        ]
        | None = None,
        close_wait_s: float = CLOSE_WAIT_S,
    ) -> None:
        super().__init__(parent)
        self._mmc = mmcore or CMMCorePlus.instance()
        self._main_window = parent
        self._sequence_factory = sequence_factory or _default_sequence
        self._close_wait_s = close_wait_s
        self._job: _Job | None = None
        self._job_kind = ""
        self._sequence: _SequenceLike | None = None
        self._stop_on_destroy: _StopOnDestroy | None = None
        self._shown: _Shown | None = None
        self._laser_group = ""
        self._mda_relay: _MdaRelay | None = None

        # status ----------------------------------------------------------------
        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        self.status_label.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )

        # parameters ------------------------------------------------------------
        self.laser = QComboBox()
        self.laser.setToolTip("Laser preset of the calibration volumes")
        self.exposure = QDoubleSpinBox()
        self.exposure.setRange(0.1, 10_000.0)
        self.exposure.setDecimals(1)
        self.exposure.setSuffix(" ms")
        self.exposure.setValue(_DEFAULTS.exposure_ms)
        self.planes = QSpinBox()
        self.planes.setRange(MIN_SLICES, 10_000)
        self.planes.setValue(_DEFAULTS.num_slices)
        self.step = QDoubleSpinBox()
        self.step.setRange(0.001, 100.0)
        self.step.setDecimals(3)
        self.step.setSingleStep(0.05)
        self.step.setSuffix(" um")
        self.step.setValue(_DEFAULTS.nominal_step_um)
        self.mode_combo = QComboBox()
        self.mode_combo.addItem("Full (stage X and Y)", FULL_MODE)
        self.mode_combo.addItem("Single move (stage X only)", SINGLE_MOVE_MODE)
        self.mode_combo.setToolTip(
            "Full: moves along stage X and Y, with cross-checks of the stage. "
            "Single move: the fallback from one move along stage X; it does not "
            "check the scan axis angle, the stage axes or the stage scale"
        )
        self.moves = QLineEdit(", ".join(f"{d:g}" for d in _DEFAULTS.move_distances_um))
        self.moves.setToolTip(
            "Stage moves in um, comma-separated; each is made +/- along stage X "
            "and stage Y"
        )
        self.single_move = QDoubleSpinBox()
        self.single_move.setRange(0.0, 1000.0)
        self.single_move.setDecimals(3)
        self.single_move.setSingleStep(1.0)
        self.single_move.setValue(_SINGLE_MOVE_DEFAULT_UM)
        self.single_move.setToolTip(
            "One stage move in um, along stage X (the scan axis of this rig)"
        )
        self.settle = QDoubleSpinBox()
        self.settle.setRange(0.0, 60.0)
        self.settle.setDecimals(2)
        self.settle.setSuffix(" s")
        self.settle.setValue(_DEFAULTS.settle_s)
        self.sample = QLineEdit()
        self.sample.setPlaceholderText("required, e.g. 200 nm beads on a coverslip")
        self.sample.setToolTip("Stored with the calibration as its provenance")
        self.out_dir = QLineEdit(str(DEFAULT_OUT_DIR))
        self.browse = QPushButton("Browse...")
        self.derived = QLabel()
        self.derived.setWordWrap(True)

        out_row = QHBoxLayout()
        out_row.setContentsMargins(0, 0, 0, 0)
        out_row.addWidget(self.out_dir, 1)
        out_row.addWidget(self.browse)

        self.params = QGroupBox("Parameters")
        form = QFormLayout(self.params)
        form.addRow("Laser preset", self.laser)
        form.addRow("Exposure", self.exposure)
        form.addRow("Planes", self.planes)
        form.addRow("Nominal step", self.step)
        form.addRow("Mode", self.mode_combo)
        form.addRow("Moves (um)", self.moves)
        form.addRow("Move along stage X (um)", self.single_move)
        form.addRow("Settle time", self.settle)
        form.addRow("Sample", self.sample)
        form.addRow("Output folder", out_row)
        form.addRow(self.derived)

        # run -------------------------------------------------------------------
        self.start_btn = QPushButton("Start")
        self.cancel_btn = QPushButton("Cancel")
        self.cancel_btn.setEnabled(False)
        self.load_btn = QPushButton("Load run folder...")
        run_row = QHBoxLayout()
        run_row.addWidget(self.start_btn)
        run_row.addWidget(self.cancel_btn)
        run_row.addWidget(self.load_btn)
        self.progress = QProgressBar()
        self.progress.setRange(0, 1)
        self.progress.setValue(0)
        self.progress.setFormat("idle")
        self.progress_msg = QLabel()
        self.progress_msg.setWordWrap(True)
        self.problems = QLabel()
        self.problems.setWordWrap(True)

        # result ----------------------------------------------------------------
        self.result_box = QGroupBox("Result")
        self.result_label = QLabel("No result yet.")
        self.result_label.setWordWrap(True)
        self.result_label.setTextFormat(Qt.TextFormat.RichText)
        self.result_label.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )
        self.accept_btn = QPushButton("Accept...")
        self.accept_btn.setEnabled(False)
        self.revert_btn = QPushButton("Revert to nominal...")
        self.restore_btn = QPushButton("Restore accepted value from folder...")
        self.message = QLabel()
        self.message.setWordWrap(True)
        self.message.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )
        rbox = QVBoxLayout(self.result_box)
        rbox.addWidget(self.result_label)
        acc_row = QHBoxLayout()
        acc_row.addWidget(self.accept_btn)
        acc_row.addWidget(self.revert_btn)
        rbox.addLayout(acc_row)
        rbox.addWidget(self.restore_btn)
        rbox.addWidget(self.message)

        layout = QVBoxLayout(self)
        layout.addWidget(self.status_label)
        layout.addWidget(self.params)
        layout.addLayout(run_row)
        # right under the buttons: a refused Start must be seen where it was pressed
        layout.addWidget(self.problems)
        layout.addWidget(self.progress)
        layout.addWidget(self.progress_msg)
        layout.addWidget(self.result_box)
        layout.addStretch(1)

        # connections (bound methods only, so nothing outlives the panel) ------
        self.browse.clicked.connect(self._browse_out_dir)
        self.start_btn.clicked.connect(self.start)
        self.cancel_btn.clicked.connect(self.cancel)
        self.load_btn.clicked.connect(self._load_clicked)
        self.accept_btn.clicked.connect(self.accept)
        self.revert_btn.clicked.connect(self.revert_to_nominal)
        self.restore_btn.clicked.connect(self._restore_clicked)
        self.planes.valueChanged.connect(self._update_derived)
        self.step.valueChanged.connect(self._update_derived)
        self.moves.textChanged.connect(self._update_derived)
        self.single_move.valueChanged.connect(self._update_derived)
        self.mode_combo.currentIndexChanged.connect(self._on_mode_changed)
        self._form = form
        self._show_mode_rows()

        events = getattr(self._mmc, "events", None)
        if events is not None:
            events.systemConfigurationLoaded.connect(self._on_config_loaded)
        mda_events = getattr(getattr(self._mmc, "mda", None), "events", None)
        if mda_events is not None:
            self._mda_relay = _MdaRelay(self)
            self._mda_relay.changed.connect(self._on_mda_changed)
            mda_events.sequenceStarted.connect(self._mda_relay.notify)
            mda_events.sequenceFinished.connect(self._mda_relay.notify)

        self.refresh()

    # ------------------------------------------------------------------ state
    @property
    def running(self) -> bool:
        """True while a calibration run or a folder analysis is in progress.

        From the start until its result has been taken over (``done`` delivered),
        not only while the worker lives: in between, a new run would be orphaned
        by the end of the old one.
        """
        return self._job is not None

    @property
    def shown(self) -> _Shown | None:
        """The result on display (None before the first)."""
        return self._shown

    def refresh(self) -> None:
        """Re-read the slope in use and the laser presets; update the buttons."""
        self._refresh_status()
        self._refresh_presets()
        self._update_derived()
        self._update_buttons()

    @Slot()
    def _on_config_loaded(self, *_: Any) -> None:
        self.refresh()

    @Slot()
    def _on_mda_changed(self, *_: Any) -> None:
        self._update_buttons()

    def _refresh_status(self) -> None:
        try:
            text = describe_status(acceptance.current_status())
        except Exception as e:
            logger.exception("Could not read the slice calibration")
            text = f"Slice slope in use: unknown ({e})"
        self.status_label.setText(text)

    def _engine_is_asi(self) -> bool:
        try:
            return isinstance(self._mmc.mda.engine, ASISPIMEngine)
        except Exception:
            return False

    def _group(self) -> str:
        try:
            engine = self._mmc.mda.engine
            if isinstance(engine, ASISPIMEngine):
                return engine.hw.laser_config_group
        except Exception:
            pass
        return HardwareConstants().laser_config_group

    def _refresh_presets(self) -> None:
        """Fill the laser combo from the loaded configuration (empty if none)."""
        group = self._group()
        presets: list[str] = []
        current = ""
        if self._engine_is_asi():
            try:
                if group in list(self._mmc.getAvailableConfigGroups()):
                    presets = [str(p) for p in self._mmc.getAvailableConfigs(group)]
                    current = str(self._mmc.getCurrentConfig(group))
            except Exception:
                logger.debug("Could not read the laser presets", exc_info=True)
                presets = []
        previous = self.laser.currentText()
        self._laser_group = group if presets else ""
        self.laser.blockSignals(True)
        try:
            self.laser.clear()
            self.laser.addItems(presets)
            for choice in (previous, current):
                if choice and choice in presets:
                    self.laser.setCurrentText(choice)
                    break
        finally:
            self.laser.blockSignals(False)

    def _mda_running(self) -> bool:
        try:
            return bool(self._mmc.mda.is_running())
        except Exception:
            return False

    @property
    def mode(self) -> str:
        """The selected mode, ``"full"`` or ``"single_move"``."""
        data = self.mode_combo.currentData()
        return data if data in (FULL_MODE, SINGLE_MOVE_MODE) else FULL_MODE

    def _on_mode_changed(self, *_: Any) -> None:
        self._show_mode_rows()
        self._update_derived()

    def _show_mode_rows(self) -> None:
        """Show the Moves row in the full mode, the single distance row otherwise."""
        single = self.mode == SINGLE_MOVE_MODE
        for widget, visible in ((self.moves, not single), (self.single_move, single)):
            # the label and the field: whole row (setRowVisible needs Qt 6.4)
            label = self._form.labelForField(widget)
            if label is not None:
                label.setVisible(visible)
            widget.setVisible(visible)

    def _update_derived(self, *_: Any) -> None:
        planes = self.planes.value()
        step = self.step.value()
        scan = (planes - 1) * step
        if self.mode == SINGLE_MOVE_MODE:
            plan = replace(
                _DEFAULTS,
                num_slices=planes,
                nominal_step_um=step,
                move_distances_um=(self.single_move.value(),),
                mode=SINGLE_MOVE_MODE,
            )
            text = (
                f"Scan length {scan:g} um at the nominal step; 3 volumes planned "
                "(reference, one move along stage X, return)."
            )
            self.derived.setText("\n".join([text, *plan.notes()]))
            return
        try:
            moves = parse_distances(self.moves.text())
        except ValueError as e:
            self.derived.setText(f"Scan length {scan:g} um. Moves: {e}.")
            return
        n_volumes = 2 + 4 * len(moves)
        self.derived.setText(
            f"Scan length {scan:g} um at the nominal step; {n_volumes} volumes "
            "planned (reference, +/- each move on stage X and Y, return)."
        )

    def _update_buttons(self) -> None:
        busy = self.running
        idle = not busy
        can_start = idle and self.laser.count() > 0 and self._engine_is_asi()
        self.start_btn.setEnabled(can_start)
        self.start_btn.setToolTip(
            ""
            if can_start or busy
            else opm_mode_problem()
            or "Load the rig configuration (ASI SPIM engine and laser presets)"
        )
        self.cancel_btn.setEnabled(busy and self._job_kind == "run")
        self.params.setEnabled(idle)
        self.load_btn.setEnabled(idle)
        no_mda = not self._mda_running()
        shown = self._shown
        self.accept_btn.setEnabled(
            idle and no_mda and shown is not None and shown.acceptable
        )
        blockers = shown.blockers if shown is not None else []
        self.accept_btn.setToolTip(" ".join(blockers))
        self.revert_btn.setEnabled(idle and no_mda)
        self.restore_btn.setEnabled(idle and no_mda)

    # ------------------------------------------------------------------- plan
    def build_plan(self) -> tuple[CalibrationPlan | None, list[str]]:
        """The plan of the current parameters and the problems found in it."""
        problems: list[str] = []
        mode = self.mode
        if mode == SINGLE_MOVE_MODE:
            # 0 is passed on: plan.validate() refuses it, with its own message
            moves: tuple[float, ...] = (float(self.single_move.value()),)
        else:
            try:
                moves = parse_distances(self.moves.text())
            except ValueError as e:
                return None, [f"Move distances: {e}."]
        sample = self.sample.text().strip()
        if not sample:
            problems.append("Describe the sample (it is stored with the calibration).")
        out_text = self.out_dir.text().strip()
        if not out_text:
            problems.append("Choose an output folder.")
        plan = CalibrationPlan(
            laser_config=self.laser.currentText(),
            laser_group=self._laser_group,
            out_dir=Path(out_text or ".").expanduser(),
            num_slices=self.planes.value(),
            nominal_step_um=self.step.value(),
            exposure_ms=self.exposure.value(),
            move_distances_um=moves,
            settle_s=self.settle.value(),
            sample=sample,
            mode=mode,
        )
        return plan, problems

    def _browse_out_dir(self) -> None:
        path = self._choose_folder("Output folder for calibration runs")
        if path is not None:
            self.out_dir.setText(str(path))

    # -------------------------------------------------------------------- run
    def start(self) -> bool:
        """Check and start a run on the worker thread; False if it did not start."""
        if self.running:
            return False
        self.problems.clear()
        plan, problems = self.build_plan()
        if plan is not None:
            problems += [p for p in check_ready(self._mmc, plan) if p not in problems]
        if problems or plan is None:
            logger.warning("Galvo calibration not started: %s", "; ".join(problems))
            self.problems.setText(
                "Not started:\n" + "\n".join(f"- {p}" for p in problems)
            )
            # also where the run's own messages go, so it is seen in either place
            self.progress_msg.setText(f"Not started: {problems[0]}")
            return False
        relay = _Relay()

        def on_progress(p: Progress) -> None:  # worker thread; queued to the GUI
            relay.progress.emit(p.message, p.volumes_done, p.volumes_total)

        sequence = self._sequence_factory(self._mmc, plan, on_progress)
        job = _Job(
            sequence.run,
            name="galvo-calibration",
            cancel=sequence.cancel,
            relay=relay,
        )
        self._sequence = sequence
        self._start_job(job, "run", self._on_run_done)
        self.progress.setRange(0, len(plan.stage_offsets()))
        self.progress.setValue(0)
        self.progress.setFormat("starting")
        self.progress_msg.setText("Starting the calibration run.")
        self.message.clear()
        return True

    def _start_job(self, job: _Job, kind: str, on_done: Callable[[Any], None]) -> None:
        job.relay.progress.connect(self._on_progress)
        job.relay.done.connect(on_done)
        self._job = job
        self._job_kind = kind
        self._stop_on_destroy = _StopOnDestroy(job, self._close_wait_s)
        self.destroyed.connect(self._stop_on_destroy)
        job.start()
        self._update_buttons()

    def _end_job(self) -> None:
        if self._stop_on_destroy is not None:
            try:
                self.destroyed.disconnect(self._stop_on_destroy)
            except (TypeError, RuntimeError):
                pass
            self._stop_on_destroy = None
        if self._job is not None:
            self._job.thread.join(self._close_wait_s)
        self._job = None
        self._job_kind = ""
        self._sequence = None

    def cancel(self) -> None:
        """Ask a running calibration to stop; it restores the rig itself."""
        if not self.running or self._sequence is None or self._job_kind != "run":
            return
        self._sequence.cancel()
        self.cancel_btn.setEnabled(False)
        self.progress_msg.setText("Cancelling, restoring the rig...")

    @Slot(str, int, int)
    def _on_progress(self, message: str, done: int, total: int) -> None:
        total = max(int(total), 1)
        done = min(max(int(done), 0), total)
        self.progress.setRange(0, total)
        self.progress.setValue(done)
        if done >= total:
            self.progress.setFormat(f"all {total} volumes taken")
        else:
            self.progress.setFormat(f"volume {done + 1} of {total}")
        if self._sequence is None or not getattr(
            self._sequence, "cancel_requested", False
        ):
            self.progress_msg.setText(message)

    @Slot(object)
    def _on_run_done(self, result: object) -> None:
        self._end_job()
        if isinstance(result, CalibrationRun):
            shown = _from_run(result)
            self.progress.setFormat(result.status)
            self.progress_msg.setText(f"Run {result.status}.")
        else:
            shown = _Shown(
                origin="run",
                status="failed",
                error=f"Unexpected error: {result!r}",
                fit=None,
                camera="",
                run_dir=None,
                sample="",
                n_volumes=0,
            )
            self.progress.setFormat("failed")
            self.progress_msg.setText("Run failed.")
        self._show(shown)
        self._refresh_status()
        self._update_buttons()

    # ------------------------------------------------------------ load folder
    def _load_clicked(self) -> None:
        path = self._choose_folder("Calibration run folder")
        if path is not None:
            self.load_run_folder(path)

    def load_run_folder(self, path: str | Path) -> bool:
        """Re-analyse a run folder on the worker thread and show it."""
        if self.running:
            return False
        folder = Path(path)
        job = _Job(lambda: _load_folder(folder), name="galvo-calibration-load")
        self._start_job(job, "load", self._on_load_done)
        self.progress.setRange(0, 0)
        self.progress.setFormat("analysing")
        self.progress_msg.setText(f"Analysing {folder}...")
        self.message.clear()
        return True

    @Slot(object)
    def _on_load_done(self, result: object) -> None:
        self._end_job()
        self.progress.setRange(0, 1)
        self.progress.setValue(0)
        self.progress.setFormat("idle")
        if isinstance(result, _Shown):
            self.progress_msg.setText(f"Analysed {result.run_dir}.")
            self._show(result)
        else:
            self.progress_msg.setText(f"Could not analyse the folder: {result!r}")
        self._update_buttons()

    # ----------------------------------------------------------------- result
    def _show(self, shown: _Shown) -> None:
        self._shown = shown
        self.result_label.setText(self.result_html(shown))

    def result_html(self, shown: _Shown) -> str:
        """The result view of ``shown`` (rich text)."""
        e = html.escape
        lines: list[str] = []
        bad = [s for s in (shown.restore or []) if not s.ok]
        for s in bad:
            lines.append(_check_rig_line(s))
        single = shown.fit is not None and shown.fit.mode == SINGLE_MOVE_MODE
        if single:
            lines.append(f"<b>{e(SINGLE_MOVE_LABEL)}</b>")
            lines.append(e(_SINGLE_MOVE_ABSENT))
        if shown.origin == "folder":
            stored = f" (the run itself ended as '{e(shown.stored_status)}')"
            lines.append(
                f"Re-analysed from the folder: <b>{e(shown.status)}</b>"
                f"{stored if shown.stored_status else ''}"
            )
        else:
            lines.append(f"Status: <b>{e(shown.status)}</b>")
        if shown.error:
            lines.append(f"<b>Error:</b> {e(shown.error)}")
        fit = shown.fit
        blockers = shown.blockers
        if blockers:
            lines.append("<b>Accept is not possible:</b>")
            lines += [f"&nbsp;&nbsp;- {e(b)}" for b in blockers]
        if fit is not None:
            lines += self._fit_lines(fit, shown)
        warnings = list(shown.warnings)
        if fit is not None:
            warnings += [w for w in fit.warnings if w not in warnings]
        if single:
            # said by the label above, in fewer words
            warnings = [w for w in warnings if w != SINGLE_MOVE_NOTE]
        for w in warnings:
            lines.append(f"Warning: {e(w)}")
        for m in shown.missing:
            lines.append(f"Missing: {e(m)}")
        if shown.restore is not None:
            lines.append("Restore:")
            for s in shown.restore:
                state = "ok" if s.ok else "<b>FAILED</b>"
                lines.append(f"&nbsp;&nbsp;{e(s.step)}: {state}, {e(s.detail)}")
        elif shown.origin == "run" and shown.run_dir is None:
            lines.append("Nothing was touched on the rig.")
        if shown.run_dir is not None:
            lines.append(f"Run folder: {e(str(shown.run_dir))}")
        return "<br>".join(lines)

    def _fit_lines(self, fit: CalibrationFit, shown: _Shown) -> list[str]:
        e = html.escape
        pixel = float(fit.geometry.pixel_um)
        pixel_pct = (fit.pixel_um_measured / pixel - 1.0) * 100.0
        ruler_pct = (fit.step_um_pixel_ref / fit.step_um - 1.0) * 100.0
        look = (
            f" <b>More than {RULER_LOOK_PCT:g} %: check the stage scale before "
            "accepting.</b>"
            if math.isfinite(ruler_pct) and abs(ruler_pct) > RULER_LOOK_PCT
            else ""
        )
        cam = shown.camera
        ref_beads = shown.reference_beads.get(cam)
        matched = shown.matched_beads.get(cam) or []
        beads = f"; beads in the reference {ref_beads}" if ref_beads is not None else ""
        if matched:
            beads += f"; matched per move {min(matched)} to {max(matched)}"
        repeat = fit.repeat_position_disagreement
        repeat_text = (
            "no repeated stage position"
            if not math.isfinite(repeat)
            else f"{repeat:.3f} (planes or px)"
        )
        try:
            compare = compare_sentence(
                fit.slope_um_per_deg, acceptance.current_status()
            )
        except Exception as ex:
            compare = f"Could not compare with the slope in use ({ex})."
        slope_lines = [
            f"<b>Slope: {_num(fit.slope_um_per_deg, '.3f')} +/- "
            f"{_num(fit.slope_se_um_per_deg, '.3f')} um/deg</b> (stage ruler)",
            f"Step: {_num(fit.step_um, '.5f')} +/- {_num(fit.step_se_um, '.5f')} um "
            f"per plane, {_num(100 * fit.ratio_to_nominal, '.2f')} % of the nominal "
            f"{fit.nominal_step_um:g} um",
        ]
        if fit.mode == SINGLE_MOVE_MODE:
            # no rulers cross-check, no angles, no fit residual: only what was measured
            return [
                *slope_lines,
                f"Stage tilt {_num(fit.stage_tilt_deg, '.2f')} deg",
                *self._tilt_sign_lines(fit),
                f"Volumes {fit.n_volumes} (recorded {shown.n_volumes}){e(beads)}",
                f"Return to the start disagrees by {e(repeat_text)}",
                f"Camera: {e(cam)}",
                e(compare),
            ]
        return [
            *slope_lines,
            f"Pixel ruler: slope {_num(fit.slope_um_per_deg_pixel_ref, '.3f')} +/- "
            f"{_num(fit.slope_se_um_per_deg_pixel_ref, '.3f')} um/deg, step "
            f"{_num(fit.step_um_pixel_ref, '.5f')} um; measured pixel "
            f"{_num(fit.pixel_um_measured, '.5f')} um against the camera's "
            f"{pixel:g} um ({_num(pixel_pct, '+.2f')} %)",
            f"The two rulers differ by {_num(ruler_pct, '+.2f')} %.{look} "
            f"{e(RULER_SCOPE_SENTENCE)}",
            f"Scan axis to stage X {_num(fit.scan_axis_to_stage_x_deg, '.2f')} deg; "
            f"axes angle {_num(fit.axes_orthogonality_deg, '.2f')} deg (90 expected); "
            f"stage tilt {_num(fit.stage_tilt_deg, '.2f')} deg",
            *self._tilt_sign_lines(fit),
            f"Fit residual rms: {_num(fit.residual_rms_planes, '.3f')} planes, "
            f"{_num(fit.residual_rms_px, '.3f')} px",
            f"Volumes {fit.n_volumes} (recorded {shown.n_volumes}){e(beads)}",
            f"Return to the start disagrees by {e(repeat_text)}",
            f"Camera: {e(cam)}",
            e(compare),
        ]

    @staticmethod
    def _tilt_sign_lines(fit: CalibrationFit) -> list[str]:
        """Both candidate slopes when the result depends on the tilt sign."""
        if not fit.tilt_sign_matters:
            return []
        other = fit.step_um_opposite_row_sign / fit.deg_per_plane
        used = fit.geometry.row_sign
        return [
            "<b>Tilt sign not confirmed:</b> the slope depends on whether the "
            "camera rows run with the galvo sweep. Candidates: "
            f"{_num(fit.slope_um_per_deg, '.3f')} um/deg (sign {used:+d}, shown "
            f"above) and {_num(other, '.3f')} um/deg (sign {-used:+d})."
        ]

    # ------------------------------------------------------- accept and undo
    def accept(self) -> bool:
        """Ask, then store the shown slope; True if it was stored."""
        shown = self._shown
        if self.running or shown is None:
            return False
        blockers = shown.blockers
        if blockers:
            self.message.setText("Not accepted: " + " ".join(blockers))
            return False
        if not shown.acceptable:
            return False
        fit = shown.fit
        assert fit is not None and shown.run_dir is not None
        if self._mda_running():
            self.message.setText("Not accepted: an acquisition is running.")
            return False
        status = acceptance.current_status()
        warnings = (
            "\n".join(f"- {w}" for w in shown.warnings) if shown.warnings else "None."
        )
        when = acceptance.parse_when(shown.measured_at)
        measured = (
            shown.measured_at
            if when is not None
            else "unknown (the time of the click is recorded)"
        )
        fallback = (
            f"{SINGLE_MOVE_LABEL}: one stage move; the scan axis angle, the stage "
            "axes and the stage scale were not checked.\n"
            if fit.mode == SINGLE_MOVE_MODE
            else ""
        )
        text = (
            f"Now in use: {describe_in_use(status)}\n"
            f"New: {fit.slope_um_per_deg:.3f} +/- {fit.slope_se_um_per_deg:.3f} "
            "um/deg (stage ruler)\n"
            f"{fallback}"
            f"Measured at: {measured}\n"
            f"Sample: '{shown.sample}'\n"
            f"Run folder: {shown.run_dir}\n\n"
            "Every later acquisition uses the new slope to turn the requested "
            "step into galvo angle, so requested steps become real steps. Data "
            "taken before keep the slope recorded with them.\n\n"
            f"Warnings:\n{warnings}"
        )
        if not self._ask("Accept the measured slice slope?", text):
            self.message.setText("Not accepted.")
            return False
        run_status = shown.stored_status if shown.origin == "folder" else shown.status
        outcome = acceptance.accept(
            fit,
            run_dir=shown.run_dir,
            sample=shown.sample,
            mmc=self._mmc,
            when=when,
            run_status=run_status,
            missing=shown.missing,
        )
        self._after_change(outcome)
        return outcome.ok

    def revert_to_nominal(self) -> bool:
        """Ask, then put the nominal slope back; True if it was stored."""
        if self.running:
            return False
        text = (
            f"Now in use: {describe_in_use(acceptance.current_status())}.\n\n"
            "Every later acquisition uses the nominal slope "
            f"{NOMINAL_SLICE_SLOPE_UM_PER_DEG:g} um/deg. Data taken "
            "before keep the slope recorded with them."
        )
        if not self._ask("Revert to the nominal slice slope?", text):
            return False
        outcome = acceptance.revert_to_nominal(mmc=self._mmc)
        self._after_change(outcome)
        return outcome.ok

    def _restore_clicked(self) -> None:
        path = self._choose_folder("Run folder holding accepted.json")
        if path is not None:
            self.restore_from_folder(path)

    def restore_from_folder(self, path: str | Path) -> bool:
        """Show what ``path`` holds, ask, then store again the slope accepted there.

        With any problem in the file nothing is offered: the problems are shown
        (dialog and message area) and nothing is stored.
        """
        if self.running:
            return False
        folder = Path(path)
        preview = acceptance.read_accepted(folder)
        try:
            in_use = describe_in_use(acceptance.current_status())
        except Exception as e:
            logger.exception("Could not read the slice calibration")
            in_use = f"unknown ({e})"
        if preview.problems or preview.record is None:
            problems = preview.problems or ["The file holds no record."]
            self.message.setText(
                f"Cannot restore from {preview.path}: " + " ".join(problems)
            )
            self._inform(
                "Cannot restore an accepted slice slope",
                self._describe_accepted(preview, in_use)
                + "\n\nProblems:\n"
                + "\n".join(f"- {p}" for p in problems)
                + "\n\nNothing was changed.",
            )
            return False
        text = (
            self._describe_accepted(preview, in_use)
            + "\n\nEvery later acquisition uses it. Data taken before keep the "
            "slope recorded with them."
        )
        if not self._ask("Restore an accepted slice slope?", text):
            return False
        outcome = acceptance.restore_from_file(preview.path, mmc=self._mmc)
        self._after_change(outcome)
        return outcome.ok

    @staticmethod
    def _describe_accepted(preview: acceptance.AcceptedPreview, in_use: str) -> str:
        """What an ``accepted.json`` holds, for the restore dialog."""
        rec = preview.record
        if rec is None:
            slope = "no record"
            lines = []
        else:
            unc = (
                ""
                if rec.uncertainty_um_per_deg is None
                else f" +/- {rec.uncertainty_um_per_deg:.3f}"
            )
            slope = f"{rec.slope_um_per_deg:.3f}{unc} um/deg"
            lines = [
                f"Measured at: {rec.measured_at or 'unknown'}",
                f"Sample: {rec.sample or 'unknown'}",
                f"Method: {rec.method or 'unknown'}",
            ]
        return "\n".join(
            [
                f"File: {preview.path}",
                f"Slope: {slope}",
                *lines,
                f"Accepted at: {preview.accepted_at or 'unknown'}",
                f"Run folder: {preview.run_dir or 'unknown'}",
                f"Now in use: {in_use}",
            ]
        )

    def _after_change(self, outcome: acceptance.AcceptOutcome) -> None:
        parts: list[str] = []
        if outcome.ok and outcome.persisted is False:
            parts.append(
                "The settings file does not hold the value: " + outcome.message
            )
        else:
            parts.append(outcome.message)
        if outcome.accepted_file is not None:
            parts.append(f"Written: {outcome.accepted_file}")
        self.message.setText("\n".join(parts))
        if outcome.ok:
            self._refresh_galvo_controls()
        self._refresh_status()
        if self._shown is not None:
            self._show(self._shown)
        self._update_buttons()

    def _refresh_galvo_controls(self) -> None:
        roots: list[QWidget] = []
        if isinstance(self._main_window, QWidget):
            roots.append(self._main_window)
        roots.append(self.window())
        seen: set[int] = set()
        for root in roots:
            for w in root.findChildren(GalvoControlWidget):
                if id(w) in seen:
                    continue
                seen.add(id(w))
                try:
                    w.refresh()
                except Exception:
                    logger.exception("Could not refresh a galvo control")

    # ----------------------------------------------------------- dialogs
    def _ask(self, title: str, text: str) -> bool:
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Icon.Question)
        box.setWindowTitle(title)
        box.setText(title)
        box.setInformativeText(text)
        box.setStandardButtons(
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel
        )
        box.setDefaultButton(QMessageBox.StandardButton.Cancel)
        try:
            return box.exec() == QMessageBox.StandardButton.Yes
        finally:
            box.deleteLater()

    def _inform(self, title: str, text: str) -> None:
        """Tell the user something, with OK as the only way on."""
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Icon.Warning)
        box.setWindowTitle(title)
        box.setText(title)
        box.setInformativeText(text)
        box.setStandardButtons(QMessageBox.StandardButton.Ok)
        try:
            box.exec()
        finally:
            box.deleteLater()

    def _choose_folder(self, title: str) -> Path | None:
        start = self.out_dir.text().strip() or str(DEFAULT_OUT_DIR)
        path = QFileDialog.getExistingDirectory(self, title, start)
        return Path(path) if path else None

    # ----------------------------------------------------------- lifetime
    def shutdown(self, timeout_s: float | None = None) -> bool:
        """Cancel a running job and wait for it (bounded); True if none is left."""
        job = self._job
        if job is None or not job.alive():
            return True
        if self._job_kind == "run":
            # the wait below blocks the GUI thread: show why before it starts
            self.progress_msg.setText("Cancelling, restoring the rig...")
            self.progress_msg.repaint()
        return job.stop(self._close_wait_s if timeout_s is None else timeout_s)

    def showEvent(self, event: QShowEvent) -> None:
        """Re-read the slope in use and the presets when shown."""
        super().showEvent(event)
        if not self.running:
            self.refresh()

    def closeEvent(self, event: QCloseEvent) -> None:
        """Cancel a running calibration and wait for it (bounded)."""
        self.shutdown()
        super().closeEvent(event)
