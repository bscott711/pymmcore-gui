# src/pymmcore_gui/asi_z_stack/engine.py
import logging
import math
import time
from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

import numpy as np
from pymmcore_plus import CMMCorePlus
from pymmcore_plus._logger import logger as _pmp_logger
from pymmcore_plus.mda import MDAEngine
from pymmcore_plus.metadata import (
    FrameMetaV1,
    SummaryMetaV1,
    summary_metadata,
)
from useq import MDAEvent, MDASequence

from pymmcore_gui._acquisition_record import build_engine_record
from pymmcore_gui._exceptions import report_background_exception
from pymmcore_gui._settings import (
    SliceCalibrationV1,
    SpimTimingSettingsV1,
)

from .asi_controller import (
    close_all_lasers,
    configure_plogic_for_delayed_laser,
    configure_plogic_for_dual_nrt_pulses,
    describe_plogic_cell,
    log_plogic_trigger_chain_state,
    set_laser_outputs,
    set_plogic_evaluation_clock,
)
from .camera_worker_service import CameraWorkerService
from .common import AcquisitionSettings, HardwareConstants
from .galvo_position import move_galvo_slice
from .slice_calibration import (
    effective_slope,
    reported_method,
    slice_calibration,
    valid_uncertainty,
)
from .spim_timing import (
    LEGACY_SETTLE_MS,
    SliceTiming,
    readout_ms_from_camera_timing,
    timing_from_settings,
)
from .worker_pool import CameraWorkerPool, WorkerDiedError
from .z_scan import compute_galvo_scan

if TYPE_CHECKING:
    from .camera_handoff import CameraHandoffSnapshot

logger = logging.getLogger(__name__)

#: ``CRISP State`` values meaning the servo is actively holding focus.
_CRISP_LOCKED_STATES = frozenset({"Lock", "In Focus"})

#: The galvo card's per-slice timing the proven legacy setup ran with (the
#: rig's stored values, confirmed by the user 2026-10-21). Legacy restores
#: any that differ; SPIMCameraDuration/SPIMLaserDuration follow the exposure
#: (see _fit_slice_period_to_exposure).
_LEGACY_CARD_TIMING: dict[str, float] = {
    "SPIMDelayBeforeCamera(ms)": LEGACY_SETTLE_MS,
    "SPIMDelayBeforeLaser(ms)": LEGACY_SETTLE_MS,
    "SPIMDelayBeforeScan(ms)": 0.0,
    "SPIMNumScansPerSlice": 1,
}

#: Camera trigger mode for All Rows with overlapped readout (Kinetix "Level
#: Trigger Overlap"; matched loosely against the camera's own names).
LEVEL_TRIGGER_OVERLAP = "Level Trigger Overlap"

#: Galvo per-slice properties only All Rows mode writes. The proven legacy
#: setup never touches them (it relies on the values stored on the card), so
#: an All Rows run snapshots them and restores them in teardown.
_ALL_ROWS_GALVO_PROPS = (
    "SPIMDelayBeforeCamera(ms)",
    "SPIMDelayBeforeLaser(ms)",
    "SPIMCameraDuration(ms)",
    "SPIMLaserDuration(ms)",
    "SPIMDelayBeforeScan(ms)",
    "SPIMNumScansPerSlice",
    "SPIMDelayBeforeSide(ms)",
)

#: Galvo single-axis sweep properties every run overwrites. Live/Snap image
#: through the same galvo, so a run snapshots them all and teardown puts them
#: back -- the card ends up exactly as the user left it in Device Properties.
_GALVO_SCAN_PROPS = (
    "SingleAxisYOffset(deg)",
    "SingleAxisYAmplitude(deg)",
    "SingleAxisXOffset(deg)",
    "SingleAxisXAmplitude(deg)",
)


class _TeardownIncompleteError(RuntimeError):
    """One or more ``teardown_sequence`` steps failed (the rest still ran).

    Shown as a sticky notice: the hardware may be left in a run state (galvo
    sweeping, PLogic clock on, a laser open) until the user checks it.
    """

    persistent_notice = True


@dataclass
class _VolumeRecord:
    """Focus/position state around one hardware-triggered volume.

    Collected per timepoint so drift across a timelapse can be attributed:
    CRISP moving the piezo, the stage, or neither (the galvo is the only
    thing this engine moves).
    """

    index: dict[str, int]
    piezo_before: float | None
    crisp_state: str | None
    xy: tuple[float, float] | None
    galvo_offset_deg: str | None
    piezo_after: float | None = None
    frames: dict[str, int] = field(default_factory=dict)


def _try_float(value: Any) -> float | None:
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _finite_or_none(value: Any) -> float | None:
    """``float(value)`` if that is finite, else None (the record is strict JSON)."""
    number = _try_float(value)
    return number if number is not None and math.isfinite(number) else None


def _build_galvo_record(
    *,
    galvo_label: str,
    cal: SliceCalibrationV1,
    slope: float,
    used_stored: bool,
    amplitude_written: str,
    offset_written: str,
    live_offset_deg: float,
    nominal_step_um: float,
    num_slices: int,
    stationary: bool,
) -> dict[str, Any]:
    """Build the per-run ``galvo_scan`` record (format 1).

    ``slope`` and ``used_stored`` are :func:`effective_slope` of ``cal``, from the
    one read of the record per run, so the slope and its provenance agree. If
    the stored slope was not used (it was not plausible and the nominal slope
    was), the provenance says nominal.

    Keys (angles are the card's degrees; z is um of sample z):

    - ``format`` (int): 1.
    - ``galvo_label`` (str): the galvo device.
    - ``slope_um_per_deg`` (float): the slice slope the run used, um per degree.
    - ``slope_uncertainty_um_per_deg`` (float >= 0 or None): its uncertainty;
      None if unknown, nominal, or not a finite number >= 0.
    - ``slope_method`` (str), ``slope_measured_at`` (str, ISO 8601 or ""): where
      the slope came from.
    - ``amplitude_deg`` (float or None): ``SingleAxisYAmplitude(deg)`` as
      written, the sweep from the first slice to the last; its sign is the sweep
      direction (negative sweeps downward). ``0.0001`` for the stationary engine.
    - ``offset_deg`` (float or None): ``SingleAxisYOffset(deg)`` as written, the
      sweep centre (absolute galvo position, Live offset included).
    - ``live_offset_deg`` (float or None): the Live offset the sweep is placed
      relative to (the card's offset before the run).
    - ``nominal_step_um`` (float or None): the REQUESTED step between consecutive
      slices in um, signed like ``amplitude_deg``; 0.0 without a z plan. The
      amplitude was computed from it at the recorded slope, so it is the real
      step only if that slope is the true one.
    - ``num_slices`` (int): slices per sweep.
    - ``stationary`` (bool): True if the galvo does not sweep.

    The actual step is ``|amplitude_deg| * true_slope / (num_slices - 1)`` um.
    ``amplitude_deg`` and ``offset_deg`` are ``float()`` of the exact strings sent
    to the card, so the record holds what the card was given. Any value that is
    not a finite number (a NaN Live offset, say) is stored as None, so the record
    stays strict JSON.
    """
    return {
        "format": 1,
        "galvo_label": galvo_label,
        "slope_um_per_deg": float(slope),
        "slope_uncertainty_um_per_deg": (
            valid_uncertainty(cal.uncertainty_um_per_deg) if used_stored else None
        ),
        "slope_method": reported_method(cal, used_stored),
        "slope_measured_at": cal.measured_at if used_stored else "",
        "amplitude_deg": _finite_or_none(amplitude_written),
        "offset_deg": _finite_or_none(offset_written),
        "live_offset_deg": _finite_or_none(live_offset_deg),
        "nominal_step_um": _finite_or_none(nominal_step_um),
        "num_slices": int(num_slices),
        "stationary": bool(stationary),
    }


def _attach_galvo_record(summary: Any, record: dict[str, Any] | None) -> None:
    """Put a copy of *record* at ``summary["extra"]["galvo_scan"]``.

    Tolerates a missing record, a summary that is not a dict (tests stub it to
    ``None``) and a non-dict ``extra``; never raises.
    """
    if record is None or not isinstance(summary, dict):
        return
    try:
        extra = summary.setdefault("extra", {})
        if not isinstance(extra, dict):
            logger.warning("Summary metadata 'extra' is not a dict; galvo_scan dropped")
            return
        extra["galvo_scan"] = dict(record)
    except Exception as e:
        logger.warning("Could not attach the galvo_scan record: %r", e)


def _attach_acquisition_record(
    summary: Any, engine: Any, sequence: MDASequence
) -> None:
    """Put the engine half of ``.acquisition.json`` in ``summary["extra"]``.

    It goes at ``summary["extra"]["acquisition"]``.

    The writer adds the rest and writes the file at ``sequenceStarted`` (see
    :mod:`pymmcore_gui._acquisition_record`). Reads no device. Tolerates a summary
    that is not a dict and a non-dict ``extra``; never raises.
    """
    if not isinstance(summary, dict):
        return
    try:
        extra = summary.setdefault("extra", {})
        if not isinstance(extra, dict):
            logger.warning(
                "Summary metadata 'extra' is not a dict; acquisition record dropped"
            )
            return
        extra["acquisition"] = build_engine_record(engine, sequence, summary)
    except Exception as e:
        logger.warning("Could not attach the acquisition record: %r", e)


class _ASITriggerEngineBase(MDAEngine):
    """Shared plumbing for ASI PLogic-triggered SPIM MDA engines.

    Subclasses drive the galvo as the SPIM state machine's "master" -- the
    device whose ``SPIMState`` property is toggled to trigger a stack, and
    whose settle pulses feed PLogic once :func:`set_plogic_evaluation_clock`
    (``PM E=1``) selects them as its cell-evaluation clock -- see
    :class:`ASISPIMEngine` (real z-stack, galvo amplitude derived from the
    z-plan) and :class:`ASIStationaryTriggerEngine` (galvo held stationary,
    piezo armed alongside it, both amplitude ~0 -- see its docstring for
    why). Everything below is genuinely identical between them: draining
    the camera's circular buffer, tagging frames with camera/slice indices,
    and saving/restoring each camera's ``TriggerMode`` around the MDA.
    """

    #: Device label whose SPIMState property triggers/idles a stack. Set by
    #: each subclass's __init__ before setup_sequence runs.
    _master_axis_label: str

    #: Value to write to SPIMState to start a stack. Not necessarily the
    #: same across axis card types -- the galvo's SPIMState accepts
    #: "Running" directly, but a live bench test showed the piezo's allowed
    #: values are only ('Armed', 'Idle') (mmc.getAllowedPropertyValues),
    #: with no "Running" value at all; setting "Running" on it fails
    #: immediately in the ASI adapter's own validation, before any serial
    #: command is even sent. Matches ASI's own reference plugin (see
    #: ASIStationaryTriggerEngine's docstring): the piezo is only ever
    #: armed, never told to run -- the galvo is always what receives
    #: "Running". No current subclass overrides this default, since none of
    #: them use the piezo as _master_axis_label; kept as an extension point.
    _trigger_spim_state_value: str = "Running"

    def __init__(self, mmc: CMMCorePlus, hw: HardwareConstants):
        # We disable pymmcore-plus hardware sequencing because the ASI SPIM
        # state machine handles the Z-stack sequencing internally via TTL
        # triggers.
        super().__init__(mmc, use_hardware_sequencing=False)
        self.hw = hw
        self._num_slices = 0
        self._exposure_ms = 10.0
        self._pixel_size_um = 0.0
        self._original_autoshutter = True
        self._snapshot: CameraHandoffSnapshot | None = None
        self._worker_pool: CameraWorkerPool | None = None
        self._piezo_pos_at_setup: float | None = None
        # Plan positions of the galvo sweep, in slice order; used to give each
        # frame its real z_pos. Empty when nothing scans (stationary engine).
        self._z_positions: tuple[float, ...] = ()
        # One record per triggered volume this run (see _VolumeRecord).
        self._volume_records: list[_VolumeRecord] = []
        # Galvo sweep settings from before the MDA (see _GALVO_SCAN_PROPS),
        # restored in teardown so Live images the same plane it did before.
        self._galvo_scan_before: dict[str, str] | None = None
        # The Live galvo slice offset parsed from that snapshot (None if it was
        # not captured or unreadable); teardown statically moves the mirror
        # back to it, since the offset property is only the sweep centre.
        self._live_offset_deg: float | None = None
        # The galvo_scan record of the current run (see _build_galvo_record);
        # None until setup_sequence builds it.
        self._galvo_record: dict[str, Any] | None = None

    def _set_event_z(self, event: MDAEvent) -> None:
        """No-op: Z-stepping here is done entirely by the galvo hardware trigger.

        ``event_iterator`` below forwards only the z-index-0 sub-event of
        each collapsed stack, so the inherited ``MDAEngine._set_event_z``
        would call ``mmcore.setZPosition()`` with that sub-event's resolved
        position -- the *bottom* of the intended range for the default
        ``go_up=True`` direction -- physically moving the piezo (this rig's
        Core-Focus device) by ``-range/2`` before the galvo stack even
        triggers. Since the galvo's own sweep is positioned relative to
        wherever the focus device physically sits at trigger time (its
        ``SingleAxisYOffset(deg)`` is computed from the z-plan against that
        position in ``setup_sequence`` -- see :mod:`.z_scan`), that stray
        pre-move shifts the whole optical
        stack by another ``range/2`` in the same direction -- landing the
        pre-acquisition focus at the very last slice instead of the middle,
        and leaving the piezo parked away from where the user left it
        (nothing restores it afterward). Confirmed bench symptom: a
        symmetric ``ZRangeAround`` stack put the focused plane at the last
        slice instead of the middle, and the piezo's position read
        differently after a run than before it.
        """

    def setup_single_event(self, event: MDAEvent) -> None:
        """Set up hardware for one event, replicating the base method minus exposure.

        Copied from ``MDAEngine.setup_single_event`` verbatim, with one
        deliberate omission: the trailing ``mmcore.setExposure(event.exposure)``
        block. This engine bakes exposure into the PLogic pulse width at
        ``setup_sequence`` time instead (see
        :func:`~pymmcore_gui.asi_z_stack.asi_controller.
        configure_plogic_for_dual_nrt_pulses`), and each camera worker
        subprocess owns its own independent ``CMMCorePlus`` (see
        :meth:`_handoff_to_workers`) -- so ``core.setExposure()`` against the
        main process's core is never meaningful here, not even for the very
        first event, before the handoff has run. Left in place, the
        inherited version's own try/except silently logs "Failed to set
        exposure. %s" on every event from the 2nd one onward, once every
        physical camera has been released to a worker and the main-process
        core has no camera device left for ``setExposure`` to target -- this
        is the exact spurious warning seen in production logs. Everything
        else here (XY position, channel switching, properties/ROI/SLM
        no-ops, the trailing keep-shutter-open block) is kept verbatim for
        fidelity with the base dispatch, even where it's a no-op for this
        engine (``_set_event_z`` is already overridden separately -- see its
        docstring).

        Parameters
        ----------
        event : MDAEvent
            The event to use for the hardware config.
        """
        if event.keep_shutter_open:
            ...

        self._set_event_xy_position(event)

        if event.z_pos is not None:
            self._set_event_z(event)
        if event.slm_image is not None:
            self._set_event_slm_image(event)

        self._set_event_channel(event)

        mmcore = self.mmcore
        if event.properties is not None:
            self._set_event_properties(event.properties)
        if event.roi is not None:
            self._set_event_roi(event)
        if (
            # (if autoshutter wasn't set at the beginning of the sequence
            # then it never matters...)
            self._autoshutter_was_set
            # if we want to leave the shutter open after this event, and
            # autoshutter is currently enabled...
            and event.keep_shutter_open
            and mmcore.getAutoShutter()
        ):
            # we have to disable autoshutter and open the shutter
            mmcore.setAutoShutter(False)
            mmcore.setShutterOpen(True)

    def _snapshot_piezo_position(self) -> None:
        """Record the piezo's position so :meth:`_warn_if_piezo_moved` can compare.

        Called at the top of each subclass's ``setup_sequence``, before any
        hardware is touched.
        """
        mmc = self.mmcore
        self._volume_records = []
        if self.hw.piezo_a_label in mmc.getLoadedDevices():
            self._piezo_pos_at_setup = mmc.getPosition(self.hw.piezo_a_label)
        else:
            self._piezo_pos_at_setup = None

    def _snapshot_galvo_scan(self) -> dict[str, str]:
        """Record the galvo's sweep settings before ``setup_sequence`` rewrites them."""
        mmc = self.mmcore
        label = self.hw.galvo_a_label
        self._galvo_scan_before = {
            prop: mmc.getProperty(label, prop)
            for prop in _GALVO_SCAN_PROPS
            if mmc.hasProperty(label, prop)
        }
        self._live_offset_deg = _try_float(
            self._galvo_scan_before.get("SingleAxisYOffset(deg)")
        )
        return self._galvo_scan_before

    def _restore_galvo_scan(self) -> None:
        """Put back the galvo sweep settings Live had before the MDA (teardown)."""
        before = self._galvo_scan_before
        self._galvo_scan_before = None
        if not before:
            return
        label = self.hw.galvo_a_label
        for prop, value in before.items():
            self.mmcore.setProperty(label, prop, value)
        logger.info(
            "Restored pre-MDA galvo "
            + ", ".join(f"{prop}={value}" for prop, value in before.items())
        )

    def _return_galvo_to_live_offset(self) -> None:
        """Statically move the mirror back to the Live offset (teardown, no raise).

        Restoring ``SingleAxisYOffset(deg)`` only re-centres the sweep (serial
        ``SAO``); it does not move an idle mirror, which would otherwise stay
        wherever the last sweep left it while Live shows the old plane. Call
        after ``SPIMState=Idle`` and :meth:`_restore_galvo_scan`.
        """
        live_offset_deg = self._live_offset_deg
        self._live_offset_deg = None
        if live_offset_deg is None:
            return
        try:
            move_galvo_slice(self.mmcore, self.hw.galvo_a_label, live_offset_deg)
        except Exception as e:
            logger.warning("Could not return galvo to the Live offset: %r", e)

    def _prepare_volume(self, event: MDAEvent) -> dict[str, Any]:
        """Per-volume hardware prep before arming; returns extra ``arm_all`` options.

        Runs after ``setup_event`` (so the channel's laser preset is already
        applied). The base engine needs nothing; see ASISPIMEngine.
        """
        return {}

    def _after_arm(self) -> None:
        """Hook between arming the cameras and triggering the volume."""

    def _start_volume(self) -> None:
        """Write the trigger value to the master axis's ``SPIMState``."""
        self.mmcore.setProperty(
            self._master_axis_label, "SPIMState", self._trigger_spim_state_value
        )

    def _after_volume(self) -> None:
        """Hook after a volume's workers are stopped and drained."""

    def _trigger_timing_summary(self) -> str:
        """One line on the slice timing this run triggers with (for errors)."""
        return ""

    def _crisp_state(self) -> str | None:
        """Return CRISP's ``CRISP State``, or ``None`` if CRISP isn't loaded."""
        mmc = self.mmcore
        if self.hw.crisp_label not in mmc.getLoadedDevices():
            return None
        try:
            return str(mmc.getProperty(self.hw.crisp_label, "CRISP State"))
        except Exception:
            return None

    def _warn_if_piezo_moved(self) -> None:
        """Log a warning if the piezo's position changed since ``setup_sequence``.

        Nothing in this engine ever moves the piezo (see :meth:`_set_event_z`),
        so a change means something else did. On this rig that is almost
        always CRISP holding focus -- the message says so when CRISP is
        locked, and otherwise points at the remaining suspects (joystick
        wheel creep, an ASI SPIM auto-home side effect).
        """
        mmc = self.mmcore
        if (
            self._piezo_pos_at_setup is None
            or self.hw.piezo_a_label not in mmc.getLoadedDevices()
        ):
            return
        current = mmc.getPosition(self.hw.piezo_a_label)
        delta = current - self._piezo_pos_at_setup
        if abs(delta) > 0.05:  # um -- above readback noise, well below a real move
            state = self._crisp_state()
            if state in _CRISP_LOCKED_STATES:
                cause = (
                    f"CRISP is locked ({state!r}), so this is CRISP moving the "
                    "objective -- in this OPM that shifts the imaged volume "
                    "relative to the sample unless the sample moved with it."
                )
            else:
                cause = (
                    "CRISP is not locked; this engine never commands the piezo "
                    "-- check the joystick wheel and whether the ASI SPIM state "
                    "machine is auto-homing it."
                )
            logger.warning(
                f"Piezo ({self.hw.piezo_a_label}) moved {delta:+.3f} um during "
                f"acquisition: {self._piezo_pos_at_setup:.3f} -> {current:.3f}. "
                + cause
            )

    def _log_galvo_spim_properties(self, label: str, tag: str) -> None:
        """Log every SPIM/single-axis property *label* currently holds.

        The galvo card's per-slice timing (``SPIMDelayBeforeCamera`` and
        friends) persists on the card between sessions; logging it makes the
        timing a run actually used visible instead of assumed.
        """
        mmc = self.mmcore
        if label not in mmc.getLoadedDevices():
            return
        for prop in mmc.getDevicePropertyNames(label):
            if "SPIM" in prop or "SingleAxis" in prop:
                logger.info(f"  [{tag}] {prop} = {mmc.getProperty(label, prop)}")

    def _read_volume_state(self, event: MDAEvent) -> _VolumeRecord:
        """Snapshot piezo, CRISP, XY and galvo offset just before a volume."""
        mmc = self.mmcore
        loaded = mmc.getLoadedDevices()
        piezo = None
        if self.hw.piezo_a_label in loaded:
            piezo = _try_float(mmc.getPosition(self.hw.piezo_a_label))
        xy: tuple[float, float] | None = None
        try:
            if mmc.getXYStageDevice():
                x, y = mmc.getXYPosition()
                xy = (float(x), float(y))
        except Exception:
            xy = None
        offset = None
        if self.hw.galvo_a_label in loaded:
            offset = str(
                mmc.getProperty(self.hw.galvo_a_label, "SingleAxisYOffset(deg)")
            )
        return _VolumeRecord(
            index=dict(event.index),
            piezo_before=piezo,
            crisp_state=self._crisp_state(),
            xy=xy,
            galvo_offset_deg=offset,
        )

    def _finish_volume_record(self, record: _VolumeRecord) -> None:
        """Read the piezo after a volume and log one line for the timepoint."""
        mmc = self.mmcore
        if self.hw.piezo_a_label in mmc.getLoadedDevices():
            record.piezo_after = _try_float(mmc.getPosition(self.hw.piezo_a_label))
        self._volume_records.append(record)

        parts = [f"Volume {record.index}:"]
        if record.piezo_before is not None and record.piezo_after is not None:
            during = record.piezo_after - record.piezo_before
            parts.append(
                f"piezo {record.piezo_before:.3f} -> {record.piezo_after:.3f} um "
                f"({during:+.3f} during volume"
            )
            if self._piezo_pos_at_setup is not None:
                since = record.piezo_after - self._piezo_pos_at_setup
                parts[-1] += f", {since:+.3f} since run start"
            parts[-1] += ")"
        parts.append(f"CRISP={record.crisp_state}")
        if record.xy is not None:
            parts.append(f"XY=({record.xy[0]:.2f}, {record.xy[1]:.2f})")
        parts.append(f"galvo offset={record.galvo_offset_deg} deg")
        frames = ", ".join(f"{k}={v}" for k, v in record.frames.items())
        parts.append(f"frames: {frames or 'none'} (expected {self._num_slices} each)")
        logger.info(" ".join(parts))
        short = [k for k, v in record.frames.items() if v != self._num_slices]
        if short:
            logger.warning(
                f"Volume {record.index}: {short} delivered a frame count other "
                f"than {self._num_slices}; z labels for that volume may be "
                "shifted."
            )

    def _log_drift_summary(self) -> None:
        """Summarize piezo motion across this run's volumes (see _VolumeRecord)."""
        pairs = [
            (r.piezo_before, r.piezo_after)
            for r in self._volume_records
            if r.piezo_before is not None and r.piezo_after is not None
        ]
        if len(pairs) < 2:
            return
        within = [after - before for before, after in pairs]
        firsts = [before for before, _ in pairs]
        last = pairs[-1][1]
        logger.info(
            f"Drift summary over {len(pairs)} volumes: piezo start "
            f"{firsts[0]:.3f} -> last {last:.3f} um (net {last - firsts[0]:+.3f} "
            f"um; range {min(firsts):.3f}..{max(firsts):.3f}); largest move "
            f"within one volume {max(within, key=abs):+.3f} um."
        )

    def _refuse_dead_pool(self) -> None:
        """Fail the run before any hardware moves if a camera worker is dead.

        The persistent pool outlives a worker crash; without this check the
        run would configure the PLogic/galvo and only time out at the arm.
        ``check_workers_alive`` raises a ``WorkerDiedError`` subclass.
        """
        svc = CameraWorkerService.get_active()
        if svc is not None:
            svc.check_workers_alive()

    def _handoff_to_workers(self) -> None:
        """Acquire the session's persistent camera worker pool for this MDA run.

        Camera-1/Camera-2 now live permanently in worker processes owned by
        :class:`~pymmcore_gui.asi_z_stack.camera_worker_service.
        CameraWorkerService` (spawned once, at config load -- see
        ``_main_window.py::_on_system_config_loaded``), not spawned fresh per
        MDA run. This just claims exclusive use of the already-running pool
        for the duration of this sequence (stopping Live first if it was
        running) -- see :meth:`~pymmcore_gui.asi_z_stack.camera_worker_service.
        CameraWorkerService.acquire_for_mda`. :meth:`_reclaim_from_workers`
        releases the claim; it does **not** shut the pool down or reload
        cameras into the main process -- that's the service's job, for the
        whole session, not this engine's.

        Called lazily from :meth:`exec_event` on its first invocation, not
        from ``setup_sequence`` -- kept that way for a minimal diff even
        though the original reason for deferring it (cameras needing to
        stay loaded in-process until after ``sequenceStarted``, for
        ``MultiCameraHandler``/``NDVViewersManager`` to enumerate them) no
        longer applies: those now resolve camera labels through the service
        too (see ``_multi_camera_handler.physical_camera_labels``), not
        through the main-process core.

        Caches ``pixel_size_um`` here via the main-process core --
        believed camera-role-independent (tied to the active pixel-size
        config/objective, not a loaded camera device), unlike the other
        Camera-role-dependent methods this class avoids post-handoff. Not
        yet bench-verified under the persistent design specifically.
        """
        mmc = self.mmcore
        self._pixel_size_um = mmc.getPixelSizeUm(True)
        svc = CameraWorkerService.get_active()
        if svc is None or svc.geometry is None:
            raise RuntimeError(
                "Camera worker service is not active for this session -- "
                "cannot run a hardware-triggered MDA without it."
            )
        self._snapshot = svc.geometry
        self._worker_pool = svc.acquire_for_mda()
        sizes = ", ".join(
            "{}={}x{}".format(label, *svc.frame_size(label))
            for label in self._snapshot.camera_labels
        )
        logger.info(
            f"Acquired persistent camera worker pool for MDA: "
            f"{self._snapshot.camera_labels} ({sizes} {self._snapshot.dtype_str})."
        )

    def _reclaim_from_workers(self) -> None:
        """Undo :meth:`_handoff_to_workers`.

        Written defensively (``None`` guards, catch-and-log) since
        :class:`~pymmcore_plus.mda.MDARunner` calls ``teardown_sequence``
        unconditionally on completion, cancellation, *or* any exception out
        of ``setup_sequence``/``exec_event`` -- this may run against a
        partial handoff (e.g. ``_handoff_to_workers`` raised before
        finishing). Lighter-weight than the old per-MDA version: no
        ``shutdown_all``/``reload_cameras_after_handoff`` -- the pool and the
        cameras' worker-process ownership are session-lifetime, owned by
        ``CameraWorkerService``, not this engine.
        """
        if self._worker_pool is not None:
            svc = CameraWorkerService.get_active()
            if svc is not None:
                try:
                    svc.release_from_mda()
                except Exception:
                    logger.error(
                        "Error releasing camera worker pool from MDA.", exc_info=True
                    )
            self._worker_pool = None
        self._snapshot = None

    def _warn_if_circular_buffer_too_small(self, per_camera_images: int) -> None:
        """Log a warning if a worker's circular buffer can't fit one z-stack.

        Each camera now lives in its own worker process with its own
        circular buffer (``HardwareConstants.worker_circular_buffer_mb``) --
        unlike the old single shared 30 GB main-process buffer this replaces,
        each worker's buffer only ever needs to hold *one* camera's frames,
        not ``n_cameras`` worth. Reads image geometry from
        :class:`~pymmcore_gui.asi_z_stack.camera_worker_service.
        CameraWorkerService`'s cached geometry, **not** the main process's
        core -- under the persistent-worker design the cameras are already
        released from the main process long before ``setup_sequence`` (which
        calls this) runs, so ``mmc.getImageWidth()``/etc. would misbehave
        here if used directly (this is a real bug this class had until the
        persistent-worker redesign; ``_handoff_to_workers`` used to run
        *after* this call, not before -- it no longer does). Mirrors an
        earlier, hard-won lesson from the old single-buffer design: never
        resize a circular buffer after a camera is armed for external
        triggering (that crashed PVCAM's driver, ``pvcam64.dll``, exception
        ``0xc0000409`` / STATUS_STACK_BUFFER_OVERRUN, even more reliably than
        the wraparound it was meant to prevent) -- so this only warns, it
        never resizes anything itself. Each worker sizes its own buffer once
        at startup, before arming -- see
        :func:`~pymmcore_gui.asi_z_stack.camera_worker.run_camera_worker`.

        Parameters
        ----------
        per_camera_images : int
            The number of frames one camera's z-stack will produce (not
            multiplied by camera count -- each worker only buffers its own).
        """
        svc = CameraWorkerService.get_active()
        geometry = svc.geometry if svc is not None else None
        if svc is not None and geometry is not None:
            # Current (possibly cropped) frame size, not the spawn snapshot's.
            bytes_per_frame = geometry.bytes_per_pixel * max(
                w * h
                for w, h in (svc.frame_size(label) for label in geometry.camera_labels)
            )
        else:
            mmc = self.mmcore
            bytes_per_frame = (
                mmc.getImageWidth() * mmc.getImageHeight() * mmc.getBytesPerPixel()
            )
        if bytes_per_frame <= 0:
            return
        required_mb = (bytes_per_frame * per_camera_images * 1.5) / (1024 * 1024)
        if required_mb > self.hw.worker_circular_buffer_mb:
            logger.warning(
                f"Worker circular buffer ({self.hw.worker_circular_buffer_mb} MB) "
                f"may be too small for {per_camera_images} frames "
                f"(~{required_mb:.0f} MB needed) -- consider raising "
                "HardwareConstants.worker_circular_buffer_mb."
            )

    def _fit_slice_period_to_exposure(self) -> None:
        """Stretch the galvo card's per-slice period to cover the exposure.

        The card's slice period is max(delay+duration) over its scan/camera/
        laser phases, and nothing else here sets it -- measured on the rig
        (2026-09-23) at a fixed ~36 ms (SPIMDelayBeforeLaser 25.75 +
        SPIMLaserDuration 10) regardless of exposure. With a 100 ms exposure
        the non-retriggerable PLogic camera pulse swallowed most slice
        triggers, the cameras got ~50 of 301 frames, and the run stalled.
        Lasers and cameras are driven by PLogic, not the card's own laser
        output, so this only lengthens each slice; at 10 ms exposure it
        leaves the card exactly as it was.

        ``SPIMCameraDuration`` is set to the exposure too: with the cameras in
        Level Trigger the rig has always run with the card's camera pulse
        equal to the exposure (per the user, 2026-10-21).
        """
        exposure = f"{self._exposure_ms:.4f}"
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SPIMLaserDuration(ms)", exposure
        )
        if self.mmcore.hasProperty(self.hw.galvo_a_label, "SPIMCameraDuration(ms)"):
            self.mmcore.setProperty(
                self.hw.galvo_a_label, "SPIMCameraDuration(ms)", exposure
            )
        delay_before_laser = float(
            self.mmcore.getProperty(self.hw.galvo_a_label, "SPIMDelayBeforeLaser(ms)")
        )
        logger.info(
            f"Galvo slice period >= {delay_before_laser + self._exposure_ms:.2f} ms "
            f"(SPIMDelayBeforeLaser {delay_before_laser:.2f} + "
            f"SPIMLaserDuration {self._exposure_ms:.2f})."
        )

    def _reset_channel_config_cache(self) -> None:
        """Force the next per-channel config switch to actually happen.

        Mirrors the stock ``MDAEngine.setup_sequence``'s own
        ``core._last_config = ("", "")`` reset (added for
        https://github.com/pymmcore-plus/pymmcore-plus/issues/503) -- which
        neither ``ASISPIMEngine`` nor ``ASIStationaryTriggerEngine`` ever ran,
        since both override ``setup_sequence`` completely rather than calling
        ``super()``. Without it, ``_set_event_channel`` compares the
        sequence's first channel against whatever ``"Lasers"`` config was
        last actually applied (e.g. a Live/Snap selection, or the previous
        MDA's final channel); if they match, it treats the channel as already
        correct and skips calling ``mmc.setConfig(...)`` for it entirely --
        silently leaving that channel's whole z-stack running under whatever
        raw PLogic BNC wiring ``setup_sequence`` happened to leave behind,
        rather than its own selected laser. Calling this at the top of every
        ``setup_sequence`` guarantees the first channel always gets a real,
        unconditional ``setConfig`` call, same as every later channel change.
        """
        self.mmcore._last_config = ("", "")

    def _shutter_gated_bncs(self) -> list[int]:
        """BNC addresses of currently-active, shutter-gated lasers.

        A laser qualifies only if it is both (a) driven by the current
        ``"Lasers"`` preset and (b) listed in
        :attr:`~pymmcore_gui.asi_z_stack.common.HardwareConstants.shutter_gated_wavelengths`.
        Diode lasers firing alongside it -- e.g. the other three wavelengths
        under the ``all_lasers_preset`` -- are deliberately excluded, so they
        keep per-frame blanking off PLogic's laser NRT cell while only the
        shutter-gated wavelength is held open for the whole burst.
        """
        if not self.hw.laser_open_full_stack:
            return []
        group = self.hw.laser_config_group
        mmc = self.mmcore
        if group not in mmc.getAvailableConfigGroups():
            return []
        preset = mmc.getCurrentConfig(group)
        if preset == self.hw.all_lasers_preset:
            active = set(self.hw.laser_bnc_addr)
        elif preset in self.hw.laser_bnc_addr:
            active = {preset}
        else:
            return []
        gated = active.intersection(self.hw.shutter_gated_wavelengths)
        return [self.hw.laser_bnc_addr[w] for w in gated]

    def event_iterator(self, events: Iterable[MDAEvent]) -> Iterator[MDAEvent]:
        """Collapse each hardware z-stack down to a single event.

        The ASI SPIM state machine acquires an entire z-stack per trigger,
        so :meth:`exec_event` yields every slice itself. useq emits one
        event per z-slice, so forward only the first slice of each stack
        (``z`` index 0, or events with no ``z`` axis) and drop the rest --
        otherwise the stack would be re-triggered once per slice.

        Only **per-volume** channel switching is possible today: a whole
        z-stack is triggered by a single, uninterrupted hardware burst (see
        :meth:`exec_event`), with no software checkpoint between slices where
        a different laser could be selected. This holds regardless of which
        ``axis_order`` ("...cz" vs "...zc") the MDA sequence uses -- that
        setting has no effect on this engine's actual trigger timing, only on
        event bookkeeping order. True per-slice (interleaved) laser switching
        would need a different PLogic wiring scheme entirely (a hardware
        mod-N BNC counter clocked per-slice, as ASI's own diSPIM plugin
        implements) and is not currently implemented.
        """
        for event in events:
            if event.index.get("z", 0) == 0:
                yield event

    def _build_frame_meta(
        self,
        sub_event: MDAEvent,
        camera_label: str,
        camera_metadata: dict[str, object],
        images_remaining: int,
        runner_time_ms: float,
    ) -> FrameMetaV1:
        """Build ``FrameMetaV1`` by hand, avoiding the stock ``get_frame_metadata``.

        ``self.get_frame_metadata`` calls Camera-role-dependent core methods
        (``getExposure()`` with no camera argument, in particular) that
        misbehave once every physical camera has been released to a worker
        process -- so this reconstructs the same fields from values already
        cached while the cameras were still loaded (see
        :meth:`_handoff_to_workers`), plus the per-frame ``camera_metadata``
        each worker reports.

        Parameters
        ----------
        sub_event : MDAEvent
            This frame's per-slice/per-camera event.
        camera_label : str
            Which physical camera produced this frame.
        camera_metadata : dict[str, object]
            The raw MMCore image-tag dict the worker read off its own
            circular buffer.
        images_remaining : int
            Images still buffered in the worker's circular buffer.
        runner_time_ms : float
            Elapsed time since the MDA sequence started.
        """
        meta: FrameMetaV1 = {
            "format": "frame-dict",
            "version": "1.0",
            "pixel_size_um": self._pixel_size_um,
            "camera_device": camera_label,
            "exposure_ms": self._exposure_ms,
            "property_values": (),
            "runner_time_ms": runner_time_ms,
            "mda_event": sub_event,
            "hardware_triggered": True,
            "images_remaining_in_buffer": images_remaining,
            "camera_metadata": camera_metadata,
        }
        if self._include_frame_position_metadata is True:
            from pymmcore_plus.metadata.functions import position

            meta["position"] = position(self.mmcore)
        return meta

    def _log_exec_failure(
        self, event: MDAEvent, frames_per_camera: dict[str, int]
    ) -> None:
        """Log ONE error line saying what state the run and its workers were in.

        Goes through the pymmcore-plus logger so it lands in the same file as
        the runner's "MDA Started/Finished" lines. Called from the active
        ``except`` clause (``exc_info=True`` is that exception), before the
        ``finally`` drains the pool. Never raises: a diagnostic must not mask
        the original failure.
        """
        try:
            status = getattr(self.mmcore.mda, "status", None)
            finish_reason = getattr(status, "finish_reason", None)
            cancel_requested = getattr(status, "cancel_requested", None)
            workers = []
            pool = self._worker_pool
            for worker in getattr(pool, "workers", None) or []:
                label = getattr(worker, "camera_label", "?")
                proc = getattr(worker, "process", None)
                try:
                    alive = proc.is_alive() if proc is not None else None
                except Exception:
                    alive = None
                exitcode = getattr(proc, "exitcode", None)
                workers.append(f"{label}(alive={alive}, exitcode={exitcode})")
            _pmp_logger.error(
                f"exec_event failed: event index={dict(event.index)}, "
                f"frames_per_camera={frames_per_camera}, "
                f"finish_reason={finish_reason}, "
                f"cancel_requested={cancel_requested}, "
                f"workers=[{', '.join(workers)}]",
                exc_info=True,
            )
        except Exception:
            logger.debug("Could not log exec_event failure.", exc_info=True)

    def exec_event(
        self, event: MDAEvent
    ) -> Iterable[tuple[np.ndarray, MDAEvent, FrameMetaV1]]:
        """Trigger the PLogic/SPIM stack and yield one payload per slice/camera.

        A single event (see :meth:`event_iterator`) drives the whole z-stack.
        Each physical camera's worker process streams its own frames back
        independently (see :mod:`~pymmcore_gui.asi_z_stack.worker_pool`); each
        is tagged with its physical camera (``camera_device`` + ``cam`` index,
        the latter now from the worker pool's own ordering, not a Multi
        Camera-specific metadata tag) and its slice (``z`` index, the
        worker's own arrival-order counter) so per-camera writers receive a
        full, distinct z-stack.

        A generator ``send()`` of ``"cancel"`` (how
        :class:`~pymmcore_plus.mda.MDARunner` delivers MDA cancellation into a
        running ``exec_event``) stops both workers and returns early instead
        of being silently ignored, as it was before this method streamed
        frames straight from a shared circular buffer.

        The camera handoff itself happens lazily, here, on the first call --
        see :meth:`_handoff_to_workers`'s docstring for why it can't happen
        in ``setup_sequence``. Subsequent calls within the same MDA run (one
        per timepoint/collapsed z-stack) reuse the same worker pool.
        """
        if self._worker_pool is None:
            self._handoff_to_workers()
        assert self._worker_pool is not None and self._snapshot is not None
        n_cameras = self._snapshot.n_cameras

        # Everything from here to the ``finally`` is inside one ``try`` so a
        # failure at ANY point (arm, laser-on, start trigger) still drains the
        # pool and switches a laser off. Without that a worker left armed
        # discards its next ArmCmd and every later run/Live/Snap times out.
        # What the ``finally`` and the failure log read is set up first.
        gated_bncs: list[int] = []
        streaming = False  # True once frames are being iterated
        record: _VolumeRecord | None = None
        frames_per_camera: dict[str, int] = dict.fromkeys(
            self._snapshot.camera_labels, 0
        )
        try:
            arm_options = self._prepare_volume(event)
            self._worker_pool.arm_all(
                self._num_slices,
                armed_timeout=self.hw.worker_arm_timeout_s,
                **arm_options,
            )
            logger.info(
                f"{n_cameras} camera(s) armed for {self._num_slices} images each."
            )
            self._after_arm()
            if not self._volume_records:  # once per run: what the cameras armed with
                for label, timing in self._worker_pool.camera_timing().items():
                    if isinstance(timing, dict) and timing:
                        summary = ", ".join(
                            f"{k}={v}" for k, v in sorted(timing.items())
                        )
                        logger.info(f"{label} timing: {summary}")

            # Shutter-gated lasers (e.g. 561, a CW laser behind a physical
            # shutter) can't follow per-frame TTL blanking reliably, so hold them
            # open for the whole burst instead of pulsing them per slice. The
            # channel's "Lasers" preset is already applied by this point (via
            # setup_single_event -> _set_event_channel, before exec_event runs),
            # so _shutter_gated_bncs() reflects the laser this burst will use.
            gated_bncs = self._shutter_gated_bncs()
            if gated_bncs:
                set_laser_outputs(
                    self.hw.plogic_label,
                    self.hw.tiger_comm_hub_label,
                    gated_bncs,
                    True,
                    self.hw.plogic_always_on_cell,
                )
                if self.hw.shutter_open_settle_ms > 0:
                    time.sleep(self.hw.shutter_open_settle_ms / 1000.0)

            # See _trigger_spim_state_value's docstring: currently always
            # "Running" on the galvo (its NO_SCAN/SLICE_SCAN_ONLY trigger path)
            # -- the piezo's SPIMState property has no "Running" value at all,
            # so no engine here uses it as _master_axis_label. Both workers are
            # already armed and waiting for the shared PLogic/TTL trigger below --
            # that hardware signal, not software call order, is what actually
            # synchronizes the two cameras' exposures.
            mmc = self.mmcore
            # Per-timepoint focus/position record (logged after the volume), so
            # drift across a timelapse can be attributed. Never allowed to break
            # an acquisition.
            try:
                record = self._read_volume_state(event)
            except Exception:
                logger.debug("Could not read pre-volume state.", exc_info=True)
                record = None

            self._start_volume()
            spim_state = mmc.getProperty(self._master_axis_label, "SPIMState")
            logger.info(
                f"{self._master_axis_label} SPIMState readback: '{spim_state}'."
            )

            runner_t0 = event.metadata.get("runner_t0")
            streaming = True
            for (
                camera_label,
                slice_idx,
                img,
                camera_metadata,
                images_remaining,
            ) in self._worker_pool.iter_frames(stall_timeout_s=5.0):
                cam_index = self._snapshot.camera_labels.index(camera_label)
                frames_per_camera[camera_label] = (
                    frames_per_camera.get(camera_label, 0) + 1
                )
                new_index = {**event.index, "z": slice_idx}
                if n_cameras > 1:
                    new_index["cam"] = cam_index
                update: dict[str, object] = {"index": new_index}
                # The collapsed event carries slice 0's z_pos; shift it to
                # the plane this slice actually imaged.
                if (
                    event.z_pos is not None
                    and self._z_positions
                    and slice_idx < len(self._z_positions)
                ):
                    update["z_pos"] = event.z_pos + (
                        self._z_positions[slice_idx] - self._z_positions[0]
                    )
                sub_event = event.model_copy(update=update)

                runner_time_ms = (
                    (time.perf_counter() - runner_t0) * 1000.0 if runner_t0 else 0.0
                )
                meta = self._build_frame_meta(
                    sub_event,
                    camera_label,
                    camera_metadata,
                    images_remaining,
                    runner_time_ms,
                )
                received = yield img, sub_event, meta
                if received == "cancel":
                    logger.info("MDA cancelled -- stopping camera workers.")
                    return
            if record is not None:
                record.frames = frames_per_camera
                try:
                    self._finish_volume_record(record)
                except Exception:
                    logger.debug("Could not log volume state.", exc_info=True)
        except TimeoutError as err:
            self._log_exec_failure(event, frames_per_camera)
            if not streaming or any(frames_per_camera.values()):
                raise
            # Not one frame from any camera: no trigger ever reached them.
            # Say what this run drove the galvo/PLogic with, so the log alone
            # tells which timing to check on the scope.
            raise TimeoutError(
                f"{err}. No camera got a single frame, so no trigger reached "
                "them -- check PLogic BNC1 on the scope during a run. "
                f"{self._trigger_timing_summary()}"
            ) from err
        except WorkerDiedError:
            logger.error(
                "A camera worker process died during acquisition.", exc_info=True
            )
            self._log_exec_failure(event, frames_per_camera)
            raise
        except Exception:
            # Anything else (arm/prepare/start failure, a worker's ErrorMsg as
            # a RuntimeError). GeneratorExit/cancel are not Exceptions.
            self._log_exec_failure(event, frames_per_camera)
            raise
        finally:
            # Guarantees every worker gets a StopCmd on every exit path from
            # this generator -- normal completion, "cancel", WorkerDiedError,
            # a TimeoutError from iter_frames's stall guard, a plain
            # RuntimeError wrapping a worker's ErrorMsg, or this generator
            # being abandoned mid-iteration by its caller and closed by the
            # interpreter (GeneratorExit thrown at the yield above) -- the
            # mechanism behind a production deadlock where an abandoned
            # generator left a worker blocked forever in
            # camera_worker._wait_for_free_slot, waiting for a SlotFreeCmd/
            # StopCmd that would never come. stop_all() is best-effort/
            # idempotent (worker_pool.py's own conn-closed/OSError guards),
            # so the extra call this now makes on ordinary per-event
            # completion (never called there before) is harmless: a StopCmd
            # against an already-idle worker.
            # Each step runs even if an earlier one raises (lasers off,
            # then drain, then _after_volume).
            try:
                if gated_bncs:
                    set_laser_outputs(
                        self.hw.plogic_label,
                        self.hw.tiger_comm_hub_label,
                        gated_bncs,
                        False,
                        self.hw.plogic_always_on_cell,
                    )
            finally:
                try:
                    # stop_and_drain, not stop_all: the pool is
                    # session-persistent, so frames left queued by a
                    # cancel/error would otherwise be read by the next
                    # Snap/Live/MDA as its own.
                    self._worker_pool.stop_and_drain(
                        timeout=self.hw.worker_shutdown_timeout_s
                    )
                finally:
                    self._after_volume()


class ASISPIMEngine(_ASITriggerEngineBase):
    """Custom MDA Engine for ASI SPIM Z-stacks, galvo-driven TTL triggering.

    ``setup_sequence`` deliberately does NOT call
    :func:`~pymmcore_gui.asi_z_stack.asi_controller.open_global_shutter` --
    that's session-level (opened once via ``ensure_global_shutter_open``),
    not per-MDA. Confirmed on the bench: that function's first command
    (``CCA X=0``) has no ``M E=`` guard, so it lands on whatever PLogic cell
    was last selected. Called right after
    :func:`~pymmcore_gui.asi_z_stack.asi_controller.
    configure_plogic_for_dual_nrt_pulses` (as it used to be here), that's
    address 33 (BNC1) -- clobbering the camera-cell routing that call just
    set up, silently, every single MDA run. Likewise ``BeamEnabled`` is set
    once per session (``ensure_beam_enabled``), not toggled per MDA.
    """

    def __init__(self, mmc: CMMCorePlus, hw: HardwareConstants):
        super().__init__(mmc, hw)
        self._master_axis_label = hw.galvo_a_label
        # Advanced slice timing for the current run (see spim_timing.py), a
        # copy of SettingsV1.spim_timing taken at setup_sequence; None until
        # then (and for engines driven without setup, e.g. in tests).
        self._timing_cfg: SpimTimingSettingsV1 | None = None
        self._readout_ms = 0.0
        # Where _readout_ms came from: "override", "camera_reported" or
        # "fallback" (set by _resolve_readout_ms; recorded in .acquisition.json).
        self._readout_source = ""
        self._applied_timing: SliceTiming | None = None
        # Galvo per-slice values an All Rows run overwrote, put back in
        # teardown (see _ALL_ROWS_GALVO_PROPS).
        self._galvo_timing_before: dict[str, str] | None = None
        # Set once parking has failed this run (reset in setup_sequence).
        self._park_disabled = False
        # Whether this run's setup_sequence captured _original_autoshutter
        # (reset at the top of setup_sequence; see _restore_autoshutter).
        self._autoshutter_captured = False

    def _check_galvo_reach(
        self,
        amplitude_deg: float,
        offset_deg: float,
        live_offset_deg: float = 0.0,
        *,
        slope: float,
    ) -> None:
        """Raise if the requested sweep falls outside the galvo's property limits.

        Checked before any hardware is touched, so an unreachable Top/Bottom
        (or Above/Below) range fails loudly instead of being silently clipped
        by the card.
        """
        mmc = self.mmcore
        label = self.hw.galvo_a_label
        if mmc.hasPropertyLimits(label, "SingleAxisYOffset(deg)"):
            lo = mmc.getPropertyLowerLimit(label, "SingleAxisYOffset(deg)")
            hi = mmc.getPropertyUpperLimit(label, "SingleAxisYOffset(deg)")
            half = abs(amplitude_deg) / 2
            if offset_deg - half < lo or offset_deg + half > hi:
                rel = offset_deg - live_offset_deg
                raise ValueError(
                    "Z stack is outside the galvo's reach: it spans "
                    f"{(rel - half) * slope:+.2f} to "
                    f"{(rel + half) * slope:+.2f} um from the Live plane, "
                    f"but the galvo covers {(lo - live_offset_deg) * slope:+.2f} to "
                    f"{(hi - live_offset_deg) * slope:+.2f} um. Move focus closer "
                    "to the range or shrink it."
                )
        if mmc.hasPropertyLimits(label, "SingleAxisYAmplitude(deg)"):
            lo = mmc.getPropertyLowerLimit(label, "SingleAxisYAmplitude(deg)")
            hi = mmc.getPropertyUpperLimit(label, "SingleAxisYAmplitude(deg)")
            if not lo <= amplitude_deg <= hi:
                raise ValueError(
                    f"Z stack range {amplitude_deg * slope:+.2f} um needs a galvo "
                    f"amplitude of {amplitude_deg:.4f} deg, outside the card's "
                    f"[{lo}, {hi}] deg limits."
                )

    # ------------------------------------------------------------------
    # Advanced slice timing (see spim_timing.py)
    # ------------------------------------------------------------------

    def _reported_readout_ms(self) -> float | None:
        """Largest rolling readout time the cameras reported on their last arm."""
        pool = self._worker_pool
        if pool is not None:
            timings = pool.camera_timing()
        elif (svc := CameraWorkerService.get_active()) is not None:
            timings = svc.camera_timing()
        else:
            return None
        values = [
            r
            for t in timings.values()
            if isinstance(t, dict) and (r := readout_ms_from_camera_timing(t))
        ]
        return max(values) if values else None

    def _resolve_readout_ms(self, cfg: SpimTimingSettingsV1) -> float:
        """Readout time to plan with: override, camera-reported, or fallback."""
        if cfg.readout_ms_override is not None:
            self._readout_source = "override"
            return cfg.readout_ms_override
        if (reported := self._reported_readout_ms()) is not None:
            self._readout_source = "camera_reported"
            return reported
        self._readout_source = "fallback"
        logger.warning(
            "Cameras haven't reported a readout time yet (Snap or Live once to "
            f"measure it); planning with {cfg.fallback_readout_ms:g} ms."
        )
        return cfg.fallback_readout_ms

    def _timing_for(self, exposure_ms: float, laser_held_on: bool) -> SliceTiming:
        assert self._timing_cfg is not None
        return timing_from_settings(
            self._timing_cfg,
            exposure_ms,
            self._readout_ms,
            laser_held_on=laser_held_on,
        )

    def _apply_plogic_timing(self, timing: SliceTiming) -> None:
        """Program PLogic's camera/laser cells for *timing*'s mode."""
        previous = self._applied_timing
        if timing.mode == "all_rows":
            cells = (
                timing.camera_pulse_ms,
                timing.laser_delay_ms,
                timing.laser_pulse_ms,
            )
            if (
                previous is None
                or previous.mode != "all_rows"
                or (
                    previous.camera_pulse_ms,
                    previous.laser_delay_ms,
                    previous.laser_pulse_ms,
                )
                != cells
            ):
                self._log_delay_cell_once()
                configure_plogic_for_delayed_laser(
                    self.hw.plogic_label,
                    self.hw.tiger_comm_hub_label,
                    self.hw.plogic_camera_cell,
                    self.hw.plogic_laser_on_cell,
                    self.hw.plogic_laser_delay_cell,
                    self.hw.pulses_per_ms,
                    self.hw.plogic_4khz_clock_addr,
                    self.hw.plogic_trigger_ttl_addr,
                    timing.camera_pulse_ms,
                    timing.laser_delay_ms,
                    timing.laser_pulse_ms,
                )
            return
        if (
            previous is None
            or previous.mode != "legacy"
            or previous.camera_pulse_ms != timing.camera_pulse_ms
        ):
            configure_plogic_for_dual_nrt_pulses(
                AcquisitionSettings(
                    camera_exposure_ms=timing.camera_pulse_ms,
                    laser_trig_duration_ms=timing.camera_pulse_ms,
                ),
                self.hw.plogic_label,
                self.hw.tiger_comm_hub_label,
                self.hw.plogic_camera_cell,
                self.hw.pulses_per_ms,
                self.hw.plogic_4khz_clock_addr,
                self.hw.plogic_trigger_ttl_addr,
                self.hw.plogic_laser_on_cell,
            )

    _delay_cell_logged = False

    def _log_delay_cell_once(self) -> None:
        """Log the delay cell's programming before All Rows first overwrites it.

        The cell is unused by the proven setup (ASI's diSPIM cell map lists it
        free); this records what it held, once per session, in case it turns
        out to matter.
        """
        if type(self)._delay_cell_logged:
            return
        type(self)._delay_cell_logged = True
        cell = self.hw.plogic_laser_delay_cell
        before = describe_plogic_cell(self.hw.plogic_label, cell)
        logger.info(
            f"PLogic cell {cell} before All Rows used it as the laser delay: "
            f"{before or 'not readable via the PLogic adapter'}."
        )

    def _set_galvo_timing(self, timing: SliceTiming) -> None:
        """Write *timing*'s per-slice delays to the galvo card, logging changes.

        Both the camera and laser delays get the settle, so the slice TTL
        PLogic triggers from (backplane address 41) fires ``settle`` after
        each step whichever of the card's lines it carries; the laser
        duration sets the hold (slice period = settle + hold).
        """
        mmc = self.mmcore
        label = self.hw.galvo_a_label
        values: list[tuple[str, float]] = [
            ("SPIMDelayBeforeCamera(ms)", timing.settle_ms),
            ("SPIMDelayBeforeLaser(ms)", timing.settle_ms),
            ("SPIMCameraDuration(ms)", timing.hold_ms),
            ("SPIMLaserDuration(ms)", timing.hold_ms),
            ("SPIMDelayBeforeScan(ms)", 0.0),
            ("SPIMNumScansPerSlice", 1),
            ("SPIMDelayBeforeSide(ms)", timing.volume_start_settle_ms),
        ]
        changes: list[str] = []
        for prop, value in values:
            if not mmc.hasProperty(label, prop):
                logger.warning(f"Galvo {label} has no {prop}; left as is.")
                continue
            before = mmc.getProperty(label, prop)
            try:
                same = abs(float(before) - value) < 1e-6
            except (TypeError, ValueError):
                same = False
            if not same:
                text = (
                    str(int(value)) if prop == "SPIMNumScansPerSlice" else f"{value:g}"
                )
                mmc.setProperty(label, prop, text)
                changes.append(f"{prop} {before} -> {text}")
        if changes:
            logger.info("Galvo timing: " + "; ".join(changes))

    def _read_galvo_timing(self) -> dict[str, str]:
        """The galvo card's current values of every property All Rows rewrites."""
        mmc = self.mmcore
        label = self.hw.galvo_a_label
        return {
            prop: mmc.getProperty(label, prop)
            for prop in _ALL_ROWS_GALVO_PROPS
            if mmc.hasProperty(label, prop)
        }

    def _restore_galvo_timing(self) -> None:
        """Put back the per-slice delays an All Rows run overwrote (teardown)."""
        before = self._galvo_timing_before
        self._galvo_timing_before = None
        if not before:
            return
        mmc = self.mmcore
        label = self.hw.galvo_a_label
        restored = []
        for prop, value in before.items():
            if mmc.getProperty(label, prop) != value:
                mmc.setProperty(label, prop, value)
                restored.append(f"{prop}={value}")
        if restored:
            logger.info("Galvo timing restored after All Rows: " + "; ".join(restored))

    def _restore_legacy_card_timing(self) -> None:
        """Make sure the galvo card holds the proven legacy per-slice timing.

        The legacy setup never wrote these; it relied on the values stored on
        the card (see :data:`_LEGACY_CARD_TIMING`). An All Rows run from before
        teardown restored the card could have left different ones, so legacy
        writes the known-good values back -- a no-op on a card that has them.
        """
        mmc = self.mmcore
        label = self.hw.galvo_a_label
        for prop, value in _LEGACY_CARD_TIMING.items():
            if not mmc.hasProperty(label, prop):
                continue
            current = mmc.getProperty(label, prop)
            try:
                if abs(float(current) - value) < 1e-6:
                    continue
            except (TypeError, ValueError):
                pass
            text = str(int(value)) if prop == "SPIMNumScansPerSlice" else f"{value:.4f}"
            logger.warning(
                f"Galvo {prop} was {current}, not the proven {text}; restoring it "
                "for legacy timing."
            )
            mmc.setProperty(label, prop, text)

    def _apply_timing(self, timing: SliceTiming) -> None:
        self._apply_plogic_timing(timing)
        self._set_galvo_timing(timing)
        self._applied_timing = timing
        logger.info(f"Slice timing: {timing.describe(self._num_slices)}")

    def _prepare_volume(self, event: MDAEvent) -> dict[str, Any]:
        """Fit the slice timing to this volume's channel, return arm options.

        Legacy does nothing here: like the proven engine it keeps the PLogic
        and galvo programming from setup_sequence for the whole run.
        """
        if self._timing_cfg is None or self._timing_cfg.mode != "all_rows":
            return {}
        exposure = float(event.exposure) if event.exposure else self._exposure_ms
        held_on = bool(self._shutter_gated_bncs())
        timing = self._timing_for(exposure, held_on)
        if timing != self._applied_timing:
            self._apply_timing(timing)
        self._exposure_ms = exposure
        # The camera stays in Level Trigger (the PLogic pulse sets each row's
        # integration), exactly as in legacy, unless Overlap is switched on.
        if timing.overlap:
            return {"trigger_mode": LEVEL_TRIGGER_OVERLAP}
        return {}

    def _park_active(self) -> bool:
        """Parking is requested for this run and has not failed yet."""
        cfg = self._timing_cfg
        return cfg is not None and cfg.park_at_start and not self._park_disabled

    def _park_galvo_at_start(self) -> None:
        """Hold the galvo at the sweep start (``SPIMState=Armed``) between volumes.

        Off unless ``park_at_start`` is set. Never raises: if the card lacks
        ``Armed``, rejects the write, or does not read it back, one warning is
        logged and parking is off for the rest of the run. The volume start
        then goes through ``Idle`` (see ``_start_volume``): a card in ``Armed``
        that is written ``Running`` directly emits no camera triggers.
        """
        if not self._park_active():
            return
        galvo = self.hw.galvo_a_label
        try:
            allowed = self.mmcore.getAllowedPropertyValues(galvo, "SPIMState")
            if "Armed" not in allowed:
                raise RuntimeError(f"'Armed' not in allowed SPIMState values {allowed}")
            self.mmcore.setProperty(galvo, "SPIMState", "Armed")
            state = self.mmcore.getProperty(galvo, "SPIMState")
            if state != "Armed":
                raise RuntimeError(f"SPIMState read back '{state}', expected 'Armed'")
        except Exception as err:
            self._park_disabled = True
            logger.warning(
                f"Parking the galvo at the sweep start failed ({err}); "
                "parking is off for the rest of this run."
            )
            return
        logger.info(f"{galvo} parked at the sweep start (SPIMState=Armed).")

    def _start_volume(self) -> None:
        """Start the volume; when parked, go ``Armed -> Idle -> Running``.

        On the rig (2026-12-09 bench) the card accepted ``Running`` straight from
        ``Armed`` and read it back, but sent no camera triggers (0 frames).
        Writing ``Idle`` first fixed it. If the start still raises, one warning is
        logged and parking is off for the rest of the run.
        """
        if not self._park_active():
            super()._start_volume()
            return
        try:
            self.mmcore.setProperty(self._master_axis_label, "SPIMState", "Idle")
            super()._start_volume()
        except Exception as err:
            # Safety net: start once more from Idle, with parking off.
            self._park_disabled = True
            logger.warning(
                f"Starting a volume from the parked (Armed) galvo failed ({err}); "
                "going via Idle and turning parking off for the rest of this run."
            )
            self.mmcore.setProperty(self._master_axis_label, "SPIMState", "Idle")
            super()._start_volume()

    def _after_volume(self) -> None:
        self._park_galvo_at_start()

    def _trigger_timing_summary(self) -> str:
        timing = self._applied_timing
        if timing is None:
            return ""
        return f"Slice timing used: {timing.describe(self._num_slices)}."

    def _after_arm(self) -> None:
        """Re-time the galvo if the armed cameras report a different readout.

        The readout planned with in setup comes from the last Snap/Live arm;
        the cameras' readout in this run's own trigger/ROI setup is the one
        that matters, and it's known only now -- before the volume triggers.
        """
        cfg = self._timing_cfg
        timing = self._applied_timing
        if (
            cfg is None
            or timing is None
            or timing.mode != "all_rows"
            or cfg.readout_ms_override is not None
        ):
            return
        reported = self._reported_readout_ms()
        if reported is None or abs(reported - self._readout_ms) <= 0.05:
            return
        logger.warning(
            f"Cameras report a {reported:.3f} ms readout, but this run was timed "
            f"for {self._readout_ms:.3f} ms; re-timing before triggering."
        )
        self._readout_ms = reported
        self._apply_timing(self._timing_for(timing.exposure_ms, timing.laser_held_on))

    def setup_sequence(self, sequence: MDASequence) -> SummaryMetaV1 | None:
        """Prepare hardware and calculate Z-stack parameters."""
        from pymmcore_gui._settings import SettingsV1

        # Teardown restores autoshutter only to a value this run captured
        # (step 3 below); a setup that fails before then leaves it alone.
        self._autoshutter_captured = False
        self._refuse_dead_pool()
        self._galvo_record = None

        # 0. Force the sequence's first channel to get a real hardware
        # config switch -- see _reset_channel_config_cache's docstring.
        self._reset_channel_config_cache()
        self._snapshot_piezo_position()

        # One slope for the whole run: the sweep, the reach check and the
        # record below all use this value, whatever the setting does later.
        # The record is read once and the slope derived from that same object,
        # so the slope and its provenance cannot come from two different saves.
        cal = slice_calibration()
        slope, used_stored = effective_slope(cal)

        # The galvo offset Live sits at defines the Live plane; every z-plan
        # is placed relative to it (see z_scan.py).
        before = self._snapshot_galvo_scan()
        live_offset = before.get("SingleAxisYOffset(deg)")
        live_amplitude = before.get("SingleAxisYAmplitude(deg)")
        live_offset_deg = _try_float(live_offset) or 0.0
        logger.info(
            f"Pre-MDA (Live) galvo SingleAxisYOffset = {live_offset} deg, "
            f"SingleAxisYAmplitude = {live_amplitude} deg."
        )

        # 1. Calculate Z-stack parameters. The piezo never moves, so every
        # Z Stack mode (Range Around / Above-Below / Top-Bottom) is realized
        # purely through the galvo sweep's signed amplitude and its offset
        # from the Live plane -- see z_scan.py.
        if sequence.z_plan:
            current_focus = self.mmcore.getZPosition()
            scan = compute_galvo_scan(
                sequence.z_plan,
                current_focus_um=current_focus,
                slope_um_per_deg=slope,
                live_offset_deg=live_offset_deg,
            )
            self._num_slices = scan.num_slices
            self._z_positions = scan.z_positions
            nominal_step_um = scan.step_um
            galvo_amplitude_deg = scan.amplitude_deg
            galvo_offset_deg = scan.offset_deg
            self._check_galvo_reach(
                galvo_amplitude_deg, galvo_offset_deg, live_offset_deg, slope=slope
            )
            direction = "up" if getattr(sequence.z_plan, "go_up", True) else "down"
            note = (
                ""
                if sequence.z_plan.is_relative
                else f"; absolute plan, placed against the piezo at {current_focus:.3f}"
            )
            logger.info(
                f"Z plan {type(sequence.z_plan).__name__} ({direction}): "
                f"{scan.describe()}{note}."
            )
        else:
            self._num_slices = 1
            self._z_positions = ()
            galvo_amplitude_deg = 0.0
            galvo_offset_deg = live_offset_deg
            nominal_step_um = 0.0

        # What is written to the card, and the record of it (the strings are
        # the single source for both, so they cannot drift apart).
        amplitude_written = f"{galvo_amplitude_deg:.4f}"
        offset_written = f"{galvo_offset_deg:.4f}"
        try:
            self._galvo_record = _build_galvo_record(
                galvo_label=self.hw.galvo_a_label,
                cal=cal,
                slope=slope,
                used_stored=used_stored,
                amplitude_written=amplitude_written,
                offset_written=offset_written,
                live_offset_deg=live_offset_deg,
                nominal_step_um=nominal_step_um,
                num_slices=self._num_slices,
                stationary=False,
            )
        except Exception as e:
            self._galvo_record = None
            logger.warning(f"Could not build the galvo_scan record: {e!r}")
        logger.info(
            f"Galvo slice slope {slope:.4f} um/deg "
            f"(method: {reported_method(cal, used_stored)}; "
            f"measured_at: {(cal.measured_at if used_stored else '') or 'never'})."
        )

        # 2. Determine exposure
        if (
            sequence.channels
            and len(sequence.channels) > 0
            and sequence.channels[0].exposure
        ):
            self._exposure_ms = sequence.channels[0].exposure
        else:
            svc = CameraWorkerService.get_active()
            self._exposure_ms = (
                svc.last_known_exposure_ms
                if svc is not None
                else self.mmcore.getExposure()
            )

        # 3. Prepare Hardware
        logger.info("--- SEQUENCE STARTED: Preparing PLogic and Camera ---")
        self._original_autoshutter = self.mmcore.getAutoShutter()
        self._autoshutter_captured = True
        self.mmcore.setAutoShutter(False)
        # Circular-buffer sizing reads geometry from CameraWorkerService,
        # not the main-process core -- see _warn_if_circular_buffer_too_small's
        # docstring. The pool handoff itself is deliberately NOT done here,
        # kept lazy in exec_event as before -- see _handoff_to_workers's
        # docstring for why (a smaller reason now than it used to be, but the
        # structure is kept for a minimal diff).
        self._warn_if_circular_buffer_too_small(self._num_slices)

        # Advanced slice timing: a snapshot of the settings for this run, so
        # edits mid-run apply to the next MDA only.
        self._timing_cfg = SettingsV1.instance().spim_timing.model_copy(deep=True)
        self._park_disabled = False
        self._readout_ms = self._resolve_readout_ms(self._timing_cfg)
        self._applied_timing = None
        first = sequence.channels[0].config if sequence.channels else ""
        timing = self._timing_for(
            self._exposure_ms, first in self.hw.shutter_gated_wavelengths
        )
        if timing.mode == "all_rows":
            self._apply_plogic_timing(timing)
        else:
            # Legacy: exactly the PLogic programming proven on the rig --
            # camera and laser cells as E-long one-shots off the slice TTL.
            configure_plogic_for_dual_nrt_pulses(
                AcquisitionSettings(
                    camera_exposure_ms=self._exposure_ms,
                    laser_trig_duration_ms=self._exposure_ms,
                ),
                self.hw.plogic_label,
                self.hw.tiger_comm_hub_label,
                self.hw.plogic_camera_cell,
                self.hw.pulses_per_ms,
                self.hw.plogic_4khz_clock_addr,
                self.hw.plogic_trigger_ttl_addr,
                self.hw.plogic_laser_on_cell,
            )

        # Deliberately not calling open_global_shutter() here -- it's
        # session-level (opened once via ensure_global_shutter_open), not
        # per-MDA. Confirmed on the bench: its first command (`CCA X=0`) has
        # no M E= guard, so it lands on whatever cell was last selected --
        # which, called right after configure_plogic_for_dual_nrt_pulses, is
        # address 33 (BNC1), clobbering the camera-cell routing that call
        # just set up. The sibling repo never has this problem because it
        # only calls open_global_shutter once at startup, before any PLogic
        # cell has ever been selected.

        # 4. Configure Galvo. BeamEnabled is deliberately not touched here --
        # see ensure_beam_enabled in asi_controller.py.
        logger.debug("Configuring ASI galvo for SPIM scan...")
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SPIMNumSlices", str(self._num_slices)
        )
        self.mmcore.setProperty(
            self.hw.galvo_a_label,
            "SingleAxisYAmplitude(deg)",
            amplitude_written,
        )
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMNumRepeats", "1")
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMNumSides", "1")
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMFirstSide", "A")
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SPIMAlternateDirectionsEnable", "No"
        )
        self.mmcore.setProperty(
            self.hw.galvo_a_label,
            "SPIMScanDuration(ms)",
            str(self.hw.line_scan_duration_ms),
        )
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SPIMInterleaveSidesEnable", "No"
        )
        # Reverted: an earlier version of this line set "Yes" (disable piezo
        # homing), on the theory that a piezo-home wait was stalling the
        # state machine. That was unconfirmed and turned out to contradict
        # the microscope-control sibling repo's reference config
        # (hardware_profiles/default_config.yml), which explicitly uses "No"
        # (piezo home enabled, the SCANR default) for this exact galvo card
        # -- match that known-good value instead of guessing.
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMPiezoHomeDisable", "No")
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SingleAxisXAmplitude(deg)", "0.0"
        )
        self.mmcore.setProperty(self.hw.galvo_a_label, "SingleAxisXOffset(deg)", "0.0")
        self.mmcore.setProperty(
            self.hw.galvo_a_label,
            "SingleAxisYOffset(deg)",
            offset_written,
        )
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMNumSlicesPerPiezo", "1")
        self.mmcore.setProperty(
            self.hw.galvo_a_label,
            "SPIMDelayBeforeRepeat(ms)",
            str(self.hw.delay_before_repeat_ms),
        )
        if timing.mode == "all_rows":
            # All Rows rewrites the card's per-slice delays (see
            # _set_galvo_timing); remember what was there so teardown puts the
            # card back exactly as the proven legacy setup expects it.
            self._galvo_timing_before = self._read_galvo_timing()
            self._set_galvo_timing(timing)
        else:
            # Legacy: exactly the galvo writes proven on the rig. The other
            # per-slice delays stay whatever the card holds -- that is the
            # configuration the microscope was tuned and verified with.
            self.mmcore.setProperty(
                self.hw.galvo_a_label,
                "SPIMDelayBeforeSide(ms)",
                str(self.hw.delay_before_side_ms),
            )
            self._restore_legacy_card_timing()
            self._fit_slice_period_to_exposure()
        self._applied_timing = timing
        logger.info(f"Slice timing: {timing.describe(self._num_slices)}")
        #
        # No raw "TTL X=/Y=" command is sent to the scanner anywhere in
        # this engine -- confirmed against a captured log of the sibling
        # repo's real, successful run, which never sends one either. The
        # SPIM scan is driven entirely through the SPIMState/SingleAxis*
        # device-adapter properties set above.
        set_plogic_evaluation_clock(self.hw.tiger_comm_hub_label, running=True)
        # Everything the galvo card will actually use this run.
        self._log_galvo_spim_properties(self.hw.galvo_a_label, "galvo")

        logger.info(
            f"--- PLogic and Camera ready --- "
            f"(slices={self._num_slices}, amplitude={galvo_amplitude_deg:.4f}deg, "
            f"offset={galvo_offset_deg:.4f}deg, "
            f"exposure={self._exposure_ms:.1f}ms)"
        )

        # Optional: hold the mirror at the sweep start so volume 1 benefits.
        self._park_galvo_at_start()

        # Return summary metadata. This automatically queries
        # getNumberOfCameraChannels() and informs the OmeWritersSink
        # that it needs to expect interleaved multi-camera data. The galvo_scan
        # record rides along in ``extra`` for the output handlers.
        summary = summary_metadata(self.mmcore, mda_sequence=sequence)
        _attach_galvo_record(summary, self._galvo_record)
        _attach_acquisition_record(summary, self, sequence)
        return summary

    def _teardown_step(
        self,
        name: str,
        step: Callable[[], object],
        failed: list[tuple[str, Exception]],
    ) -> None:
        """Run one teardown step; log and record a failure instead of raising."""
        try:
            step()
        except Exception as e:
            logger.error(
                f"Teardown step '{name}' failed; continuing with the rest.",
                exc_info=True,
            )
            failed.append((name, e))

    def _restore_autoshutter(self) -> None:
        """Put back the autoshutter value this run's setup captured, if any."""
        if not self._autoshutter_captured:
            logger.debug(
                "Autoshutter left as is: setup did not capture it for this run."
            )
            return
        self.mmcore.setAutoShutter(self._original_autoshutter)

    def teardown_sequence(self, sequence: MDASequence) -> None:
        """Clean up hardware state after the sequence finishes.

        Never raises: each step runs on its own, so one serial error cannot
        skip the laser safety net or the worker release, and the runner still
        emits ``sequenceFinished`` (which finalizes the stores). Failed steps
        are logged with their traceback and reported once at the end.
        """
        logger.info("--- SEQUENCE FINISHED: Cleaning up hardware ---")
        failed: list[tuple[str, Exception]] = []
        step = self._teardown_step
        mmc = self.mmcore
        galvo = self.hw.galvo_a_label
        step("piezo check", self._warn_if_piezo_moved, failed)
        step("drift summary", self._log_drift_summary, failed)
        step(
            "PLogic clock off (PM E=0)",
            lambda: set_plogic_evaluation_clock(
                self.hw.tiger_comm_hub_label, running=False
            ),
            failed,
        )
        galvo_loaded = False
        try:
            galvo_loaded = galvo in mmc.getLoadedDevices()
        except Exception as e:
            logger.error(
                "Teardown step 'galvo device check' failed; skipping the galvo "
                "restore steps.",
                exc_info=True,
            )
            failed.append(("galvo device check", e))
        if galvo_loaded:
            step(
                "SPIMState=Idle",
                lambda: mmc.setProperty(galvo, "SPIMState", "Idle"),
                failed,
            )
            # Undo this run's sweep (amplitude and center shift) so Live/Snap
            # image the same plane they did before the MDA.
            step("galvo sweep restore", self._restore_galvo_scan, failed)
            step("galvo Live offset", self._return_galvo_to_live_offset, failed)
            step("galvo timing restore", self._restore_galvo_timing, failed)

        # Belt-and-suspenders: exec_event's own finally block already closes
        # any shutter-gated laser it opened after every burst, so this is
        # only a safety net against a run aborting between volumes.
        if self.hw.laser_open_full_stack:
            step("close lasers", close_all_lasers, failed)

        # Deliberately not closing the global shutter here -- it's
        # session-level infrastructure (opened once via
        # ensure_global_shutter_open so software snap/live can gate
        # individual lasers), not something to toggle per MDA run. The
        # sibling repo's own cleanup never closes it either.
        time.sleep(0.1)
        step("autoshutter restore", self._restore_autoshutter, failed)
        step("camera worker release", self._reclaim_from_workers, failed)
        logger.info("--- Hardware cleanup complete ---")
        if failed:
            self._report_teardown_failures(failed)

    def _report_teardown_failures(self, failed: list[tuple[str, Exception]]) -> None:
        """Raise one sticky GUI notice naming every teardown step that failed."""
        try:
            names = ", ".join(name for name, _ in failed)
            err = _TeardownIncompleteError(
                f"{len(failed)} cleanup step(s) failed: {names}. Check the "
                "lasers, galvo and PLogic before the next run (details in the log)."
            )
            err.__cause__ = failed[0][1]
            report_background_exception(err, "MDA teardown")
        except Exception:
            logger.exception("Could not report the failed teardown steps.")


class ASIStationaryTriggerEngine(_ASITriggerEngineBase):
    """PLogic-triggered MDA engine with the galvo and piezo both held still.

    Rebuilt from ASI's own reference implementation (the ``ASIdiSPIM``
    Micro-Manager plugin's ``ControllerUtils.java``,
    ``triggerControllerStartAcquisition``/``prepareControllerForAquisition_Side``
    methods -- see https://github.com/mdcurtis/micromanager-upstream/blob/
    master/plugins/ASIdiSPIM/src/org/micromanager/asidispim/Utils/
    ControllerUtils.java), not a guess: in every non-stage-scan acquisition
    mode, including piezo-driven ones, that plugin *never* sets the piezo's
    ``SPIMState`` to ``"Running"`` -- it only ever arms it (``"Armed"``,
    set during ``prepareControllerForAquisition_Side``, alongside its
    ``SingleAxisAmplitude``/``SingleAxisOffset``). The device that actually
    receives ``SPIMState="Running"`` to kick off the whole synchronized
    sequence is always the galvo/scanner. This matches what a live bench
    test found independently: the piezo's ``SPIMState`` property has no
    ``"Running"`` value at all (``mmc.getAllowedPropertyValues`` returned
    only ``('Armed', 'Idle')``); trying to set it failed instantly in the
    ASI adapter's own validation, before any serial command was even sent.

    So: the galvo is the trigger master (:class:`ASISPIMEngine`'s mechanism,
    ``SPIMState="Running"``), but its own ``SingleAxisYAmplitude(deg)`` is
    forced near zero here instead of being derived from the z-plan, so it
    does not optically scan either -- matching the user's requirement that
    *nothing* physically moves, since this engine exists purely to validate
    the trigger chain (and later, CRISP coexistence) in isolation from any
    real Z motion. The piezo is armed in parallel (``SPIMState="Armed"``,
    also near-zero amplitude) since ASI's reference always arms it even in
    modes where it isn't the one stepping, suggesting the Tiger controller's
    internal multi-axis SPIM coordination may expect it.

    ASI's reference plugin also never sends ``TTL X=/Y=`` or ``PM E=``
    anywhere in this file -- both dropped here, on the theory that whatever
    physical/firmware path carries the galvo's settle pulse to PLogic is
    either fixed/hardwired or handled internally by mechanisms this engine
    doesn't need to touch directly. This engine keeps the existing dual-NRT
    PLogic cell programming (:func:`configure_plogic_for_dual_nrt_pulses`)
    rather than replicating ASI's actual camera/laser mechanism
    (``setupHardwareChannelSwitching`` in the same file: a counter cell
    clocked by the falling edge of backplane TTL1/address 42, cycling
    through laser-channel BNCs via a mod-N counter) -- that's a
    substantially more complex, multi-channel-cycling design that's out of
    scope unless dual-NRT still doesn't work with this corrected trigger
    architecture.
    """

    def __init__(self, mmc: CMMCorePlus, hw: HardwareConstants):
        super().__init__(mmc, hw)
        self._master_axis_label = hw.galvo_a_label
        # _trigger_spim_state_value stays at the base class default
        # ("Running") -- matches ASI's reference, which always sends
        # SPIMState="Running" to the galvo/scanner, never the piezo.

    def setup_sequence(self, sequence: MDASequence) -> SummaryMetaV1 | None:
        """Prepare hardware; both galvo and piezo stay stationary."""
        self._refuse_dead_pool()
        self._galvo_record = None
        # 0. Force the sequence's first channel to get a real hardware
        # config switch -- see _reset_channel_config_cache's docstring.
        self._reset_channel_config_cache()
        self._snapshot_piezo_position()
        self._snapshot_galvo_scan()
        # Hold the mirror at the Live offset (not 0.0) so the stationary
        # volumes image the plane Live showed.
        hold_offset_deg = self._live_offset_deg or 0.0
        logger.info(f"Stationary galvo hold offset = {hold_offset_deg} deg (Live).")

        # 1. Number of trigger pulses/frames wanted. Neither axis moves, so
        # there's no amplitude/step-size to compute from the z_plan
        # positions -- only their count matters.
        if sequence.z_plan:
            self._num_slices = len(list(sequence.z_plan))
        else:
            self._num_slices = 1

        # 2. Determine exposure
        if (
            sequence.channels
            and len(sequence.channels) > 0
            and sequence.channels[0].exposure
        ):
            self._exposure_ms = sequence.channels[0].exposure
        else:
            svc = CameraWorkerService.get_active()
            self._exposure_ms = (
                svc.last_known_exposure_ms
                if svc is not None
                else self.mmcore.getExposure()
            )

        # 3. Prepare hardware
        logger.info(
            "--- SEQUENCE STARTED: Preparing PLogic and Camera (stationary) ---"
        )
        self._original_autoshutter = self.mmcore.getAutoShutter()
        self.mmcore.setAutoShutter(False)
        # Circular-buffer sizing reads geometry from CameraWorkerService,
        # not the main-process core -- see _warn_if_circular_buffer_too_small's
        # docstring. The pool handoff itself is deliberately NOT done here,
        # kept lazy in exec_event as before -- see _handoff_to_workers's
        # docstring for why (a smaller reason now than it used to be, but the
        # structure is kept for a minimal diff).
        self._warn_if_circular_buffer_too_small(self._num_slices)

        settings = AcquisitionSettings(
            camera_exposure_ms=self._exposure_ms,
            laser_trig_duration_ms=self._exposure_ms,
        )
        configure_plogic_for_dual_nrt_pulses(
            settings,
            self.hw.plogic_label,
            self.hw.tiger_comm_hub_label,
            self.hw.plogic_camera_cell,
            self.hw.pulses_per_ms,
            self.hw.plogic_4khz_clock_addr,
            self.hw.plogic_trigger_ttl_addr,
            self.hw.plogic_laser_on_cell,
        )

        # Deliberately not calling open_global_shutter() here -- see
        # ASISPIMEngine.setup_sequence's comment on the same point.

        # 4. Configure the galvo as trigger master, held stationary.
        # SingleAxisYAmplitude(deg) is set just below the piezo's own step
        # resolution equivalent for the galvo (a small nonzero value, not
        # exactly 0) -- the piezo's identical-shaped property hard-rejected
        # SPIMState=Running at amplitude 0.0 on the bench, so the same
        # nonzero-amplitude validation is assumed possible here too.
        logger.debug("Configuring ASI galvo as a stationary SPIM trigger master...")
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SPIMNumSlices", str(self._num_slices)
        )
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SingleAxisYAmplitude(deg)", "0.0001"
        )
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMNumRepeats", "1")
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMNumSides", "1")
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMFirstSide", "A")
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SPIMAlternateDirectionsEnable", "No"
        )
        self.mmcore.setProperty(
            self.hw.galvo_a_label,
            "SPIMScanDuration(ms)",
            str(self.hw.line_scan_duration_ms),
        )
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SPIMInterleaveSidesEnable", "No"
        )
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMPiezoHomeDisable", "No")
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SingleAxisXAmplitude(deg)", "0.0"
        )
        self.mmcore.setProperty(self.hw.galvo_a_label, "SingleAxisXOffset(deg)", "0.0")
        self.mmcore.setProperty(
            self.hw.galvo_a_label, "SingleAxisYOffset(deg)", str(hold_offset_deg)
        )
        self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMNumSlicesPerPiezo", "1")
        self.mmcore.setProperty(
            self.hw.galvo_a_label,
            "SPIMDelayBeforeRepeat(ms)",
            str(self.hw.delay_before_repeat_ms),
        )
        self.mmcore.setProperty(
            self.hw.galvo_a_label,
            "SPIMDelayBeforeSide(ms)",
            str(self.hw.delay_before_side_ms),
        )
        self._fit_slice_period_to_exposure()

        # 5. Arm the piezo in parallel, also held stationary. Matches ASI's
        # reference (prepareControllerForAquisition_Side): the piezo is
        # always armed even when it isn't the axis actually stepping.
        logger.debug("Arming ASI piezo (stationary, SPIMState=Armed)...")
        self.mmcore.setProperty(
            self.hw.piezo_a_label, "SPIMNumSlices", str(self._num_slices)
        )
        self.mmcore.setProperty(
            self.hw.piezo_a_label, "SingleAxisAmplitude(um)", "0.0001"
        )
        self.mmcore.setProperty(self.hw.piezo_a_label, "SPIMState", "Armed")

        # Diagnostic: dump both axes' live SPIM/scan state so the run log
        # shows exactly what each card accepted.
        self._log_galvo_spim_properties(self.hw.galvo_a_label, "galvo")
        self._log_galvo_spim_properties(self.hw.piezo_a_label, "piezo")

        log_plogic_trigger_chain_state(
            self.hw.plogic_label, self.hw.tiger_comm_hub_label
        )

        logger.info(
            f"--- PLogic and Camera ready (stationary) --- "
            f"(slices={self._num_slices}, exposure={self._exposure_ms:.1f}ms)"
        )

        # The slope is not used here (nothing scans); it is recorded for
        # consistency with the scanning engine.
        try:
            cal = slice_calibration()
            slope, used_stored = effective_slope(cal)
            self._galvo_record = _build_galvo_record(
                galvo_label=self.hw.galvo_a_label,
                cal=cal,
                slope=slope,
                used_stored=used_stored,
                amplitude_written="0.0001",
                offset_written=str(hold_offset_deg),
                live_offset_deg=hold_offset_deg,
                nominal_step_um=0.0,
                num_slices=self._num_slices,
                stationary=True,
            )
        except Exception as e:
            self._galvo_record = None
            logger.warning(f"Could not build the galvo_scan record: {e!r}")
        summary = summary_metadata(self.mmcore, mda_sequence=sequence)
        _attach_galvo_record(summary, self._galvo_record)
        _attach_acquisition_record(summary, self, sequence)
        return summary

    def teardown_sequence(self, sequence: MDASequence) -> None:
        """Clean up hardware state after the sequence finishes."""
        logger.info("--- SEQUENCE FINISHED: Cleaning up hardware (stationary) ---")
        self._warn_if_piezo_moved()
        self._log_drift_summary()
        if self.hw.galvo_a_label in self.mmcore.getLoadedDevices():
            self.mmcore.setProperty(self.hw.galvo_a_label, "SPIMState", "Idle")
            self._restore_galvo_scan()
            self._return_galvo_to_live_offset()
        if self.hw.piezo_a_label in self.mmcore.getLoadedDevices():
            self.mmcore.setProperty(self.hw.piezo_a_label, "SPIMState", "Idle")

        # Deliberately not closing the global shutter here -- see
        # ASISPIMEngine.teardown_sequence's comment on the same point.
        time.sleep(0.1)
        self.mmcore.setAutoShutter(self._original_autoshutter)
        self._reclaim_from_workers()
        logger.info("--- Hardware cleanup complete ---")
