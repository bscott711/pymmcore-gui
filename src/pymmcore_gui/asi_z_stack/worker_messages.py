"""IPC message types exchanged between the main process and a camera worker.

Every message is a frozen, plain-data dataclass -- no numpy arrays, no
``CMMCorePlus``/device references -- so they pickle cleanly across the
``multiprocessing.Pipe`` connecting a :class:`~pymmcore_gui.asi_z_stack.
worker_pool.CameraWorkerHandle` to its :func:`~pymmcore_gui.asi_z_stack.
camera_worker.run_camera_worker` subprocess. Frame pixel data itself travels
separately, via shared memory (see :mod:`~pymmcore_gui.asi_z_stack.worker_pool`);
:class:`FrameMsg` only carries the shared-memory slot index and metadata needed
to interpret it.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

# ---------------------------------------------------------------------------
# Main process -> worker
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ArmCmd:
    """Arm the camera for a sequence of *n_images* frames.

    ``external_trigger`` selects the camera's trigger mode for this arm:
    ``True`` (MDA) waits for PLogic's hardware trigger; ``False`` (Snap)
    free-runs on the camera's internal trigger -- nothing else would ever
    trigger it outside an MDA.

    ``trigger_mode`` names an exact ``TriggerMode`` (e.g. ``"Edge Trigger"``
    for the camera's All Rows mode) instead of the worker's default choice.
    ``expose_out_mode`` selects the camera's expose-out signal mode (e.g.
    ``"All Rows"``, matched case-insensitively); ``None`` restores the
    camera's own startup mode. ``exposure_ms`` sets the camera's exposure
    before arming; ``None`` leaves it as is.
    """

    n_images: int
    external_trigger: bool = True
    trigger_mode: str | None = None
    expose_out_mode: str | None = None
    exposure_ms: float | None = None


@dataclass(frozen=True)
class ArmLiveCmd:
    """Arm the camera for unbounded, free-running acquisition (internal trigger).

    Unlike :class:`ArmCmd`, there is no target frame count and no
    ``stopOnOverflow`` race to dodge (no hardware trigger to race against) --
    the worker streams frames via ``startContinuousSequenceAcquisition``
    until a :class:`StopCmd`/:class:`ShutdownCmd` arrives. See
    :func:`~pymmcore_gui.asi_z_stack.camera_worker._drain_live`.

    Always restores the camera's startup expose-out mode; ``exposure_ms`` (if
    given) sets the camera's exposure first.
    """

    exposure_ms: float | None = None


@dataclass(frozen=True)
class SlotFreeCmd:
    """Tell the worker that shared-memory slot *slot_index* is free to reuse."""

    slot_index: int


@dataclass(frozen=True)
class StopCmd:
    """Stop the current sequence acquisition, if any, and return to idle.

    A nonzero ``token`` asks for a :class:`StoppedMsg` carrying the same token
    even if the worker was already idle, so the main process can drain the
    pipe up to that exact reply (see ``CameraWorkerPool.stop_and_drain``).
    ``0`` keeps the fire-and-forget behavior: no reply when idle.
    """

    token: int = 0


@dataclass(frozen=True)
class ShutdownCmd:
    """Stop if running, unload the camera device, and exit the worker process."""


@dataclass(frozen=True)
class SetROICmd:
    """Set this camera's hardware ROI. Only valid while the worker is idle."""

    camera_label: str
    x: int
    y: int
    w: int
    h: int


@dataclass(frozen=True)
class GetROICmd:
    """Read this camera's current hardware ROI. Only valid while idle."""

    camera_label: str


@dataclass(frozen=True)
class SetPropertiesCmd:
    """Set camera properties, in order. Only valid while the worker is idle.

    Used to apply config-group presets that touch a worker-owned camera
    (e.g. a ``Port`` preset), since the main process no longer has the
    camera loaded to call ``setConfig`` against.
    """

    camera_label: str
    values: tuple[tuple[str, str], ...]


@dataclass(frozen=True)
class GetPropertiesCmd:
    """Read camera properties (value and allowed values). Only valid while idle.

    Names the camera does not have are left out of the reply. Read-only; used by
    the EPI strobe to remember the Orca's output-trigger settings before it
    changes them, and to read the readout time.
    """

    camera_label: str
    names: tuple[str, ...]


# ---------------------------------------------------------------------------
# Worker -> main process
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ReadyMsg:
    """The worker has loaded and initialized its camera and is idle."""

    camera_label: str


@dataclass(frozen=True)
class ArmedMsg:
    """The worker's camera has accepted ``startSequenceAcquisition``.

    ``timing`` carries the camera's timing-related properties (PVCAM's
    ``Timing-*`` readout/clearing/trigger delays, trigger and expose-out
    modes, port, ROI) as read right after arming -- PVCAM only reports
    them once an acquisition is set up.
    """

    camera_label: str
    timing: dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class FrameMsg:
    """One frame is ready to read from the worker's shared-memory ring buffer.

    ``height``/``width`` give the frame's own shape, which follows the
    camera's current ROI rather than the full-sensor slot size; ``0`` means
    "the slot's full-sensor shape".
    """

    camera_label: str
    slot_index: int
    slice_idx: int
    nbytes: int
    camera_metadata: dict[str, Any] = field(default_factory=dict)
    images_remaining: int = 0
    worker_perf_counter: float = 0.0
    height: int = 0
    width: int = 0


@dataclass(frozen=True)
class StoppedMsg:
    """The worker reached *images_collected* frames or acknowledged a StopCmd.

    ``token`` echoes the acknowledged :class:`StopCmd`'s token; ``0`` for a
    natural end of sequence.
    """

    camera_label: str
    images_collected: int
    token: int = 0


@dataclass(frozen=True)
class StalledMsg:
    """No new frame has arrived for *seconds_since_last_image* seconds."""

    camera_label: str
    images_collected: int
    seconds_since_last_image: float


@dataclass(frozen=True)
class ErrorMsg:
    """The worker hit an exception while armed; it has returned to idle."""

    camera_label: str
    exc_type: str
    message: str
    traceback_text: str


@dataclass(frozen=True)
class RoiMsg:
    """Reply to :class:`SetROICmd`/:class:`GetROICmd`: the ROI now in effect.

    ``error`` is set (and ``x``/``y``/``w``/``h`` are meaningless zeros) if
    the underlying ``setROI``/``getROI`` call raised.
    """

    camera_label: str
    x: int
    y: int
    w: int
    h: int
    error: str | None = None


@dataclass(frozen=True)
class PropertiesSetMsg:
    """Reply to :class:`SetPropertiesCmd`; ``error`` is set if any set failed."""

    camera_label: str
    error: str | None = None


@dataclass(frozen=True)
class PropertyValuesMsg:
    """Reply to :class:`GetPropertiesCmd`.

    ``values`` maps each property the camera has to ``(value, allowed values)``
    (an empty tuple of allowed values means "unrestricted"). ``error`` is set if
    the read raised.
    """

    camera_label: str
    values: dict[str, tuple[str, tuple[str, ...]]] = field(default_factory=dict)
    error: str | None = None


WorkerToMainMsg = (
    ReadyMsg
    | ArmedMsg
    | FrameMsg
    | StoppedMsg
    | StalledMsg
    | ErrorMsg
    | RoiMsg
    | PropertiesSetMsg
    | PropertyValuesMsg
)
MainToWorkerMsg = (
    ArmCmd
    | ArmLiveCmd
    | SlotFreeCmd
    | StopCmd
    | ShutdownCmd
    | SetROICmd
    | GetROICmd
    | SetPropertiesCmd
    | GetPropertiesCmd
)
