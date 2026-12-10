"""Main-process orchestration of one or more camera worker subprocesses.

:class:`CameraWorkerPool` owns the whole lifecycle of a set of
:mod:`~pymmcore_gui.asi_z_stack.camera_worker` subprocesses for one hardware-
triggered MDA run: spawning them, arming them together, draining their
interleaved frame streams, and shutting them down. It never blocks on a single
worker in isolation -- every wait uses ``multiprocessing.connection.wait()``
across every worker's control pipe *and* its process sentinel together, so a
worker that dies outright (e.g. a native ``pvcam64.dll`` crash) is detected as
promptly as one that simply sends a message, and is reported as a distinct,
recognizable :class:`WorkerDiedError` rather than a hang.

Frame pixel data travels through a per-worker
``multiprocessing.shared_memory.SharedMemory`` ring buffer that this module
creates and owns (workers only attach to it); control messages travel over a
``multiprocessing.Pipe`` (see :mod:`~pymmcore_gui.asi_z_stack.worker_messages`).
"""

from __future__ import annotations

import contextlib
import os
import re
import time
from dataclasses import replace
from multiprocessing import get_context
from multiprocessing.connection import wait as mp_wait
from multiprocessing.shared_memory import SharedMemory
from typing import TYPE_CHECKING, Any

import numpy as np
from pymmcore_plus._logger import current_logfile
from pymmcore_plus._logger import logger as _pymmcore_plus_logger

from .camera_worker import CameraWorkerConfig, run_camera_worker
from .worker_messages import (
    ArmCmd,
    ArmedMsg,
    ArmLiveCmd,
    ErrorMsg,
    FrameMsg,
    GetPropertiesCmd,
    GetROICmd,
    PropertiesSetMsg,
    PropertyValuesMsg,
    ReadyMsg,
    RoiMsg,
    SetPropertiesCmd,
    SetROICmd,
    ShutdownCmd,
    SlotFreeCmd,
    StalledMsg,
    StopCmd,
    StoppedMsg,
)

if TYPE_CHECKING:
    from collections.abc import Iterator
    from multiprocessing.context import SpawnContext
    from multiprocessing.process import BaseProcess

    # multiprocessing.Pipe() returns platform-specific connection types
    # (Connection on POSIX, PipeConnection on Windows) with no common public
    # base type in typeshed -- Any is the pragmatic cross-platform choice.
    Connection = Any

#: :meth:`CameraWorkerPool.iter_frames`'s default stall guard, in seconds.
#: The engine and the worker service pass the same value.
DEFAULT_STALL_TIMEOUT_S = 5.0

#: How long a worker whose pipe has closed is given to exit, so its exit code
#: can go into the :class:`WorkerDiedError`.
_DEAD_WORKER_JOIN_TIMEOUT_S = 0.5


def _worker_log_file(camera_label: str) -> str:
    """Compute a per-worker sibling of the main process's pymmcore-plus logfile.

    Every worker process re-imports ``pymmcore_plus`` on spawn, which
    re-runs its import-time ``configure_logging()`` and would otherwise
    attach a second, independent ``RotatingFileHandler`` to the exact same
    shared logfile as the main process. On Windows that second open handle
    blocks the main process's log rotation (``os.rename`` -> ``WinError
    32``). Pointing each worker at its own file via ``PYMM_LOG_FILE``
    sidesteps this without touching pymmcore-plus internals.

    Parameters
    ----------
    camera_label : str
        The camera this worker owns, used to make its logfile name unique.

    Returns
    -------
    str
        A sibling logfile path, or ``"0"`` (pymmcore-plus's own syntax for
        "disable file logging") if the main process has no logfile
        configured.
    """
    current = current_logfile(_pymmcore_plus_logger)
    if current is None:
        return "0"
    safe_label = re.sub(r"[^\w-]", "_", camera_label)
    return str(current.with_name(f"{current.stem}-worker-{safe_label}{current.suffix}"))


def _worker_stderr_file(camera_label: str) -> str:
    """Compute a per-worker stderr/stdout capture file, sibling to its log.

    ``camera_worker.py``'s own diagnostic ``_log()`` calls print to stderr,
    which a spawned ``multiprocessing`` child has no visible destination
    for under a GUI app launched with no attached console -- confirmed on
    the rig 2026-09-22: a worker hung during startup with zero trace of
    which call it was stuck on anywhere, once the process was gone. Reuses
    the same naming convention as :func:`_worker_log_file` so both files
    sit next to each other.

    Parameters
    ----------
    camera_label : str
        The camera this worker owns, used to make its file name unique.

    Returns
    -------
    str
        A sibling file path, or ``""`` (meaning "leave stderr as inherited,
        don't redirect") if the main process has no logfile configured --
        there is no sensible sibling location to pick in that case.
    """
    current = current_logfile(_pymmcore_plus_logger)
    if current is None:
        return ""
    safe_label = re.sub(r"[^\w-]", "_", camera_label)
    return str(
        current.with_name(f"{current.stem}-worker-{safe_label}-stderr{current.suffix}")
    )


class WorkerDiedError(RuntimeError):
    """A camera worker process exited unexpectedly (e.g. a native crash).

    Distinguishable from an ordinary :class:`RuntimeError` raised from a
    worker's own :class:`~pymmcore_gui.asi_z_stack.worker_messages.ErrorMsg`:
    this means the *process itself* is gone, not that it reported a soft
    error and returned to idle. Contains the OS exit code where available --
    a native crash typically shows up as a large negative/unsigned value
    (e.g. ``STATUS_STACK_BUFFER_OVERRUN``'s signed 32-bit form).
    """

    #: The GUI shows exceptions carrying this attribute (on the exception or
    #: its ``__cause__``) as a sticky toast: a dead worker stays dead until the
    #: GUI is restarted, so the message must not time out.
    persistent_notice = True

    def __init__(self, camera_label: str, exitcode: int | None) -> None:
        self.camera_label = camera_label
        self.exitcode = exitcode
        super().__init__(
            f"camera worker for {camera_label!r} died (exit code {exitcode})"
        )


class CameraCommitExhaustedError(RuntimeError):
    """A camera worker stopped because the system commit (RAM + page file) ran out.

    Raised from a worker's ``ErrorMsg`` with ``exc_type == "CommitHeadroomError"``.
    The worker is alive and idle (it refused to call a pymmcore image getter that
    would have crashed it), but the situation persists until memory is freed, so
    the GUI keeps the message on screen.
    """

    persistent_notice = True


def _worker_error(msg: ErrorMsg) -> RuntimeError:
    """The exception for a worker's ``ErrorMsg`` (typed for commit exhaustion)."""
    if msg.exc_type == "CommitHeadroomError":
        return CameraCommitExhaustedError(f"{msg.camera_label}: {msg.message}")
    return RuntimeError(
        f"{msg.camera_label} worker error: {msg.message}\n{msg.traceback_text}"
    )


def _format_exitcode(exitcode: int | None) -> str:
    """Decimal exit code, plus hex for a Windows NTSTATUS-style negative code."""
    if exitcode is not None and exitcode < 0:
        return f"{exitcode}, 0x{exitcode & 0xFFFFFFFF:08x}"
    return str(exitcode)


class CameraWorkersDeadError(WorkerDiedError):
    """One or more camera worker processes are already dead when work is requested.

    Raised up front (before arming anything) instead of letting a later arm
    fail with a generic error. ``camera_label``/``exitcode`` are the first dead
    worker's; ``dead`` lists every dead worker as ``(label, exitcode)``.
    """

    def __init__(self, dead: list[tuple[str, int | None]]) -> None:
        label, exitcode = dead[0]
        super().__init__(label, exitcode)
        self.dead = list(dead)
        described = "; ".join(
            f"camera worker process for {lbl!r} is dead "
            f"(exit code {_format_exitcode(code)})"
            for lbl, code in dead
        )
        # Overwrite the message set by WorkerDiedError.__init__.
        self.args = (f"{described}; restart the GUI to restart the camera workers",)


class CameraWorkerHandle:
    """One camera worker subprocess: its pipe, shared-memory ring, and state."""

    def __init__(
        self,
        camera_label: str,
        config: CameraWorkerConfig,
        height: int,
        width: int,
        dtype: str,
        n_slots: int,
    ) -> None:
        self.camera_label = camera_label
        self.config = config
        self.height = height
        self.width = width
        self.dtype = dtype
        self.n_slots = n_slots
        self.slot_nbytes = height * width * np.dtype(dtype).itemsize
        self.process: BaseProcess | None = None
        self.conn: Connection | None = None
        self.shm: SharedMemory | None = None
        # Camera timing reported by the most recent ArmedMsg (see
        # worker_messages.ArmedMsg.timing); empty until the first arm.
        self.last_timing: dict[str, str] = {}

    @classmethod
    def from_config(
        cls, config: CameraWorkerConfig, n_slots: int
    ) -> CameraWorkerHandle:
        """Build a handle whose frame geometry comes from ``config.geometry``.

        For cameras whose geometry is known up front rather than snapshotted
        from the main core (``ReadyMsg`` carries none).

        Parameters
        ----------
        config : CameraWorkerConfig
            Must have ``geometry`` set.
        n_slots : int
            Number of shared-memory frame slots.

        Returns
        -------
        CameraWorkerHandle
            An unspawned handle for ``config.camera_label``.

        Raises
        ------
        ValueError
            If ``config.geometry`` is ``None``.
        """
        if config.geometry is None:
            raise ValueError(
                f"CameraWorkerConfig for {config.camera_label!r} has no geometry"
            )
        height, width, dtype = config.geometry
        return cls(config.camera_label, config, height, width, dtype, n_slots)

    def is_dead(self) -> bool:
        """Whether the worker process was started and has since exited.

        A handle that was never spawned is not "dead". Cheap: no I/O.
        """
        process = self.process
        if process is None:
            return False
        if getattr(process, "exitcode", None) is not None:
            return True
        is_alive = getattr(process, "is_alive", None)
        return is_alive is not None and not is_alive()

    def died_error(self) -> WorkerDiedError:
        """The :class:`WorkerDiedError` for this worker, after a short join.

        Used when the pipe reads as closed (``EOFError``/``OSError``): the
        process is gone or going, and its sentinel may not be ready yet. The
        bounded join lets the exit code be collected.
        """
        process = self.process
        join = getattr(process, "join", None)
        if join is not None:
            with contextlib.suppress(Exception):
                join(timeout=_DEAD_WORKER_JOIN_TIMEOUT_S)
        return WorkerDiedError(self.camera_label, getattr(process, "exitcode", None))

    def recv(self) -> Any:
        """Receive one message; a closed pipe raises :class:`WorkerDiedError`.

        When a worker dies, its pipe end reads EOF at the same moment its
        sentinel becomes ready, and ``mp_wait`` lists the pipe first, so the
        bare ``EOFError`` would otherwise reach the caller with no camera
        label or exit code.
        """
        assert self.conn is not None
        try:
            return self.conn.recv()
        except (EOFError, OSError) as err:
            raise self.died_error() from err

    def _poll(self, timeout: float) -> bool:
        """``conn.poll`` that reports a closed pipe as :class:`WorkerDiedError`."""
        assert self.conn is not None
        try:
            return bool(self.conn.poll(timeout))
        except (EOFError, OSError) as err:
            raise self.died_error() from err

    def spawn(self, ctx: SpawnContext) -> None:
        """Create this worker's shared memory and pipe, then start its process.

        Parameters
        ----------
        ctx : SpawnContext
            The ``multiprocessing`` spawn context to launch the process with.
        """
        shm = SharedMemory(create=True, size=self.slot_nbytes * self.n_slots)
        self.shm = shm
        self.config = replace(
            self.config,
            shm_name=shm.name,
            slot_nbytes=self.slot_nbytes,
            n_slots=self.n_slots,
            stderr_log_file=_worker_stderr_file(self.camera_label),
        )
        parent_conn, child_conn = ctx.Pipe(duplex=True)
        self.conn = parent_conn
        process = ctx.Process(
            target=run_camera_worker,
            args=(self.config, child_conn),
            daemon=False,
        )
        # See _worker_log_file: give this worker its own pymmcore-plus
        # logfile so it doesn't fight the main process over rotation of
        # the shared one. spawn_all() spawns workers one at a time, so
        # this set/restore around start() (which snapshots the env for
        # the new process) can't race with another worker's spawn().
        prev_log_file = os.environ.get("PYMM_LOG_FILE")
        os.environ["PYMM_LOG_FILE"] = _worker_log_file(self.camera_label)
        try:
            process.start()
        finally:
            if prev_log_file is None:
                os.environ.pop("PYMM_LOG_FILE", None)
            else:
                os.environ["PYMM_LOG_FILE"] = prev_log_file
        self.process = process
        child_conn.close()

    def read_frame(
        self, slot_index: int, nbytes: int, height: int = 0, width: int = 0
    ) -> np.ndarray:
        """Copy one frame out of shared memory slot *slot_index*.

        Parameters
        ----------
        slot_index : int
            Which ring-buffer slot the worker wrote the frame into.
        nbytes : int
            The exact byte length the worker wrote.
        height : int
            The frame's height (from ``FrameMsg``). With a cropped camera ROI
            this is smaller than the full-sensor slot; ``0`` means the slot's
            own full-sensor shape.
        width : int
            The frame's width; see *height*.

        Returns
        -------
        np.ndarray
            An owned copy (safe to use after the slot is recycled).
        """
        assert self.shm is not None
        if not (height and width):
            height, width = self.height, self.width
        expected = height * width * np.dtype(self.dtype).itemsize
        if nbytes != expected or nbytes > self.slot_nbytes:
            raise ValueError(
                f"{self.camera_label} frame is {nbytes} bytes, expected {expected} "
                f"for {width}x{height} (slot holds {self.slot_nbytes})"
            )
        arr: np.ndarray = np.ndarray(
            (height, width),
            dtype=self.dtype,
            buffer=self.shm.buf,
            offset=slot_index * self.slot_nbytes,
        )
        return arr.copy()

    def set_roi(
        self, x: int, y: int, w: int, h: int, timeout: float = 5.0
    ) -> tuple[int, int, int, int]:
        """Set this worker's camera ROI and return the ROI now in effect.

        Only valid while the worker is idle (not mid-arm/drain) -- callers
        (:class:`~pymmcore_gui.asi_z_stack.camera_worker_service.
        CameraWorkerService`) are responsible for enforcing that; this is a
        plain synchronous request/response over the same pipe ``iter_frames``
        streams frames over, safe here only because no concurrent
        ``FrameMsg`` traffic is possible while idle.
        """
        assert self.conn is not None
        self.conn.send(SetROICmd(self.camera_label, x, y, w, h))
        return self._recv_roi(timeout)

    def get_roi(self, timeout: float = 5.0) -> tuple[int, int, int, int]:
        """Read this worker's camera ROI. Only valid while the worker is idle."""
        assert self.conn is not None
        self.conn.send(GetROICmd(self.camera_label))
        return self._recv_roi(timeout)

    def set_properties(
        self, values: tuple[tuple[str, str], ...], timeout: float = 5.0
    ) -> None:
        """Set this worker's camera properties, in order. Only valid while idle.

        Same idle-only request/response contract as :meth:`set_roi`.
        """
        assert self.conn is not None
        self.conn.send(SetPropertiesCmd(self.camera_label, values))
        if not self._poll(timeout):
            raise TimeoutError(
                f"{self.camera_label} did not respond to a property request "
                f"within {timeout:.1f}s"
            )
        msg = self.recv()
        if not isinstance(msg, PropertiesSetMsg):
            raise RuntimeError(
                f"{self.camera_label}: unexpected reply to property request: {msg!r}"
            )
        if msg.error is not None:
            raise RuntimeError(f"{self.camera_label}: {msg.error}")

    def get_properties(
        self, names: tuple[str, ...], timeout: float = 5.0
    ) -> dict[str, tuple[str, tuple[str, ...]]]:
        """Read camera properties: ``{name: (value, allowed values)}``.

        Names the camera does not have are left out. Only valid while idle, with
        the same request/response contract as :meth:`set_properties`.
        """
        assert self.conn is not None
        self.conn.send(GetPropertiesCmd(self.camera_label, names))
        if not self._poll(timeout):
            raise TimeoutError(
                f"{self.camera_label} did not respond to a property read "
                f"within {timeout:.1f}s"
            )
        msg = self.recv()
        if not isinstance(msg, PropertyValuesMsg):
            raise RuntimeError(
                f"{self.camera_label}: unexpected reply to property read: {msg!r}"
            )
        if msg.error is not None:
            raise RuntimeError(f"{self.camera_label}: {msg.error}")
        return msg.values

    def _recv_roi(self, timeout: float) -> tuple[int, int, int, int]:
        if not self._poll(timeout):
            raise TimeoutError(
                f"{self.camera_label} did not respond to an ROI request "
                f"within {timeout:.1f}s"
            )
        msg = self.recv()
        if not isinstance(msg, RoiMsg):
            raise RuntimeError(
                f"{self.camera_label}: unexpected reply to ROI request: {msg!r}"
            )
        if msg.error is not None:
            raise RuntimeError(f"{self.camera_label}: {msg.error}")
        return msg.x, msg.y, msg.w, msg.h


class CameraWorkerPool:
    """Orchestrates a set of :class:`CameraWorkerHandle` for one MDA run."""

    def __init__(self, workers: list[CameraWorkerHandle]) -> None:
        self.workers = workers
        self._ctx = get_context("spawn")
        self._stop_token = 0

    def dead_workers(self) -> list[tuple[str, int | None]]:
        """``(camera_label, exitcode)`` of every worker whose process has exited."""
        return [
            (w.camera_label, getattr(w.process, "exitcode", None))
            for w in self.workers
            if w.is_dead()
        ]

    def spawn_all(self, ready_timeout: float = 30.0) -> None:
        """Start every worker process and wait for all of them to report ready.

        Parameters
        ----------
        ready_timeout : float
            Seconds to wait for every worker's
            :class:`~pymmcore_gui.asi_z_stack.worker_messages.ReadyMsg`.
        """
        for worker in self.workers:
            worker.spawn(self._ctx)
        self._wait_for_all(ReadyMsg, ready_timeout)

    def arm_all(
        self,
        n_images: int,
        armed_timeout: float = 10.0,
        *,
        external_trigger: bool = True,
        trigger_mode: str | None = None,
        expose_out_mode: str | None = None,
        exposure_ms: float | None = None,
    ) -> None:
        """Arm every worker for *n_images* frames and wait for all acks.

        Parameters
        ----------
        n_images : int
            The true per-camera frame count this arm cycle expects (not
            multiplied by camera count -- each worker owns exactly one
            physical camera).
        armed_timeout : float
            Seconds to wait for every worker's
            :class:`~pymmcore_gui.asi_z_stack.worker_messages.ArmedMsg`.
        external_trigger : bool
            ``True`` (MDA) to wait for the hardware trigger; ``False`` (Snap)
            to free-run on the camera's internal trigger.
        trigger_mode : str | None
            An exact ``TriggerMode`` to use instead of the worker's default
            (see :class:`~pymmcore_gui.asi_z_stack.worker_messages.ArmCmd`).
        expose_out_mode : str | None
            Expose-out mode for this arm; ``None`` restores the camera's own.
        exposure_ms : float | None
            Camera exposure to set before arming; ``None`` leaves it.
        """
        cmd = ArmCmd(
            n_images,
            external_trigger=external_trigger,
            trigger_mode=trigger_mode,
            expose_out_mode=expose_out_mode,
            exposure_ms=exposure_ms,
        )
        for worker in self.workers:
            assert worker.conn is not None
            worker.conn.send(cmd)
        self._wait_for_all(ArmedMsg, armed_timeout)

    def arm_live_all(
        self, armed_timeout: float = 10.0, *, exposure_ms: float | None = None
    ) -> None:
        """Arm every worker for unbounded, free-running acquisition.

        Live counterpart to :meth:`arm_all` -- no target frame count, since
        there's nothing to over-arm/under-arm against (no hardware trigger).
        Frames are then drained the same way, via :meth:`iter_frames`, until
        :meth:`stop_all` is called.

        Parameters
        ----------
        armed_timeout : float
            Seconds to wait for every worker's
            :class:`~pymmcore_gui.asi_z_stack.worker_messages.ArmedMsg`.
        exposure_ms : float | None
            Camera exposure to set before arming; ``None`` leaves it.
        """
        for worker in self.workers:
            assert worker.conn is not None
            worker.conn.send(ArmLiveCmd(exposure_ms=exposure_ms))
        self._wait_for_all(ArmedMsg, armed_timeout)

    def camera_timing(self) -> dict[str, dict[str, str]]:
        """Each camera's timing from its most recent arm (see ``ArmedMsg``)."""
        return {w.camera_label: dict(w.last_timing) for w in self.workers}

    def _worker_for(self, camera_label: str) -> CameraWorkerHandle:
        for worker in self.workers:
            if worker.camera_label == camera_label:
                return worker
        raise KeyError(f"No camera worker for {camera_label!r}")

    def set_roi(
        self, camera_label: str, x: int, y: int, w: int, h: int, timeout: float = 5.0
    ) -> tuple[int, int, int, int]:
        """Set *camera_label*'s ROI via its worker. Only valid while idle.

        The pool itself does not enforce "must be idle" -- that policy lives
        on :class:`~pymmcore_gui.asi_z_stack.camera_worker_service.
        CameraWorkerService`, which is the only intended caller.
        """
        return self._worker_for(camera_label).set_roi(x, y, w, h, timeout)

    def get_roi(
        self, camera_label: str, timeout: float = 5.0
    ) -> tuple[int, int, int, int]:
        """Read *camera_label*'s current ROI via its worker. Only valid while idle."""
        return self._worker_for(camera_label).get_roi(timeout)

    def set_properties(
        self,
        camera_label: str,
        values: tuple[tuple[str, str], ...],
        timeout: float = 5.0,
    ) -> None:
        """Set *camera_label*'s properties via its worker. Only valid while idle."""
        self._worker_for(camera_label).set_properties(values, timeout)

    def get_properties(
        self,
        camera_label: str,
        names: tuple[str, ...],
        timeout: float = 5.0,
    ) -> dict[str, tuple[str, tuple[str, ...]]]:
        """Read *camera_label*'s properties via its worker. Only valid while idle."""
        return self._worker_for(camera_label).get_properties(names, timeout)

    def iter_frames(
        self, stall_timeout_s: float = DEFAULT_STALL_TIMEOUT_S
    ) -> Iterator[tuple[str, int, np.ndarray, dict[str, Any], int]]:
        """Yield frames from every armed worker as they arrive, interleaved.

        Parameters
        ----------
        stall_timeout_s : float
            Raise :class:`TimeoutError` if *no* worker sends anything for
            this many seconds (a safety net behind each worker's own
            per-camera stall detection).

        Yields
        ------
        tuple[str, int, np.ndarray, dict[str, Any], int]
            ``(camera_label, slice_idx, frame, camera_metadata,
            images_remaining)`` for each frame, in arrival order across all
            workers.
        """
        active = {w.camera_label: w for w in self.workers}
        frames_seen = dict.fromkeys(active, 0)
        # Measured from the last *frame*, not the last message: a stalled
        # worker keeps sending StalledMsg, which used to reset this guard
        # forever -- the MDA hung with no error and could not be cancelled.
        last_frame_time = time.monotonic()
        while active:
            conn_map: dict[Any, CameraWorkerHandle] = {}
            sentinel_map: dict[Any, CameraWorkerHandle] = {}
            for worker in active.values():
                assert worker.conn is not None and worker.process is not None
                conn_map[worker.conn] = worker
                sentinel_map[worker.process.sentinel] = worker

            remaining_s = stall_timeout_s - (time.monotonic() - last_frame_time)
            ready = (
                mp_wait([*conn_map, *sentinel_map], timeout=remaining_s)
                if remaining_s > 0
                else []
            )
            if not ready:
                raise TimeoutError(
                    f"no frame from any camera worker for {stall_timeout_s:.1f}s "
                    f"(frames received so far: {frames_seen}; still waiting on "
                    f"{sorted(active)}) -- the cameras stopped being triggered"
                )

            for obj in ready:
                if obj in sentinel_map:
                    dead = sentinel_map[obj]
                    raise WorkerDiedError(dead.camera_label, dead.process.exitcode)  # type: ignore[union-attr]
                worker = conn_map[obj]
                msg = worker.recv()
                if isinstance(msg, FrameMsg):
                    img = worker.read_frame(
                        msg.slot_index, msg.nbytes, msg.height, msg.width
                    )
                    worker.conn.send(SlotFreeCmd(msg.slot_index))  # type: ignore[union-attr]
                    frames_seen[worker.camera_label] += 1
                    last_frame_time = time.monotonic()
                    yield (
                        worker.camera_label,
                        msg.slice_idx,
                        img,
                        msg.camera_metadata,
                        msg.images_remaining,
                    )
                elif isinstance(msg, StoppedMsg):
                    active.pop(worker.camera_label, None)
                elif isinstance(msg, StalledMsg):
                    pass
                elif isinstance(msg, ErrorMsg):
                    active.pop(worker.camera_label, None)
                    raise _worker_error(msg)

    def stop_all(self) -> None:
        """Send every worker a ``StopCmd`` (best-effort, non-blocking)."""
        for worker in self.workers:
            if worker.conn is not None and not worker.conn.closed:
                try:
                    worker.conn.send(StopCmd())
                except OSError:
                    pass

    def stop_and_drain(self, timeout: float = 10.0) -> None:
        """Stop every worker and discard everything it sent before acknowledging.

        Leaves each pipe empty and each worker idle, so the next command's
        reply isn't preceded by leftovers from this cycle. A plain
        :meth:`stop_all` doesn't: breaking out of :meth:`iter_frames` early
        (Snap takes one frame of an over-armed sequence; an MDA cancel) left
        the rest of that cycle's ``FrameMsg``/``StoppedMsg`` queued, and the
        persistent pool's *next* :meth:`iter_frames` read them as its own --
        stale frames first, then a stale ``StoppedMsg`` ending it early.

        Best-effort: a dead worker is skipped and a timeout is logged, not
        raised, since this runs in ``finally`` blocks.

        Parameters
        ----------
        timeout : float
            Total seconds to wait for every worker's acknowledgement.
        """
        self._stop_token += 1
        token = self._stop_token
        pending: dict[str, CameraWorkerHandle] = {}
        for worker in self.workers:
            if worker.conn is None or worker.conn.closed:
                continue
            try:
                worker.conn.send(StopCmd(token))
            except OSError:
                continue
            pending[worker.camera_label] = worker

        deadline = time.monotonic() + timeout
        while pending:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                _pymmcore_plus_logger.warning(
                    f"Camera workers {sorted(pending)} did not acknowledge stop "
                    f"within {timeout:.1f}s."
                )
                return
            conn_map: dict[Any, CameraWorkerHandle] = {
                w.conn: w for w in pending.values()
            }
            sentinel_map: dict[Any, CameraWorkerHandle] = {
                w.process.sentinel: w for w in pending.values() if w.process
            }
            for obj in mp_wait([*conn_map, *sentinel_map], timeout=remaining):
                if obj in sentinel_map:
                    pending.pop(sentinel_map[obj].camera_label, None)
                    continue
                worker = conn_map[obj]
                try:
                    msg = worker.conn.recv()  # type: ignore[union-attr]
                except (EOFError, OSError):
                    pending.pop(worker.camera_label, None)
                    continue
                if isinstance(msg, FrameMsg):
                    # Free the slot so a worker blocked waiting for one can
                    # still see the StopCmd.
                    with contextlib.suppress(OSError):
                        worker.conn.send(SlotFreeCmd(msg.slot_index))  # type: ignore[union-attr]
                elif isinstance(msg, StoppedMsg) and msg.token == token:
                    pending.pop(worker.camera_label, None)

    def shutdown_all(self, timeout: float = 10.0) -> None:
        """Send every worker a ``ShutdownCmd``, join, and release shared memory.

        Parameters
        ----------
        timeout : float
            Total seconds to wait, across all workers, for clean process exit
            before escalating to ``terminate()``.
        """
        for worker in self.workers:
            if worker.conn is not None and not worker.conn.closed:
                try:
                    worker.conn.send(ShutdownCmd())
                except OSError:
                    pass

        deadline = time.monotonic() + timeout
        for worker in self.workers:
            if worker.process is not None:
                remaining = max(0.0, deadline - time.monotonic())
                worker.process.join(timeout=remaining)
                if worker.process.is_alive():
                    worker.process.terminate()
                    worker.process.join(timeout=5.0)
            if worker.shm is not None:
                # One worker's failure (e.g. a BufferError while a frame view
                # is still exported) must not skip the remaining workers.
                for name, step in (
                    ("close", worker.shm.close),
                    ("unlink", worker.shm.unlink),
                ):
                    try:
                        step()
                    except FileNotFoundError:
                        pass
                    except Exception:
                        _pymmcore_plus_logger.error(
                            f"Could not {name} shared memory of "
                            f"{worker.camera_label}'s camera worker.",
                            exc_info=True,
                        )

    def _wait_for_all(self, expected: type, timeout: float) -> None:
        """Block until every worker has sent an *expected*-type message.

        Parameters
        ----------
        expected : type
            The worker-to-main message type each worker must send.
        timeout : float
            Total seconds to wait across all workers.
        """
        pending = {w.camera_label: w for w in self.workers}
        deadline = time.monotonic() + timeout
        while pending:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"timed out waiting for {expected.__name__} from {sorted(pending)}"
                )
            conn_map: dict[Any, CameraWorkerHandle] = {}
            sentinel_map: dict[Any, CameraWorkerHandle] = {}
            for worker in pending.values():
                assert worker.conn is not None and worker.process is not None
                conn_map[worker.conn] = worker
                sentinel_map[worker.process.sentinel] = worker

            ready = mp_wait([*conn_map, *sentinel_map], timeout=remaining)
            for obj in ready:
                if obj in sentinel_map:
                    dead = sentinel_map[obj]
                    raise WorkerDiedError(dead.camera_label, dead.process.exitcode)  # type: ignore[union-attr]
                worker = conn_map[obj]
                msg = worker.recv()
                if isinstance(msg, ErrorMsg):
                    raise _worker_error(msg)
                if isinstance(msg, expected):
                    if isinstance(msg, ArmedMsg):
                        worker.last_timing = dict(msg.timing)
                    pending.pop(worker.camera_label, None)
