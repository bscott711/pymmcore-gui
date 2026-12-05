"""Unit tests for worker_pool.py's pure helpers.

``CameraWorkerPool``/``CameraWorkerHandle`` need a real subprocess and
shared memory, so they're left to bench/integration verification
(consistent with this package's existing convention -- see
``test_asi_zstack_camera_worker.py``). ``_worker_stderr_file`` takes only a
camera label and reads the current logfile path, so it's directly
unit-testable with a mocked logfile.
"""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Any

import pymmcore_gui.asi_z_stack.worker_pool as worker_pool_mod
from pymmcore_gui.asi_z_stack.worker_pool import _worker_stderr_file

if TYPE_CHECKING:
    import threading

    import pytest


def test_worker_stderr_file_is_sibling_of_main_logfile(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Same directory/stem as the main process's own pymmcore-plus logfile."""
    main_log = Path("/logs/pymmcore-plus-pid1234.log")
    monkeypatch.setattr(worker_pool_mod, "current_logfile", lambda _logger: main_log)

    result = _worker_stderr_file("Camera-1")

    assert result == str(Path("/logs/pymmcore-plus-pid1234-worker-Camera-1-stderr.log"))


def test_worker_stderr_file_sanitizes_unsafe_characters_in_label(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Regression guard: a camera label isn't necessarily filesystem-safe."""
    main_log = Path("/logs/pymmcore-plus-pid1234.log")
    monkeypatch.setattr(worker_pool_mod, "current_logfile", lambda _logger: main_log)

    result = _worker_stderr_file("Camera:1/weird")

    assert "/" not in Path(result).name
    assert ":" not in Path(result).name


def test_worker_stderr_file_empty_when_no_main_logfile_configured(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """No sensible sibling location exists -- caller must leave stderr inherited."""
    monkeypatch.setattr(worker_pool_mod, "current_logfile", lambda _logger: None)

    assert _worker_stderr_file("Camera-1") == ""


def test_iter_frames_times_out_when_worker_only_reports_stalls() -> None:
    """Rig hang 2026-09-23: a stalled worker's repeated StalledMsg reset the
    stall guard forever, so the MDA hung with no error and no way to cancel."""
    import threading
    import time
    from multiprocessing import Pipe
    from types import SimpleNamespace

    import pytest

    from pymmcore_gui.asi_z_stack.worker_messages import StalledMsg
    from pymmcore_gui.asi_z_stack.worker_pool import (
        CameraWorkerHandle,
        CameraWorkerPool,
    )

    parent, child = Pipe(duplex=True)
    never_ready, _keep_open = Pipe(duplex=False)
    handle = CameraWorkerHandle(
        "Camera-1",
        None,  # type: ignore[arg-type]
        height=1,
        width=1,
        dtype="uint16",
        n_slots=1,
    )
    handle.conn = parent
    handle.process = SimpleNamespace(sentinel=never_ready, exitcode=None)  # type: ignore[assignment]

    stop = threading.Event()

    def _spam_stalls() -> None:
        while not stop.is_set():
            child.send(StalledMsg("Camera-1", 50, 6.0))
            time.sleep(0.05)

    spammer = threading.Thread(target=_spam_stalls, daemon=True)
    spammer.start()
    try:
        start = time.monotonic()
        with pytest.raises(TimeoutError, match="no frame"):
            list(CameraWorkerPool([handle]).iter_frames(stall_timeout_s=0.5))
        assert time.monotonic() - start < 3.0
    finally:
        stop.set()
        spammer.join(timeout=1)


def test_set_properties_round_trip_and_error() -> None:
    import threading
    from multiprocessing import Pipe

    import pytest

    from pymmcore_gui.asi_z_stack.worker_messages import (
        PropertiesSetMsg,
        SetPropertiesCmd,
    )
    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerHandle

    parent, child = Pipe(duplex=True)
    handle = CameraWorkerHandle(
        "Camera-1",
        None,  # type: ignore[arg-type]
        height=1,
        width=1,
        dtype="uint16",
        n_slots=1,
    )
    handle.conn = parent
    received: list[SetPropertiesCmd] = []

    def _reply(error: str | None) -> None:
        received.append(child.recv())
        child.send(PropertiesSetMsg("Camera-1", error=error))

    t = threading.Thread(target=_reply, args=(None,))
    t.start()
    handle.set_properties((("Port", "Sensitivity"),), timeout=2.0)
    t.join()
    assert received == [SetPropertiesCmd("Camera-1", (("Port", "Sensitivity"),))]

    t = threading.Thread(target=_reply, args=("Invalid property value",))
    t.start()
    with pytest.raises(RuntimeError, match="Invalid property value"):
        handle.set_properties((("Port", "Bogus"),), timeout=2.0)
    t.join()


def _pipe_handle(label: str):  # type: ignore[no-untyped-def]
    from multiprocessing import Pipe
    from types import SimpleNamespace

    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerHandle

    parent, child = Pipe(duplex=True)
    never_ready, keep_open = Pipe(duplex=False)
    handle = CameraWorkerHandle(
        label,
        None,  # type: ignore[arg-type]
        height=1,
        width=1,
        dtype="uint16",
        n_slots=1,
    )
    handle.conn = parent
    handle.process = SimpleNamespace(sentinel=never_ready, exitcode=None)  # type: ignore[assignment]
    return handle, child, keep_open


def test_stop_and_drain_discards_leftovers_up_to_token() -> None:
    """Snap's early break used to leave frames + a StoppedMsg queued, which the
    persistent pool's next iter_frames read as its own."""
    import threading

    from pymmcore_gui.asi_z_stack.worker_messages import (
        FrameMsg,
        SlotFreeCmd,
        StopCmd,
        StoppedMsg,
    )
    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerPool

    handle, child, _keep = _pipe_handle("Camera-1")
    seen: list[object] = []

    def _worker() -> None:
        # Leftovers from the interrupted cycle, then the natural end.
        child.send(FrameMsg("Camera-1", 0, 1, 2))
        child.send(StoppedMsg("Camera-1", 2))
        # stop_and_drain sends its StopCmd before reading anything.
        cmd = child.recv()
        seen.append(cmd)
        child.send(StoppedMsg("Camera-1", 0, cmd.token))

    t = threading.Thread(target=_worker)
    t.start()
    CameraWorkerPool([handle]).stop_and_drain(timeout=2.0)
    t.join()

    assert isinstance(seen[0], StopCmd)
    assert seen[0].token
    assert handle.conn is not None
    assert not handle.conn.poll(0.1)  # nothing left for the next command
    # The leftover frame's slot was handed back.
    assert child.recv() == SlotFreeCmd(0)


def test_stop_and_drain_times_out_without_raising() -> None:
    import time

    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerPool

    handle, _child, _keep = _pipe_handle("Camera-1")
    start = time.monotonic()
    CameraWorkerPool([handle]).stop_and_drain(timeout=0.3)
    assert time.monotonic() - start < 2.0


def test_arm_all_records_camera_timing() -> None:
    """ArmedMsg.timing lands on the handle and in pool.camera_timing()."""
    from pymmcore_gui.asi_z_stack.worker_messages import ArmCmd, ArmedMsg
    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerPool

    handle, child, _keep = _pipe_handle("Camera-1")
    pool = CameraWorkerPool([handle])
    timing = {"Timing-ReadoutTimeNs": "6400000", "TriggerMode": "Edge Trigger"}
    child.send(ArmedMsg("Camera-1", timing))

    pool.arm_all(81, armed_timeout=2.0)

    assert isinstance(child.recv(), ArmCmd)
    assert pool.camera_timing() == {"Camera-1": timing}


def test_read_frame_uses_message_shape_for_cropped_frames() -> None:
    from multiprocessing.shared_memory import SharedMemory

    import numpy as np
    import pytest

    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerHandle

    handle = CameraWorkerHandle(
        "Camera-1",
        None,  # type: ignore[arg-type]
        height=8,
        width=10,
        dtype="uint16",
        n_slots=2,
    )
    shm = SharedMemory(create=True, size=handle.slot_nbytes * 2)
    handle.shm = shm
    try:
        cropped = np.arange(4 * 6, dtype=np.uint16).reshape(4, 6)
        offset = handle.slot_nbytes  # slot 1
        shm.buf[offset : offset + cropped.nbytes] = cropped.tobytes()

        out = handle.read_frame(1, cropped.nbytes, height=4, width=6)
        np.testing.assert_array_equal(out, cropped)

        with pytest.raises(ValueError, match="expected"):
            handle.read_frame(1, cropped.nbytes, height=5, width=6)
    finally:
        shm.close()
        shm.unlink()


def test_dead_workers_reports_dead_and_ignores_alive_and_unspawned() -> None:
    from types import SimpleNamespace

    from pymmcore_gui.asi_z_stack.worker_pool import (
        CameraWorkerHandle,
        CameraWorkerPool,
        CameraWorkersDeadError,
        WorkerDiedError,
    )

    def _handle(label: str, process: object) -> CameraWorkerHandle:
        handle = CameraWorkerHandle(
            label,
            None,  # type: ignore[arg-type]
            height=1,
            width=1,
            dtype="uint16",
            n_slots=1,
        )
        handle.process = process  # type: ignore[assignment]
        return handle

    alive = _handle("Camera-1", SimpleNamespace(exitcode=None, is_alive=lambda: True))
    bare_alive = _handle("Camera-2", SimpleNamespace(exitcode=None))
    crashed = _handle("Camera-3", SimpleNamespace(exitcode=-1073740791))
    vanished = _handle(
        "Camera-4", SimpleNamespace(exitcode=None, is_alive=lambda: False)
    )
    unspawned = _handle("Camera-5", None)

    assert not alive.is_dead()
    assert not bare_alive.is_dead()
    assert crashed.is_dead()
    assert vanished.is_dead()
    assert not unspawned.is_dead()

    pool = CameraWorkerPool([alive, bare_alive, crashed, vanished, unspawned])
    dead = pool.dead_workers()
    assert dead == [("Camera-3", -1073740791), ("Camera-4", None)]
    assert CameraWorkerPool([alive, bare_alive]).dead_workers() == []

    err = CameraWorkersDeadError(dead)
    assert isinstance(err, WorkerDiedError)
    assert err.persistent_notice is True
    assert (err.camera_label, err.exitcode) == ("Camera-3", -1073740791)
    assert err.dead == dead
    assert "'Camera-3'" in str(err)
    assert "-1073740791" in str(err)
    assert "'Camera-4'" in str(err)
    assert "restart the GUI" in str(err)


def test_error_msg_commit_headroom_raises_typed_persistent_error() -> None:
    """A worker that refused to allocate (commit exhausted) surfaces as a typed,
    sticky-toast exception; every other ErrorMsg stays a plain RuntimeError."""
    import threading

    from pymmcore_gui._exceptions import is_persistent_notice
    from pymmcore_gui.asi_z_stack.worker_messages import ErrorMsg
    from pymmcore_gui.asi_z_stack.worker_pool import (
        CameraCommitExhaustedError,
        CameraWorkerPool,
    )

    def _run(exc_type: str, message: str) -> BaseException:
        handle, child, _keep = _pipe_handle("Camera-1")
        child.send(ErrorMsg("Camera-1", exc_type, message, "tb-text"))
        pool = CameraWorkerPool([handle])
        out: list[BaseException] = []

        def _consume() -> None:
            try:
                list(pool.iter_frames(stall_timeout_s=2.0))
            except BaseException as exc:
                out.append(exc)

        t = threading.Thread(target=_consume)
        t.start()
        t.join(5.0)
        assert out, "iter_frames did not raise"
        return out[0]

    typed = _run(
        "CommitHeadroomError", "System commit is nearly exhausted: 34 MiB free"
    )
    assert isinstance(typed, CameraCommitExhaustedError)
    assert is_persistent_notice(typed)
    assert "34 MiB free" in str(typed)
    assert "Camera-1" in str(typed)

    other = _run("AcquisitionError", "worker failed during arm/drain")
    assert type(other) is RuntimeError
    assert not is_persistent_notice(other)
    assert (
        str(other) == "Camera-1 worker error: worker failed during arm/drain\ntb-text"
    )


def test_wait_for_all_commit_headroom_error_is_typed() -> None:
    import pytest

    from pymmcore_gui.asi_z_stack.worker_messages import ArmedMsg, ErrorMsg
    from pymmcore_gui.asi_z_stack.worker_pool import (
        CameraCommitExhaustedError,
        CameraWorkerPool,
    )

    handle, child, _keep = _pipe_handle("Camera-1")
    child.send(ErrorMsg("Camera-1", "CommitHeadroomError", "low commit", ""))
    pool = CameraWorkerPool([handle])
    with pytest.raises(CameraCommitExhaustedError, match="low commit"):
        pool._wait_for_all(ArmedMsg, timeout=2.0)


def test_handle_from_config_uses_supplied_geometry() -> None:
    from pymmcore_gui.asi_z_stack.camera_worker import CameraWorkerConfig
    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerHandle

    config = CameraWorkerConfig(camera_label="FakeCam", geometry=(6, 10, "uint16"))
    handle = CameraWorkerHandle.from_config(config, n_slots=3)

    assert handle.camera_label == "FakeCam"
    assert handle.config is config
    assert (handle.height, handle.width, handle.dtype) == (6, 10, "uint16")
    assert handle.n_slots == 3
    assert handle.slot_nbytes == 6 * 10 * 2


def test_handle_from_config_without_geometry_raises() -> None:
    import pytest

    from pymmcore_gui.asi_z_stack.camera_worker import CameraWorkerConfig
    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerHandle

    with pytest.raises(ValueError, match="no geometry"):
        CameraWorkerHandle.from_config(CameraWorkerConfig(camera_label="X"), n_slots=2)


def test_shutdown_all_continues_after_one_shared_memory_error() -> None:
    """A BufferError closing one worker's shared memory (a frame view still
    exported) used to skip the cleanup of every later worker."""
    from types import SimpleNamespace
    from unittest.mock import patch

    from pymmcore_gui.asi_z_stack.worker_pool import (
        CameraWorkerHandle,
        CameraWorkerPool,
    )

    calls: list[str] = []

    def _handle(label: str, close_error: BaseException | None) -> CameraWorkerHandle:
        handle = CameraWorkerHandle(
            label,
            None,  # type: ignore[arg-type]
            height=1,
            width=1,
            dtype="uint16",
            n_slots=1,
        )

        def _close() -> None:
            calls.append(f"{label}.close")
            if close_error is not None:
                raise close_error

        handle.shm = SimpleNamespace(  # type: ignore[assignment]
            close=_close, unlink=lambda: calls.append(f"{label}.unlink")
        )
        return handle

    pool = CameraWorkerPool(
        [
            _handle("Camera-1", BufferError("cannot close exported pointers exist")),
            _handle("Camera-2", None),
            _handle("Camera-3", FileNotFoundError()),
        ]
    )
    with patch(
        "pymmcore_gui.asi_z_stack.worker_pool._pymmcore_plus_logger.error"
    ) as log_error:
        pool.shutdown_all(timeout=0.1)

    assert calls == [
        "Camera-1.close",
        "Camera-1.unlink",
        "Camera-2.close",
        "Camera-2.unlink",
        "Camera-3.close",
        "Camera-3.unlink",
    ]
    # Only the BufferError is logged; a missing segment stays silent.
    assert log_error.call_count == 1
    assert "Camera-1" in log_error.call_args.args[0]


def _dying_pipe_handle(label: str, exitcode: int):  # type: ignore[no-untyped-def]
    """A pipe handle whose fake process reports *exitcode* once joined."""
    handle, child, keep_open = _pipe_handle(label)
    process: Any = handle.process
    joins: list[float | None] = []

    def _join(timeout: float | None = None) -> None:
        joins.append(timeout)
        process.exitcode = exitcode

    process.join = _join
    return handle, child, keep_open, joins


def _die_after_one_command(child) -> threading.Thread:  # type: ignore[no-untyped-def]
    """Fake worker: read one command, then exit (its pipe end closes)."""
    import threading

    def _run() -> None:
        child.recv()
        child.close()

    t = threading.Thread(target=_run)
    t.start()
    return t


_EXIT = -1073740791  # STATUS_STACK_BUFFER_OVERRUN, signed


def test_iter_frames_dead_worker_pipe_eof_raises_worker_died() -> None:
    """When a worker dies its pipe reads EOF before its sentinel is looked
    at; that used to surface as a bare EOFError with no camera label."""
    import pytest

    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerPool, WorkerDiedError

    handle, child, _keep, joins = _dying_pipe_handle("Camera-1", _EXIT)
    child.close()
    with pytest.raises(WorkerDiedError) as info:
        list(CameraWorkerPool([handle]).iter_frames(stall_timeout_s=2.0))
    assert (info.value.camera_label, info.value.exitcode) == ("Camera-1", _EXIT)
    assert isinstance(info.value.__cause__, EOFError)
    assert joins and joins[0] is not None  # bounded join for the exit code


def test_arm_dead_worker_pipe_eof_raises_worker_died() -> None:
    import pytest

    from pymmcore_gui.asi_z_stack.worker_pool import CameraWorkerPool, WorkerDiedError

    handle, child, _keep, _joins = _dying_pipe_handle("Camera-2", _EXIT)
    t = _die_after_one_command(child)
    try:
        with pytest.raises(WorkerDiedError) as info:
            CameraWorkerPool([handle]).arm_all(5, armed_timeout=2.0)
    finally:
        t.join(timeout=2.0)
    assert (info.value.camera_label, info.value.exitcode) == ("Camera-2", _EXIT)


def test_roi_and_property_requests_dead_worker_raise_worker_died() -> None:
    import pytest

    from pymmcore_gui.asi_z_stack.worker_pool import WorkerDiedError

    handle, child, _keep, _joins = _dying_pipe_handle("Camera-1", _EXIT)
    t = _die_after_one_command(child)
    try:
        with pytest.raises(WorkerDiedError, match="Camera-1"):
            handle.get_roi(timeout=2.0)
    finally:
        t.join(timeout=2.0)

    handle, child, _keep, _joins = _dying_pipe_handle("Camera-1", _EXIT)
    t = _die_after_one_command(child)
    try:
        with pytest.raises(WorkerDiedError, match="Camera-1"):
            handle.set_properties((("Port", "Sensitivity"),), timeout=2.0)
    finally:
        t.join(timeout=2.0)
