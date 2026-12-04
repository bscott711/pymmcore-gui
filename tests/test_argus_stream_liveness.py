"""The stream sender can neither die silently nor hold a session forever.

Two failure paths that used to be silent:

- An exception while the sender was opening its session (for example a
  ``direct_endpoint`` typed without ``tcp://``) ended the sender thread with
  no ERROR state. The label stayed "connecting…" and every volume of the run
  piled up in a queue nothing drained, on the PC that was acquiring.
- The stream ended only on ``sequenceFinished``/``sequenceCanceled``. A run
  whose runner emitted neither kept its Argus session (and the live lease
  that holds the backfill) open while the sender heartbeated "acquiring".

A healthy run must send exactly what it sent before: the last test pins it.
"""

from __future__ import annotations

import logging
import time
from typing import TYPE_CHECKING, Any

import numpy as np
import pytest
import useq
from opym.stream.protocol import MSG_FRAME, MSG_SESSION_END, MSG_SESSION_START
from pymmcore_plus.mda import MDARunner
from pymmcore_plus.mda._runner import RunState

from pymmcore_gui._argus_stream import ArgusStreamSession, StreamState
from pymmcore_gui._argus_stream import _session as session_mod
from pymmcore_gui._argus_stream._session import _RunWorker
from pymmcore_gui._argus_stream._volume_assembler import Volume
from pymmcore_gui._settings import ArgusStreamSettingsV1
from test_argus_stream import (
    _FakeReceiver,
    _full_settings,
    _links_session,
    _NoopTunnel,
    _save_seq,
    _StubCore,
    _timelapse,
    _wait,
)

if TYPE_CHECKING:
    from collections.abc import Iterator

_SESSION_LOGGER = "pymmcore_gui._argus_stream._session"


@pytest.fixture
def fake() -> Iterator[_FakeReceiver]:
    receiver = _FakeReceiver()
    yield receiver
    receiver.close()


def _of(receiver: _FakeReceiver, msg_type: bytes) -> list[dict]:
    return [h for t, _s, h, _p in receiver.messages if t == msg_type]


def _plane() -> np.ndarray:
    return np.zeros((4, 4), dtype="uint16")


def _volume(t: int = 0) -> Volume:
    return Volume(
        t=t,
        c=0,
        array=np.zeros((2, 4, 4), dtype="uint16"),
        timestamp=0.0,
        camera_id="Camera",
    )


def _worker(
    states: list[tuple[StreamState, str]],
    endpoints: list[str],
    direct_endpoint: str = "",
) -> _RunWorker:
    return _RunWorker(
        session_id="liveness-test",
        endpoints=endpoints,
        header={},  # pyright: ignore[reportArgumentType]
        buffer_budget_bytes=2**30,
        on_state=lambda s, d: states.append((s, d)),
        direct_endpoint=direct_endpoint,
    )


# --- STR-01: a failure while opening the session -----------------------------


def test_a_failure_opening_the_session_ends_the_run_as_an_error(
    fake: _FakeReceiver, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Before: the thread died before its try; the label stayed CONNECTING
    and every volume of the run queued up with nothing draining it."""

    def refuse(self: _RunWorker) -> Any:
        raise OSError("no socket for link 0")

    monkeypatch.setattr(_RunWorker, "_start_session", refuse)
    session = _links_session(fake.port, links=1)
    states: list[tuple[StreamState, str]] = []
    session._on_state_changed = lambda s, d: states.append((s, d))
    seq = _timelapse(3)
    session.sequenceStarted(seq, {})  # pyright: ignore[reportArgumentType]
    worker = session._all_workers[0]
    worker.join(timeout=5)
    assert not worker.is_alive()
    assert states[0] == (StreamState.CONNECTING, "")
    assert states[-1][0] == StreamState.ERROR  # not CONNECTING, not IDLE
    assert "no socket for link 0" in states[-1][1]
    assert worker.paused.is_set() and "OSError" in worker.error
    for event in seq:  # the acquisition goes on
        session.frameReady(_plane(), event, {})  # pyright: ignore[reportArgumentType]
    assert worker.submit(_volume()) == -1
    assert worker._to_send.qsize() == 0
    assert not session._assembler._pending
    assert fake.messages == []
    session.sequenceFinished(seq)
    session.shutdown(timeout=1)


@pytest.mark.parametrize(
    ("direct", "tunnel", "setting"),
    [
        ("137.216.250.14:5556", "tcp://127.0.0.1:1", "direct_endpoint"),
        ("", "tcp://127.0.0.1:70000", "local_port"),
    ],
)
def test_a_malformed_endpoint_names_its_setting(
    direct: str, tunnel: str, setting: str
) -> None:
    """Before: a raw "ZMQError: Invalid argument", and the thread died."""
    states: list[tuple[StreamState, str]] = []
    worker = _worker(states, [tunnel], direct_endpoint=direct)
    worker.start()
    worker.join(timeout=5)
    assert not worker.is_alive()
    assert f"ArgusStreamSettingsV1.{setting}" in worker.error
    assert "tcp://host:port" in worker.error
    assert "ZMQError" not in worker.error
    assert [s for s, _d in states] == [StreamState.CONNECTING, StreamState.ERROR]
    assert setting in states[-1][1] and "local save continues" in states[-1][1]
    assert worker.paused.is_set()
    assert worker.submit(_volume()) == -1
    assert worker._to_send.qsize() == 0


def test_volumes_for_a_sender_that_ended_are_refused_and_logged_once(
    caplog: pytest.LogCaptureFixture,
) -> None:
    states: list[tuple[StreamState, str]] = []
    worker = _worker(states, ["tcp://127.0.0.1:1"])
    worker.run = lambda: None  # type: ignore[method-assign]  # the thread just ends
    worker.start()
    worker.join(timeout=5)
    assert not worker.is_alive()
    with caplog.at_level(logging.WARNING, logger=_SESSION_LOGGER):
        results = [worker.submit(_volume(t)) for t in range(3)]
    assert worker._to_send.qsize() == 0  # before: one more per volume
    assert results == [-1, -1, -1]
    refused = [r for r in caplog.records if "dropped, not queued" in r.getMessage()]
    assert len(refused) == 1
    assert worker.paused.is_set()  # frameReady stops assembling for it


# --- STR-07: no end-of-run signal ---------------------------------------------


class _RunnerCore(_StubCore):
    """A core whose ``mda`` is a real runner, its state set by the test."""

    def __init__(self) -> None:
        super().__init__()
        self.mda = MDARunner()

    def set_state(self, state: RunState) -> None:
        # The runner's own state machine; is_running() reads it.
        self.mda._state = state


def _runner_session(port: int) -> tuple[ArgusStreamSession, _RunnerCore]:
    core = _RunnerCore()
    core.set_state(RunState.WAITING)
    settings = _full_settings(
        ArgusStreamSettingsV1(
            enabled=True,
            local_port=port,
            stream_links=1,
            gpfs_scratch_root="/scratch",
        )
    )
    session = ArgusStreamSession(
        core,  # pyright: ignore[reportArgumentType]
        _NoopTunnel(),  # pyright: ignore[reportArgumentType]
        get_settings=lambda: settings,
    )
    return session, core


@pytest.mark.parametrize("over", [RunState.FINISHING, RunState.IDLE])
def test_a_run_without_an_end_signal_is_ended_once_the_mda_stops(
    fake: _FakeReceiver, monkeypatch: pytest.MonkeyPatch, over: RunState
) -> None:
    """FINISHING is where a teardown error leaves the runner (no signal)."""
    monkeypatch.setattr(session_mod, "_NO_END_SIGNAL_S", 0.3)
    session, core = _runner_session(fake.port)
    seq = _timelapse(2)
    session.sequenceStarted(seq, {})  # pyright: ignore[reportArgumentType]
    for event in seq:  # every plane, then neither end signal
        session.frameReady(_plane(), event, {})  # pyright: ignore[reportArgumentType]
    assert _wait(lambda: len(_of(fake, MSG_FRAME)) == 2)
    core.set_state(over)
    assert _wait(lambda: bool(_of(fake, MSG_SESSION_END)))
    worker = session._all_workers[0]
    worker.join(timeout=5)
    assert not worker.is_alive()
    time.sleep(0.3)
    assert _of(fake, MSG_SESSION_END) == [
        {"reason": "client_abort", "detail": "no end-of-run signal"}
    ]
    session.shutdown(timeout=1)


@pytest.mark.parametrize(
    ("state", "planes"),
    [
        (RunState.WAITING, True),  # a long interval between timepoints
        (RunState.PAUSED, True),  # paused by the user: still "running"
        (RunState.IDLE, False),  # not before the run's first plane
    ],
)
def test_a_healthy_run_is_never_ended_by_the_fallback(
    fake: _FakeReceiver,
    monkeypatch: pytest.MonkeyPatch,
    state: RunState,
    planes: bool,
) -> None:
    monkeypatch.setattr(session_mod, "_NO_END_SIGNAL_S", 0.3)
    session, core = _runner_session(fake.port)
    seq = _timelapse(3)
    session.sequenceStarted(seq, {})  # pyright: ignore[reportArgumentType]
    assert _wait(lambda: bool(_of(fake, MSG_SESSION_START)))
    if planes:
        session.frameReady(_plane(), next(iter(seq)), {})  # pyright: ignore[reportArgumentType]
        assert _wait(lambda: len(_of(fake, MSG_FRAME)) == 1)
    core.set_state(state)
    time.sleep(1.2)  # four fallback periods
    assert _of(fake, MSG_SESSION_END) == []
    worker = session._worker
    assert worker is not None and worker.is_alive()
    session.sequenceFinished(seq)
    assert _wait(lambda: bool(_of(fake, MSG_SESSION_END)))
    assert _of(fake, MSG_SESSION_END) == [{"reason": "complete"}]
    session.shutdown(timeout=1)


# --- a healthy run is unchanged on the wire -----------------------------------


def _healthy_run_on_the_wire(receiver: _FakeReceiver) -> list[tuple[Any, ...]]:
    """Stream a short two-timepoint run and return what reached Argus.

    One entry per message, in arrival order: its type, its header keys, the
    SESSION_END header itself or a FRAME's (t, c, frame_index), and the
    payload size. Values that change from run to run (ids, clock times) are
    left out.
    """
    session = _links_session(receiver.port, links=1)
    seq = _save_seq(
        channels=["488nm"],
        z_plan=useq.ZRangeAround(range=1, step=1),
        time_plan={"interval": 0, "loops": 2},
    )
    session.sequenceStarted(seq, {})  # pyright: ignore[reportArgumentType]
    for event in seq:
        session.frameReady(_plane(), event, {})  # pyright: ignore[reportArgumentType]
    session.sequenceFinished(seq)
    assert _wait(lambda: bool(_of(receiver, MSG_SESSION_END)))
    worker = session._all_workers[0]
    worker.join(timeout=5)
    assert not worker.is_alive()
    session.shutdown(timeout=1)
    wire: list[tuple[Any, ...]] = []
    for msg_type, _sid, header, payload in receiver.messages:
        entry: tuple[Any, ...] = (msg_type, tuple(sorted(header)))
        if msg_type == MSG_SESSION_END:
            entry += (header,)
        if msg_type == MSG_FRAME:
            entry += ((header["t"], header["c"], header["frame_index"]),)
        wire.append((*entry, len(payload or b"")))
    return wire


_START_KEYS = (
    "accepts",
    "base_name",
    "channel_names",
    "channels",
    "dtype",
    "num_timepoints",
    "output_format",
    "raw_root",
    "shape_zyx",
    "t_interval_s",
    "xy_pixel_size",
    "z_step_um",
)
_FRAME_KEYS = (
    "acq_first_s",
    "acq_last_s",
    "c",
    "camera_id",
    "dtype",
    "frame_index",
    "queued_s",
    "sent_s",
    "shape_zyx",
    "t",
    "timestamp",
)
# Recorded from the sender before the liveness changes (2 planes of 4x4
# uint16 per volume = 64 bytes).
_HEALTHY_WIRE = [
    (MSG_SESSION_START, _START_KEYS, 0),
    (MSG_FRAME, _FRAME_KEYS, (0, 0, 0), 64),
    (MSG_FRAME, _FRAME_KEYS, (1, 0, 1), 64),
    (MSG_SESSION_END, ("reason",), {"reason": "complete"}, 0),
]


def test_a_healthy_run_sends_exactly_what_it_sent_before(
    fake: _FakeReceiver,
) -> None:
    assert _healthy_run_on_the_wire(fake) == _HEALTHY_WIRE
