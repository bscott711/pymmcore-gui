from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from typing import TYPE_CHECKING
from unittest.mock import patch

from pymmcore_plus.mda import RunState

from pymmcore_gui._mmcore_shutdown import (
    _MDA_TEARDOWN_TIMEOUT_S,
    shutdown_mmcore,
    track_mda_thread,
)

if TYPE_CHECKING:
    from collections.abc import Iterable, Iterator


def test_shutdown_unloads_all_devices(mmcore) -> None:
    assert len(mmcore.getLoadedDevices()) > 1
    shutdown_mmcore(mmcore)
    assert mmcore.getLoadedDevices() == ("Core",)


def test_shutdown_stops_live_sequence(mmcore) -> None:
    mmcore.startContinuousSequenceAcquisition(0)
    assert mmcore.isSequenceRunning()
    shutdown_mmcore(mmcore)
    assert not mmcore.isSequenceRunning()
    assert mmcore.getLoadedDevices() == ("Core",)


def test_shutdown_cancels_running_mda(mmcore) -> None:
    import useq

    thread = mmcore.run_mda(
        useq.MDASequence(
            time_plan=useq.TIntervalLoops(interval=1, loops=1000),  # pyright: ignore
        ),
    )
    assert mmcore.mda.is_running()
    shutdown_mmcore(mmcore, mda_thread=thread)
    assert not thread.is_alive()
    assert not mmcore.mda.is_running()
    assert mmcore.getLoadedDevices() == ("Core",)


def test_shutdown_auto_tracks_mda_thread_without_explicit_arg(mmcore) -> None:
    """Regression test: polling `is_running()` alone is racy.

    `MDARunner.cancel()` can flip the runner to a non-running state while the
    acquisition thread is still mid-``setup_sequence()`` (a stand-in for a
    blocking hardware call). Without `track_mda_thread`, `shutdown_mmcore`
    would fall back to polling `is_running()` and could call
    `unloadAllDevices()` while that thread is still actively running --
    exactly the race that can leave a camera driver in a bad state. With
    tracking enabled, `shutdown_mmcore(mmcore)` (no `mda_thread` kwarg) must
    still correctly join the real thread before unloading.
    """
    import useq

    track_mda_thread(mmcore)
    mmcore.run_mda(
        useq.MDASequence(
            time_plan=useq.TIntervalLoops(interval=1, loops=1000),  # pyright: ignore
        ),
    )
    assert mmcore.mda.is_running()
    shutdown_mmcore(mmcore)  # no mda_thread kwarg: must auto-detect it
    assert not mmcore.mda.is_running()
    assert mmcore.getLoadedDevices() == ("Core",)


def test_shutdown_is_idempotent(mmcore) -> None:
    shutdown_mmcore(mmcore)
    # calling again on an already-unloaded core must not raise
    shutdown_mmcore(mmcore)
    assert mmcore.getLoadedDevices() == ("Core",)


def test_shutdown_tolerates_unload_exception(mmcore) -> None:
    with patch.object(mmcore, "unloadAllDevices", side_effect=RuntimeError("boom")):
        shutdown_mmcore(mmcore)  # must not raise


def test_shutdown_does_not_hang_on_slow_unload(mmcore) -> None:
    def _slow_unload() -> None:
        time.sleep(5)

    with patch.object(mmcore, "unloadAllDevices", side_effect=_slow_unload):
        start = time.monotonic()
        shutdown_mmcore(mmcore, unload_timeout=0.2)
        elapsed = time.monotonic() - start
    assert elapsed < 2.0


def test_shutdown_tolerates_undead_mda_thread(mmcore) -> None:
    stuck = threading.Event()

    def _never_finishes() -> None:
        stuck.wait()

    thread = threading.Thread(target=_never_finishes, daemon=True)
    thread.start()
    try:
        start = time.monotonic()
        shutdown_mmcore(mmcore, mda_thread=thread, mda_cancel_timeout=0.2)
        elapsed = time.monotonic() - start
        assert elapsed < 2.0
        assert mmcore.getLoadedDevices() == ("Core",)
    finally:
        stuck.set()
        thread.join()


# -- Order of the shutdown steps, with fakes (no Micro-Manager needed) -------
#
# The recorded "calls" are the steps that act on hardware or on another
# thread: the camera worker service shutdown, stopping Live on the main core,
# the MDA cancel and join, closing lasers, waiting for background readers and
# unloading devices. Read-only queries (isSequenceRunning, mda.is_running,
# Thread.is_alive, mda.status) are not recorded.


class _FakeMDA:
    """A runner with a phase. ``cancel`` ends the run (phase *after_cancel*)."""

    def __init__(
        self,
        calls: list[str],
        phase: RunState,
        after_cancel: RunState = RunState.IDLE,
    ) -> None:
        self._calls = calls
        self._phase = phase
        self._after_cancel = after_cancel

    @property
    def status(self) -> SimpleNamespace:
        return SimpleNamespace(phase=self._phase)

    def cancel(self) -> None:
        self._calls.append("mda.cancel")
        if self._phase is not RunState.IDLE:
            self._phase = self._after_cancel

    def is_running(self) -> bool:
        return self._phase not in (RunState.IDLE, RunState.FINISHING)


class _FakeCore:
    def __init__(
        self,
        calls: list[str],
        *,
        mda_phase: RunState = RunState.IDLE,
        mda_after_cancel: RunState = RunState.IDLE,
        live: bool = False,
    ) -> None:
        self._calls = calls
        self._live = live
        self.mda = _FakeMDA(calls, mda_phase, mda_after_cancel)

    def isSequenceRunning(self) -> bool:
        return self._live

    def stopSequenceAcquisition(self) -> None:
        self._calls.append("stopSequenceAcquisition")
        self._live = False

    def unloadAllDevices(self) -> None:
        self._calls.append("unloadAllDevices")


class _FakeService:
    def __init__(self, calls: list[str]) -> None:
        self._calls = calls
        self.timeouts: list[float | None] = []

    def shutdown(self, timeout: float | None = None) -> None:
        self._calls.append("service.shutdown")
        self.timeouts.append(timeout)


class _FakeThread:
    """A stand-in MDA thread: alive until joined, unless *stuck*."""

    def __init__(self, calls: list[str], *, alive: bool, stuck: bool = False) -> None:
        self._calls = calls
        self._alive = alive
        self._stuck = stuck
        self.join_timeouts: list[float | None] = []

    def join(self, timeout: float | None = None) -> None:
        self._calls.append("mda_thread.join")
        self.join_timeouts.append(timeout)
        if not self._stuck:
            self._alive = False

    def is_alive(self) -> bool:
        return self._alive


def _run_shutdown(
    core: _FakeCore,
    calls: list[str],
    *,
    mda_thread: _FakeThread | None,
    service: _FakeService | None,
    **kwargs: float,
) -> None:
    with (
        patch(
            "pymmcore_gui._mmcore_shutdown._close_lasers",
            lambda: calls.append("close_lasers"),
        ),
        patch(
            "pymmcore_gui._mmcore_shutdown._quiesce_background_reads",
            lambda _timeout: calls.append("quiesce_background_reads"),
        ),
    ):
        shutdown_mmcore(
            core,  # type: ignore[arg-type]
            mda_thread=mda_thread,  # type: ignore[arg-type]
            camera_worker_service=service,  # type: ignore[arg-type]
            **kwargs,
        )


# Recorded from the code before the MDA-first change (origin/main ae3dc6e).
_NO_MDA_ORDER = [
    "service.shutdown",
    "mda.cancel",
    "close_lasers",
    "quiesce_background_reads",
    "unloadAllDevices",
]
_NO_MDA_LIVE_ON_CORE_ORDER = [
    "service.shutdown",
    "stopSequenceAcquisition",
    "mda.cancel",
    "close_lasers",
    "quiesce_background_reads",
    "unloadAllDevices",
]
_NO_MDA_FINISHED_THREAD_ORDER = [
    "service.shutdown",
    "mda.cancel",
    "mda_thread.join",
    "close_lasers",
    "quiesce_background_reads",
    "unloadAllDevices",
]


def test_shutdown_order_without_mda_is_unchanged() -> None:
    """With no MDA running, the steps run in the order they always did: the
    worker service first (it stops Live on worker cameras), then Live on the
    main core, the no-op MDA cancel, lasers, background readers, unload."""
    calls: list[str] = []
    _run_shutdown(_FakeCore(calls), calls, mda_thread=None, service=_FakeService(calls))
    assert calls == _NO_MDA_ORDER

    calls = []
    _run_shutdown(
        _FakeCore(calls, live=True), calls, mda_thread=None, service=_FakeService(calls)
    )
    assert calls == _NO_MDA_LIVE_ON_CORE_ORDER

    # A thread from an MDA that already finished.
    calls = []
    _run_shutdown(
        _FakeCore(calls),
        calls,
        mda_thread=_FakeThread(calls, alive=False),
        service=_FakeService(calls),
    )
    assert calls == _NO_MDA_FINISHED_THREAD_ORDER

    # A live MDA thread whose runner is already IDLE: it only waits for the
    # save handlers to flush. The order is the old one, and the join keeps the
    # old 10 s bound even though the default budget is longer.
    calls = []
    thread = _FakeThread(calls, alive=True)
    _run_shutdown(
        _FakeCore(calls, live=True),
        calls,
        mda_thread=thread,
        service=_FakeService(calls),
    )
    assert calls == [
        "service.shutdown",
        "stopSequenceAcquisition",
        "mda.cancel",
        "mda_thread.join",
        "close_lasers",
        "quiesce_background_reads",
        "unloadAllDevices",
    ]
    assert thread.join_timeouts == [10.0]

    calls = []
    thread = _FakeThread(calls, alive=True)
    _run_shutdown(
        _FakeCore(calls), calls, mda_thread=thread, service=_FakeService(calls)
    )
    assert calls == _NO_MDA_FINISHED_THREAD_ORDER
    assert thread.join_timeouts == [10.0]

    # A caller's smaller budget is kept.
    calls = []
    thread = _FakeThread(calls, alive=True)
    _run_shutdown(
        _FakeCore(calls),
        calls,
        mda_thread=thread,
        service=_FakeService(calls),
        mda_cancel_timeout=0.5,
    )
    assert thread.join_timeouts == [0.5]


_MDA_FIRST_ORDER = [
    "mda.cancel",
    "mda_thread.join",
    "service.shutdown",
    "close_lasers",
    "quiesce_background_reads",
    "unloadAllDevices",
]


def test_shutdown_cancels_and_joins_mda_before_worker_service() -> None:
    """Closing during an MDA used to shut the camera workers down under the
    MDA thread: the current volume was cut short and read as complete, and
    shared memory was freed while that thread could be reading it."""
    calls: list[str] = []
    thread = _FakeThread(calls, alive=True)
    _run_shutdown(
        _FakeCore(calls, mda_phase=RunState.ACQUIRING),
        calls,
        mda_thread=thread,
        service=_FakeService(calls),
    )
    assert calls == _MDA_FIRST_ORDER

    # is_running() already False (the runner is FINISHING, inside
    # teardown_sequence) while the thread is still alive.
    calls = []
    _run_shutdown(
        _FakeCore(calls, mda_phase=RunState.FINISHING),
        calls,
        mda_thread=_FakeThread(calls, alive=True),
        service=_FakeService(calls),
    )
    assert calls == _MDA_FIRST_ORDER

    # No thread handle: cancel and wait for the runner before the service.
    calls = []
    _run_shutdown(
        _FakeCore(calls, mda_phase=RunState.ACQUIRING),
        calls,
        mda_thread=None,
        service=_FakeService(calls),
    )
    assert calls == [c for c in _MDA_FIRST_ORDER if c != "mda_thread.join"]


def test_default_mda_join_covers_engine_stall_and_drain() -> None:
    """The join must outlast the engine's own stop path: an arm wait or the
    iter_frames stall guard, then stop_and_drain."""
    from pymmcore_gui.asi_z_stack.common import HardwareConstants
    from pymmcore_gui.asi_z_stack.worker_pool import DEFAULT_STALL_TIMEOUT_S

    hw = HardwareConstants()
    calls: list[str] = []
    thread = _FakeThread(calls, alive=True)
    _run_shutdown(
        _FakeCore(calls, mda_phase=RunState.ACQUIRING),
        calls,
        mda_thread=thread,
        service=None,
    )
    (join_timeout,) = thread.join_timeouts
    assert join_timeout is not None
    assert join_timeout > DEFAULT_STALL_TIMEOUT_S + hw.worker_shutdown_timeout_s
    assert join_timeout > hw.worker_arm_timeout_s + hw.worker_shutdown_timeout_s
    # The arm wait and the stall wait run one after the other in exec_event.
    assert (
        join_timeout
        > hw.worker_arm_timeout_s
        + DEFAULT_STALL_TIMEOUT_S
        + hw.worker_shutdown_timeout_s
    )
    # ... and still leaves the full teardown budget after those waits.
    assert join_timeout >= (
        hw.worker_arm_timeout_s
        + DEFAULT_STALL_TIMEOUT_S
        + hw.worker_shutdown_timeout_s
        + _MDA_TEARDOWN_TIMEOUT_S
    )


def test_engine_stall_timeouts_match_pool_default() -> None:
    """The engine and the worker service pass the stall guard as a literal;
    the shutdown join budget is derived from DEFAULT_STALL_TIMEOUT_S, so the
    two must agree."""
    import ast
    from pathlib import Path

    import pymmcore_gui.asi_z_stack.worker_pool as worker_pool_mod

    package_dir = Path(worker_pool_mod.__file__).parent
    literals: list[float] = []
    for name in ("engine.py", "camera_worker_service.py"):
        tree = ast.parse((package_dir / name).read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if not (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute)
                and node.func.attr == "iter_frames"
            ):
                continue
            for kw in node.keywords:
                if kw.arg != "stall_timeout_s":
                    continue
                if not isinstance(kw.value, ast.Constant):
                    continue
                value = kw.value.value
                assert isinstance(value, int | float)
                literals.append(float(value))
    assert literals, "no iter_frames(stall_timeout_s=<literal>) call found"
    assert set(literals) == {worker_pool_mod.DEFAULT_STALL_TIMEOUT_S}


def test_shutdown_continues_when_mda_join_times_out(caplog) -> None:  # type: ignore[no-untyped-def]
    import logging

    calls: list[str] = []
    thread = _FakeThread(calls, alive=True, stuck=True)
    with caplog.at_level(logging.WARNING, logger="pymmcore_gui"):
        _run_shutdown(
            _FakeCore(calls, mda_phase=RunState.ACQUIRING),
            calls,
            mda_thread=thread,
            service=_FakeService(calls),
            mda_cancel_timeout=0.05,
        )
    # Joined once (not again at the old position), then everything else ran.
    assert calls == _MDA_FIRST_ORDER
    assert thread.join_timeouts == [0.05]
    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert any("did not finish within" in r.getMessage() for r in errors)


def test_shutdown_without_thread_waits_for_runner_teardown(caplog) -> None:  # type: ignore[no-untyped-def]
    """With no thread handle the wait ends when the runner is IDLE, not when
    is_running() turns False (the start of FINISHING, before teardown_sequence
    has run); a runner stuck in FINISHING is reported at ERROR."""
    import logging

    calls: list[str] = []
    core = _FakeCore(
        calls,
        mda_phase=RunState.ACQUIRING,
        mda_after_cancel=RunState.FINISHING,
    )
    with caplog.at_level(logging.WARNING, logger="pymmcore_gui"):
        start = time.monotonic()
        _run_shutdown(
            core,
            calls,
            mda_thread=None,
            service=_FakeService(calls),
            mda_cancel_timeout=0.3,
        )
        elapsed = time.monotonic() - start
    assert elapsed >= 0.3
    assert not core.mda.is_running()
    errors = [r for r in caplog.records if r.levelno >= logging.ERROR]
    assert any("did not stop within" in r.getMessage() for r in errors)
    assert calls[0] == "mda.cancel"
    assert calls[1] == "service.shutdown"


def test_mda_phase_check_failure_takes_the_old_order(caplog) -> None:  # type: ignore[no-untyped-def]
    """If the runner's phase cannot be read, shutdown logs it and runs the
    steps in the old order."""
    import logging

    calls: list[str] = []
    core = _FakeCore(calls)

    class _Broken:
        @property
        def status(self) -> None:
            raise RuntimeError("boom")

        def cancel(self) -> None:
            calls.append("mda.cancel")

    core.mda = _Broken()  # type: ignore[assignment]
    with caplog.at_level(logging.WARNING, logger="pymmcore_gui"):
        _run_shutdown(core, calls, mda_thread=None, service=_FakeService(calls))
    assert calls == _NO_MDA_ORDER
    assert any("whether an MDA is running" in r.getMessage() for r in caplog.records)


def test_mda_state_check_import_failure_takes_the_old_order(caplog) -> None:  # type: ignore[no-untyped-def]
    """If ``RunState`` cannot be imported, shutdown logs it and runs the steps in
    the old order instead of raising before any step."""
    import logging
    import sys

    calls: list[str] = []
    with (
        caplog.at_level(logging.WARNING, logger="pymmcore_gui"),
        patch.dict(sys.modules, {"pymmcore_plus.mda": None}),
    ):
        _run_shutdown(
            _FakeCore(calls), calls, mda_thread=None, service=_FakeService(calls)
        )
    assert calls == _NO_MDA_ORDER
    assert any("whether an MDA is running" in r.getMessage() for r in caplog.records)


def test_real_runner_phase_contract() -> None:
    """Pin the two facts of the real ``MDARunner`` that ``_mda_is_running`` uses.

    Inside ``teardown_sequence`` the phase is FINISHING while ``is_running()`` is
    already False; and the phase is IDLE while the run's thread still waits for a
    save handler to flush. Nothing here needs a core or Micro-Manager.
    """
    import useq
    from pymmcore_plus.mda import MDARunner

    runner = MDARunner()
    in_teardown: list[tuple[RunState, bool]] = []
    flush_started = threading.Event()
    release = threading.Event()

    class _Engine:
        def setup_sequence(self, sequence: object) -> None:
            return None

        def setup_event(self, event: object) -> None:
            return None

        def exec_event(self, event: object) -> list[object]:
            return []

        def event_iterator(self, events: Iterable[object]) -> Iterator[object]:
            return iter(events)

        def teardown_event(self, event: object) -> None:
            return None

        def teardown_sequence(self, sequence: object) -> None:
            in_teardown.append((runner.status.phase, runner.is_running()))

    class _Handler:
        def frameReady(self, *args: object) -> None:
            return None

        def sequenceFinished(self, sequence: object) -> None:
            flush_started.set()
            release.wait()

    runner.set_engine(_Engine())  # type: ignore[arg-type]
    handler = _Handler()
    sequence = useq.MDASequence(axis_order="t", time_plan={"interval": 0, "loops": 1})
    thread = threading.Thread(
        target=lambda: runner.run(sequence, output=handler),  # type: ignore[arg-type]
        daemon=True,
    )
    thread.start()
    try:
        assert flush_started.wait(10.0)
        deadline = time.monotonic() + 10.0
        while runner.status.phase is not RunState.IDLE and time.monotonic() < deadline:
            time.sleep(0.01)
        assert in_teardown == [(RunState.FINISHING, False)]
        assert runner.status.phase is RunState.IDLE
        assert thread.is_alive()
    finally:
        release.set()
        thread.join(10.0)
    assert not thread.is_alive()
