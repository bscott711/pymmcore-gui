"""Unit tests for the PLogic-triggered ASI SPIM MDA engines.

These exercise the event/frame bookkeeping shared by
:class:`~pymmcore_gui.asi_z_stack.engine.ASISPIMEngine` (galvo, scanning) and
:class:`~pymmcore_gui.asi_z_stack.engine.ASIStationaryTriggerEngine` (galvo
as trigger master, both galvo and piezo held stationary) against a mocked
core and a mocked :class:`~pymmcore_gui.asi_z_stack.worker_pool.CameraWorkerPool`,
so no ASI hardware, PVCAM camera, or subprocess is required. ``exec_event``
sources frames entirely from the worker pool (see
:mod:`~pymmcore_gui.asi_z_stack.worker_pool`), so these tests mock that pool
rather than the old direct ``core.startSequenceAcquisition``/
``popNextImageAndMD`` circular-buffer draining.
"""

from __future__ import annotations

import json
import logging
import math
import time
from typing import TYPE_CHECKING, Any, cast
from unittest.mock import MagicMock, call

import numpy as np
import pytest
import useq
from useq._mda_event import Channel as EventChannel

from pymmcore_gui._settings import SliceCalibrationV1, SpimTimingSettingsV1
from pymmcore_gui.asi_z_stack import engine as engine_module
from pymmcore_gui.asi_z_stack.camera_handoff import CameraHandoffSnapshot
from pymmcore_gui.asi_z_stack.common import HardwareConstants
from pymmcore_gui.asi_z_stack.engine import (
    ASISPIMEngine,
    ASIStationaryTriggerEngine,
    _ASITriggerEngineBase,
    _VolumeRecord,
)
from pymmcore_gui.asi_z_stack.slice_calibration import (
    UNKNOWN_SLICE_METHOD,
    is_nominal,
    slice_calibration,
    slice_slope_um_per_deg,
)
from pymmcore_gui.asi_z_stack.spim_timing import compute_slice_timing
from pymmcore_gui.asi_z_stack.worker_pool import WorkerDiedError

if TYPE_CHECKING:
    from collections.abc import Generator

    from pymmcore_plus.metadata import FrameMetaV1

    from pymmcore_gui._settings import Settings


def _make_engine(
    n_cameras: int,
    n_slices: int,
    engine_cls: type[_ASITriggerEngineBase] = ASISPIMEngine,
) -> tuple[MagicMock, _ASITriggerEngineBase, MagicMock]:
    """Build an engine with a mocked core and a mocked, pre-armed worker pool.

    Stands in for what :meth:`_ASITriggerEngineBase._handoff_to_workers`
    would otherwise set up against real hardware -- these tests exercise
    ``exec_event``'s frame/index bookkeeping and cancellation/error handling
    directly, not the handoff itself (covered separately by real-hardware
    bench verification).

    Returns
    -------
    tuple[MagicMock, _ASITriggerEngineBase, MagicMock]
        ``(core, engine, worker_pool)`` -- ``worker_pool`` is returned
        separately (not just ``engine._worker_pool``) so callers get a
        concretely-``MagicMock``-typed handle instead of the narrower
        ``CameraWorkerPool | None`` the engine attribute is typed as.
    """
    core = MagicMock()
    core.getAutoShutter.return_value = True

    engine = engine_cls(core, HardwareConstants())
    engine._num_slices = n_slices
    engine._exposure_ms = 10.0
    engine._pixel_size_um = 0.5

    camera_labels = tuple(f"cam{i}" for i in range(n_cameras))
    engine._snapshot = CameraHandoffSnapshot(
        n_cameras=n_cameras,
        camera_labels=camera_labels,
        core_camera_role="MultiCam" if n_cameras > 1 else camera_labels[0],
        image_width=2,
        image_height=2,
        bytes_per_pixel=2,
        n_components=1,
    )
    pool = MagicMock()
    engine._worker_pool = pool
    return core, engine, pool


def _queue_frames(pool: MagicMock, entries: list[tuple[str, int]]) -> None:
    """Arm the mock worker pool's ``iter_frames`` to yield one frame per entry.

    Parameters
    ----------
    pool : MagicMock
        The engine's mocked ``_worker_pool``.
    entries : list[tuple[str, int]]
        ``(camera_label, slice_idx)`` pairs, in arrival order.
    """
    frames: list[tuple[str, int, np.ndarray, dict[str, object], int]] = [
        (label, slice_idx, np.zeros((2, 2), dtype=np.uint16), {}, 0)
        for label, slice_idx in entries
    ]
    pool.iter_frames.return_value = iter(frames)


def test_exec_event_tags_dual_camera_slices() -> None:
    """Each (camera, slice) frame gets a unique cam + z index and camera_device."""
    core, engine, pool = _make_engine(n_cameras=2, n_slices=3)
    # Interleaved arrival: slice0 cam0, slice0 cam1, slice1 cam0, ...
    _queue_frames(
        pool,
        [("cam0", 0), ("cam1", 0), ("cam0", 1), ("cam1", 1), ("cam0", 2), ("cam1", 2)],
    )

    event = useq.MDAEvent(index={"t": 0})
    payloads = list(engine.exec_event(event))

    assert len(payloads) == 6
    seen = {
        (meta["camera_device"], sub.index["cam"], sub.index["z"])
        for _img, sub, meta in payloads
    }
    assert seen == {
        ("cam0", 0, 0),
        ("cam0", 0, 1),
        ("cam0", 0, 2),
        ("cam1", 1, 0),
        ("cam1", 1, 1),
        ("cam1", 1, 2),
    }
    # the base index is preserved on every frame
    assert all(sub.index["t"] == 0 for _img, sub, _meta in payloads)

    # every camera worker is armed once, for the true per-camera slice count
    pool.arm_all.assert_called_once_with(
        3, armed_timeout=engine.hw.worker_arm_timeout_s
    )
    core.setProperty.assert_any_call("Scanner:AB:33", "SPIMState", "Running")


def test_exec_event_single_camera_has_no_cam_index() -> None:
    """Single-camera frames carry z but no cam axis, and the right camera_device."""
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=4)
    _queue_frames(pool, [("cam0", 0), ("cam0", 1), ("cam0", 2), ("cam0", 3)])

    payloads = list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    assert [sub.index["z"] for _img, sub, _meta in payloads] == [0, 1, 2, 3]
    assert all("cam" not in sub.index for _img, sub, _meta in payloads)
    assert all(meta["camera_device"] == "cam0" for _img, _sub, meta in payloads)


def test_exec_event_cancel_stops_workers() -> None:
    """A generator ``send("cancel")`` stops both workers and ends the stack early.

    Regression test: the old implementation streamed frames straight off a
    shared circular buffer and never read the value sent into it, so MDA
    cancellation was silently ignored mid-stack.
    """
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=5)
    _queue_frames(pool, [("cam0", i) for i in range(5)])

    # exec_event's declared return type matches the base class's Iterable
    # protocol, but it's actually implemented as a generator -- cast so the
    # test can use send()/next() on it directly.
    gen = cast(
        "Generator[tuple[np.ndarray, useq.MDAEvent, FrameMetaV1], str | None, None]",
        engine.exec_event(useq.MDAEvent(index={"t": 0})),
    )
    first = next(gen)
    assert first[1].index["z"] == 0

    with pytest.raises(StopIteration):
        gen.send("cancel")

    pool.stop_and_drain.assert_called_once()


def test_exec_event_worker_died_stops_survivor_and_reraises() -> None:
    """A ``WorkerDiedError`` from the pool stops the survivor and propagates.

    This is the containment behavior the worker-process redesign exists for:
    a native crash in one camera's worker must not silently hang or corrupt
    the run -- it surfaces as a distinct, catchable error.
    """
    _core, engine, pool = _make_engine(n_cameras=2, n_slices=3)
    pool.iter_frames.side_effect = WorkerDiedError("cam0", -1073740791)

    with pytest.raises(WorkerDiedError):
        list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    pool.stop_and_drain.assert_called_once()


def test_event_iterator_collapses_z_stack() -> None:
    """A pure z-stack collapses to a single event (the first slice)."""
    _core, engine, _pool = _make_engine(n_cameras=1, n_slices=3)
    events = [useq.MDAEvent(index={"z": i}) for i in range(3)]

    out = list(engine.event_iterator(iter(events)))

    assert len(out) == 1
    assert out[0].index["z"] == 0


def test_event_iterator_one_event_per_channel() -> None:
    """z+channel sequences emit one stack event per channel, all at z==0."""
    _core, engine, _pool = _make_engine(n_cameras=2, n_slices=3)
    events = [useq.MDAEvent(index={"c": c, "z": z}) for c in range(2) for z in range(3)]

    out = list(engine.event_iterator(iter(events)))

    assert len(out) == 2
    assert all(e.index["z"] == 0 for e in out)


def test_event_iterator_passthrough_without_z() -> None:
    """Sequences without a z axis pass through unchanged."""
    _core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    events = [useq.MDAEvent(index={"t": t}) for t in range(2)]

    out = list(engine.event_iterator(iter(events)))

    assert len(out) == 2


def test_stationary_engine_triggers_galvo_not_piezo() -> None:
    """ASIStationaryTriggerEngine triggers the galvo, same as ASISPIMEngine.

    Per ASI's own reference plugin (ASIdiSPIM's ControllerUtils.java), the
    piezo's SPIMState is only ever set to "Armed" (during setup_sequence,
    not exercised by this mocked-core exec_event test) -- the device that
    actually receives SPIMState="Running" to trigger a stack is always the
    galvo/scanner, confirmed independently on the bench (the piezo's
    SPIMState property has no "Running" value at all;
    getAllowedPropertyValues returned only ('Armed', 'Idle')). So
    ASIStationaryTriggerEngine's exec_event behavior is deliberately
    identical to ASISPIMEngine's here -- this is a regression check that the
    class is wired correctly, not a test of unique behavior.
    """
    core, engine, pool = _make_engine(
        n_cameras=1, n_slices=2, engine_cls=ASIStationaryTriggerEngine
    )
    _queue_frames(pool, [("cam0", 0), ("cam0", 1)])

    list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    core.setProperty.assert_any_call("Scanner:AB:33", "SPIMState", "Running")
    assert ("PiezoStage:P:34", "SPIMState", "Running") not in [
        call.args for call in core.setProperty.call_args_list
    ]


@pytest.mark.parametrize("engine_cls", [ASISPIMEngine, ASIStationaryTriggerEngine])
def test_setup_event_never_moves_focus_device(
    engine_cls: type[_ASITriggerEngineBase],
) -> None:
    """``setup_event`` must never call ``core.setZPosition`` for these engines.

    Regression test for the actual mis-centered-stack bug: ``event_iterator``
    collapses a whole z-stack down to its z-index-0 sub-event, and the stock
    ``MDAEngine.setup_single_event`` calls ``_set_event_z`` (->
    ``mmcore.setZPosition``) whenever that sub-event's ``z_pos`` is not
    ``None``. Since z-index 0 resolves to the *bottom* of the range for the
    default ``go_up=True`` direction, this physically pre-moved the piezo --
    this rig's Core-Focus device -- by ``-range/2`` before the galvo's own
    independent ``+/-range/2`` sweep (always centered on wherever the focus
    device is at trigger time) ran on top of it -- landing the user's actual
    pre-acquisition focus at the very last slice instead of the middle, and
    leaving the piezo parked away from where the user left it.
    ``_ASITriggerEngineBase._set_event_z`` is now a no-op specifically to
    prevent this; this test exercises the real ``setup_event`` dispatch path
    (not ``_set_event_z`` directly) so it fails if that dispatch ever changes.
    """
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=3, engine_cls=engine_cls)

    event = useq.MDAEvent(index={"t": 0, "z": 0}, z_pos=-50.0)
    engine.setup_event(event)

    core.setZPosition.assert_not_called()


@pytest.mark.parametrize("engine_cls", [ASISPIMEngine, ASIStationaryTriggerEngine])
def test_warn_if_piezo_moved(
    caplog: pytest.LogCaptureFixture,
    engine_cls: type[_ASITriggerEngineBase],
) -> None:
    """``_warn_if_piezo_moved`` only logs when the piezo's position changed.

    Defensive check for this class of bug: with ``_set_event_z`` now a
    no-op, nothing in these engines should ever move the piezo. If it moves
    anyway (e.g. an ASI-firmware auto-home side effect of the galvo's
    ``SPIMState`` going to ``"Running"``), this should surface as a warning
    instead of silently trusting the hardware.
    """
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=3, engine_cls=engine_cls)
    core.getLoadedDevices.return_value = ["PiezoStage:P:34", "Scanner:AB:33"]

    core.getPosition.return_value = 10.0
    engine._snapshot_piezo_position()
    with caplog.at_level(logging.WARNING):
        engine._warn_if_piezo_moved()
    assert not caplog.records

    core.getPosition.return_value = 10.0
    engine._snapshot_piezo_position()
    core.getPosition.return_value = 15.0
    with caplog.at_level(logging.WARNING):
        engine._warn_if_piezo_moved()
    assert len(caplog.records) == 1
    assert "10.000" in caplog.records[0].message
    assert "15.000" in caplog.records[0].message


@pytest.mark.parametrize("engine_cls", [ASISPIMEngine, ASIStationaryTriggerEngine])
def test_setup_event_never_calls_set_exposure(
    engine_cls: type[_ASITriggerEngineBase],
) -> None:
    """``setup_event`` must never call ``core.setExposure``, but still switches channel.

    Regression test for the spurious "Failed to set exposure" warning seen
    in production logs: the inherited ``MDAEngine.setup_single_event`` calls
    ``mmcore.setExposure(event.exposure)`` unconditionally whenever
    ``event.exposure`` is set, which fails on every event once
    ``_handoff_to_workers`` has released every physical camera -- this
    engine bakes exposure into the PLogic pulse width instead, so the call
    is never useful here. ``_ASITriggerEngineBase.setup_single_event`` drops
    that call but must still perform the real channel-switch
    (``_set_event_channel`` -> ``core.setConfig``).
    """
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=3, engine_cls=engine_cls)
    event = useq.MDAEvent(
        index={"t": 0, "z": 0},
        channel=EventChannel(config="488nm", group="Lasers"),
        exposure=25.0,
    )

    engine.setup_event(event)

    core.setExposure.assert_not_called()
    core.setConfig.assert_called_once_with("Lasers", "488nm")


def test_exec_event_timeout_stops_workers_and_reraises() -> None:
    """A ``TimeoutError`` from ``iter_frames`` (stall guard) still stops workers.

    Regression test for a gap in the old explicit stop_all()-on-error
    handling: only ``WorkerDiedError`` triggered a stop, so a plain
    ``TimeoutError`` (worker_pool.py's stall guard) or a worker's own
    ``ErrorMsg``-derived ``RuntimeError`` left the survivor running with no
    stop signal. ``exec_event`` now calls ``stop_and_drain()`` in a ``finally``
    block that covers every exit path.
    """
    _core, engine, pool = _make_engine(n_cameras=2, n_slices=3)
    pool.iter_frames.side_effect = TimeoutError(
        "no message from any camera worker for 5.0s"
    )

    with pytest.raises(TimeoutError):
        list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    pool.stop_and_drain.assert_called_once()


def test_exec_event_zero_frame_stall_names_the_timing() -> None:
    """No frame from any camera: the error says what timing triggered it."""
    _core, engine, pool = _make_engine(n_cameras=2, n_slices=3)
    assert isinstance(engine, ASISPIMEngine)
    engine._applied_timing = compute_slice_timing("all_rows", 10.0, 4.04, 0.25)
    pool.iter_frames.side_effect = TimeoutError("no frame for 5.0s")

    with pytest.raises(TimeoutError) as info:
        list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    message = str(info.value)
    assert message.startswith("no frame for 5.0s")
    assert "no trigger reached them" in message
    assert "PLogic BNC1" in message
    assert "all_rows: settle 0.25" in message


def test_exec_event_partial_stall_keeps_original_error() -> None:
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=3)

    def frames() -> Generator[tuple[str, int, np.ndarray, dict, int], None, None]:
        yield "cam0", 0, np.zeros((2, 2), dtype=np.uint16), {}, 2
        raise TimeoutError("no frame for 5.0s")

    pool.iter_frames.return_value = frames()

    with pytest.raises(TimeoutError, match=r"^no frame for 5\.0s$"):
        list(engine.exec_event(useq.MDAEvent(index={"t": 0})))


def test_exec_event_generator_close_stops_workers() -> None:
    """Abandoning ``exec_event`` mid-iteration (``GeneratorExit``) still stops workers.

    This is the actual mechanism behind the production deadlock: if
    ``exec_event``'s generator is closed/garbage-collected before being
    fully drained (e.g. the runner's own iteration is abandoned by an
    exception elsewhere), the interpreter throws ``GeneratorExit`` at the
    generator's current ``yield``. The old code only called ``stop_all()``
    from the ``"cancel"`` branch and the ``WorkerDiedError`` handler, so an
    abandoned generator left workers blocked forever in
    ``camera_worker._wait_for_free_slot``, waiting for a ``SlotFreeCmd``/
    ``StopCmd`` that would never come. The ``finally`` block now covers
    this path too.
    """
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=3)
    _queue_frames(pool, [("cam0", 0), ("cam0", 1), ("cam0", 2)])

    gen = cast(
        "Generator[tuple[np.ndarray, useq.MDAEvent, FrameMetaV1], str | None, None]",
        engine.exec_event(useq.MDAEvent(index={"t": 0})),
    )
    next(gen)
    gen.close()

    pool.stop_and_drain.assert_called_once()


def test_exec_event_normal_completion_also_stops_workers() -> None:
    """Ordinary, uncancelled completion also calls ``stop_and_drain()`` exactly once.

    New (safe, intentional) side effect of moving ``stop_all()`` into a
    ``finally`` block: it now fires on every exit path, including normal
    completion, where it previously never fired at all. Harmless -- workers
    are already idle by the time ``iter_frames`` naturally exhausts, so the
    extra ``StopCmd`` lands on an idle worker as a guarded no-op -- but
    locked in here as a named test so it isn't mistaken for a regression by
    a future reader.
    """
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    _queue_frames(pool, [("cam0", 0), ("cam0", 1)])

    list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    pool.stop_and_drain.assert_called_once()


def test_reset_channel_config_cache_clears_last_config() -> None:
    """``_reset_channel_config_cache`` unconditionally clears the cache.

    Direct unit test of the helper both ``setup_sequence`` overrides call --
    see :func:`test_setup_sequence_resets_channel_config_cache` for the
    end-to-end regression test that it's actually wired in.
    """
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    core._last_config = ("Lasers", "488nm")

    engine._reset_channel_config_cache()

    assert core._last_config == ("", "")


@pytest.mark.parametrize("engine_cls", [ASISPIMEngine, ASIStationaryTriggerEngine])
def test_setup_sequence_resets_channel_config_cache(
    monkeypatch: pytest.MonkeyPatch,
    engine_cls: type[_ASITriggerEngineBase],
) -> None:
    """``setup_sequence`` must invalidate a stale ``core._last_config``.

    Regression test for the wrong-laser bug: both ``ASISPIMEngine`` and
    ``ASIStationaryTriggerEngine.setup_sequence`` completely override the
    stock ``MDAEngine.setup_sequence`` (rather than calling ``super()``), so
    they must replicate its ``core._last_config = ("", "")`` reset
    themselves. Without it, ``_set_event_channel`` can wrongly treat the
    sequence's first channel as "already configured" (because it happens to
    match whatever config was last actually applied, e.g. from Live/Snap or
    the previous MDA run) and skip calling ``mmc.setConfig(...)`` for it --
    silently leaving that channel's whole z-stack running under whatever raw
    PLogic wiring was left over from setup instead of its own selected laser.

    Heavy hardware/network side effects (``configure_plogic_for_dual_nrt_pulses``,
    ``set_plogic_evaluation_clock``, ``log_plogic_trigger_chain_state``,
    ``summary_metadata``) are stubbed out -- they talk to PLogic's own
    process-global ``CMMCorePlus`` singleton (a separate concern, unrelated to
    the cache-reset behavior under test here) rather than the mocked ``core``.
    """
    monkeypatch.setattr(
        engine_module, "configure_plogic_for_dual_nrt_pulses", MagicMock()
    )
    monkeypatch.setattr(engine_module, "set_plogic_evaluation_clock", MagicMock())
    monkeypatch.setattr(engine_module, "log_plogic_trigger_chain_state", MagicMock())
    monkeypatch.setattr(engine_module, "summary_metadata", MagicMock(return_value=None))

    core, engine, _pool = _make_engine(n_cameras=1, n_slices=3, engine_cls=engine_cls)
    # Simulate a stale cache left over from a prior Live/Snap selection or MDA
    # run that happens to match this sequence's first (and only) channel.
    core._last_config = ("Lasers", "488nm")
    core.getExposure.return_value = 10.0
    # Real ints, not MagicMocks -- _warn_if_circular_buffer_too_small does
    # arithmetic/comparisons on these.
    core.getImageWidth.return_value = 2
    core.getImageHeight.return_value = 2
    core.getBytesPerPixel.return_value = 2

    sequence = useq.MDASequence(
        channels=(useq.Channel(config="488nm", group="Lasers", exposure=10.0),)
    )
    engine.setup_sequence(sequence)

    assert core._last_config == ("", "")


# --- Z Stack mode -> galvo sweep offset/amplitude ---


def _setup_spim_engine(
    monkeypatch: pytest.MonkeyPatch, focus_um: float = 0.0
) -> tuple[MagicMock, ASISPIMEngine]:
    """ASISPIMEngine with PLogic side effects stubbed and a readable galvo core."""
    monkeypatch.setattr(
        engine_module, "configure_plogic_for_dual_nrt_pulses", MagicMock()
    )
    monkeypatch.setattr(engine_module, "set_plogic_evaluation_clock", MagicMock())
    monkeypatch.setattr(engine_module, "summary_metadata", MagicMock(return_value=None))
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    core.getExposure.return_value = 10.0
    core.getImageWidth.return_value = 2
    core.getImageHeight.return_value = 2
    core.getBytesPerPixel.return_value = 2
    core.getZPosition.return_value = focus_um
    core.getProperty.return_value = "0.1234"
    core.hasPropertyLimits.return_value = False
    return core, cast("ASISPIMEngine", engine)


def _galvo_value(core: MagicMock, prop: str) -> float:
    values = [
        c.args[2]
        for c in core.setProperty.call_args_list
        if c.args[:2] == ("Scanner:AB:33", prop)
    ]
    return float(values[-1])


@pytest.mark.parametrize(
    ("z_plan", "focus", "offset_um", "amplitude_um"),
    [
        (useq.ZRangeAround(range=10, step=1), 0.0, 0.0, 10.0),
        (useq.ZAboveBelow(above=10, below=0, step=1), 0.0, 5.0, 10.0),
        (useq.ZAboveBelow(above=0, below=10, step=1), 0.0, -5.0, 10.0),
        (useq.ZTopBottom(top=110, bottom=100, step=1), 100.0, 5.0, 10.0),
        (useq.ZRangeAround(range=10, step=1, go_up=False), 0.0, 0.0, -10.0),
    ],
)
def test_setup_sequence_honors_z_stack_mode(
    monkeypatch: pytest.MonkeyPatch,
    z_plan: useq.ZPlan,
    focus: float,
    offset_um: float,
    amplitude_um: float,
) -> None:
    """Each Z Stack mode sets its own galvo sweep center/direction, not always 0.

    The sweep is placed relative to the galvo offset Live sits at (0.1234 deg
    here), so slice i images the Live plane + z[i] in every mode.
    """
    core, engine = _setup_spim_engine(monkeypatch, focus_um=focus)
    engine.setup_sequence(useq.MDASequence(z_plan=z_plan))

    slope = slice_slope_um_per_deg()
    assert _galvo_value(core, "SingleAxisYOffset(deg)") == pytest.approx(
        0.1234 + offset_um / slope, abs=1e-4
    )
    assert _galvo_value(core, "SingleAxisYAmplitude(deg)") == pytest.approx(
        amplitude_um / slope, abs=1e-4
    )


def test_teardown_restores_galvo_sweep(monkeypatch: pytest.MonkeyPatch) -> None:
    """Live/Snap after an MDA must see the galvo exactly as before it.

    Not just the sweep center: the amplitude was left at the run's 0.3 deg on
    the bench after the user had set it to 0.
    """
    core, engine = _setup_spim_engine(monkeypatch)
    monkeypatch.setattr(engine_module.time, "sleep", lambda _s: None)
    monkeypatch.setattr(engine, "_reclaim_from_workers", MagicMock())
    core.getLoadedDevices.return_value = ["Scanner:AB:33"]
    live = {
        "SingleAxisYOffset(deg)": "0.1234",
        "SingleAxisYAmplitude(deg)": "0.0000",
        "SingleAxisXOffset(deg)": "0.0100",
        "SingleAxisXAmplitude(deg)": "0.0200",
    }
    core.getProperty.side_effect = lambda dev, prop: live.get(prop, "0.1234")
    seq = useq.MDASequence(z_plan=useq.ZAboveBelow(above=10, below=0, step=1))

    engine.setup_sequence(seq)
    assert _galvo_value(core, "SingleAxisYAmplitude(deg)") != 0.0
    engine.teardown_sequence(seq)

    for prop, value in live.items():
        assert _galvo_value(core, prop) == pytest.approx(float(value))


def test_stationary_teardown_restores_galvo_sweep(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    for name in (
        "configure_plogic_for_dual_nrt_pulses",
        "log_plogic_trigger_chain_state",
        "summary_metadata",
    ):
        monkeypatch.setattr(engine_module, name, MagicMock())
    monkeypatch.setattr(engine_module.time, "sleep", lambda _s: None)
    core, engine, _pool = _make_engine(
        n_cameras=1, n_slices=1, engine_cls=ASIStationaryTriggerEngine
    )
    monkeypatch.setattr(engine, "_reclaim_from_workers", MagicMock())
    core.getLoadedDevices.return_value = ["Scanner:AB:33"]
    core.getProperty.return_value = "0.1234"
    core.getExposure.return_value = 10.0
    core.getImageWidth.return_value = 2
    core.getImageHeight.return_value = 2
    core.getBytesPerPixel.return_value = 2

    engine.setup_sequence(useq.MDASequence())
    engine.teardown_sequence(useq.MDASequence())

    assert _galvo_value(core, "SingleAxisYOffset(deg)") == pytest.approx(0.1234)
    assert _galvo_value(core, "SingleAxisYAmplitude(deg)") == pytest.approx(0.1234)


def _setup_stationary_engine(
    monkeypatch: pytest.MonkeyPatch,
) -> tuple[MagicMock, ASIStationaryTriggerEngine]:
    """Stationary engine with PLogic stubbed and a core whose galvo reads back."""
    for name in (
        "configure_plogic_for_dual_nrt_pulses",
        "log_plogic_trigger_chain_state",
        "summary_metadata",
    ):
        monkeypatch.setattr(engine_module, name, MagicMock())
    monkeypatch.setattr(engine_module.time, "sleep", lambda _s: None)
    core, engine, _pool = _make_engine(
        n_cameras=1, n_slices=1, engine_cls=ASIStationaryTriggerEngine
    )
    monkeypatch.setattr(engine, "_reclaim_from_workers", MagicMock())
    core.getLoadedDevices.return_value = ["Scanner:AB:33"]
    core.getProperty.return_value = "0.1234"
    core.getGalvoPosition.return_value = (0.05, 0.0)
    core.getExposure.return_value = 10.0
    core.getImageWidth.return_value = 2
    core.getImageHeight.return_value = 2
    core.getBytesPerPixel.return_value = 2
    return core, cast("ASIStationaryTriggerEngine", engine)


def _call_index(core: MagicMock, name: str, *args: object) -> int:
    """Index of the last ``core.<name>(*args)`` call in ``core.mock_calls``."""
    matches = [
        i for i, c in enumerate(core.mock_calls) if c == getattr(call, name)(*args)
    ]
    assert matches, f"no {name}{args} call recorded"
    return matches[-1]


def test_stationary_setup_holds_galvo_at_live_offset(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The stationary hold uses the Live offset, not a hard-coded 0.0."""
    core, engine = _setup_stationary_engine(monkeypatch)

    engine.setup_sequence(useq.MDASequence())

    assert _galvo_value(core, "SingleAxisYOffset(deg)") == pytest.approx(0.1234)
    core.setGalvoPosition.assert_not_called()


def test_stationary_teardown_returns_mirror_to_live_offset(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    core, engine = _setup_stationary_engine(monkeypatch)

    engine.setup_sequence(useq.MDASequence())
    engine.teardown_sequence(useq.MDASequence())

    core.setGalvoPosition.assert_called_once_with("Scanner:AB:33", 0.05, 0.1234)
    move = _call_index(core, "setGalvoPosition", "Scanner:AB:33", 0.05, 0.1234)
    idle = _call_index(core, "setProperty", "Scanner:AB:33", "SPIMState", "Idle")
    restore = _call_index(
        core, "setProperty", "Scanner:AB:33", "SingleAxisYOffset(deg)", "0.1234"
    )
    assert idle < move
    assert restore < move


def test_spim_teardown_returns_mirror_to_live_offset(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    core, engine = _setup_spim_engine(monkeypatch)
    monkeypatch.setattr(engine_module.time, "sleep", lambda _s: None)
    monkeypatch.setattr(engine, "_reclaim_from_workers", MagicMock())
    core.getLoadedDevices.return_value = ["Scanner:AB:33"]
    core.getGalvoPosition.return_value = (0.05, 0.3)
    seq = useq.MDASequence(z_plan=useq.ZAboveBelow(above=10, below=0, step=1))

    engine.setup_sequence(seq)
    core.setGalvoPosition.assert_not_called()
    engine.teardown_sequence(seq)

    core.setGalvoPosition.assert_called_once_with("Scanner:AB:33", 0.05, 0.1234)
    move = _call_index(core, "setGalvoPosition", "Scanner:AB:33", 0.05, 0.1234)
    idle = _call_index(core, "setProperty", "Scanner:AB:33", "SPIMState", "Idle")
    restore = _call_index(
        core, "setProperty", "Scanner:AB:33", "SingleAxisYOffset(deg)", "0.1234"
    )
    assert idle < move
    assert restore < move


def _junk_live_offset(_dev: str, prop: str) -> str:
    """Only the Live slice offset is unreadable; everything else reads 0.1234."""
    return "junk" if prop == "SingleAxisYOffset(deg)" else "0.1234"


def test_stationary_teardown_unreadable_live_offset_skips_move(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    core, engine = _setup_stationary_engine(monkeypatch)
    core.getProperty.side_effect = _junk_live_offset

    engine.setup_sequence(useq.MDASequence())
    engine.teardown_sequence(useq.MDASequence())

    core.setGalvoPosition.assert_not_called()


def test_spim_teardown_unreadable_live_offset_skips_move(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    core, engine = _setup_spim_engine(monkeypatch)
    monkeypatch.setattr(engine_module.time, "sleep", lambda _s: None)
    monkeypatch.setattr(engine, "_reclaim_from_workers", MagicMock())
    core.getLoadedDevices.return_value = ["Scanner:AB:33"]
    core.getProperty.side_effect = _junk_live_offset

    engine.setup_sequence(useq.MDASequence())
    engine.teardown_sequence(useq.MDASequence())

    core.setGalvoPosition.assert_not_called()


def test_setup_sequence_rejects_unreachable_top_bottom(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A Top/Bottom range beyond the galvo's limits fails before any hardware call."""
    core, engine = _setup_spim_engine(monkeypatch, focus_um=0.0)
    core.hasPropertyLimits.return_value = True
    core.getPropertyLowerLimit.return_value = -1.0
    core.getPropertyUpperLimit.return_value = 1.0
    seq = useq.MDASequence(z_plan=useq.ZTopBottom(top=500, bottom=490, step=1))

    with pytest.raises(ValueError, match="outside the galvo's reach"):
        engine.setup_sequence(seq)
    core.setProperty.assert_not_called()


# --- slice slope: one persisted setting, read once per run ---

MEASURED_SLOPE = 90.73

_RECORD_KEYS = {
    "format",
    "galvo_label",
    "slope_um_per_deg",
    "slope_uncertainty_um_per_deg",
    "slope_method",
    "slope_measured_at",
    "amplitude_deg",
    "offset_deg",
    "live_offset_deg",
    "nominal_step_um",
    "num_slices",
    "stationary",
}


def _unreachable_top_bottom() -> useq.MDASequence:
    return useq.MDASequence(z_plan=useq.ZTopBottom(top=500, bottom=490, step=1))


def test_default_slope_writes_the_unchanged_card_values(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """With default settings a 30 um range is 0.3 deg: the nominal 100 um/deg."""
    core, engine = _setup_spim_engine(monkeypatch)
    engine.setup_sequence(useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1)))

    writes = {
        c.args[1]: c.args[2]
        for c in core.setProperty.call_args_list
        if c.args[0] == "Scanner:AB:33"
    }
    assert writes["SingleAxisYAmplitude(deg)"] == "0.3000"
    assert writes["SingleAxisYOffset(deg)"] == "0.1234"
    assert slice_calibration().method == "nominal, never measured"
    assert is_nominal()


def test_the_default_slope_still_names_microns_in_the_reach_error(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    core, engine = _setup_spim_engine(monkeypatch)
    core.hasPropertyLimits.return_value = True
    core.getPropertyLowerLimit.return_value = -1.0
    core.getPropertyUpperLimit.return_value = 1.0

    with pytest.raises(ValueError, match="outside the galvo's reach") as err:
        engine.setup_sequence(_unreachable_top_bottom())
    # the galvo covers (lo - live) * 100 um; live is 0.1234 deg
    assert f"{(-1.0 - 0.1234) * 100.0:+.2f}" in str(err.value)


def test_engine_follows_the_slope_setting(
    monkeypatch: pytest.MonkeyPatch, settings: Settings
) -> None:
    """The amplitude, the reach error and the record all use the stored slope."""
    settings.galvo.slice_calibration.slope_um_per_deg = MEASURED_SLOPE
    core, engine = _setup_spim_engine(monkeypatch)

    engine.setup_sequence(useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1)))
    assert _galvo_value(core, "SingleAxisYAmplitude(deg)") == pytest.approx(
        30 / MEASURED_SLOPE, abs=1e-4
    )
    assert f"{30 / MEASURED_SLOPE:.4f}" == "0.3307"
    assert engine._galvo_record is not None
    assert engine._galvo_record["slope_um_per_deg"] == MEASURED_SLOPE

    core.setProperty.reset_mock()
    core.hasPropertyLimits.return_value = True
    core.getPropertyLowerLimit.return_value = -1.0
    core.getPropertyUpperLimit.return_value = 1.0
    with pytest.raises(ValueError, match="outside the galvo's reach") as err:
        engine.setup_sequence(_unreachable_top_bottom())
    msg = str(err.value)
    assert f"{(-1.0 - 0.1234) * MEASURED_SLOPE:+.2f}" in msg
    assert f"{(1.0 - 0.1234) * MEASURED_SLOPE:+.2f}" in msg
    assert f"{(-1.0 - 0.1234) * 100.0:+.2f}" not in msg


def _measured_cal(**kw: Any) -> SliceCalibrationV1:
    fields: dict[str, Any] = {
        "slope_um_per_deg": MEASURED_SLOPE,
        "uncertainty_um_per_deg": 0.4,
        "measured_at": "2026-12-01T10:00:00+00:00",
        "method": "bead stack",
    }
    fields.update(kw)
    return SliceCalibrationV1(**fields)


def test_one_slope_per_run(monkeypatch: pytest.MonkeyPatch, settings: Settings) -> None:
    """The record is read once in setup_sequence; a later change is not recorded."""
    settings.galvo.slice_calibration = _measured_cal()
    core, engine = _setup_spim_engine(monkeypatch)
    summary: dict[str, Any] = {}
    monkeypatch.setattr(
        engine_module, "summary_metadata", MagicMock(return_value=summary)
    )
    reads = MagicMock(side_effect=[_measured_cal(), SliceCalibrationV1()])
    monkeypatch.setattr(engine_module, "slice_calibration", reads)

    engine.setup_sequence(useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1)))

    assert reads.call_count == 1
    assert not hasattr(engine_module, "slice_slope_um_per_deg")  # no second read
    assert _galvo_value(core, "SingleAxisYAmplitude(deg)") == pytest.approx(
        30 / MEASURED_SLOPE, abs=1e-4
    )
    assert summary["extra"]["galvo_scan"]["slope_um_per_deg"] == MEASURED_SLOPE

    # a change after the run started does not touch what that run recorded
    settings.galvo.slice_calibration.slope_um_per_deg = 50.0
    assert engine._galvo_record is not None
    assert engine._galvo_record["slope_um_per_deg"] == MEASURED_SLOPE
    assert summary["extra"]["galvo_scan"]["slope_um_per_deg"] == MEASURED_SLOPE


@pytest.mark.parametrize("engine_kind", ["spim", "stationary"])
def test_a_save_during_setup_cannot_split_slope_and_provenance(
    monkeypatch: pytest.MonkeyPatch, settings: Settings, engine_kind: str
) -> None:
    """A calibration saved right after the engine's read changes nothing of the run.

    The slope, the amplitude and the provenance all come from the one record
    read, so the record never pairs one save's slope with another's method.
    """
    settings.galvo.slice_calibration = _measured_cal()
    engine: _ASITriggerEngineBase
    if engine_kind == "spim":
        core, engine = _setup_spim_engine(monkeypatch)
    else:
        core, engine = _setup_stationary_engine(monkeypatch)

    def read_then_save() -> SliceCalibrationV1:
        cal = slice_calibration()
        settings.galvo.slice_calibration = SliceCalibrationV1()  # a reset lands
        return cal

    monkeypatch.setattr(engine_module, "slice_calibration", read_then_save)
    engine.setup_sequence(useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1)))

    record = engine._galvo_record
    assert record is not None
    assert record["slope_um_per_deg"] == MEASURED_SLOPE
    assert record["slope_method"] == "bead stack"
    assert record["slope_uncertainty_um_per_deg"] == 0.4
    if engine_kind == "spim":
        assert _galvo_value(core, "SingleAxisYAmplitude(deg)") == pytest.approx(
            30 / MEASURED_SLOPE, abs=1e-4
        )


def test_a_nan_live_offset_still_gives_a_strict_json_record(
    monkeypatch: pytest.MonkeyPatch, settings: Settings
) -> None:
    """Non-finite numbers are stored as None so the sidecar can still be written."""
    settings.galvo.slice_calibration = _measured_cal(uncertainty_um_per_deg=math.nan)
    core, engine = _setup_spim_engine(monkeypatch)
    core.getProperty.return_value = "nan"  # the card's Live offset reads NaN
    summary: dict[str, Any] = {}
    monkeypatch.setattr(
        engine_module, "summary_metadata", MagicMock(return_value=summary)
    )

    engine.setup_sequence(useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1)))

    record = summary["extra"]["galvo_scan"]
    assert set(record) == _RECORD_KEYS
    assert record["live_offset_deg"] is None
    assert record["offset_deg"] is None
    assert record["amplitude_deg"] == 0.3307
    assert record["slope_uncertainty_um_per_deg"] is None
    assert record["slope_method"] == "bead stack"
    json.dumps(record, allow_nan=False)


def test_galvo_record_keys_types_and_written_values(
    monkeypatch: pytest.MonkeyPatch, settings: Settings
) -> None:
    cal = settings.galvo.slice_calibration
    cal.slope_um_per_deg = MEASURED_SLOPE
    cal.uncertainty_um_per_deg = 0.4
    cal.measured_at = "2026-12-01T10:00:00+00:00"
    cal.method = "bead stack"
    core, engine = _setup_spim_engine(monkeypatch)
    summary: dict[str, Any] = {}
    monkeypatch.setattr(
        engine_module, "summary_metadata", MagicMock(return_value=summary)
    )

    engine.setup_sequence(
        useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1, go_up=False))
    )

    record = summary["extra"]["galvo_scan"]
    assert set(record) == _RECORD_KEYS
    assert record["format"] == 1
    assert record["galvo_label"] == "Scanner:AB:33"
    assert record["slope_um_per_deg"] == MEASURED_SLOPE
    assert record["slope_uncertainty_um_per_deg"] == 0.4
    assert record["slope_method"] == "bead stack"
    assert record["slope_measured_at"] == "2026-12-01T10:00:00+00:00"
    # the record holds exactly what was written to the card, after .4f
    amp = [
        c.args[2]
        for c in core.setProperty.call_args_list
        if c.args[:2] == ("Scanner:AB:33", "SingleAxisYAmplitude(deg)")
    ][-1]
    off = [
        c.args[2]
        for c in core.setProperty.call_args_list
        if c.args[:2] == ("Scanner:AB:33", "SingleAxisYOffset(deg)")
    ][-1]
    assert record["amplitude_deg"] == float(amp)
    assert record["offset_deg"] == float(off)
    assert record["amplitude_deg"] < 0  # go_up=False sweeps downward
    assert record["live_offset_deg"] == 0.1234
    assert record["nominal_step_um"] == -1.0
    assert record["num_slices"] == 31
    assert record["stationary"] is False
    for key, kind in (
        ("format", int),
        ("galvo_label", str),
        ("slope_um_per_deg", float),
        ("slope_method", str),
        ("slope_measured_at", str),
        ("amplitude_deg", float),
        ("offset_deg", float),
        ("live_offset_deg", float),
        ("nominal_step_um", float),
        ("num_slices", int),
        ("stationary", bool),
    ):
        assert isinstance(record[key], kind), key
    json.dumps(record)


def test_galvo_record_without_a_z_plan(monkeypatch: pytest.MonkeyPatch) -> None:
    _core, engine = _setup_spim_engine(monkeypatch)
    summary: dict[str, Any] = {}
    monkeypatch.setattr(
        engine_module, "summary_metadata", MagicMock(return_value=summary)
    )

    engine.setup_sequence(useq.MDASequence())

    record = summary["extra"]["galvo_scan"]
    assert record["amplitude_deg"] == 0.0
    assert record["offset_deg"] == 0.1234
    assert record["nominal_step_um"] == 0.0
    assert record["num_slices"] == 1
    assert record["slope_method"] == "nominal, never measured"
    assert record["slope_uncertainty_um_per_deg"] is None
    assert record["slope_measured_at"] == ""
    json.dumps(record)


def test_galvo_record_tolerates_a_missing_or_odd_summary(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _core, engine = _setup_spim_engine(monkeypatch)  # summary_metadata -> None
    assert engine.setup_sequence(useq.MDASequence()) is None
    assert engine._galvo_record is not None

    odd: dict[str, Any] = {"extra": 5}
    monkeypatch.setattr(engine_module, "summary_metadata", MagicMock(return_value=odd))
    assert engine.setup_sequence(useq.MDASequence()) is odd
    assert odd == {"extra": 5}

    keep: dict[str, Any] = {"extra": {"other": 1}}
    monkeypatch.setattr(engine_module, "summary_metadata", MagicMock(return_value=keep))
    engine.setup_sequence(useq.MDASequence())
    assert keep["extra"]["other"] == 1
    assert keep["extra"]["galvo_scan"]["format"] == 1


def test_a_failing_record_never_fails_the_acquisition(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    core, engine = _setup_spim_engine(monkeypatch)
    summary: dict[str, Any] = {}
    monkeypatch.setattr(
        engine_module, "summary_metadata", MagicMock(return_value=summary)
    )
    monkeypatch.setattr(
        engine_module, "_build_galvo_record", MagicMock(side_effect=ValueError("bad"))
    )
    with caplog.at_level(logging.WARNING, logger=engine_module.logger.name):
        engine.setup_sequence(
            useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1))
        )

    assert _galvo_value(core, "SingleAxisYAmplitude(deg)") == pytest.approx(0.3)
    assert "galvo_scan" not in summary.get("extra", {})
    assert engine._galvo_record is None
    assert any("galvo_scan record" in r.getMessage() for r in caplog.records)


def test_setup_sequence_resets_the_record_and_logs_the_slope(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    _core, engine = _setup_spim_engine(monkeypatch)
    engine._galvo_record = {"stale": True}
    with caplog.at_level(logging.INFO, logger=engine_module.logger.name):
        engine.setup_sequence(useq.MDASequence())
    assert engine._galvo_record is not None
    assert "stale" not in engine._galvo_record
    assert any(
        "slice slope 100.0000 um/deg" in r.getMessage()
        and "nominal, never measured" in r.getMessage()
        and "measured_at: never" in r.getMessage()
        for r in caplog.records
    )


def test_a_bad_stored_slope_is_recorded_as_nominal(
    monkeypatch: pytest.MonkeyPatch, settings: Settings
) -> None:
    settings.galvo.slice_calibration.slope_um_per_deg = 0.0
    settings.galvo.slice_calibration.method = "bead stack"
    settings.galvo.slice_calibration.measured_at = "2026-12-01"
    core, engine = _setup_spim_engine(monkeypatch)
    engine.setup_sequence(useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1)))

    assert _galvo_value(core, "SingleAxisYAmplitude(deg)") == pytest.approx(0.3)
    record = engine._galvo_record
    assert record is not None
    assert record["slope_um_per_deg"] == 100.0
    assert record["slope_method"] == "nominal, never measured"
    assert record["slope_measured_at"] == ""


def _slope_log_lines(caplog: pytest.LogCaptureFixture) -> list[str]:
    return [
        r.getMessage()
        for r in caplog.records
        if r.getMessage().startswith("Galvo slice slope ")
    ]


def test_a_bad_stored_slope_is_logged_as_nominal(
    monkeypatch: pytest.MonkeyPatch,
    settings: Settings,
    caplog: pytest.LogCaptureFixture,
) -> None:
    """The run log names the provenance of the slope used, not the stored one."""
    settings.galvo.slice_calibration = _measured_cal()
    settings.galvo.slice_calibration.slope_um_per_deg = 0.0
    _core, engine = _setup_spim_engine(monkeypatch)
    with caplog.at_level(logging.INFO, logger=engine_module.logger.name):
        engine.setup_sequence(
            useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1))
        )
    lines = _slope_log_lines(caplog)
    assert len(lines) == 1
    assert "100.0000 um/deg" in lines[0]
    assert "method: nominal, never measured;" in lines[0]
    assert "measured_at: never" in lines[0]
    assert "bead stack" not in lines[0]


@pytest.mark.parametrize("engine_kind", ["spim", "stationary"])
def test_a_slope_without_provenance_is_recorded_and_logged_as_unknown(
    monkeypatch: pytest.MonkeyPatch,
    settings: Settings,
    caplog: pytest.LogCaptureFixture,
    engine_kind: str,
) -> None:
    """A stored slope with the nominal method (a hand edit) is used, not nominal."""
    settings.galvo.slice_calibration = SliceCalibrationV1(
        slope_um_per_deg=MEASURED_SLOPE
    )
    engine: _ASITriggerEngineBase
    if engine_kind == "spim":
        _core, engine = _setup_spim_engine(monkeypatch)
    else:
        _core, engine = _setup_stationary_engine(monkeypatch)
    with caplog.at_level(logging.INFO, logger=engine_module.logger.name):
        engine.setup_sequence(
            useq.MDASequence(z_plan=useq.ZRangeAround(range=30, step=1))
        )
    record = engine._galvo_record
    assert record is not None
    assert record["slope_um_per_deg"] == MEASURED_SLOPE
    assert record["slope_method"] == UNKNOWN_SLICE_METHOD
    if engine_kind == "spim":
        lines = _slope_log_lines(caplog)
        assert len(lines) == 1
        assert f"method: {UNKNOWN_SLICE_METHOD};" in lines[0]


def test_stationary_engine_records_a_bad_stored_slope_as_nominal(
    monkeypatch: pytest.MonkeyPatch, settings: Settings
) -> None:
    settings.galvo.slice_calibration = _measured_cal(sample="beads")
    settings.galvo.slice_calibration.slope_um_per_deg = 0.0
    _core, engine = _setup_stationary_engine(monkeypatch)
    engine.setup_sequence(useq.MDASequence(z_plan=useq.ZRangeAround(range=4, step=1)))

    record = engine._galvo_record
    assert record is not None
    assert record["stationary"] is True
    assert record["slope_um_per_deg"] == 100.0
    assert record["slope_method"] == "nominal, never measured"
    assert record["slope_uncertainty_um_per_deg"] is None
    assert record["slope_measured_at"] == ""


def test_stationary_engine_records_a_stationary_galvo(
    monkeypatch: pytest.MonkeyPatch, settings: Settings
) -> None:
    settings.galvo.slice_calibration.slope_um_per_deg = MEASURED_SLOPE
    _core, engine = _setup_stationary_engine(monkeypatch)
    summary: dict[str, Any] = {}
    monkeypatch.setattr(
        engine_module, "summary_metadata", MagicMock(return_value=summary)
    )

    engine.setup_sequence(useq.MDASequence(z_plan=useq.ZRangeAround(range=4, step=1)))

    record = summary["extra"]["galvo_scan"]
    assert set(record) == _RECORD_KEYS
    assert record["stationary"] is True
    assert record["amplitude_deg"] == 0.0001
    assert record["offset_deg"] == 0.1234
    assert record["live_offset_deg"] == 0.1234
    assert record["nominal_step_um"] == 0.0
    assert record["num_slices"] == 5
    assert record["slope_um_per_deg"] == MEASURED_SLOPE
    json.dumps(record)


def test_exec_event_sets_per_slice_z_pos() -> None:
    """Every frame carries the z it imaged, not the collapsed event's slice-0 z."""
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=3)
    engine._z_positions = (0.0, 2.0, 4.0)
    _queue_frames(pool, [("cam0", 0), ("cam0", 1), ("cam0", 2)])

    payloads = list(engine.exec_event(useq.MDAEvent(index={"t": 0}, z_pos=100.0)))

    assert [sub.z_pos for _img, sub, _meta in payloads] == [100.0, 102.0, 104.0]


# --- Shutter-gated laser (561): whole-stack-open instead of per-slice blanking ---
#
# The 561 line is a CW laser behind a physical mechanical shutter (Oxxius
# L4C), which can't reliably follow PLogic's per-frame TTL blanking (laser
# NRT cell 10, fired every slice like the camera). These tests cover holding
# it open for a whole per-volume burst instead: see
# ``_ASITriggerEngineBase._shutter_gated_bncs`` and its use in ``exec_event``.


def test_shutter_gated_bncs_single_wavelength_preset() -> None:
    """A single shutter-gated wavelength preset returns its own BNC."""
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"

    assert engine._shutter_gated_bncs() == [40]


def test_shutter_gated_bncs_diode_preset_returns_empty() -> None:
    """A diode-only preset (not shutter-gated) returns no BNCs."""
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "488nm"

    assert engine._shutter_gated_bncs() == []


def test_shutter_gated_bncs_all_lasers_preset_returns_only_gated() -> None:
    """The "AllLasers" preset pulls out only the shutter-gated wavelength's BNC.

    Regression coverage for the "all lasers at once" case: cell 10 fires
    per-slice for every wavelength under this preset, so the diode BNCs
    (37/38/39) must stay off this list -- only 561's BNC (40) should be
    re-pointed to the always-on cell, pulling it out of the simultaneous
    per-slice triggering while the diodes keep blanking normally.
    """
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "AllLasers"

    assert engine._shutter_gated_bncs() == [40]


def test_shutter_gated_bncs_flag_off_returns_empty() -> None:
    """``laser_open_full_stack=False`` disables the feature entirely."""
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    engine.hw.laser_open_full_stack = False
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"

    assert engine._shutter_gated_bncs() == []


def test_shutter_gated_bncs_missing_config_group_returns_empty() -> None:
    """No "Lasers" config group loaded (e.g. a demo config) returns no BNCs."""
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    core.getAvailableConfigGroups.return_value = []

    assert engine._shutter_gated_bncs() == []


def test_exec_event_opens_then_closes_shutter_gated_laser(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A shutter-gated channel opens its laser before the burst, closes after.

    The mechanical 561 shutter can't follow per-frame TTL blanking reliably,
    so ``exec_event`` must hold it open for the whole per-volume burst
    instead -- via the same ``set_laser_outputs`` primitive snap/live
    already use to gate lasers -- and close it again only after the last
    frame has been delivered.
    """
    calls: list[tuple[str, tuple[object, ...]]] = []
    mock_set_laser_outputs = MagicMock(
        side_effect=lambda *a, **kw: calls.append(("set_laser_outputs", a))
    )
    monkeypatch.setattr(engine_module, "set_laser_outputs", mock_set_laser_outputs)
    monkeypatch.setattr(time, "sleep", MagicMock())

    core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"
    core.setProperty.side_effect = lambda *a, **kw: calls.append(("setProperty", a))
    _queue_frames(pool, [("cam0", 0), ("cam0", 1)])

    list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    laser_calls = [c for c in calls if c[0] == "set_laser_outputs"]
    assert len(laser_calls) == 2
    assert laser_calls[0][1][2] == [40]  # bnc_addrs
    assert laser_calls[0][1][3] is True  # on=True -- opened
    assert laser_calls[1][1][3] is False  # on=False -- closed

    open_idx = calls.index(laser_calls[0])
    close_idx = calls.index(laser_calls[1])
    trigger_idx = calls.index(
        ("setProperty", (engine._master_axis_label, "SPIMState", "Running"))
    )
    assert open_idx < trigger_idx < close_idx


def test_exec_event_settle_delay_honored(monkeypatch: pytest.MonkeyPatch) -> None:
    """The configured shutter settle delay is slept before the burst fires."""
    monkeypatch.setattr(engine_module, "set_laser_outputs", MagicMock())
    mock_sleep = MagicMock()
    monkeypatch.setattr(time, "sleep", mock_sleep)

    core, engine, pool = _make_engine(n_cameras=1, n_slices=1)
    engine.hw.shutter_open_settle_ms = 25.0
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"
    _queue_frames(pool, [("cam0", 0)])

    list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    mock_sleep.assert_called_once_with(0.025)


def test_exec_event_does_not_gate_diode_channel(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A diode-only channel (e.g. 488) never touches ``set_laser_outputs``."""
    mock_set_laser_outputs = MagicMock()
    monkeypatch.setattr(engine_module, "set_laser_outputs", mock_set_laser_outputs)

    core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "488nm"
    _queue_frames(pool, [("cam0", 0), ("cam0", 1)])

    list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    mock_set_laser_outputs.assert_not_called()


def test_exec_event_respects_flag_off(monkeypatch: pytest.MonkeyPatch) -> None:
    """``laser_open_full_stack=False`` disables the shutter bracket, even for 561."""
    mock_set_laser_outputs = MagicMock()
    monkeypatch.setattr(engine_module, "set_laser_outputs", mock_set_laser_outputs)

    core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    engine.hw.laser_open_full_stack = False
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"
    _queue_frames(pool, [("cam0", 0), ("cam0", 1)])

    list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    mock_set_laser_outputs.assert_not_called()


def test_exec_event_closes_shutter_gated_laser_on_worker_death(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A ``WorkerDiedError`` still closes the shutter-gated laser via ``finally``.

    Mirrors :func:`test_exec_event_worker_died_stops_survivor_and_reraises`:
    the shutter must never be left open on an aborted run.
    """
    mock_set_laser_outputs = MagicMock()
    monkeypatch.setattr(engine_module, "set_laser_outputs", mock_set_laser_outputs)
    monkeypatch.setattr(time, "sleep", MagicMock())

    core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"
    pool.iter_frames.side_effect = WorkerDiedError("cam0", -1073740791)

    with pytest.raises(WorkerDiedError):
        list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    on_values = [call.args[3] for call in mock_set_laser_outputs.call_args_list]
    assert on_values == [True, False]


def test_teardown_sequence_closes_all_lasers_when_flag_on(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """``teardown_sequence``'s safety net closes any shutter-gated laser left open.

    Strictly redundant with ``exec_event``'s own per-burst ``finally`` close,
    but guards against a run aborting between volumes rather than mid-burst.
    """
    monkeypatch.setattr(engine_module, "set_plogic_evaluation_clock", MagicMock())
    monkeypatch.setattr(time, "sleep", MagicMock())
    mock_close_all_lasers = MagicMock()
    monkeypatch.setattr(engine_module, "close_all_lasers", mock_close_all_lasers)

    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)

    engine.teardown_sequence(useq.MDASequence())

    mock_close_all_lasers.assert_called_once()


def test_teardown_sequence_skips_close_all_lasers_when_flag_off(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The teardown safety net is itself gated by ``laser_open_full_stack``."""
    monkeypatch.setattr(engine_module, "set_plogic_evaluation_clock", MagicMock())
    monkeypatch.setattr(time, "sleep", MagicMock())
    mock_close_all_lasers = MagicMock()
    monkeypatch.setattr(engine_module, "close_all_lasers", mock_close_all_lasers)

    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    engine.hw.laser_open_full_stack = False

    engine.teardown_sequence(useq.MDASequence())

    mock_close_all_lasers.assert_not_called()


def test_warn_if_piezo_moved_names_crisp_when_locked(
    caplog: pytest.LogCaptureFixture,
) -> None:
    """With CRISP locked the warning attributes the move to CRISP, not SPIM homing."""
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=3)
    core.getLoadedDevices.return_value = ["PiezoStage:P:34", "CRISPAFocus:P:34"]
    core.getProperty.side_effect = lambda dev, prop: (
        "In Focus" if prop == "CRISP State" else "0"
    )

    core.getPosition.return_value = 10.0
    engine._snapshot_piezo_position()
    core.getPosition.return_value = 12.5
    with caplog.at_level(logging.WARNING):
        engine._warn_if_piezo_moved()

    assert len(caplog.records) == 1
    assert "+2.500" in caplog.records[0].message
    assert "CRISP is locked" in caplog.records[0].message


def test_exec_event_logs_one_line_per_volume(caplog: pytest.LogCaptureFixture) -> None:
    """Each volume logs piezo before/after, CRISP state, XY, offset and frames."""
    core, engine, pool = _make_engine(n_cameras=2, n_slices=2)
    core.getLoadedDevices.return_value = [
        "PiezoStage:P:34",
        "CRISPAFocus:P:34",
        "Scanner:AB:33",
    ]
    core.getXYStageDevice.return_value = "XY"
    core.getXYPosition.return_value = (-3218.0, 2482.3)
    core.getProperty.side_effect = lambda dev, prop: {
        "CRISP State": "In Focus",
        "SingleAxisYOffset(deg)": "0.2000",
    }.get(prop, "Running")
    engine._piezo_pos_at_setup = -69.4
    core.getPosition.side_effect = [-69.4, -69.6]  # before, after the volume
    _queue_frames(pool, [("cam0", 0), ("cam1", 0), ("cam0", 1), ("cam1", 1)])

    with caplog.at_level(logging.INFO):
        list(engine.exec_event(useq.MDAEvent(index={"t": 3})))

    lines = [r.message for r in caplog.records if r.message.startswith("Volume")]
    assert len(lines) == 1
    line = lines[0]
    assert "{'t': 3}" in line
    assert "-69.400 -> -69.600 um" in line
    assert "-0.200 during volume" in line
    assert "CRISP=In Focus" in line
    assert "XY=(-3218.00, 2482.30)" in line
    assert "galvo offset=0.2000 deg" in line
    assert "cam0=2, cam1=2" in line
    assert not [r for r in caplog.records if r.levelno >= logging.WARNING]


def test_exec_event_warns_on_short_frame_count(
    caplog: pytest.LogCaptureFixture,
) -> None:
    """A camera delivering fewer frames than slices is flagged (z labels shift)."""
    core, engine, pool = _make_engine(n_cameras=2, n_slices=2)
    core.getLoadedDevices.return_value = []
    core.getXYStageDevice.return_value = ""
    _queue_frames(pool, [("cam0", 0), ("cam1", 0), ("cam0", 1)])

    with caplog.at_level(logging.INFO):
        list(engine.exec_event(useq.MDAEvent(index={"t": 0})))

    warnings_ = [r.message for r in caplog.records if r.levelno == logging.WARNING]
    assert len(warnings_) == 1
    assert "['cam1']" in warnings_[0]


def test_drift_summary_spans_all_volumes(caplog: pytest.LogCaptureFixture) -> None:
    core, engine, pool = _make_engine(n_cameras=1, n_slices=1)
    core.getLoadedDevices.return_value = ["PiezoStage:P:34"]
    core.getXYStageDevice.return_value = ""
    engine._piezo_pos_at_setup = 0.0
    core.getPosition.side_effect = [0.0, 0.1, 1.0, 1.3, 2.0, 2.05]
    for t in range(3):
        _queue_frames(pool, [("cam0", 0)])
        list(engine.exec_event(useq.MDAEvent(index={"t": t})))

    with caplog.at_level(logging.INFO):
        engine._log_drift_summary()

    summary = caplog.records[-1].message
    assert "over 3 volumes" in summary
    assert "net +2.050 um" in summary
    assert "largest move within one volume +0.300 um" in summary


def test_setup_sequence_logs_galvo_spim_properties(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """The card-persisted per-slice delays are logged, not assumed."""
    for name in (
        "configure_plogic_for_dual_nrt_pulses",
        "set_plogic_evaluation_clock",
        "summary_metadata",
    ):
        monkeypatch.setattr(engine_module, name, MagicMock())
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=1)
    core.getLoadedDevices.return_value = ["Scanner:AB:33"]
    core.getDevicePropertyNames.return_value = [
        "SPIMDelayBeforeCamera(ms)",
        "SingleAxisYOffset(deg)",
        "Description",
    ]
    core.getProperty.side_effect = lambda dev, prop: {
        "SPIMDelayBeforeCamera(ms)": "0.25",
        "SPIMDelayBeforeLaser(ms)": "25.75",
        "SingleAxisYOffset(deg)": "0.0",
    }.get(prop, "x")
    core.hasPropertyLimits.return_value = False
    core.getImageWidth.return_value = 2
    core.getImageHeight.return_value = 2
    core.getBytesPerPixel.return_value = 2
    core.getExposure.return_value = 10.0

    with caplog.at_level(logging.INFO):
        engine.setup_sequence(useq.MDASequence(channels=["405nm"]))

    messages = [r.message for r in caplog.records]
    assert "  [galvo] SPIMDelayBeforeCamera(ms) = 0.25" in messages
    assert not any("Description" in m for m in messages)
    assert any(
        "Pre-MDA (Live) galvo SingleAxisYOffset = 0.0 deg" in m for m in messages
    )


# --- Advanced slice timing / All Rows mode ---


def _all_rows_engine(
    monkeypatch: pytest.MonkeyPatch,
    settings: object,
    readout_override: float | None = 6.0,
    overlap: bool = False,
) -> tuple[MagicMock, ASISPIMEngine, MagicMock]:
    timing = settings.spim_timing  # type: ignore[attr-defined]
    timing.mode = "all_rows"
    timing.galvo_settle_ms = 2.0
    timing.readout_ms_override = readout_override
    timing.level_trigger_overlap = overlap
    delayed = MagicMock()
    monkeypatch.setattr(engine_module, "configure_plogic_for_delayed_laser", delayed)
    monkeypatch.setattr(
        engine_module, "describe_plogic_cell", MagicMock(return_value={})
    )
    core, engine = _setup_spim_engine(monkeypatch)
    engine.setup_sequence(
        useq.MDASequence(
            channels=(useq.Channel(config="488nm", group="Lasers", exposure=10.0),)
        )
    )
    return core, engine, delayed


def _cells(delayed: MagicMock) -> tuple[float, float, float]:
    """(camera pulse, laser delay, laser pulse) of the last PLogic programming."""
    args = delayed.call_args.args
    return args[-3], args[-2], args[-1]


def test_all_rows_setup_programs_delayed_laser_and_galvo(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    core, _engine, delayed = _all_rows_engine(monkeypatch, settings)

    delayed.assert_called_once()
    args = delayed.call_args.args
    assert args[2:5] == (11, 10, 9)  # camera cell, laser cell, delay cell
    # S=6, E=10, margin 0.5: laser 6.5 ms after the trigger for 10 ms, inside
    # a 17 ms camera pulse
    assert _cells(delayed) == (17.0, 6.5, 10.0)
    engine_module.configure_plogic_for_dual_nrt_pulses.assert_not_called()  # type: ignore[attr-defined]
    # plain Level Trigger, s=2: hold = max(C, C + S - s) = 21, period 23 ms
    assert _galvo_value(core, "SPIMDelayBeforeCamera(ms)") == 2.0
    assert _galvo_value(core, "SPIMDelayBeforeLaser(ms)") == 2.0
    assert _galvo_value(core, "SPIMCameraDuration(ms)") == 21.0
    assert _galvo_value(core, "SPIMLaserDuration(ms)") == 21.0
    assert _galvo_value(core, "SPIMNumScansPerSlice") == 1
    assert _galvo_value(core, "SPIMDelayBeforeSide(ms)") == 0.0


def test_all_rows_keeps_level_trigger_and_retimes_per_channel(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    core, engine, delayed = _all_rows_engine(monkeypatch, settings)
    event = useq.MDAEvent(
        index={"t": 0}, channel={"config": "561nm", "group": "Lasers"}, exposure=20.0
    )

    options = engine._prepare_volume(event)

    assert options == {}  # cameras arm exactly as in legacy (Level Trigger)
    assert _cells(delayed) == (27.0, 6.5, 20.0)  # reprogrammed for E = 20
    assert _galvo_value(core, "SPIMLaserDuration(ms)") == 31.0


def test_all_rows_overlap_arms_level_trigger_overlap(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    core, engine, _delayed = _all_rows_engine(monkeypatch, settings, overlap=True)

    options = engine._prepare_volume(useq.MDAEvent(exposure=10.0))

    assert options == {"trigger_mode": "Level Trigger Overlap"}
    # galvo steps as soon as the camera pulse (and the laser in it) ends
    assert _galvo_value(core, "SPIMLaserDuration(ms)") == 17.0


def test_all_rows_held_on_laser_uses_plain_level_trigger(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    core, engine, delayed = _all_rows_engine(monkeypatch, settings, overlap=True)
    monkeypatch.setattr(engine, "_shutter_gated_bncs", lambda: [40])

    options = engine._prepare_volume(useq.MDAEvent(exposure=10.0))

    assert options == {}  # constant light: no overlap
    assert _cells(delayed)[0] == 10.0  # camera pulse = E
    assert _galvo_value(core, "SPIMLaserDuration(ms)") == 16.5  # S + E + margin


def test_all_rows_after_arm_retimes_to_reported_readout(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    core, engine, delayed = _all_rows_engine(
        monkeypatch, settings, readout_override=None
    )
    assert engine._readout_ms == 13.5  # fallback: nothing reported yet
    pool = cast("MagicMock", engine._worker_pool)
    pool.camera_timing.return_value = {
        "cam0": {"Timing-ReadoutTimeNs": "8000000"},
        "cam1": {"Timing-ReadoutTimeNs": "7000000"},
    }

    engine._after_arm()

    assert engine._readout_ms == 8.0  # slowest camera wins
    assert _cells(delayed) == (19.0, 8.5, 10.0)
    # S=8, s=2: hold = max(19, 19 + 8 - 2)
    assert _galvo_value(core, "SPIMLaserDuration(ms)") == 25.0


def test_legacy_mode_keeps_original_arming(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    core, engine = _setup_spim_engine(monkeypatch)
    engine.setup_sequence(useq.MDASequence(channels=["488nm"]))

    assert engine._prepare_volume(useq.MDAEvent(exposure=10.0)) == {}
    # default settings: 25.75 ms settle + 10 ms hold = the original 35.75 ms
    assert _galvo_value(core, "SPIMDelayBeforeLaser(ms)") == 25.75
    assert _galvo_value(core, "SPIMLaserDuration(ms)") == 10.0


def test_legacy_mode_ignores_all_rows_settle(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    """A settle tuned for All Rows must not leak into the known-good legacy run."""
    timing = settings.spim_timing  # type: ignore[attr-defined]
    timing.galvo_settle_ms = 0.25
    timing.volume_start_settle_ms = 3.0
    timing.margin_ms = 0.0
    core, engine = _setup_spim_engine(monkeypatch)
    engine.setup_sequence(useq.MDASequence(channels=["488nm"]))

    # exactly the proven legacy card timing: 25.75 ms camera/laser delays,
    # no scan delay, one scan per slice, camera/laser pulses = exposure
    assert _galvo_value(core, "SPIMDelayBeforeSide(ms)") == 0.0
    assert _galvo_value(core, "SPIMDelayBeforeCamera(ms)") == 25.75
    assert _galvo_value(core, "SPIMDelayBeforeLaser(ms)") == 25.75
    assert _galvo_value(core, "SPIMDelayBeforeScan(ms)") == 0.0
    assert _galvo_value(core, "SPIMNumScansPerSlice") == 1
    assert _galvo_value(core, "SPIMLaserDuration(ms)") == 10.0
    assert _galvo_value(core, "SPIMCameraDuration(ms)") == 10.0
    # legacy PLogic: the proven E-long one-shots, never the All Rows cells
    engine_module.configure_plogic_for_dual_nrt_pulses.assert_called_once()  # type: ignore[attr-defined]
    settings_arg = engine_module.configure_plogic_for_dual_nrt_pulses.call_args.args[0]  # type: ignore[attr-defined]
    assert settings_arg.camera_exposure_ms == 10.0
    # no per-volume or after-arm changes in legacy
    core.setProperty.reset_mock()
    assert engine._prepare_volume(useq.MDAEvent(exposure=20.0)) == {}
    engine._after_arm()
    core.setProperty.assert_not_called()


def test_all_rows_teardown_restores_card_timing(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    """An All Rows run puts the galvo card's per-slice values back afterwards."""
    monkeypatch.setattr(engine_module.time, "sleep", lambda _s: None)
    core, engine, _all_rows = _all_rows_engine(monkeypatch, settings)
    monkeypatch.setattr(engine, "_reclaim_from_workers", MagicMock())
    core.getLoadedDevices.return_value = ["Scanner:AB:33"]
    # setup wrote All Rows values over the card's "0.1234"s; teardown must
    # write every one of them back
    core.getProperty.return_value = "all-rows value"
    core.setProperty.reset_mock()

    engine.teardown_sequence(useq.MDASequence())

    restored = {
        c.args[1]: c.args[2]
        for c in core.setProperty.call_args_list
        if c.args[0] == "Scanner:AB:33" and c.args[1] != "SPIMState"
    }
    for prop in (
        "SPIMDelayBeforeCamera(ms)",
        "SPIMDelayBeforeLaser(ms)",
        "SPIMLaserDuration(ms)",
        "SPIMNumScansPerSlice",
    ):
        assert restored.get(prop) == "0.1234"


# --- Park the galvo at the sweep start between volumes ---

_GALVO = "Scanner:AB:33"


def _spim_state_core(
    core: MagicMock,
    allowed: tuple[str, ...] = ("Idle", "Armed", "Running"),
    reject: tuple[str, ...] = (),
    readback: dict[str, str] | None = None,
) -> list[str]:
    """Make ``core`` remember the galvo's SPIMState; return the write log.

    ``reject`` values raise on write (the card refusing a transition);
    ``readback`` maps a written value to what the card then reports.
    """
    state = {"v": "Idle"}
    writes: list[str] = []

    def set_property(dev: str, prop: str, value: str) -> None:
        if (dev, prop) == (_GALVO, "SPIMState"):
            if value in reject:
                raise RuntimeError(f"card rejected SPIMState={value}")
            writes.append(value)
            state["v"] = (readback or {}).get(value, value)

    core.setProperty.side_effect = set_property
    core.getAllowedPropertyValues.return_value = allowed
    core.getProperty.side_effect = lambda dev, prop: (
        state["v"] if prop == "SPIMState" else "0.1234"
    )
    return writes


def _run_volumes(engine: _ASITriggerEngineBase, pool: MagicMock, n: int) -> None:
    for t in range(n):
        _queue_frames(pool, [("cam0", 0), ("cam0", 1)])
        list(engine.exec_event(useq.MDAEvent(index={"t": t})))


def _park_engine(
    park: bool, **core_kwargs: object
) -> tuple[MagicMock, ASISPIMEngine, MagicMock, list[str]]:
    core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    writes = _spim_state_core(core, **core_kwargs)  # type: ignore[arg-type]
    engine = cast("ASISPIMEngine", engine)
    engine._timing_cfg = SpimTimingSettingsV1(park_at_start=park)
    return core, engine, pool, writes


def test_park_default_is_off() -> None:
    assert SpimTimingSettingsV1().park_at_start is False


def test_park_parks_after_each_volume_and_starts_via_idle() -> None:
    _core, engine, pool, writes = _park_engine(park=True)

    engine._park_galvo_at_start()  # what setup_sequence does at its end
    assert writes == ["Armed"]
    _run_volumes(engine, pool, 2)

    # parked after setup; each volume goes Armed -> Idle -> Running, then parks
    assert writes == ["Armed", "Idle", "Running", "Armed", "Idle", "Running", "Armed"]


def test_park_running_is_always_preceded_by_idle_never_armed() -> None:
    """Regression: Running written straight from Armed gave 0 camera triggers."""
    _core, engine, pool, writes = _park_engine(park=True)

    engine._park_galvo_at_start()
    _run_volumes(engine, pool, 4)

    running = [i for i, w in enumerate(writes) if w == "Running"]
    assert len(running) == 4
    assert all(writes[i - 1] == "Idle" for i in running)


def test_park_runs_at_end_of_setup_and_idle_at_teardown(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    settings.spim_timing.park_at_start = True  # type: ignore[attr-defined]
    core, engine = _setup_spim_engine(monkeypatch)
    writes = _spim_state_core(core)
    monkeypatch.setattr(engine_module.time, "sleep", lambda _s: None)
    monkeypatch.setattr(engine, "_reclaim_from_workers", MagicMock())
    core.getLoadedDevices.return_value = [_GALVO]
    seq = useq.MDASequence(z_plan=useq.ZAboveBelow(above=10, below=0, step=1))

    engine.setup_sequence(seq)
    assert writes == ["Armed"]  # volume 1 benefits
    engine.teardown_sequence(seq)

    assert writes == ["Armed", "Idle"]  # teardown is the neutral return


def test_park_off_writes_no_armed_and_changes_nothing() -> None:
    """Negative control: with parking off the writes are exactly the old ones."""
    core, engine, pool, writes = _park_engine(park=False)

    engine._park_galvo_at_start()
    _run_volumes(engine, pool, 2)

    assert writes == ["Running", "Running"]
    assert "Armed" not in writes
    core.getAllowedPropertyValues.assert_not_called()
    # nothing but the two Running writes touched the core's properties
    assert core.setProperty.call_count == 2


def test_park_without_armed_warns_once_and_proceeds(
    caplog: pytest.LogCaptureFixture,
) -> None:
    _core, engine, pool, writes = _park_engine(park=True, allowed=("Idle", "Running"))

    with caplog.at_level(logging.WARNING):
        engine._park_galvo_at_start()
        _run_volumes(engine, pool, 2)

    assert writes == ["Running", "Running"]
    assert engine._park_disabled
    warnings = [r for r in caplog.records if r.levelno == logging.WARNING]
    assert len(warnings) == 1
    assert "Armed" in warnings[0].getMessage()


def test_park_readback_mismatch_disables_parking() -> None:
    _core, engine, pool, writes = _park_engine(park=True, readback={"Armed": "Idle"})

    engine._park_galvo_at_start()
    assert engine._park_disabled
    _run_volumes(engine, pool, 2)

    assert writes == ["Armed", "Running", "Running"]  # one try, then never again


def test_park_write_error_never_raises(caplog: pytest.LogCaptureFixture) -> None:
    _core, engine, _pool, writes = _park_engine(park=True, reject=("Armed",))

    with caplog.at_level(logging.WARNING):
        engine._park_galvo_at_start()

    assert writes == []
    assert engine._park_disabled
    assert sum(r.levelno == logging.WARNING for r in caplog.records) == 1


def test_park_running_rejected_from_armed_goes_via_idle(
    caplog: pytest.LogCaptureFixture,
) -> None:
    core, engine, pool, writes = _park_engine(park=True)
    engine._park_galvo_at_start()
    assert writes == ["Armed"]

    # the card now refuses Running while it is parked (only the first try)
    first = {"done": False}
    plain = core.setProperty.side_effect

    def picky(dev: str, prop: str, value: str) -> None:
        if (dev, prop, value) == (_GALVO, "SPIMState", "Running") and not first["done"]:
            first["done"] = True
            raise RuntimeError("Running not accepted from Armed")
        plain(dev, prop, value)

    core.setProperty.side_effect = picky
    with caplog.at_level(logging.WARNING):
        _run_volumes(engine, pool, 2)

    assert writes == ["Armed", "Idle", "Idle", "Running", "Running"]
    assert engine._park_disabled  # not parked again after the failure
    assert sum(r.levelno == logging.WARNING for r in caplog.records) == 1


def test_park_flag_resets_each_run(
    monkeypatch: pytest.MonkeyPatch, settings: object
) -> None:
    settings.spim_timing.park_at_start = True  # type: ignore[attr-defined]
    core, engine = _setup_spim_engine(monkeypatch)
    writes = _spim_state_core(core)
    engine._park_disabled = True  # left over from an earlier run

    engine.setup_sequence(useq.MDASequence(channels=["488nm"]))

    assert not engine._park_disabled
    assert writes == ["Armed"]


def test_stationary_engine_never_parks() -> None:
    core, engine, pool = _make_engine(
        n_cameras=1, n_slices=2, engine_cls=ASIStationaryTriggerEngine
    )
    writes = _spim_state_core(core)
    _run_volumes(engine, pool, 1)
    assert writes == ["Running"]


# --- failures before the first frame (arm / laser / start) must still clean up ---


def _event(t: int) -> useq.MDAEvent:
    """An event at timepoint ``t`` (validated, so the index type-checks)."""
    return useq.MDAEvent.model_validate({"index": {"t": t}})


def test_exec_event_arm_failure_stops_workers_and_reraises() -> None:
    """``arm_all`` raising (outside the old ``try``) still drains the pool.

    Without ``stop_and_drain`` a worker that did get its ``ArmCmd`` stays
    armed and discards the next one, wedging every later run until restart.
    """
    _core, engine, pool = _make_engine(n_cameras=2, n_slices=3)
    err = WorkerDiedError("cam0", -1073741819)
    pool.arm_all.side_effect = err

    with pytest.raises(WorkerDiedError) as excinfo:
        list(engine.exec_event(_event(0)))

    assert excinfo.value is err
    pool.stop_and_drain.assert_called_once()


def test_exec_event_prepare_volume_failure_stops_workers_and_reraises(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    err = RuntimeError("prepare failed")

    def boom(event: useq.MDAEvent) -> dict[str, object]:
        raise err

    monkeypatch.setattr(engine, "_prepare_volume", boom)

    with pytest.raises(RuntimeError) as excinfo:
        list(engine.exec_event(_event(0)))

    assert excinfo.value is err
    pool.arm_all.assert_not_called()
    pool.stop_and_drain.assert_called_once()


def test_exec_event_start_failure_closes_laser_and_stops_workers(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """``_start_volume`` raising after the gated laser went on switches it off."""
    mock_set_laser_outputs = MagicMock()
    monkeypatch.setattr(engine_module, "set_laser_outputs", mock_set_laser_outputs)
    monkeypatch.setattr(time, "sleep", MagicMock())

    core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"
    err = RuntimeError("start failed")

    def boom() -> None:
        raise err

    monkeypatch.setattr(engine, "_start_volume", boom)

    with pytest.raises(RuntimeError) as excinfo:
        list(engine.exec_event(_event(0)))

    assert excinfo.value is err
    on_values = [call.args[3] for call in mock_set_laser_outputs.call_args_list]
    assert on_values == [True, False]
    pool.stop_and_drain.assert_called_once()


def test_exec_event_pre_laser_failure_does_not_touch_laser(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Failing before the laser went on must not switch it off either."""
    mock_set_laser_outputs = MagicMock()
    monkeypatch.setattr(engine_module, "set_laser_outputs", mock_set_laser_outputs)

    core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"
    pool.arm_all.side_effect = RuntimeError("arm failed")

    with pytest.raises(RuntimeError):
        list(engine.exec_event(_event(0)))

    mock_set_laser_outputs.assert_not_called()
    pool.stop_and_drain.assert_called_once()


def test_exec_event_failure_logs_one_diagnostic_line(
    caplog: pytest.LogCaptureFixture,
) -> None:
    """One ERROR line on the pymmcore-plus logger names the event and the workers."""
    _core, engine, pool = _make_engine(n_cameras=2, n_slices=3)
    alive = MagicMock()
    alive.camera_label = "cam0"
    alive.process.is_alive.return_value = True
    alive.process.exitcode = None
    dead = MagicMock()
    dead.camera_label = "cam1"
    dead.process.is_alive.return_value = False
    dead.process.exitcode = -1073741819
    pool.workers = [alive, dead]
    pool.arm_all.side_effect = RuntimeError("arm blew up")

    with caplog.at_level(logging.ERROR, logger="pymmcore-plus"):
        with pytest.raises(RuntimeError, match="arm blew up"):
            list(engine.exec_event(_event(7)))

    records = [r for r in caplog.records if r.name == "pymmcore-plus"]
    assert len(records) == 1
    rec = records[0]
    assert rec.levelno == logging.ERROR
    assert rec.exc_info is not None
    msg = rec.getMessage()
    assert "{'t': 7}" in msg
    assert "{'cam0': 0, 'cam1': 0}" in msg
    assert "finish_reason" in msg
    assert "cancel_requested" in msg
    assert "cam0" in msg
    assert "alive=True" in msg
    assert "alive=False" in msg
    assert "exitcode=-1073741819" in msg


def test_exec_event_diagnostic_never_masks_original_error() -> None:
    """Workers lacking ``process``/``is_alive`` don't break the re-raise."""
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    pool.workers = [object(), MagicMock(camera_label="cam0", process=None)]
    err = RuntimeError("arm blew up")
    pool.arm_all.side_effect = err

    with pytest.raises(RuntimeError) as excinfo:
        list(engine.exec_event(_event(0)))

    assert excinfo.value is err


def test_exec_event_cancel_is_not_logged_as_error(
    caplog: pytest.LogCaptureFixture,
) -> None:
    _core, engine, pool = _make_engine(n_cameras=1, n_slices=3)
    _queue_frames(pool, [("cam0", i) for i in range(3)])
    with caplog.at_level(logging.ERROR, logger="pymmcore-plus"):
        gen = cast(
            "Generator[object, str | None, None]",
            engine.exec_event(_event(0)),
        )
        next(gen)
        with pytest.raises(StopIteration):
            gen.send("cancel")

    assert not [r for r in caplog.records if r.levelno >= logging.ERROR]


def test_exec_event_arm_timeout_propagates_unchanged() -> None:
    """An arm-ack ``TimeoutError`` is not the "no trigger reached" stall.

    No frame iteration has started, so the zero-frame rewrite (which blames
    PLogic BNC1) must not apply: the very same exception reaches the runner.
    """
    _core, engine, pool = _make_engine(n_cameras=2, n_slices=3)
    err = TimeoutError("armed")
    pool.arm_all.side_effect = err

    with pytest.raises(TimeoutError) as excinfo:
        list(engine.exec_event(_event(0)))

    assert excinfo.value is err
    assert str(excinfo.value) == "armed"
    pool.stop_and_drain.assert_called_once()


def test_exec_event_laser_off_failure_still_drains_and_runs_after_volume(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """``set_laser_outputs(..., False)`` raising must not skip the other cleanup."""
    laser_off = RuntimeError("laser off failed")

    def fake_laser(
        _plogic: str, _hub: str, _bncs: list[int], on: bool, _cell: int
    ) -> None:
        if not on:
            raise laser_off

    monkeypatch.setattr(engine_module, "set_laser_outputs", fake_laser)
    monkeypatch.setattr(time, "sleep", MagicMock())

    core, engine, pool = _make_engine(n_cameras=1, n_slices=2)
    core.getAvailableConfigGroups.return_value = ["Lasers"]
    core.getCurrentConfig.return_value = "561nm"
    after_volume = MagicMock()
    monkeypatch.setattr(engine, "_after_volume", after_volume)

    def boom() -> None:
        raise RuntimeError("start failed")

    monkeypatch.setattr(engine, "_start_volume", boom)

    with pytest.raises(RuntimeError, match="laser off failed"):
        list(engine.exec_event(_event(0)))

    pool.stop_and_drain.assert_called_once()
    after_volume.assert_called_once()


@pytest.mark.parametrize("engine_cls", [ASISPIMEngine, ASIStationaryTriggerEngine])
def test_setup_sequence_refuses_dead_pool_before_hardware(
    monkeypatch: pytest.MonkeyPatch, engine_cls: type[_ASITriggerEngineBase]
) -> None:
    """A dead camera worker fails ``setup_sequence`` before any hardware call."""
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=2, engine_cls=engine_cls)
    svc = MagicMock()
    err = WorkerDiedError("Camera-1", -1)
    svc.check_workers_alive.side_effect = err
    monkeypatch.setattr(
        "pymmcore_gui.asi_z_stack.engine.CameraWorkerService.get_active",
        MagicMock(return_value=svc),
    )
    core.reset_mock()  # drop the constructor's reads; only setup_sequence counts

    with pytest.raises(WorkerDiedError) as excinfo:
        engine.setup_sequence(useq.MDASequence.model_validate({"channels": ["488nm"]}))

    assert excinfo.value is err
    svc.check_workers_alive.assert_called_once()
    assert core.mock_calls == []


def test_setup_sequence_dead_pool_generic_error_propagates(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    core, engine, _pool = _make_engine(n_cameras=1, n_slices=2)
    svc = MagicMock()
    svc.check_workers_alive.side_effect = RuntimeError("dead")
    monkeypatch.setattr(
        "pymmcore_gui.asi_z_stack.engine.CameraWorkerService.get_active",
        MagicMock(return_value=svc),
    )

    with pytest.raises(RuntimeError, match="dead"):
        engine.setup_sequence(useq.MDASequence())

    core.setProperty.assert_not_called()


# --- teardown_sequence always finishes ---

_PIEZO = "PiezoStage:P:34"
_CRISP = "CRISPAFocus:P:34"


class _TeardownRig:
    """A set-up ASISPIMEngine whose teardown calls land in one ordered log."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        core, engine = _setup_spim_engine(monkeypatch)
        core.getLoadedDevices.return_value = [_GALVO, _PIEZO, _CRISP]
        core.getAutoShutter.return_value = False  # not the constructor's True
        core.getPosition.return_value = 10.0
        core.getGalvoPosition.return_value = (0.05, 0.1234)
        self.seq = useq.MDASequence(z_plan=useq.ZAboveBelow(above=10, below=0, step=1))
        engine.setup_sequence(self.seq)
        engine._volume_records = [
            _VolumeRecord({"t": 0}, 10.0, None, None, None, piezo_after=10.1),
            _VolumeRecord({"t": 1}, 10.2, None, None, None, piezo_after=10.4),
        ]
        engine._galvo_timing_before = {"SPIMDelayBeforeCamera(ms)": "0.5000"}
        core.getPosition.return_value = 10.5  # the piezo moved during the run

        self.core = core
        self.engine = engine
        self.clock = MagicMock()
        self.lasers = MagicMock()
        self.sleep = MagicMock()
        self.svc = MagicMock()
        self.report = MagicMock()
        self.rec = MagicMock()
        self.rec.attach_mock(core, "core")
        self.rec.attach_mock(self.clock, "set_plogic_evaluation_clock")
        self.rec.attach_mock(self.lasers, "close_all_lasers")
        self.rec.attach_mock(self.sleep, "sleep")
        self.rec.attach_mock(self.svc, "svc")
        monkeypatch.setattr(engine_module, "set_plogic_evaluation_clock", self.clock)
        monkeypatch.setattr(engine_module, "close_all_lasers", self.lasers)
        monkeypatch.setattr(time, "sleep", self.sleep)
        monkeypatch.setattr(
            "pymmcore_gui.asi_z_stack.engine.CameraWorkerService.get_active",
            MagicMock(return_value=self.svc),
        )
        monkeypatch.setattr(engine_module, "report_background_exception", self.report)


#: Every call a healthy teardown makes, in order, recorded from the code before
#: the steps were guarded. Guarding must not change a single one.
_HEALTHY_TEARDOWN_CALLS = [
    call.core.getLoadedDevices(),
    call.core.getPosition(_PIEZO),
    call.core.getLoadedDevices(),
    call.core.getProperty(_CRISP, "CRISP State"),
    call.set_plogic_evaluation_clock("TigerCommHub", running=False),
    call.core.getLoadedDevices(),
    call.core.setProperty(_GALVO, "SPIMState", "Idle"),
    call.core.setProperty(_GALVO, "SingleAxisYOffset(deg)", "0.1234"),
    call.core.setProperty(_GALVO, "SingleAxisYAmplitude(deg)", "0.1234"),
    call.core.setProperty(_GALVO, "SingleAxisXOffset(deg)", "0.1234"),
    call.core.setProperty(_GALVO, "SingleAxisXAmplitude(deg)", "0.1234"),
    call.core.getGalvoPosition(_GALVO),
    call.core.setGalvoPosition(_GALVO, 0.05, 0.1234),
    call.core.getGalvoPosition(_GALVO),
    call.core.getProperty(_GALVO, "SPIMDelayBeforeCamera(ms)"),
    call.core.setProperty(_GALVO, "SPIMDelayBeforeCamera(ms)", "0.5000"),
    call.close_all_lasers(),
    call.sleep(0.1),
    call.core.setAutoShutter(False),
    call.svc.release_from_mda(),
]

_HEALTHY_TEARDOWN_LOGS = [
    ("INFO", "--- SEQUENCE FINISHED: Cleaning up hardware ---"),
    (
        "WARNING",
        "Piezo (PiezoStage:P:34) moved +0.500 um during acquisition: 10.000 -> "
        "10.500. CRISP is not locked; this engine never commands the piezo -- "
        "check the joystick wheel and whether the ASI SPIM state machine is "
        "auto-homing it.",
    ),
    (
        "INFO",
        "Drift summary over 2 volumes: piezo start 10.000 -> last 10.400 um (net "
        "+0.400 um; range 10.000..10.200); largest move within one volume "
        "+0.200 um.",
    ),
    (
        "INFO",
        "Restored pre-MDA galvo SingleAxisYOffset(deg)=0.1234, "
        "SingleAxisYAmplitude(deg)=0.1234, SingleAxisXOffset(deg)=0.1234, "
        "SingleAxisXAmplitude(deg)=0.1234",
    ),
    ("INFO", "setGalvoPosition('Scanner:AB:33', x=0.0500, y=0.1234)"),
    ("INFO", "Galvo 'Scanner:AB:33' readback: x=0.0500, y=0.1234"),
    ("INFO", "Galvo timing restored after All Rows: SPIMDelayBeforeCamera(ms)=0.5000"),
    ("INFO", "--- Hardware cleanup complete ---"),
]


def _boom(*_args: object, **_kwargs: object) -> None:
    raise RuntimeError("serial timeout")


def _fail_set_property(core: MagicMock, prop: str) -> None:
    """Make ``core.setProperty`` raise for the galvo's ``prop`` only."""

    def set_property(dev: str, p: str, value: str) -> None:
        if (dev, p) == (_GALVO, prop):
            raise RuntimeError(f"serial timeout writing {prop}={value}")

    core.setProperty.side_effect = set_property


def _fail_third_device_list(core: MagicMock) -> None:
    """Only the galvo check (the third ``getLoadedDevices``) raises."""
    devices = list(core.getLoadedDevices.return_value)
    count = {"n": 0}

    def loaded() -> list[str]:
        count["n"] += 1
        if count["n"] == 3:
            raise RuntimeError("serial timeout listing devices")
        return devices

    core.getLoadedDevices.side_effect = loaded


def _break_step(rig: _TeardownRig, mp: pytest.MonkeyPatch, step: str) -> None:
    core, engine = rig.core, rig.engine
    if step == "piezo check":
        core.getPosition.side_effect = _boom
    elif step == "drift summary":
        mp.setattr(engine, "_log_drift_summary", _boom)
    elif step == "PLogic clock off (PM E=0)":
        rig.clock.side_effect = _boom
    elif step == "galvo device check":
        _fail_third_device_list(core)
    elif step == "SPIMState=Idle":
        _fail_set_property(core, "SPIMState")
    elif step == "galvo sweep restore":
        _fail_set_property(core, "SingleAxisYOffset(deg)")
    elif step == "galvo Live offset":
        mp.setattr(engine, "_return_galvo_to_live_offset", _boom)
    elif step == "galvo timing restore":
        _fail_set_property(core, "SPIMDelayBeforeCamera(ms)")
    elif step == "close lasers":
        rig.lasers.side_effect = _boom
    elif step == "autoshutter restore":
        core.setAutoShutter.side_effect = _boom
    elif step == "camera worker release":
        mp.setattr(engine, "_reclaim_from_workers", _boom)
    else:  # pragma: no cover
        raise AssertionError(step)


_GALVO_STEPS = (
    "SPIMState=Idle",
    "galvo sweep restore",
    "galvo Live offset",
    "galvo timing restore",
)
_TEARDOWN_STEPS = (
    "piezo check",
    "drift summary",
    "PLogic clock off (PM E=0)",
    "galvo device check",
    *_GALVO_STEPS,
    "close lasers",
    "autoshutter restore",
    "camera worker release",
)


def _steps_that_ran(rig: _TeardownRig, logs: list[str]) -> list[str]:
    """Each step whose own effect is visible, in the order the calls were made."""
    markers = {
        "piezo check": call.core.getProperty(_CRISP, "CRISP State"),
        "PLogic clock off (PM E=0)": call.set_plogic_evaluation_clock(
            "TigerCommHub", running=False
        ),
        "SPIMState=Idle": call.core.setProperty(_GALVO, "SPIMState", "Idle"),
        "galvo sweep restore": call.core.setProperty(
            _GALVO, "SingleAxisXAmplitude(deg)", "0.1234"
        ),
        "galvo Live offset": call.core.setGalvoPosition(_GALVO, 0.05, 0.1234),
        "galvo timing restore": call.core.setProperty(
            _GALVO, "SPIMDelayBeforeCamera(ms)", "0.5000"
        ),
        "close lasers": call.close_all_lasers(),
        "autoshutter restore": call.core.setAutoShutter(False),
        "camera worker release": call.svc.release_from_mda(),
    }
    calls = rig.rec.mock_calls
    ran = sorted(
        (calls.index(marker), name)
        for name, marker in markers.items()
        if marker in calls
    )
    names = [name for _, name in ran]
    if any(m.startswith("Drift summary") for m in logs):
        names.insert(names.index("PLogic clock off (PM E=0)"), "drift summary")
    return names


def test_healthy_teardown_makes_the_same_calls_in_the_same_order(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    rig = _TeardownRig(monkeypatch)
    caplog.clear()

    with caplog.at_level(logging.DEBUG, logger="pymmcore_gui.asi_z_stack"):
        rig.engine.teardown_sequence(rig.seq)

    assert rig.rec.mock_calls == _HEALTHY_TEARDOWN_CALLS
    assert [(r.levelname, r.getMessage()) for r in caplog.records] == (
        _HEALTHY_TEARDOWN_LOGS
    )
    rig.report.assert_not_called()


@pytest.mark.parametrize("failing", _TEARDOWN_STEPS)
def test_a_failing_teardown_step_never_skips_the_others(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture, failing: str
) -> None:
    rig = _TeardownRig(monkeypatch)
    _break_step(rig, monkeypatch, failing)
    caplog.clear()

    with caplog.at_level(logging.DEBUG, logger="pymmcore_gui.asi_z_stack"):
        rig.engine.teardown_sequence(rig.seq)  # must not raise

    logs = [r.getMessage() for r in caplog.records]
    skipped = set(_GALVO_STEPS) if failing == "galvo device check" else set()
    expected = [s for s in _TEARDOWN_STEPS if s not in skipped | {failing}]
    if "galvo device check" in expected:
        expected.remove("galvo device check")  # no effect of its own to observe
    ran = [s for s in _steps_that_ran(rig, logs) if s != failing]
    assert ran == expected
    assert logs[-1] == "--- Hardware cleanup complete ---"

    errors = [r for r in caplog.records if r.levelno == logging.ERROR]
    assert len(errors) == 1
    assert f"'{failing}'" in errors[0].getMessage()
    assert errors[0].exc_info is not None  # the traceback is in the log

    rig.report.assert_called_once()
    err, context = rig.report.call_args.args
    assert context == "MDA teardown"
    assert failing in str(err)
    assert getattr(err, "persistent_notice", False) is True
    assert isinstance(err.__cause__, RuntimeError)


def test_teardown_closes_lasers_and_releases_workers_when_the_piezo_read_fails(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The first step failing used to skip everything, the laser net included."""
    rig = _TeardownRig(monkeypatch)
    rig.core.getPosition.side_effect = _boom

    rig.engine.teardown_sequence(rig.seq)

    rig.lasers.assert_called_once_with()
    rig.svc.release_from_mda.assert_called_once_with()
    assert rig.engine._worker_pool is None


def test_several_failing_teardown_steps_are_reported_once(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    rig = _TeardownRig(monkeypatch)
    rig.core.getPosition.side_effect = _boom
    rig.lasers.side_effect = _boom

    rig.engine.teardown_sequence(rig.seq)

    rig.report.assert_called_once()
    message = str(rig.report.call_args.args[0])
    assert "piezo check" in message
    assert "close lasers" in message
    rig.svc.release_from_mda.assert_called_once_with()


def test_a_failing_report_never_raises_out_of_teardown(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    rig = _TeardownRig(monkeypatch)
    rig.core.getPosition.side_effect = _boom
    rig.report.side_effect = _boom

    rig.engine.teardown_sequence(rig.seq)

    rig.report.assert_called_once()


def test_teardown_restores_the_autoshutter_this_run_captured(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    rig = _TeardownRig(monkeypatch)  # setup read autoshutter False
    rig.core.setAutoShutter.reset_mock()  # drop setup's own setAutoShutter(False)

    rig.engine.teardown_sequence(rig.seq)

    rig.core.setAutoShutter.assert_called_once_with(False)


def test_setup_failing_before_the_capture_leaves_autoshutter_alone(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """A run whose setup failed early must not reuse the last run's value."""
    rig = _TeardownRig(monkeypatch)  # run 1 captured False
    rig.engine.teardown_sequence(rig.seq)
    rig.core.setAutoShutter.reset_mock()
    rig.svc.check_workers_alive.side_effect = WorkerDiedError("Camera-1", -1)

    with pytest.raises(WorkerDiedError):
        rig.engine.setup_sequence(rig.seq)  # run 2 fails before the capture
    with caplog.at_level(logging.DEBUG, logger="pymmcore_gui.asi_z_stack"):
        rig.engine.teardown_sequence(rig.seq)

    rig.core.setAutoShutter.assert_not_called()
    assert any(
        r.levelno == logging.DEBUG and "Autoshutter left as is" in r.getMessage()
        for r in caplog.records
    )
    rig.report.assert_not_called()


def test_runner_emits_sequence_finished_when_a_teardown_step_fails(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The real MDARunner: SPIMState=Idle failing no longer hides the finish.

    Before, the exception left ``_finish_run`` early, so no store was
    finalized and the camera workers stayed claimed.
    """
    from pymmcore_plus.mda import MDARunner

    rig = _TeardownRig(monkeypatch)
    rig.svc.last_known_exposure_ms = 10.0
    rig.svc.geometry = None  # buffer check reads the core's 2x2 frame
    _fail_set_property(rig.core, "SPIMState")
    runner = MDARunner()
    runner.set_engine(rig.engine)
    finished: list[object] = []
    runner.events.sequenceFinished.connect(finished.append)

    runner.run(iter([]))  # setup and teardown only, no events

    assert len(finished) == 1
    rig.lasers.assert_called_once_with()
    rig.svc.release_from_mda.assert_called_once_with()
    rig.report.assert_called_once()
    assert "SPIMState=Idle" in str(rig.report.call_args.args[0])
