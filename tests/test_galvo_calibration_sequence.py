"""The calibration sequence on a fake rig.

A real ``MDARunner`` and the real ``ASISPIMEngine`` run on a stateful fake core
whose camera pool streams synthetic bead volumes rendered for the stage's real
position, with a true galvo step of 0.455 um against the nominal 0.5 um and a
stage rotated by 12 deg (see ``_galvo_calibration_fakes.py``).
"""

from __future__ import annotations

import enum
import importlib.util
import json
import os
import sys
import threading
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any, cast
from unittest.mock import MagicMock

import numpy as np
import pytest
import useq

from pymmcore_gui.galvo_calibration import storage
from pymmcore_gui.galvo_calibration.analysis import (
    DESCENDING_SWEEP_NOTE,
    CalibrationFit,
    VolumeProjections,
    fit_calibration,
)
from pymmcore_gui.galvo_calibration.sequence import (
    HARD_MOVE_LIMIT_UM,
    CalibrationPlan,
    CalibrationRun,
    CalibrationSequence,
    Progress,
    _VolumeCollector,
    check_ready,
    opm_mode_problem,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator
    from types import ModuleType

    from pymmcore_plus import CMMCorePlus


def _load_fakes() -> ModuleType:
    """Load ``tests/_galvo_calibration_fakes.py`` by path (``tests`` is no package)."""
    name = "_galvo_calibration_fakes"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(
        name, Path(__file__).with_name(f"{name}.py")
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


fakes = _load_fakes()
XY0 = fakes.XY0
TRUE_STEP = 0.455
NOMINAL_STEP = 0.5
NOMINAL_SLOPE = 100.0
N_PLANES = 81


@pytest.fixture
def rig() -> Iterator[Any]:
    with fakes.FakeRig() as r:
        yield r


def _plan(out_dir: Path, **kwargs: Any) -> CalibrationPlan:
    """81 planes at 0.5 um (40 um scan) and moves of 5 and 10 um (25 % of it)."""
    base: dict[str, Any] = {
        "laser_config": "561nm",
        "laser_group": "Lasers",
        "out_dir": out_dir,
        "num_slices": N_PLANES,
        "nominal_step_um": NOMINAL_STEP,
        "exposure_ms": 20.0,
        "move_distances_um": (5.0, 10.0),
        "settle_s": 0.25,
        "sample": "synthetic beads",
    }
    base.update(kwargs)
    return CalibrationPlan(**base)


def _sequence(rig: Any, plan: CalibrationPlan, **kwargs: Any) -> CalibrationSequence:
    opts: dict[str, Any] = {
        "lasers_off": rig.lasers_off,
        "sleep": lambda s: None,
        "volume_timeout_s": 30.0,
        "poll_s": 0.01,
        "join_timeout_s": 10.0,
    }
    opts.update(kwargs)
    core: CMMCorePlus = rig.core
    return CalibrationSequence(core, plan, **opts)


def _run(rig: Any, plan: CalibrationPlan, **kwargs: Any) -> CalibrationRun:
    result = _sequence(rig, plan, **kwargs).run()
    rig.join_threads()
    return result


def _assert_rig_restored(rig: Any, result: CalibrationRun) -> None:
    """Lasers off after the last volume, everything else back, report all ok."""
    assert rig.lasers_off_last()
    assert rig.restored() == []
    assert [s.step for s in result.restore] == [
        "acquisition",
        "lasers_off",
        "stage",
        "galvo_offset",
        "galvo_position",
        "laser_preset",
        "autoshutter",
    ]
    assert result.restored_ok, result.restore
    assert not any(
        t.name == "fake-run-mda" and t.is_alive() for t in threading.enumerate()
    )


# --------------------------------------------------------------------------- #
# plan
# --------------------------------------------------------------------------- #


def test_plan_offsets_reference_moves_and_return(tmp_path: Path) -> None:
    plan = _plan(tmp_path, move_distances_um=(5.0, 10.0))
    assert plan.stage_offsets() == [
        (0.0, 0.0),
        (5.0, 0.0),
        (-5.0, 0.0),
        (0.0, 5.0),
        (0.0, -5.0),
        (10.0, 0.0),
        (-10.0, 0.0),
        (0.0, 10.0),
        (0.0, -10.0),
        (0.0, 0.0),
    ]
    assert plan.validate() == []


def test_plan_defaults_are_valid(tmp_path: Path) -> None:
    plan = CalibrationPlan(laser_config="561nm", laser_group="Lasers", out_dir=tmp_path)
    assert plan.validate() == []
    assert plan.scan_length_um == pytest.approx(80.0)


@pytest.mark.parametrize(
    ("kwargs", "words"),
    [
        ({"num_slices": 20}, "planes"),
        ({"nominal_step_um": 0.0}, "nominal step"),
        ({"exposure_ms": -1.0}, "exposure"),
        ({"move_distances_um": ()}, "No stage move"),
        ({"move_distances_um": (5.0, -1.0)}, "above 0"),
        ({"move_distances_um": (11.0,)}, "25 %"),
        ({"move_distances_um": (60.0,), "num_slices": 1001}, "above the limit"),
        ({"max_move_um": HARD_MOVE_LIMIT_UM + 1}, "move limit"),
        ({"laser_config": ""}, "laser preset"),
        ({"settle_s": float("nan")}, "settle"),
    ],
)
def test_plan_validate_names_the_problem(
    tmp_path: Path, kwargs: dict[str, Any], words: str
) -> None:
    problems = _plan(tmp_path, **kwargs).validate()
    assert problems
    assert any(words in p for p in problems), problems


# --------------------------------------------------------------------------- #
# check_ready
# --------------------------------------------------------------------------- #


def _break_mda_running(rig: Any) -> None:
    rig.core.mda.is_running = lambda: True


def _break_engine(rig: Any) -> None:
    rig.core.mda.set_engine(MagicMock())


def _break_stage(rig: Any) -> None:
    rig.core.xy_device = ""


def _break_galvo(rig: Any) -> None:
    rig.core.getLoadedDevices = lambda: (fakes.XY_STAGE,)


@pytest.mark.parametrize(
    ("breaker", "plan_kwargs", "words"),
    [
        (_break_mda_running, {}, "acquisition is running"),
        (_break_engine, {}, "not the light-sheet engine"),
        (_break_stage, {}, "No XY stage"),
        (_break_galvo, {}, "galvo"),
        (None, {"laser_config": "999nm"}, "not a preset"),
        (None, {"laser_group": "Nope"}, "no config group"),
        (None, {"num_slices": 5}, "planes"),
        (None, {"move_distances_um": (60.0,), "num_slices": 1001}, "above the limit"),
    ],
)
def test_check_ready_refuses_without_touching_hardware(
    rig: Any,
    tmp_path: Path,
    breaker: Callable[[Any], None] | None,
    plan_kwargs: dict[str, Any],
    words: str,
) -> None:
    if breaker is not None:
        breaker(rig)
    plan = _plan(tmp_path / "runs", **plan_kwargs)
    problems = check_ready(rig.core, plan)
    assert any(words in p for p in problems), problems
    assert rig.core.writes() == []

    result = _sequence(rig, plan).run()
    assert result.status == "failed"
    assert words in result.error
    assert result.run_dir is None
    assert not (tmp_path / "runs").exists()
    assert result.restore == []
    assert rig.core.writes() == []
    assert rig.core.mda_calls == []


def test_check_ready_passes_on_a_good_rig(rig: Any, tmp_path: Path) -> None:
    assert check_ready(rig.core, _plan(tmp_path)) == []
    assert rig.core.writes() == []


# --------------------------------------------------------------------------- #
# end to end
# --------------------------------------------------------------------------- #


def test_end_to_end_recovers_the_true_step(rig: Any, tmp_path: Path) -> None:
    progress: list[Progress] = []
    plan = _plan(tmp_path)
    result = _run(rig, plan, on_progress=progress.append)

    assert result.status == "completed", result.error
    fit = result.fit
    assert fit is not None
    assert result.camera == "Camera-1"
    assert fit.step_um == pytest.approx(TRUE_STEP, rel=0.005)
    expected_slope = NOMINAL_SLOPE * TRUE_STEP / NOMINAL_STEP
    assert fit.slope_um_per_deg == pytest.approx(expected_slope, rel=0.005)
    # the galvo step in degrees is the engine's written amplitude over N-1 planes
    assert result.galvo_record["amplitude_deg"] == pytest.approx(0.4)
    assert result.galvo_record["num_slices"] == N_PLANES
    assert fit.deg_per_plane == pytest.approx(0.4 / (N_PLANES - 1))
    _assert_rig_restored(rig, result)

    # every volume went through the runner as a plain sequence with no metadata
    # and no output path (Argus skips it, nothing is saved as science data)
    assert len(rig.core.mda_calls) == 10
    for seq, output in rig.core.mda_calls:
        assert seq.metadata == {}
        assert not isinstance(output, str | Path)
        assert seq.z_plan.num_positions() == N_PLANES
        assert seq.channels[0].config == "561nm"
        assert seq.channels[0].group == "Lasers"
    assert rig.armed_with == [N_PLANES] * 10
    # the laser preset was set by the engine and put back by the sequence
    configs = [e for e in rig.core.log if e[0] == "setConfig"]
    assert configs[0] == ("setConfig", "Lasers", "561nm")
    assert configs[-1] == ("setConfig", "Lasers", "638nm")
    # progress reached the end
    assert progress[-1].volumes_done == progress[-1].volumes_total == 10

    # the run folder holds everything needed to redo the analysis
    run_dir = result.run_dir
    assert run_dir is not None and run_dir.parent == tmp_path
    names = sorted(p.name for p in run_dir.iterdir())
    assert "run.json" in names and "result.json" in names
    assert [n for n in names if n.endswith(".npz")] == [
        f"vol_{i:02d}_Camera-1.npz" for i in range(10)
    ]
    assert not [n for n in names if n.endswith(storage.PART_SUFFIX)]
    run = json.loads((run_dir / "run.json").read_text())
    assert run["status"] == "completed"
    assert run["restored_ok"] is True
    assert len(run["volumes"]) == 10
    assert run["start_state"]["xy_um"] == list(XY0)
    assert run["start_state"]["laser_preset"] == "638nm"
    assert run["planned_offsets_um"] == [list(o) for o in plan.stage_offsets()]
    res = json.loads((run_dir / "result.json").read_text())
    assert res["camera"] == "Camera-1"
    assert res["fit"]["step_um"] == pytest.approx(fit.step_um)

    again = storage.analyze_run_folder(run_dir)
    assert again.status == "completed"
    assert again.fit is not None
    assert again.fit.step_um == pytest.approx(fit.step_um, rel=1e-9)
    assert again.missing == []


def _spy_on_the_analysis(
    monkeypatch: pytest.MonkeyPatch, flip: bool
) -> list[dict[str, Any]]:
    """Record the galvo record the sequence hands to the analysis; optionally
    hand on a descending copy of it."""
    seen: list[dict[str, Any]] = []
    real = storage.analyze_projections

    def spy(*args: Any, **kwargs: Any) -> Any:
        record = dict(kwargs["galvo_record"])
        seen.append(record)
        if flip:
            record["amplitude_deg"] = -record["amplitude_deg"]
            record["nominal_step_um"] = -record["nominal_step_um"]
            kwargs["galvo_record"] = record
        return real(*args, **kwargs)

    monkeypatch.setattr(storage, "analyze_projections", spy)
    return seen


def test_the_sequences_own_analysis_gets_the_engines_galvo_record(
    rig: Any, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    seen = _spy_on_the_analysis(monkeypatch, flip=False)
    result = _run(rig, _plan(tmp_path))
    assert result.status == "completed", result.error
    assert seen == [result.galvo_record]
    assert result.galvo_record["amplitude_deg"] > 0
    assert result.galvo_record["nominal_step_um"] == pytest.approx(NOMINAL_STEP)
    assert result.fit is not None
    assert (result.fit.geometry.row_sign, result.fit.geometry.row_sign_confirmed) == (
        -1,
        True,
    )
    assert DESCENDING_SWEEP_NOTE not in result.warnings


def test_a_descending_sweep_record_reaches_the_result_as_an_unconfirmed_sign(
    rig: Any, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _spy_on_the_analysis(monkeypatch, flip=True)
    result = _run(rig, _plan(tmp_path))
    assert result.status == "completed", result.error
    assert result.fit is not None
    assert (result.fit.geometry.row_sign, result.fit.geometry.row_sign_confirmed) == (
        1,
        False,
    )
    assert result.warnings[0] == DESCENDING_SWEEP_NOTE
    assert result.fit.deg_per_plane == pytest.approx(0.4 / (N_PLANES - 1))
    assert result.run_dir is not None
    saved = json.loads((result.run_dir / "result.json").read_text())
    assert saved["fit"]["geometry"]["row_sign_confirmed"] is False


@pytest.mark.parametrize(("true_step", "consistent"), [(0.5, True), (0.455, False)])
def test_nominal_consistency_follows_the_true_step(
    tmp_path: Path, true_step: float, consistent: bool
) -> None:
    """True step == nominal: consistent. 9 % off: not (the negative control)."""
    with fakes.FakeRig(true_step_um=true_step) as r:
        result = _run(r, _plan(tmp_path))
    assert result.status == "completed", result.error
    assert result.fit is not None
    assert result.fit.step_um == pytest.approx(true_step, rel=0.005)
    assert result.fit.nominal_consistent is consistent


def test_the_stage_read_back_is_used_not_the_command(tmp_path: Path) -> None:
    """The stage moves 3 % more than commanded and reads back where it is.

    The step follows the read back (true step); fitted with the commanded
    positions it would come out 3 % low (0.455 / 1.03).
    """
    with fakes.FakeRig(stage_scale=1.03) as r:
        result = _run(r, _plan(tmp_path))
    assert result.status == "completed", result.error
    assert result.fit is not None
    assert result.fit.step_um == pytest.approx(TRUE_STEP, rel=0.005)
    moved = result.volumes[1]
    assert moved.readback_um[0] - XY0[0] == pytest.approx(5.0 * 1.03 + 0.04)
    assert moved.commanded_um[0] - XY0[0] == pytest.approx(5.0)

    assert result.run_dir is not None
    projs = [
        VolumeProjections.load(result.run_dir / v.files["Camera-1"])
        for v in result.volumes
    ]
    commanded = storage.analyze_projections(
        [v.commanded_um for v in result.volumes],
        {"Camera-1": projs},
        deg_per_plane=result.fit.deg_per_plane,
        nominal_step_um=NOMINAL_STEP,
    )
    assert commanded.fit is not None
    assert commanded.fit.step_um == pytest.approx(TRUE_STEP / 1.03, rel=0.005)
    assert commanded.fit.step_um != pytest.approx(TRUE_STEP, rel=0.01)


def test_two_cameras_choose_the_one_that_fits(tmp_path: Path) -> None:
    cams = ("Camera-1", "Camera-2")
    with fakes.FakeRig(cameras=cams, bead_counts={"Camera-1": 0}) as r:
        result = _run(r, _plan(tmp_path, move_distances_um=(10.0,)))
        _assert_rig_restored(r, result)
    assert result.status == "completed", result.error
    assert result.camera == "Camera-2"
    assert isinstance(result.per_camera["Camera-2"], CalibrationFit)
    assert isinstance(result.per_camera["Camera-1"], str)
    assert result.fit is not None
    assert result.fit.step_um == pytest.approx(TRUE_STEP, rel=0.005)
    assert set(result.volumes[0].files) == set(cams)

    with fakes.FakeRig(cameras=cams, bead_counts={"Camera-1": 0}) as r:
        forced = _run(r, _plan(tmp_path, move_distances_um=(10.0,), camera="Camera-1"))
    assert forced.status == "failed"
    assert "Camera-1" in forced.error


def test_collector_never_raises_into_the_runner() -> None:
    col = _VolumeCollector(3)
    event = MagicMock()
    event.index = {"z": 0}
    col.sequenceStarted(None, {})  # no galvo record: kept as None
    assert col.galvo_record is None
    plane = np.zeros((4, 5), np.uint16)
    col.frameReady(plane, event, {"camera_device": "cam"})
    col.frameReady(plane, event, {"camera_device": "cam"})  # repeated plane
    col.frameReady(plane, event, {})  # no camera
    assert "already added" in col.error
    assert col.counts == {"cam": 1}


# --------------------------------------------------------------------------- #
# failure paths: every one restores the rig
# --------------------------------------------------------------------------- #


def _stage_move_raises(rig: Any) -> None:
    rig.xy_fail = lambda x, y: abs(x - (XY0[0] + 10.0)) < 1e-6


def _stage_misses(rig: Any) -> None:
    rig.reach = lambda x, y: 1.0 if (x, y) == XY0 else 0.5


def _pool_raises(rig: Any) -> None:
    rig.fail_at = (2, 30)


def _too_few_frames(rig: Any) -> None:
    rig.planes_delivered = N_PLANES - 1


def _preset_ignored(rig: Any) -> None:
    rig.ignored_presets = {"561nm"}


@pytest.mark.parametrize(
    ("breaker", "words", "volumes_done"),
    [
        (_stage_move_raises, "stage move", 5),
        (_stage_misses, "did not reach", 1),
        (_pool_raises, "errored", 2),
        (_too_few_frames, "other than 81 planes", 0),
        (_preset_ignored, "was not applied", 0),
    ],
    ids=["move-raises", "stage-misses", "pool-raises", "short-volume", "preset"],
)
def test_failures_restore_the_rig(
    rig: Any,
    tmp_path: Path,
    breaker: Callable[[Any], None],
    words: str,
    volumes_done: int,
) -> None:
    breaker(rig)
    result = _run(rig, _plan(tmp_path))
    assert result.status == "failed"
    assert words in result.error
    assert len(result.volumes) == volumes_done
    _assert_rig_restored(rig, result)
    assert result.run_dir is not None
    run = json.loads((result.run_dir / "run.json").read_text())
    assert run["status"] == "failed"
    assert run["restored_ok"] is True
    assert len(run["volumes"]) == volumes_done


def test_blank_volumes_fail_in_the_analysis_and_restore(tmp_path: Path) -> None:
    with fakes.FakeRig(bead_counts={"Camera-1": 0}) as r:
        result = _run(r, _plan(tmp_path, move_distances_um=(10.0,)))
        _assert_rig_restored(r, result)
    assert result.status == "failed"
    assert "No camera gave a calibration" in result.error
    assert "too few beads" in str(result.per_camera["Camera-1"])
    assert result.run_dir is not None
    res = json.loads((result.run_dir / "result.json").read_text())
    assert res["fit"] is None
    assert "error" in res["per_camera"]["Camera-1"]


def test_cancel_between_volumes(rig: Any, tmp_path: Path) -> None:
    calls = []
    seq: CalibrationSequence

    def settle(seconds: float) -> None:
        calls.append(seconds)
        if len(calls) == 2:
            seq.cancel()

    seq = _sequence(rig, _plan(tmp_path), sleep=settle)
    result = seq.run()
    rig.join_threads()
    assert result.status == "cancelled"
    assert calls == [0.25, 0.25]
    assert len(result.volumes) == 2
    assert rig.volumes_started == 2
    _assert_rig_restored(rig, result)
    seq.cancel()  # idempotent, after the end too


def test_cancel_mid_volume_from_another_thread(rig: Any, tmp_path: Path) -> None:
    rig.pause_at = (1, 20)  # hold the stream of the second volume after 20 frames
    seq = _sequence(rig, _plan(tmp_path))
    box: list[CalibrationRun] = []
    worker = threading.Thread(target=lambda: box.append(seq.run()))
    worker.start()
    assert rig.paused.wait(30)
    seq.cancel()
    seq.cancel()
    worker.join(30)
    assert not worker.is_alive()
    rig.join_threads()
    result = box[0]
    assert result.status == "cancelled"
    assert "during volume 2" in result.error
    assert len(result.volumes) == 1
    assert rig.frames_sent < N_PLANES * 2
    assert str(rig.core.mda.status.finish_reason) == "canceled"
    _assert_rig_restored(rig, result)


def test_cancel_while_a_volume_starts_is_passed_on(rig: Any, tmp_path: Path) -> None:
    """A cancel between ``run_mda`` and the wait still stops that volume early."""
    rig.pause_at = (1, 5)
    seq = _sequence(rig, _plan(tmp_path))

    def hook(n_calls: int) -> None:
        if n_calls == 2:
            seq.cancel()  # the sequence does not hold the new thread yet

    rig.on_run_mda = hook
    result = seq.run()
    rig.join_threads()
    assert result.status == "cancelled"
    assert rig.frames_sent < 2 * N_PLANES
    _assert_rig_restored(rig, result)


def test_lasers_off_raising_still_restores_the_rest(rig: Any, tmp_path: Path) -> None:
    def broken() -> None:
        rig.core._record("lasers_off_attempt")
        raise RuntimeError("serial port gone")

    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)), lasers_off=broken)
    assert result.status == "completed"
    steps = {s.step: s for s in result.restore}
    assert steps["lasers_off"].ok is False
    assert "serial port gone" in steps["lasers_off"].detail
    assert all(s.ok for name, s in steps.items() if name != "lasers_off")
    assert result.restored_ok is False
    assert any("not fully restored" in w for w in result.warnings)
    assert rig.restored() == []
    assert ("lasers_off_attempt",) in rig.core.log


def test_stage_restore_raising_is_reported_and_lasers_are_off(
    rig: Any, tmp_path: Path
) -> None:
    # every move back to the start raises: the final return of the measurement
    # fails, and so does the restore
    rig.xy_fail = lambda x, y: (x, y) == XY0
    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)))
    assert result.status == "failed"
    steps = {s.step: s for s in result.restore}
    assert steps["stage"].ok is False
    assert "refused" in steps["stage"].detail
    assert all(s.ok for name, s in steps.items() if name != "stage")
    assert result.restored_ok is False
    assert rig.lasers_off_last()
    assert [b for b in rig.restored() if not b.startswith("stage")] == []
    assert rig.restored()[0].startswith("stage")


def test_a_raising_progress_callback_does_not_stop_the_run(
    rig: Any, tmp_path: Path
) -> None:
    def bad(p: Progress) -> None:
        raise RuntimeError("panel gone")

    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)), on_progress=bad)
    assert result.status == "completed"
    _assert_rig_restored(rig, result)


# --------------------------------------------------------------------------- #
# somebody else's acquisition
# --------------------------------------------------------------------------- #


def _user_sequence() -> useq.MDASequence:
    return useq.MDASequence(
        channels=(useq.Channel(config="488nm", group="Lasers", exposure=20.0),),
        z_plan=useq.ZRangeAround(range=40.0, step=0.5),
    )


def _foreign_between_volumes(rig: Any, tmp_path: Path) -> tuple[CalibrationRun, Any]:
    """The user presses Run in the MDA widget between two calibration volumes.

    The fake rig holds the user's acquisition running (it waits for a cancel).
    Returns the calibration's result and the user's thread, still running.
    """
    core = rig.core
    user: dict[str, Any] = {}
    calls = {"n": 0}

    def sleep(_s: float) -> None:
        calls["n"] += 1
        if calls["n"] == 2:  # after the 2nd stage move, before calibration volume 3
            rig.pause_at = (rig.volumes_started, 5)
            user["thread"] = core.run_mda(_user_sequence())
            assert rig.paused.wait(10)

    result = _sequence(rig, _plan(tmp_path), sleep=sleep).run()
    return result, user["thread"]


def _end_user_acquisition(rig: Any, thread: threading.Thread) -> None:
    rig.core.mda.cancel()
    thread.join(15)
    assert not thread.is_alive()
    rig.join_threads()


def test_a_foreign_acquisition_started_between_volumes_is_reported(
    rig: Any, tmp_path: Path
) -> None:
    result, user_thread = _foreign_between_volumes(rig, tmp_path)
    try:
        # the calibration stops at once and says why, in plain words
        assert result.status == "failed"
        assert "another acquisition is running" in result.error
        assert "Do not start an acquisition while a calibration runs" in result.error
        # the restore still ran every step, lasers off first
        names = [s.step for s in result.restore]
        assert names[:3] == ["acquisition", "lasers_off", "stage"]
        assert names[-1] == "foreign_acquisition"
        steps = {s.step: s for s in result.restore}
        assert all(s.ok for n, s in steps.items() if n != "foreign_acquisition")
        foreign = steps["foreign_acquisition"]
        assert foreign.ok is False
        assert foreign.detail == (
            "another acquisition was running while the calibration put the rig "
            "back: lasers were switched off and the stage and galvo were moved "
            "under it; discard that acquisition"
        )
        assert result.restored_ok is False
        assert any(foreign.detail in w for w in result.warnings)
        # the rig is back and the lasers were switched off ...
        assert rig.restored() == []
        assert rig.lasers_off_last()
        log = [e[0] for e in rig.core.log]
        assert log.index("lasers_off") < len(log) - 1 - log[::-1].index("setXYPosition")
        # ... and the user's acquisition was not cancelled by the calibration
        assert user_thread.is_alive()
        assert rig.core.mda.is_running()
        assert result.run_dir is not None
        run = json.loads((result.run_dir / "run.json").read_text())
        assert run["restored_ok"] is False
        assert run["restore"][-1]["step"] == "foreign_acquisition"
    finally:
        _end_user_acquisition(rig, user_thread)


def test_a_foreign_acquisition_started_during_the_restore_is_reported(
    rig: Any, tmp_path: Path
) -> None:
    """The user's acquisition appears while the restore runs (after its first step)."""
    started: list[threading.Thread] = []

    def lasers_off() -> None:
        rig.lasers_off()
        if not started:
            rig.pause_at = (rig.volumes_started, 5)
            started.append(rig.core.run_mda(_user_sequence()))
            assert rig.paused.wait(10)

    result = _run_without_join(
        rig, _plan(tmp_path, move_distances_um=(10.0,)), lasers_off=lasers_off
    )
    try:
        assert result.status == "completed"
        assert result.restore[-1].step == "foreign_acquisition"
        assert result.restore[-1].ok is False
        assert result.restored_ok is False
        assert started[0].is_alive()
    finally:
        _end_user_acquisition(rig, started[0])


def test_a_clean_run_has_no_foreign_acquisition_step(rig: Any, tmp_path: Path) -> None:
    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)))
    assert "foreign_acquisition" not in [s.step for s in result.restore]
    assert result.restored_ok


def test_run_mda_raising_for_another_reason_keeps_its_text(
    rig: Any, tmp_path: Path
) -> None:
    real = rig.core.run_mda
    calls = {"n": 0}

    def run_mda(events: Any, *, output: Any = None) -> threading.Thread:
        calls["n"] += 1
        if calls["n"] == 3:
            raise RuntimeError("the engine refused the sequence")
        thread: threading.Thread = real(events, output=output)
        return thread

    rig.core.run_mda = run_mda
    result = _run(rig, _plan(tmp_path))
    assert result.status == "failed"
    assert "Could not start volume 3: the engine refused the sequence" in result.error
    assert "another acquisition" not in result.error
    assert len(result.volumes) == 2
    assert "foreign_acquisition" not in [s.step for s in result.restore]
    _assert_rig_restored(rig, result)


# --------------------------------------------------------------------------- #
# volumes that time out, hang, or are cancelled inside a device wait
# --------------------------------------------------------------------------- #


def test_a_volume_that_times_out_fails_and_restores(rig: Any, tmp_path: Path) -> None:
    rig.pause_at = (1, 20)  # volume 2 stalls until the runner is cancelled
    t0 = time.monotonic()
    result = _run(rig, _plan(tmp_path), volume_timeout_s=0.3)
    assert time.monotonic() - t0 < 20
    assert result.status == "failed"
    assert "did not finish within 0.3 s" in result.error
    assert len(result.volumes) == 1
    assert rig.frames_sent < 2 * N_PLANES
    _assert_rig_restored(rig, result)


def test_a_volume_that_never_stops_is_bounded_and_the_rest_is_restored(
    rig: Any, tmp_path: Path
) -> None:
    hold = threading.Event()
    rig.pause_at = (1, 20)
    rig.wait_for_cancel = lambda timeout=10.0: hold.wait(8)  # ignores the cancel
    t0 = time.monotonic()
    try:
        result = _run_without_join(
            rig, _plan(tmp_path), volume_timeout_s=0.3, join_timeout_s=0.5
        )
        assert time.monotonic() - t0 < 7  # bounded: it did not wait for the hold
        assert any(t.is_alive() for t in rig.core.mda_threads)  # still hung
        assert result.status == "failed"
        assert "did not stop" in result.error
        steps = {s.step: s for s in result.restore}
        assert steps["acquisition"].ok is False
        assert "did not stop within 0.5 s" in steps["acquisition"].detail
        assert all(s.ok for n, s in steps.items() if n != "acquisition")
        assert result.restored_ok is False
        assert any("not fully restored" in w for w in result.warnings)
        # lasers off and everything else back although the volume hangs
        assert [e for e in rig.core.log if e[0] == "lasers_off"]
        assert rig.restored() == []
        # a hung volume of our own is not somebody else's acquisition
        assert "foreign_acquisition" not in steps
    finally:
        hold.set()
        rig.join_threads()


def _run_without_join(rig: Any, plan: CalibrationPlan, **kwargs: Any) -> CalibrationRun:
    return _sequence(rig, plan, **kwargs).run()


def test_a_cancel_during_a_volume_that_ignores_it_stops_within_the_worst_case(
    rig: Any, tmp_path: Path
) -> None:
    """Cancel to restored is two joins plus the restore, not the volume timeout."""
    hold = threading.Event()
    rig.pause_at = (1, 20)
    rig.wait_for_cancel = lambda timeout=10.0: hold.wait(30)  # ignores the cancel
    join_s = 0.5
    volume_timeout_s = 12.0
    # WORST_CASE_STOP_S = 2 joins + a margin, scaled to the injected join
    bound_s = 2 * join_s + 2.0
    seq = _sequence(
        rig,
        _plan(tmp_path),
        volume_timeout_s=volume_timeout_s,
        join_timeout_s=join_s,
    )
    box: dict[str, CalibrationRun] = {}
    worker = threading.Thread(target=lambda: box.update(result=seq.run()))
    worker.start()
    try:
        assert rig.paused.wait(20)
        t_cancel = time.monotonic()
        seq.cancel()
        worker.join(volume_timeout_s * 4)
        took = time.monotonic() - t_cancel
        assert not worker.is_alive()
        assert took <= bound_s, f"stop took {took:.2f} s, bound {bound_s:g} s"
        assert took < volume_timeout_s / 2  # not the volume's own timeout
        result = box["result"]
        assert result.status == "failed"
        assert "did not stop" in result.error
        steps = {s.step: s for s in result.restore}
        assert steps["acquisition"].ok is False
        assert f"did not stop within {join_s:g} s" in steps["acquisition"].detail
        assert all(s.ok for n, s in steps.items() if n != "acquisition")
        assert result.restored_ok is False
        assert rig.restored() == []
        assert [e for e in rig.core.log if e[0] == "lasers_off"]
    finally:
        hold.set()
        seq.cancel()
        worker.join(30)
        rig.join_threads()


def test_cancel_inside_the_stage_wait(rig: Any, tmp_path: Path) -> None:
    box: dict[str, Any] = {}
    real = rig.core.waitForDevice

    def wait(label: str) -> None:
        if "seq" in box and not box.get("done"):
            box["done"] = True
            box["seq"].cancel()
        real(label)

    rig.core.waitForDevice = wait
    seq = _sequence(rig, _plan(tmp_path))
    box["seq"] = seq
    result = seq.run()
    rig.join_threads()
    assert box["done"]
    assert result.status == "cancelled"
    assert "after a stage move" in result.error
    assert len(result.volumes) == 1  # the reference only
    assert rig.volumes_started == 1
    _assert_rig_restored(rig, result)


# --------------------------------------------------------------------------- #
# a locked run.json, strict JSON
# --------------------------------------------------------------------------- #


def test_a_locked_run_json_after_a_volume_is_a_warning_not_the_end(
    rig: Any, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    real = storage.write_json_atomic

    def locked(path: Any, data: Any, **kwargs: Any) -> None:
        # the progress rewrites (volumes, not finished yet) hit a locked file
        if (
            Path(path).name == "run.json"
            and data["volumes"]
            and not data["finished_at"]
        ):
            raise PermissionError(13, "the file is in use", str(path))
        real(path, data, **kwargs)

    monkeypatch.setattr(storage, "write_json_atomic", locked)
    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)))
    assert result.status == "completed", result.error
    assert result.fit is not None
    assert len(result.volumes) == 6
    updates = [w for w in result.warnings if "Could not update run.json" in w]
    assert len(updates) == 6
    assert "after volume 1" in updates[0] and "the measurement continues" in updates[0]
    _assert_rig_restored(rig, result)
    # the final write still happened and holds every volume
    assert result.run_dir is not None
    run = json.loads((result.run_dir / "run.json").read_text())
    assert run["status"] == "completed" and len(run["volumes"]) == 6
    assert run["finished_at"]


def test_a_failed_final_run_json_write_is_a_warning_of_the_run(
    rig: Any, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    real = storage.write_json_atomic

    def locked(path: Any, data: Any, **kwargs: Any) -> None:
        if Path(path).name == "run.json" and data["finished_at"]:
            raise PermissionError(13, "the file is in use", str(path))
        real(path, data, **kwargs)

    monkeypatch.setattr(storage, "write_json_atomic", locked)
    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)))
    assert result.status == "completed", result.error
    final = [w for w in result.warnings if "Could not write the final run.json" in w]
    assert len(final) == 1
    assert "the file is in use" in final[0] and "cannot be accepted" in final[0]
    # the folder says so too: the last run.json is the one of the last volume
    assert result.run_dir is not None
    run = json.loads((result.run_dir / "run.json").read_text())
    assert not run["finished_at"] and run["status"] != "completed"
    _assert_rig_restored(rig, result)


def test_a_run_that_fails_on_a_locked_rename_is_not_a_crash(
    rig: Any, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """With the real ``os.replace`` failing twice, the retry hides it completely."""
    real = os.replace
    fails = {"n": 0}

    def flaky(src: Any, dst: Any) -> None:
        if str(dst).endswith("run.json") and fails["n"] < 2:
            fails["n"] += 1
            raise PermissionError(13, "the file is in use", str(dst))
        real(src, dst)

    monkeypatch.setattr(os, "replace", flaky)
    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)))
    assert result.status == "completed", result.error
    assert fails["n"] == 2
    assert not any("Could not update" in w for w in result.warnings)


def test_every_file_of_a_run_is_strict_json_and_measured_at_is_set(
    rig: Any, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import dataclasses
    import math

    real_fit = fit_calibration

    def with_nonfinite(*args: Any, **kwargs: Any) -> CalibrationFit:
        fit = real_fit(*args, **kwargs)
        return dataclasses.replace(
            fit,
            repeat_position_disagreement=math.nan,
            residual_rms_px=math.inf,
            reduced_chi2=(math.nan, 1.0, 2.0),
        )

    monkeypatch.setattr(storage, "fit_calibration", with_nonfinite)
    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)))
    assert result.status == "completed", result.error
    assert result.run_dir is not None

    def no_constant(name: str) -> None:
        raise AssertionError(f"non-JSON token {name}")

    files = sorted(result.run_dir.glob("*.json"))
    assert {f.name for f in files} == {"run.json", "result.json"}
    for f in files:
        text = f.read_text()
        assert "NaN" not in text and "Infinity" not in text
        json.loads(text, parse_constant=no_constant)
    res = json.loads((result.run_dir / "result.json").read_text())
    assert res["fit"]["repeat_position_disagreement"] is None
    assert res["fit"]["residual_rms_px"] is None
    assert res["fit"]["reduced_chi2"][0] is None
    # and the stored result reads back, with NaN where it was null
    from pymmcore_gui.galvo_calibration.analysis import from_json_dict

    again = from_json_dict(CalibrationFit, res["fit"])
    assert math.isnan(again.repeat_position_disagreement)

    # the time of the last volume used travels with the run
    assert result.measured_at == result.volumes[-1].time
    assert result.measured_at
    assert storage.parse_time(result.measured_at) is not None
    assert storage.parse_time(result.measured_at).tzinfo is not None  # type: ignore[union-attr]
    assert storage.analyze_run_folder(result.run_dir).measured_at == result.measured_at


# --------------------------------------------------------------------------- #
# EPI / OPM mode guard
# --------------------------------------------------------------------------- #


class _ScopeMode(enum.Enum):
    OPM = "opm"
    EPI = "epi"


@pytest.fixture
def scope_mode(monkeypatch: pytest.MonkeyPatch) -> dict[str, Any]:
    """A stand-in ``pymmcore_gui.epi._mode`` whose mode the test switches."""
    state: dict[str, Any] = {"mode": _ScopeMode.OPM, "raises": None}

    def current_mode() -> _ScopeMode:
        if state["raises"] is not None:
            raise state["raises"]
        mode: _ScopeMode = state["mode"]
        return mode

    module = type(sys)("pymmcore_gui.epi._mode")
    module.current_mode = current_mode  # type: ignore[attr-defined]
    module.ScopeMode = _ScopeMode  # type: ignore[attr-defined]
    package = type(sys)("pymmcore_gui.epi")
    package._mode = module  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "pymmcore_gui.epi", package)
    monkeypatch.setitem(sys.modules, "pymmcore_gui.epi._mode", module)
    return state


def test_opm_mode_problem_follows_the_mode(scope_mode: dict[str, Any]) -> None:
    assert opm_mode_problem() is None
    scope_mode["mode"] = _ScopeMode.EPI
    assert opm_mode_problem() == "EPI mode is active; switch to OPM first."
    scope_mode["mode"] = _ScopeMode.OPM
    assert opm_mode_problem() is None


def test_opm_mode_problem_without_the_module_or_with_a_broken_one(
    monkeypatch: pytest.MonkeyPatch,
    scope_mode: dict[str, Any],
    caplog: pytest.LogCaptureFixture,
) -> None:
    scope_mode["raises"] = RuntimeError("mode file unreadable")
    with caplog.at_level("DEBUG", logger="pymmcore_gui.galvo_calibration.sequence"):
        assert opm_mode_problem() is None
    assert "mode file unreadable" in caplog.text
    # the module is absent (a build without the EPI mode): ImportError -> None
    modules = cast("dict[str, Any]", sys.modules)
    monkeypatch.setitem(modules, "pymmcore_gui.epi._mode", None)
    assert opm_mode_problem() is None
    # a module without the expected names: any other error -> None
    broken = type(sys)("pymmcore_gui.epi._mode")
    monkeypatch.setitem(sys.modules, "pymmcore_gui.epi._mode", broken)
    assert opm_mode_problem() is None


def test_opm_mode_problem_without_a_module_in_this_tree(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    modules = cast("dict[str, Any]", sys.modules)
    for name in ("pymmcore_gui.epi", "pymmcore_gui.epi._mode"):
        monkeypatch.setitem(modules, name, None)
    assert opm_mode_problem() is None


def test_epi_mode_is_refused_before_any_hardware_call(
    rig: Any, tmp_path: Path, scope_mode: dict[str, Any]
) -> None:
    scope_mode["mode"] = _ScopeMode.EPI
    _break_engine(rig)  # in EPI mode the installed engine is not the light-sheet one
    plan = _plan(tmp_path / "runs")
    problems = check_ready(rig.core, plan)
    assert "EPI mode is active; switch to OPM first." in problems
    assert not any("engine" in p for p in problems)  # the cause, not the symptom
    result = _sequence(rig, plan).run()
    assert result.status == "failed"
    assert result.error == "EPI mode is active; switch to OPM first."
    assert result.run_dir is None and result.restore == []
    assert rig.core.writes() == [] and rig.core.mda_calls == []
    assert not (tmp_path / "runs").exists()


def test_opm_mode_runs_normally(
    rig: Any, tmp_path: Path, scope_mode: dict[str, Any]
) -> None:
    assert check_ready(rig.core, _plan(tmp_path)) == []
    result = _run(rig, _plan(tmp_path, move_distances_um=(10.0,)))
    assert result.status == "completed", result.error
    _assert_rig_restored(rig, result)


def test_the_engine_is_read_at_the_time_of_use(
    rig: Any, tmp_path: Path, scope_mode: dict[str, Any]
) -> None:
    """Not the light-sheet engine and not EPI mode: the engine text says so."""
    _break_engine(rig)
    problems = check_ready(rig.core, _plan(tmp_path))
    assert any("not the light-sheet engine" in p for p in problems)
    rig.core.mda.set_engine(rig.core.engine)  # the toggle installs the real one again
    assert check_ready(rig.core, _plan(tmp_path)) == []


def test_a_mode_switch_between_volumes_stops_the_run_and_restores(
    rig: Any, tmp_path: Path, scope_mode: dict[str, Any]
) -> None:
    calls = {"n": 0}

    def sleep(_s: float) -> None:
        calls["n"] += 1
        if calls["n"] == 2:  # after the 2nd stage move
            scope_mode["mode"] = _ScopeMode.EPI

    result = _run(rig, _plan(tmp_path), sleep=sleep)
    assert result.status == "failed"
    assert result.error == "EPI mode is active; switch to OPM first."
    assert 1 <= len(result.volumes) < 10
    assert len(rig.core.mda_calls) == len(result.volumes)  # no volume in EPI mode
    _assert_rig_restored(rig, result)


def test_a_new_engine_installed_between_volumes_stops_the_run(
    rig: Any, tmp_path: Path, scope_mode: dict[str, Any]
) -> None:
    calls = {"n": 0}

    def sleep(_s: float) -> None:
        calls["n"] += 1
        if calls["n"] == 2:
            _break_engine(rig)  # the toggle swapped in another engine object

    result = _run(rig, _plan(tmp_path), sleep=sleep)
    assert result.status == "failed"
    assert "not the light-sheet engine" in result.error
    assert len(rig.core.mda_calls) == len(result.volumes)
    _assert_rig_restored(rig, result)
