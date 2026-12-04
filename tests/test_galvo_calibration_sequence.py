"""The calibration sequence on a fake rig.

A real ``MDARunner`` and the real ``ASISPIMEngine`` run on a stateful fake core
whose camera pool streams synthetic bead volumes rendered for the stage's real
position, with a true galvo step of 0.455 um against the nominal 0.5 um and a
stage rotated by 12 deg (see ``_galvo_calibration_fakes.py``).
"""

from __future__ import annotations

import importlib.util
import json
import sys
import threading
from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import numpy as np
import pytest

from pymmcore_gui.galvo_calibration import storage
from pymmcore_gui.galvo_calibration.analysis import CalibrationFit, VolumeProjections
from pymmcore_gui.galvo_calibration.sequence import (
    HARD_MOVE_LIMIT_UM,
    CalibrationPlan,
    CalibrationRun,
    CalibrationSequence,
    Progress,
    _VolumeCollector,
    check_ready,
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
        (_break_engine, {}, "not the ASI SPIM engine"),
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
