"""The ``.acquisition.json`` record written once at the start of a run.

The engine builds its half at the end of ``setup_sequence`` (into
``summary["extra"]["acquisition"]``); the writer adds the time anchors, summary
and sequence and writes the file at ``sequenceStarted``, like ``.galvo_scan.json``.
"""

from __future__ import annotations

import dataclasses
import hashlib
import importlib.metadata
import json
import logging
import os
import time
from datetime import datetime, timezone
from typing import TYPE_CHECKING, Any, cast
from unittest.mock import MagicMock

import numpy as np
import pytest
import useq

from pymmcore_gui import _acquisition_record
from pymmcore_gui._acquisition_record import (
    ACQUISITION_NAME,
    build_engine_record,
    build_start_text,
)
from pymmcore_gui._async_writer import AsyncWriter
from pymmcore_gui._spectral_channel_handler import SpectralChannelHandler
from pymmcore_gui.asi_z_stack import engine as engine_module
from pymmcore_gui.asi_z_stack.camera_handoff import CameraHandoffSnapshot
from pymmcore_gui.asi_z_stack.common import HardwareConstants
from pymmcore_gui.asi_z_stack.engine import (
    ASISPIMEngine,
    ASIStationaryTriggerEngine,
    _ASITriggerEngineBase,
)

if TYPE_CHECKING:
    from collections.abc import Callable
    from pathlib import Path

    from pymmcore_gui._settings import Settings

GALVO = "Scanner:AB:33"


def _sequence() -> useq.MDASequence:
    return useq.MDASequence(
        channels=(
            useq.Channel(config="488nm", group="Lasers", exposure=10.0),
            useq.Channel(config="561nm", group="Lasers", exposure=20.0),
        ),
        z_plan=useq.ZRangeAround(range=2, step=1),  # 3 slices
    )


def _summary_builder(cfg: Path) -> Callable[..., dict[str, Any]]:
    """A ``summary_metadata`` stand-in with the keys the record reads."""

    def build(core: Any, *, mda_sequence: Any = None, **_: Any) -> dict[str, Any]:
        return {
            "format": "summary-dict",
            "version": "1.0",
            "datetime": "2026-12-04 10:00:00.000000+00:00",
            "devices": (
                {
                    "label": GALVO,
                    "properties": (
                        {"name": "SPIMState", "value": "Idle"},
                        {"name": "FilterFreqY(kHz)", "value": "0.4"},
                        {"name": "FilterFreqX(kHz)", "value": "1.0"},
                    ),
                },
            ),
            "system_info": {"system_configuration_file": str(cfg)},
            "image_infos": ({"camera_label": "Camera-1", "pixel_size_um": 0.0},),
            "pixel_size_configs": (),
            "mda_sequence": mda_sequence,
        }

    return build


def _build_engine(
    engine_cls: type[_ASITriggerEngineBase] = ASISPIMEngine,
) -> tuple[MagicMock, _ASITriggerEngineBase]:
    core = MagicMock()
    core.getAutoShutter.return_value = True
    core.getExposure.return_value = 10.0
    core.getImageWidth.return_value = 2
    core.getImageHeight.return_value = 2
    core.getBytesPerPixel.return_value = 2
    core.getZPosition.return_value = 0.0
    core.getProperty.return_value = "0.1234"
    core.hasPropertyLimits.return_value = False
    engine = engine_cls(core, HardwareConstants())
    engine._snapshot = CameraHandoffSnapshot(
        n_cameras=1,
        camera_labels=("cam0",),
        core_camera_role="cam0",
        image_width=2,
        image_height=2,
        bytes_per_pixel=2,
        n_components=1,
    )
    engine._worker_pool = MagicMock()
    return core, engine


def _stub_hardware_calls(
    monkeypatch: pytest.MonkeyPatch, cfg: Path
) -> dict[str, MagicMock]:
    stubs: dict[str, MagicMock] = {}
    for name in (
        "configure_plogic_for_dual_nrt_pulses",
        "configure_plogic_for_delayed_laser",
        "set_plogic_evaluation_clock",
        "log_plogic_trigger_chain_state",
    ):
        stubs[name] = MagicMock()
        monkeypatch.setattr(engine_module, name, stubs[name])
    monkeypatch.setattr(
        engine_module, "describe_plogic_cell", MagicMock(return_value={})
    )
    monkeypatch.setattr(cast("Any", engine_module).time, "sleep", lambda _s: None)
    monkeypatch.setattr(
        engine_module, "summary_metadata", MagicMock(side_effect=_summary_builder(cfg))
    )
    return stubs


def _run_setup(
    monkeypatch: pytest.MonkeyPatch,
    cfg: Path,
    *,
    engine_cls: type[_ASITriggerEngineBase] = ASISPIMEngine,
    sequence: useq.MDASequence | None = None,
) -> tuple[MagicMock, _ASITriggerEngineBase, dict[str, Any]]:
    _stub_hardware_calls(monkeypatch, cfg)
    core, engine = _build_engine(engine_cls)
    summary = engine.setup_sequence(sequence or _sequence())
    assert isinstance(summary, dict)
    return core, engine, cast("dict[str, Any]", summary)


@pytest.fixture
def cfg_file(tmp_path: Path) -> Path:
    path = tmp_path / "rig.cfg"
    path.write_text("Device,Camera,PVCAM,Camera-1\n", encoding="utf-8")
    return path


def _all_rows(settings: Settings, readout: float | None = 6.0) -> None:
    timing = settings.spim_timing
    timing.mode = "all_rows"
    timing.galvo_settle_ms = 2.0
    timing.readout_ms_override = readout


def _start(store: Path, seq: useq.MDASequence, meta: Any, name: str = "cam") -> Any:
    from pymmcore_gui._vendored.mda_handlers import handler_for_path

    writer = AsyncWriter(
        handler_for_path(store),
        name=name,
        reporter=lambda e, c: None,
        finish_reason=lambda: "completed",
    )
    writer.sequenceStarted(seq, meta)
    return writer


def _finish(writer: Any, seq: useq.MDASequence) -> None:
    for i, event in enumerate(seq):
        writer.frameReady(np.full((4, 4), i, dtype=np.uint16), event, {})
    writer.sequenceFinished(seq)


def _record(store: Path) -> dict[str, Any]:
    return cast(
        "dict[str, Any]",
        json.loads((store / ACQUISITION_NAME).read_text(encoding="utf-8")),
    )


def _write_run(
    tmp_path: Path, summary: dict[str, Any], seq: useq.MDASequence | None = None
) -> tuple[Path, dict[str, Any]]:
    seq = seq or _sequence()
    store = tmp_path / "exp.ome.zarr"
    writer = _start(store, seq, summary)
    _finish(writer, seq)
    return store, _record(store)


# ---------------------------------------------------------------------------
# content
# ---------------------------------------------------------------------------


def test_legacy_run_writes_one_record_with_the_expected_keys(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cfg_file: Path
) -> None:
    _core, engine, summary = _run_setup(monkeypatch, cfg_file)
    store, record = _write_run(tmp_path, summary)

    assert record["schema"] == 1
    assert record["errors"] == []
    assert set(record) == {
        "schema",
        "errors",
        "engine",
        "timing",
        "galvo_card_cached",
        "software",
        "hardware",
        "settings",
        "pixel_size",
        "started",
        "sequence",
        "summary",
    }
    assert sorted(p.name for p in store.glob(".acquisition*")) == [ACQUISITION_NAME]

    seq = _sequence()
    spim = cast("ASISPIMEngine", engine)
    timing = record["timing"]
    assert timing["mode"] == "legacy"
    assert timing["readout_ms"] == spim._readout_ms
    assert timing["readout_source"] == "fallback"
    assert spim._applied_timing is not None
    assert timing["applied_at_setup"] == dataclasses.asdict(spim._applied_timing)
    assert len(timing["channels"]) == 2
    # Legacy programs the first channel's exposure once: every entry shows what
    # the hardware got (see test_legacy_channels_record_what_the_hardware_got).
    for entry, channel in zip(timing["channels"], seq.channels, strict=True):
        held_on = channel.config in spim.hw.shutter_gated_wavelengths
        expected = spim._timing_for(spim._applied_timing.exposure_ms, held_on)
        assert entry["laser_held_on"] is held_on
        for key, value in dataclasses.asdict(expected).items():
            assert entry[key] == value, key
        assert entry["slice_period_ms"] == expected.slice_period_ms
        assert entry["volume_ms"] == expected.volume_ms(spim._num_slices)
        assert entry["config"] == channel.config
    assert record["engine"]["class"] == "ASISPIMEngine"
    assert record["engine"]["num_slices"] == 3
    # the summary is kept (device state), without the sequence and this record
    assert record["summary"]["devices"][0]["label"] == GALVO
    assert "mda_sequence" not in record["summary"]
    assert "acquisition" not in record["summary"].get("extra", {})
    assert "galvo_scan" in record["summary"]["extra"]


def _card_writes(core: MagicMock, prop: str) -> list[str]:
    """Every value written to the galvo card's *prop* through the core mock."""
    return [
        str(c.args[2])
        for c in core.setProperty.call_args_list
        if c.args[:2] == (GALVO, prop)
    ]


def test_legacy_channels_record_what_the_hardware_got(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cfg_file: Path
) -> None:
    # 488nm asks for 10 ms and 561nm for 20 ms; Legacy programs 10 ms for both.
    core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    _store, record = _write_run(tmp_path, summary)

    plogic = cast("Any", engine_module).configure_plogic_for_dual_nrt_pulses
    assert plogic.call_count == 1
    sent_pulse = plogic.call_args.args[0].camera_exposure_ms
    (card_duration,) = _card_writes(core, "SPIMLaserDuration(ms)")
    assert float(card_duration) == sent_pulse == 10.0

    timing = record["timing"]
    first, second = timing["channels"]
    for entry in (first, second):
        assert entry["exposure_ms"] == sent_pulse
        assert entry["camera_pulse_ms"] == sent_pulse
        assert entry["laser_pulse_ms"] == sent_pulse
        assert entry["hold_ms"] == float(card_duration)
        assert entry["slice_period_ms"] == 25.75 + float(card_duration)
        on_ms = entry["slice_period_ms"] if entry["laser_held_on"] else sent_pulse
        assert entry["laser_on_ms_per_plane"] == on_ms
        assert entry["laser_on_vs_pulsed"] == on_ms / sent_pulse
        assert "exposure_note" in entry
    # what each channel asked for is kept, named as requested, with the flag
    assert first["requested_exposure_ms"] == 10.0
    assert first["exposure_differs_from_request"] is False
    assert second["requested_exposure_ms"] == 20.0
    assert second["exposure_differs_from_request"] is True
    assert "first channel" in second["exposure_note"]
    assert "note" in timing and "programmed" in timing


def test_legacy_programmed_values_are_the_ones_sent(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    settings: Settings,
) -> None:
    # 10.1 ms is off PLogic's 0.25 ms clock: its cycle count is truncated, the
    # card gets the exposure as is, the timing model rounds it up. The All Rows
    # settle is changed so a settle taken from the settings would show.
    settings.spim_timing.galvo_settle_ms = 2.0
    seq = useq.MDASequence(
        channels=(
            useq.Channel(config="488nm", group="Lasers", exposure=10.1),
            useq.Channel(config="561nm", group="Lasers", exposure=10.1),
        ),
        z_plan=useq.ZRangeAround(range=2, step=1),
    )
    core, engine, summary = _run_setup(monkeypatch, cfg_file, sequence=seq)
    _store, record = _write_run(tmp_path, summary, seq)

    plogic = cast("Any", engine_module).configure_plogic_for_dual_nrt_pulses
    sent = plogic.call_args.args[0]
    pulses_per_ms = plogic.call_args.args[4]
    assert pulses_per_ms == engine.hw.pulses_per_ms
    cycles = int(sent.camera_exposure_ms * pulses_per_ms)
    assert cycles == 40
    programmed = record["timing"]["programmed"]
    assert programmed["plogic_camera_pulse_ms"] == cycles / pulses_per_ms == 10.0
    assert programmed["plogic_laser_pulse_ms"] == cycles / pulses_per_ms
    (card_duration,) = _card_writes(core, "SPIMLaserDuration(ms)")
    assert programmed["card_laser_duration_ms"] == float(card_duration) == 10.1
    (card_camera,) = _card_writes(core, "SPIMCameraDuration(ms)")
    assert programmed["card_camera_duration_ms"] == float(card_camera)
    settle_writes = _card_writes(core, "SPIMDelayBeforeLaser(ms)")
    assert programmed["card_settle_ms"] == float(settle_writes[-1]) == 25.75
    (side,) = _card_writes(core, "SPIMDelayBeforeSide(ms)")
    assert programmed["card_delay_before_side_ms"] == float(side)
    # the model's own rounding is the other number, and is not the one sent
    assert record["timing"]["applied_at_setup"]["camera_pulse_ms"] == 10.25
    assert "timing model" in record["timing"]["note"]
    # the light dose follows the values sent: the truncated PLogic pulse, and the
    # card's settle plus its duration as the period (not the model's 10.25 / 36.0)
    sent_period = float(settle_writes[-1]) + float(card_duration)
    assert sent_period == pytest.approx(35.85)
    pulsed, held = record["timing"]["channels"]
    assert pulsed["camera_pulse_ms"] == 10.25  # the model, kept as the model
    assert pulsed["laser_held_on"] is False
    assert pulsed["laser_on_ms_per_plane"] == programmed["plogic_laser_pulse_ms"]
    assert pulsed["laser_on_vs_pulsed"] == 1.0
    assert held["laser_held_on"] is True
    assert held["laser_on_ms_per_plane"] == pytest.approx(sent_period)
    assert held["laser_on_vs_pulsed"] == pytest.approx(
        sent_period / programmed["plogic_laser_pulse_ms"]
    )
    for entry in (pulsed, held):
        assert "timing.programmed" in entry["exposure_note"]
        assert "what the hardware got" not in entry["exposure_note"]


def test_legacy_dose_ignores_a_readout_override_the_card_never_got(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    settings: Settings,
) -> None:
    # A 30 ms readout stretches the timing model's hold and period; Legacy sends
    # the card the exposure and its fixed settle regardless.
    settings.spim_timing.readout_ms_override = 30.0
    core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    _store, record = _write_run(tmp_path, summary)

    plogic = cast("Any", engine_module).configure_plogic_for_dual_nrt_pulses
    sent_pulse = plogic.call_args.args[0].camera_exposure_ms
    (card_duration,) = _card_writes(core, "SPIMLaserDuration(ms)")
    settle = float(_card_writes(core, "SPIMDelayBeforeLaser(ms)")[-1])
    sent_period = settle + float(card_duration)
    assert sent_period == 35.75
    pulsed, held = record["timing"]["channels"]
    # the model's period is the other number, and is not the one sent
    assert held["slice_period_ms"] != sent_period
    assert pulsed["laser_on_ms_per_plane"] == sent_pulse
    assert held["laser_on_ms_per_plane"] == sent_period
    assert held["laser_on_vs_pulsed"] == sent_period / sent_pulse
    assert record["timing"]["programmed"]["card_laser_duration_ms"] == float(
        card_duration
    )


def test_all_rows_run_records_the_planned_timing_and_the_light_ratio(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    settings: Settings,
) -> None:
    _all_rows(settings, readout=6.0)
    _core, engine, summary = _run_setup(monkeypatch, cfg_file)
    _store, record = _write_run(tmp_path, summary)
    spim = cast("ASISPIMEngine", engine)

    timing = record["timing"]
    assert timing["mode"] == "all_rows"
    assert timing["readout_ms"] == 6.0
    assert timing["readout_source"] == "override"
    assert timing["settings"] == settings.spim_timing.model_dump(mode="json")
    # a prediction: the note names where it can differ from the engine
    assert "programmed" not in timing
    assert "setup exposure" in timing["note"]
    assert "config group" in timing["note"]
    pulsed, held = timing["channels"]
    assert "requested_exposure_ms" not in pulsed
    for entry, held_on in ((pulsed, False), (held, True)):
        expected = spim._timing_for(entry["exposure_ms"], held_on)
        assert entry["laser_held_on"] is held_on
        assert entry["camera_pulse_ms"] == expected.camera_pulse_ms
        assert entry["laser_pulse_ms"] == expected.laser_pulse_ms
        assert entry["laser_delay_ms"] == expected.laser_delay_ms
        assert entry["settle_ms"] == expected.settle_ms
        assert entry["hold_ms"] == expected.hold_ms
        assert entry["slice_period_ms"] == expected.slice_period_ms
        assert entry["text"] == expected.describe(spim._num_slices)
    # the pulsed line is lit for its pulse, the held-on line for the slice period
    assert pulsed["laser_on_ms_per_plane"] == pulsed["laser_pulse_ms"]
    assert pulsed["laser_on_vs_pulsed"] == 1.0
    assert held["laser_on_ms_per_plane"] == held["slice_period_ms"]
    assert held["laser_on_vs_pulsed"] == pytest.approx(
        held["slice_period_ms"] / held["laser_pulse_ms"]
    )
    assert held["laser_on_vs_pulsed"] > 1.0
    # the first channel's entry is what the card was programmed with
    assert spim._applied_timing is not None
    assert timing["applied_at_setup"]["camera_pulse_ms"] == (
        spim._applied_timing.camera_pulse_ms
    )


def test_all_lasers_preset_names_the_held_on_and_the_pulsed_lines(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    settings: Settings,
) -> None:
    # AllLasers drives every line; only the shutter-gated 561 nm is held on, the
    # diode lines keep per-frame blanking, so the per-plane number is 561 nm's.
    _all_rows(settings, readout=6.0)
    seq = useq.MDASequence(
        channels=(
            useq.Channel(config="AllLasers", group="Lasers", exposure=10.0),
            useq.Channel(config="488nm", group="Lasers", exposure=10.0),
            useq.Channel(config="561nm", group="Lasers", exposure=10.0),
        ),
        z_plan=useq.ZRangeAround(range=2, step=1),
    )
    _core, engine, summary = _run_setup(monkeypatch, cfg_file, sequence=seq)
    _store, record = _write_run(tmp_path, summary, seq)
    hw = engine.hw
    assert hw.shutter_gated_wavelengths == ("561nm",)
    every_line = sorted(hw.laser_bnc_addr)
    others = [w for w in every_line if w != "561nm"]

    all_lasers, diode, gated = record["timing"]["channels"]
    assert all_lasers["laser_held_on"] is True
    assert all_lasers["held_on_wavelengths"] == ["561nm"]
    assert all_lasers["pulsed_wavelengths"] == others
    assert "561nm" in all_lasers["laser_on_note"]
    assert "laser_pulse_ms" in all_lasers["laser_on_note"]
    assert all_lasers["laser_on_ms_per_plane"] == all_lasers["slice_period_ms"]
    assert diode["held_on_wavelengths"] == []
    assert diode["pulsed_wavelengths"] == ["488nm"]
    assert "laser_on_note" not in diode
    assert gated["held_on_wavelengths"] == ["561nm"]
    assert gated["pulsed_wavelengths"] == []
    assert "laser_on_note" not in gated


def test_readout_source_names_where_the_readout_came_from(
    monkeypatch: pytest.MonkeyPatch,
    cfg_file: Path,
    settings: Settings,
) -> None:
    _all_rows(settings, readout=None)
    _stub_hardware_calls(monkeypatch, cfg_file)

    def source(reported: float | None, override: float | None) -> tuple[str, float]:
        settings.spim_timing.readout_ms_override = override
        _core, engine = _build_engine()
        spim = cast("ASISPIMEngine", engine)
        monkeypatch.setattr(spim, "_reported_readout_ms", lambda: reported)
        summary = spim.setup_sequence(_sequence())
        assert isinstance(summary, dict)
        record = summary["extra"]["acquisition"]
        return record["timing"]["readout_source"], record["timing"]["readout_ms"]

    assert source(8.0, None) == ("camera_reported", 8.0)
    assert source(None, None) == ("fallback", settings.spim_timing.fallback_readout_ms)
    assert source(8.0, 5.0) == ("override", 5.0)


def test_software_hardware_settings_and_pixel_size(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    settings: Settings,
) -> None:
    settings.spim_timing.margin_ms = 0.75
    _core, engine, summary = _run_setup(monkeypatch, cfg_file)
    _store, record = _write_run(tmp_path, summary)

    software = record["software"]
    for package in ("pymmcore-gui", "pymmcore-plus", "useq-schema"):
        assert software[package]["version"] == importlib.metadata.version(package)
    assert "python" in software

    hardware = record["hardware"]
    # every constant but the unused dataclass default ``cfg_path``
    expected_constants = json.loads(json.dumps(dataclasses.asdict(engine.hw)))
    expected_constants.pop("cfg_path")
    assert hardware["constants"] == expected_constants
    assert "cfg_path" not in hardware["constants"]
    assert hardware["cfg_mtime_utc"] == datetime.fromtimestamp(
        cfg_file.stat().st_mtime, timezone.utc
    ).isoformat(timespec="seconds")
    assert "when this record was built" in hardware["cfg_note"]
    assert hardware["cfg_name"] == "rig.cfg"
    assert hardware["cfg_path"] == str(cfg_file)
    assert hardware["cfg_sha256"] == hashlib.sha256(cfg_file.read_bytes()).hexdigest()

    for section in ("spim_timing", "galvo", "spectral", "mda_writer", "focus"):
        assert record["settings"][section] == getattr(settings, section).model_dump(
            mode="json"
        )
    assert record["settings"]["spim_timing"]["margin_ms"] == 0.75

    assert record["pixel_size"]["value_um"] == 0.0
    assert record["pixel_size"]["image_infos_um"] == [0.0]
    assert "image_infos" in record["pixel_size"]["source"]
    assert "Argus ignores" in record["pixel_size"]["source"]
    assert "sequenceStarted" in record["started"]["taken"]
    assert "not the runner's t0" in record["started"]["taken"]
    # cached card values from the summary, not a device read
    assert record["galvo_card_cached"]["values"] == {
        "FilterFreqY(kHz)": "0.4",
        "FilterFreqX(kHz)": "1.0",
    }


SHA_A = "a" * 40
SHA_B = "b" * 40


class _FakeDist:
    """Just enough of ``importlib.metadata.Distribution`` for ``_package_entry``."""

    def __init__(self, version: str, direct_url: dict[str, Any] | None) -> None:
        self.version = version
        self._direct = direct_url

    def read_text(self, name: str) -> str | None:
        assert name == "direct_url.json"
        return None if self._direct is None else json.dumps(self._direct)


def test_checkout_commit_reads_head_of_a_plain_checkout(tmp_path: Path) -> None:
    git = tmp_path / ".git"
    (git / "refs" / "heads").mkdir(parents=True)
    (git / "HEAD").write_text("ref: refs/heads/main\n", encoding="utf-8")
    (git / "refs" / "heads" / "main").write_text(SHA_A + "\n", encoding="utf-8")
    assert _acquisition_record._checkout_commit(tmp_path) == SHA_A
    # a ref only in packed-refs
    (git / "refs" / "heads" / "main").unlink()
    (git / "packed-refs").write_text(
        f"# pack-refs\n{SHA_B} refs/heads/other\n{SHA_A} refs/heads/main\n^{SHA_B}\n",
        encoding="utf-8",
    )
    assert _acquisition_record._checkout_commit(tmp_path) == SHA_A
    # a detached HEAD
    (git / "HEAD").write_text(SHA_B + "\n", encoding="utf-8")
    assert _acquisition_record._checkout_commit(tmp_path) == SHA_B


def test_checkout_commit_follows_a_worktree_git_file(tmp_path: Path) -> None:
    main = tmp_path / "main" / ".git"
    wt_git = main / "worktrees" / "topic"
    (main / "refs" / "heads").mkdir(parents=True)
    wt_git.mkdir(parents=True)
    (main / "refs" / "heads" / "topic").write_text(SHA_B + "\n", encoding="utf-8")
    (wt_git / "HEAD").write_text("ref: refs/heads/topic\n", encoding="utf-8")
    (wt_git / "commondir").write_text("../..\n", encoding="utf-8")
    work = tmp_path / "work"
    work.mkdir()
    (work / ".git").write_text(f"gitdir: {wt_git}\n", encoding="utf-8")
    assert _acquisition_record._checkout_commit(work) == SHA_B


def test_checkout_commit_is_none_when_it_cannot_be_read(tmp_path: Path) -> None:
    assert _acquisition_record._checkout_commit(tmp_path) is None  # no .git
    (tmp_path / ".git").mkdir()
    (tmp_path / ".git" / "HEAD").write_text("ref: refs/heads/x\n", encoding="utf-8")
    assert _acquisition_record._checkout_commit(tmp_path) is None  # ref missing
    (tmp_path / ".git" / "HEAD").write_text("garbage\n", encoding="utf-8")
    assert _acquisition_record._checkout_commit(tmp_path) is None


def test_checkout_commit_matches_git_for_this_checkout() -> None:
    import shutil
    import subprocess
    from pathlib import Path

    root = Path(__file__).resolve().parents[1]
    if not (root / ".git").exists() or shutil.which("git") is None:
        pytest.skip("not a git checkout")
    result = subprocess.run(
        ["git", "-C", str(root), "rev-parse", "HEAD"],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:  # e.g. git refuses the checkout's owner
        pytest.skip(f"git cannot read this checkout: {result.stderr.strip()}")
    assert _acquisition_record._checkout_commit(root) == result.stdout.strip()


def test_an_editable_install_records_its_source_and_checkout_commit(
    tmp_path: Path,
) -> None:
    git = tmp_path / ".git"
    (git / "refs" / "heads").mkdir(parents=True)
    (git / "HEAD").write_text("ref: refs/heads/main\n", encoding="utf-8")
    (git / "refs" / "heads" / "main").write_text(SHA_A + "\n", encoding="utf-8")
    dist = _FakeDist(
        "0.3.1.dev23+g7633756b8",
        {"url": tmp_path.as_uri(), "dir_info": {"editable": True}},
    )
    entry = _acquisition_record._package_entry(dist)
    assert entry["version"] == "0.3.1.dev23+g7633756b8"
    assert entry["editable"] is True
    assert entry["source_dir"] == str(tmp_path)
    assert entry["checkout_commit"] == SHA_A
    assert "commit" not in entry
    assert "install-time metadata" in entry["version_note"]
    # item 3: what the commit does not cover
    assert "Uncommitted edits" in entry["checkout_commit_note"]
    # an editable install with no readable checkout still carries the note
    lost = _acquisition_record._package_entry(
        _FakeDist(
            "0.3.1",
            {"url": (tmp_path / "gone").as_uri(), "dir_info": {"editable": True}},
        )
    )
    assert "checkout_commit" not in lost
    assert "install-time metadata" in lost["version_note"]


def test_a_non_editable_install_is_marked_and_a_vcs_install_keeps_its_commit() -> None:
    plain = _acquisition_record._package_entry(_FakeDist("1.2.3", None))
    assert plain["editable"] is False
    assert "checkout_commit" not in plain
    # a wheel's version is exact: no note
    assert "version_note" not in plain
    vcs = _acquisition_record._package_entry(
        _FakeDist(
            "0.1",
            {
                "url": "https://example.invalid/opym",
                "vcs_info": {"vcs": "git", "commit_id": SHA_B},
            },
        )
    )
    assert vcs["commit"] == SHA_B
    assert vcs["editable"] is False
    assert "version_note" not in vcs
    # an unreadable direct_url.json still gives the version
    broken = _acquisition_record._package_entry(_FakeDist("9", {"url": 5}))
    assert broken["version"] == "9"


def test_one_odd_package_entry_does_not_drop_the_software_part(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    real = importlib.metadata.distribution

    def distribution(name: str) -> Any:
        if name == "useq-schema":
            return _FakeDist("0.9", {"vcs_info": "git"})
        return real(name)

    monkeypatch.setattr(importlib.metadata, "distribution", distribution)
    _acquisition_record._software.cache_clear()
    try:
        software = _acquisition_record._software()
    finally:
        _acquisition_record._software.cache_clear()
    assert software["useq-schema"]["version"] == "0.9"
    assert "entry_error" in software["useq-schema"]
    # the other packages and the python version are still there
    assert software["pymmcore-gui"]["version"] == real("pymmcore-gui").version
    assert "python" in software
    # and it is JSON, so the part is kept
    assert _acquisition_record.json_safe(software)["useq-schema"]["entry_error"]


def test_missing_cfg_file_is_recorded_without_a_hash(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    _core, _engine, summary = _run_setup(monkeypatch, tmp_path / "absent.cfg")
    _store, record = _write_run(tmp_path, summary)
    assert record["hardware"]["cfg_sha256"] is None
    assert "cfg_sha256_error" in record["hardware"]


def test_time_anchors_are_taken_at_sequence_started(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cfg_file: Path
) -> None:
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    wall0, mono0, perf0 = time.time(), time.monotonic(), time.perf_counter()
    _store, record = _write_run(tmp_path, summary)
    wall1, mono1, perf1 = time.time(), time.monotonic(), time.perf_counter()

    started = record["started"]
    assert wall0 <= started["time_time_s"] <= wall1
    assert mono0 <= started["monotonic_s"] <= mono1
    assert perf0 <= started["perf_counter_s"] <= perf1
    utc = datetime.fromisoformat(started["utc"])
    assert utc.utcoffset() is not None
    assert utc.utcoffset().total_seconds() == 0  # type: ignore[union-attr]
    assert abs(utc.timestamp() - started["time_time_s"]) < 5


def test_the_original_sequence_is_recorded(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cfg_file: Path
) -> None:
    seq = _sequence()
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file, sequence=seq)
    _store, record = _write_run(tmp_path, summary, seq)
    assert useq.MDASequence.model_validate(record["sequence"]) == seq


def test_stationary_engine_record_has_no_timing_part(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cfg_file: Path
) -> None:
    _core, _engine, summary = _run_setup(
        monkeypatch, cfg_file, engine_cls=ASIStationaryTriggerEngine
    )
    _store, record = _write_run(tmp_path, summary)
    assert record["engine"]["class"] == "ASIStationaryTriggerEngine"
    assert "timing" not in record
    assert record["errors"] == []


# ---------------------------------------------------------------------------
# spectral stores
# ---------------------------------------------------------------------------


def test_spectral_stores_record_their_channel_and_crop_rect(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    settings: Settings,
) -> None:
    spectral = settings.spectral
    spectral.enabled = True
    rects = {
        "mNG_488nm": (10, 20, 300, 200),
        "mScarlet_561nm": (15, 25, 310, 210),
    }
    ready = []
    for channel in spectral.channels:
        if channel.name in rects:
            channel.rect = rects[channel.name]
            ready.append(channel)
    seq = _sequence()
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file, sequence=seq)

    monkeypatch.setattr(
        "pymmcore_gui._async_writer.report_background_exception", lambda e, c="": None
    )
    handler = SpectralChannelHandler(
        tmp_path / "acq.ome.zarr",
        ready,
        "Lasers",
        "AllLasers",
        mmcore=MagicMock(),
    )
    handler.sequenceStarted(seq, summary)
    handler.sequenceFinished(seq)

    for name, rect in rects.items():
        store = tmp_path / f"acq_{name}.ome.zarr"
        record = _record(store)
        assert record["spectral"]["this_store"]["name"] == name
        assert record["spectral"]["this_store"]["rect_xywh"] == list(rect)
        assert record["spectral"]["channel_names"] == list(rects)
        # the store's own sequence has its channels collapsed; this one does not
        assert [c["config"] for c in record["sequence"]["channels"]] == [
            "488nm",
            "561nm",
        ]
        assert record["errors"] == []


def test_a_plain_camera_store_has_no_spectral_part(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    settings: Settings,
) -> None:
    settings.spectral.enabled = True
    for channel in settings.spectral.channels:
        channel.rect = (0, 0, 10, 10)
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    _store, record = _write_run(tmp_path, summary)
    assert "spectral" not in record


# ---------------------------------------------------------------------------
# when nothing is written, and what stays the same
# ---------------------------------------------------------------------------


def _relpaths(root: Path) -> set[str]:
    return {str(p.relative_to(root)) for p in root.rglob("*")}


def test_no_record_without_the_engines_half(tmp_path: Path) -> None:
    seq = _sequence()
    store = tmp_path / "exp.ome.zarr"
    writer = _start(store, seq, {"extra": {}})
    _finish(writer, seq)
    assert not (store / ACQUISITION_NAME).exists()
    assert build_start_text({}, seq, store_label="x") is None


def test_the_run_writes_nothing_else_and_changes_no_existing_file(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cfg_file: Path
) -> None:
    seq = _sequence()
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    without = {k: v for k, v in summary.items() if k != "extra"}

    ref = tmp_path / "ref.ome.zarr"
    _finish(_start(ref, seq, without), seq)
    store = tmp_path / "exp.ome.zarr"
    _finish(_start(store, seq, summary), seq)

    assert _relpaths(ref) <= _relpaths(store)
    assert _relpaths(store) - _relpaths(ref) == {ACQUISITION_NAME, ".galvo_scan.json"}
    assert not list(store.rglob("*.part"))
    for name in (".zattrs", ".zgroup", "p0/.zarray"):
        assert (store / name).read_bytes() == (ref / name).read_bytes(), name
    assert (store / ".galvo_scan.json").is_file()


def test_an_existing_record_is_not_overwritten(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    caplog: pytest.LogCaptureFixture,
) -> None:
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    seq = _sequence()
    store = tmp_path / "exp.ome.zarr"
    first = _start(store, seq, summary)
    first_text = (store / ACQUISITION_NAME).read_text(encoding="utf-8")
    # a second start on the same store (a lazily restarted writer) leaves it alone
    first._write_acquisition_sidecar(seq, summary)
    assert (store / ACQUISITION_NAME).read_text(encoding="utf-8") == first_text
    (store / ACQUISITION_NAME).write_text("sentinel\n", encoding="utf-8")
    caplog.clear()
    with caplog.at_level(logging.WARNING, logger="pymmcore_gui._async_writer"):
        first._write_acquisition_sidecar(seq, summary)
    assert (store / ACQUISITION_NAME).read_text(encoding="utf-8") == "sentinel\n"
    warned = [r for r in caplog.records if r.levelno == logging.WARNING]
    assert len(warned) == 1
    assert "another start" in warned[0].getMessage()
    assert not list(store.rglob("*.part"))
    _finish(first, seq)


# ---------------------------------------------------------------------------
# guards: a part that raises, a write that fails
# ---------------------------------------------------------------------------


def test_an_engine_part_that_raises_is_left_out_and_named(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    caplog: pytest.LogCaptureFixture,
) -> None:
    _stub_hardware_calls(monkeypatch, cfg_file)
    _core, engine = _build_engine()
    calls = {"n": 0}
    real = ASISPIMEngine._timing_for

    def flaky(exposure_ms: float, laser_held_on: bool) -> Any:
        calls["n"] += 1
        if calls["n"] > 1:  # the first call is setup's own
            raise RuntimeError("no timing today")
        return real(cast("ASISPIMEngine", engine), exposure_ms, laser_held_on)

    monkeypatch.setattr(engine, "_timing_for", flaky)
    with caplog.at_level(logging.WARNING, logger=_acquisition_record.logger.name):
        summary = engine.setup_sequence(_sequence())
    assert isinstance(summary, dict)

    store, record = _write_run(tmp_path, cast("dict[str, Any]", summary))
    assert "timing" not in record
    assert [e for e in record["errors"] if e.startswith("timing:")]
    assert "no timing today" in "".join(record["errors"])
    for kept in ("engine", "software", "hardware", "settings", "started", "summary"):
        assert kept in record, kept
    assert any("'timing' left out" in r.getMessage() for r in caplog.records)
    assert (store / ACQUISITION_NAME).is_file()


def test_a_writer_part_that_cannot_be_serialised_is_left_out_and_named(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cfg_file: Path
) -> None:
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    summary["mda_sequence"] = object()  # not JSON, not a sequence
    store, record = _write_run(tmp_path, summary)
    assert "sequence" not in record
    assert any(e.startswith("sequence:") for e in record["errors"])
    assert "timing" in record
    assert (store / ACQUISITION_NAME).is_file()


def test_nan_in_the_summary_stays_strict_json(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cfg_file: Path
) -> None:
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    summary["position"] = {"x": float("nan"), "y": float("inf")}
    store, _record_ = _write_run(tmp_path, summary)
    text = (store / ACQUISITION_NAME).read_text(encoding="utf-8")
    assert "NaN" not in text
    assert json.loads(text)["summary"]["position"] == {"x": None, "y": None}


def test_engine_record_builder_never_raises_on_a_broken_engine() -> None:
    record = build_engine_record(object(), _sequence(), {})
    assert record["errors"]  # every part named, none raised
    assert "engine" not in record


def test_a_failing_write_logs_a_warning_and_the_run_is_unchanged(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    caplog: pytest.LogCaptureFixture,
) -> None:
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    seq = _sequence()
    ref = tmp_path / "ref.ome.zarr"
    ref_writer = _start(ref, seq, {})
    _finish(ref_writer, seq)

    def _boom(src: Any, dst: Any, *a: Any, **k: Any) -> None:
        if str(src).endswith(ACQUISITION_NAME + ".part"):
            raise OSError("disk gone")
        os.replace(src, dst, *a, **k)

    class _OS:
        replace = staticmethod(_boom)

        def __getattr__(self, name: str) -> Any:
            return getattr(os, name)

    store = tmp_path / "exp.ome.zarr"
    # only this record's os.replace fails (zarr and the galvo sidecar use it too)
    monkeypatch.setattr("pymmcore_gui._async_writer.os", _OS())
    with caplog.at_level(logging.WARNING, logger="pymmcore_gui._async_writer"):
        writer = _start(store, seq, summary)
    monkeypatch.undo()
    _finish(writer, seq)

    assert writer.frames_written == len(list(seq))
    assert not writer.incomplete
    assert not (store / ACQUISITION_NAME).exists()
    assert not list(store.rglob("*.part"))
    warnings = [r for r in caplog.records if ACQUISITION_NAME in r.getMessage()]
    assert len(warnings) == 1
    assert warnings[0].levelno == logging.WARNING
    # the other outputs are exactly the reference run's (plus the galvo sidecar)
    assert _relpaths(store) - _relpaths(ref) == {".galvo_scan.json"}


def test_an_unwritable_folder_logs_a_warning_and_never_raises(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cfg_file: Path,
    caplog: pytest.LogCaptureFixture,
) -> None:
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    seq = _sequence()
    store = tmp_path / "exp.ome.zarr"
    writer = _start(store, seq, {})  # created without a record
    real_write = type(store).write_text

    def deny(self: Path, *a: Any, **k: Any) -> int:
        if self.name == ACQUISITION_NAME + ".part":
            raise PermissionError("read-only share")
        return real_write(self, *a, **k)

    monkeypatch.setattr(type(store), "write_text", deny)
    with caplog.at_level(logging.WARNING, logger="pymmcore_gui._async_writer"):
        writer.sequenceStarted(seq, summary)  # must not raise
    monkeypatch.undo()
    _finish(writer, seq)
    assert not (store / ACQUISITION_NAME).exists()
    assert any(
        ACQUISITION_NAME in r.getMessage() and r.levelno == logging.WARNING
        for r in caplog.records
    )


# ---------------------------------------------------------------------------
# the engine makes the same device calls with and without the record
# ---------------------------------------------------------------------------


def _calls(
    monkeypatch: pytest.MonkeyPatch,
    cfg: Path,
    engine_cls: type[_ASITriggerEngineBase],
    *,
    with_record: bool,
) -> list[Any]:
    with monkeypatch.context() as m:
        if not with_record:
            m.setattr(engine_module, "_attach_acquisition_record", lambda *a: None)
        stubs = _stub_hardware_calls(m, cfg)
        core, engine = _build_engine(engine_cls)
        engine.setup_sequence(_sequence())
        out: list[Any] = [("core", list(core.mock_calls))]
        out += [(name, list(stub.mock_calls)) for name, stub in sorted(stubs.items())]
        # the worker pool and every other mock the engine holds
        pool = engine._worker_pool
        assert pool is not None
        out.append(("pool", list(cast("MagicMock", pool).mock_calls)))
        return out


@pytest.mark.parametrize(
    "engine_cls",
    [ASISPIMEngine, ASIStationaryTriggerEngine],
    ids=["spim", "stationary"],
)
@pytest.mark.parametrize("mode", ["legacy", "all_rows"])
def test_setup_makes_the_same_device_calls_in_the_same_order(
    monkeypatch: pytest.MonkeyPatch,
    cfg_file: Path,
    settings: Settings,
    engine_cls: type[_ASITriggerEngineBase],
    mode: str,
) -> None:
    """No device read or write is added by the record (a healthy setup)."""
    if mode == "all_rows":
        _all_rows(settings)
    baseline = _calls(monkeypatch, cfg_file, engine_cls, with_record=False)
    with_record = _calls(monkeypatch, cfg_file, engine_cls, with_record=True)
    assert baseline == with_record
    assert baseline[0][1], "the pin must see real core calls"


def test_the_pin_sees_a_device_read_added_to_the_record(
    monkeypatch: pytest.MonkeyPatch, cfg_file: Path
) -> None:
    """Control for the pin above: one added core read must make it differ."""
    real = _acquisition_record._engine_part

    def reading(engine: Any) -> Any:
        engine.mmcore.getProperty(GALVO, "FilterFreqY(kHz)")
        return real(engine)

    baseline = _calls(monkeypatch, cfg_file, ASISPIMEngine, with_record=True)
    monkeypatch.setattr(_acquisition_record, "_engine_part", reading)
    changed = _calls(monkeypatch, cfg_file, ASISPIMEngine, with_record=True)
    assert baseline != changed


def test_the_summary_is_unchanged_but_for_the_extra_acquisition_key(
    monkeypatch: pytest.MonkeyPatch, cfg_file: Path
) -> None:
    _core, _engine, summary = _run_setup(monkeypatch, cfg_file)
    assert set(summary["extra"]) == {"galvo_scan", "acquisition"}
    json.dumps(summary["extra"]["acquisition"], allow_nan=False)


def test_a_non_dict_extra_is_left_alone(
    monkeypatch: pytest.MonkeyPatch, cfg_file: Path
) -> None:
    _stub_hardware_calls(monkeypatch, cfg_file)
    odd: dict[str, Any] = {"extra": 5}
    monkeypatch.setattr(engine_module, "summary_metadata", MagicMock(return_value=odd))
    _core, engine = _build_engine()
    assert engine.setup_sequence(_sequence()) is odd
    assert odd == {"extra": 5}
