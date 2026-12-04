"""The settings file on disk: atomic serialized writes, unreadable files, bad values.

Every test redirects the file to ``tmp_path`` and turns the write path on (it is
off under pytest otherwise), like the app at startup.
"""

from __future__ import annotations

import json
import logging
import os
import threading
from pathlib import Path
from typing import TYPE_CHECKING, Any
from unittest.mock import patch

import pytest

from pymmcore_gui import _settings
from pymmcore_gui._settings import SettingsV1, SliceCalibrationV1

if TYPE_CHECKING:
    from collections.abc import Iterator

WRITER_THREAD = "pmm-settings-writer"
LOGGER = "pymmcore_gui._settings"


@pytest.fixture
def settings_file(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Iterator[Path]:
    """The app's settings file, moved to *tmp_path*, read and written as in the app."""
    path = tmp_path / "pmm_settings.json"
    monkeypatch.setattr(_settings, "SETTINGS_FILE_NAME", path)
    monkeypatch.setattr(_settings, "TESTING", False)
    monkeypatch.delenv("MMGUI_NO_SETTINGS", raising=False)
    for name in list(os.environ):
        if name.upper().startswith("PMM_"):
            monkeypatch.delenv(name)
    yield path
    # no write may still run (or land) after the test
    assert _settings._WRITER.wait_idle(timeout=10)


def _writer_threads() -> list[threading.Thread]:
    return [t for t in threading.enumerate() if t.name == WRITER_THREAD]


def _start(path: Path, text: str | bytes) -> SettingsV1:
    """Write *text* as the settings file and build the settings as at startup."""
    if isinstance(text, bytes):
        path.write_bytes(text)
    else:
        path.write_text(text, encoding="utf-8")
    return SettingsV1()


def _fresh() -> SettingsV1:
    """Default settings, not read from the file."""
    with patch.object(_settings, "TESTING", True):
        return SettingsV1()


# ---- writes -----------------------------------------------------------------------


def _state(entries: int, tag: int) -> SettingsV1:
    """A settings state whose JSON size grows with *entries*."""
    s = _fresh()
    s.focus.offsets = {f"preset{i}": tag + i / 1000 for i in range(entries)}
    s.galvo.live_offset_deg = -tag / 1000
    return s


def test_overlapping_flushes_leave_valid_json_and_the_last_state(
    settings_file: Path,
) -> None:
    """Several threads flushing at once (galvo nudges, timing edits, close)."""
    sizes = (1, 40, 300, 7)
    states = [
        [_state(n, 10 * k + 1), _state(n // 2 + 1, 10 * k + 2)]
        for k, n in enumerate(sizes)
    ]
    valid = {
        json.dumps(json.loads(s._settings_json())) for pair in states for s in pair
    }
    barrier = threading.Barrier(len(states))
    errors: list[str] = []

    def flush_many(pair: list[SettingsV1]) -> None:
        barrier.wait()
        for i in range(25):
            pair[i % 2].flush(timeout=10)
            text = settings_file.read_text(encoding="utf-8")
            try:
                on_disk = json.loads(text)
            except ValueError as e:
                errors.append(f"invalid JSON after a flush: {e}: ...{text[-40:]!r}")
                continue
            if json.dumps(on_disk) not in valid:
                errors.append(f"file is not any flushed state: {text[:60]!r}")

    threads = [threading.Thread(target=flush_many, args=(p,)) for p in states]
    for t in threads:
        t.start()
    for t in threads:
        t.join(30)
    assert not errors, f"{len(errors)} bad reads, first: {errors[0]}"

    last = _state(12, 99)
    last.flush(timeout=10)
    assert settings_file.read_text(encoding="utf-8") == last._settings_json()


def test_queued_flushes_write_only_the_newest_and_never_an_older_one_after_it(
    settings_file: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A slow disk: texts queued behind a running write collapse to the newest."""
    real_write = _settings._write_file_atomic
    started, release = threading.Event(), threading.Event()
    written: list[str] = []

    def slow_write(path: Path, text: str) -> None:
        started.set()
        release.wait(10)
        written.append(text)
        real_write(path, text)

    monkeypatch.setattr(_settings, "_write_file_atomic", slow_write)
    a, b, c = _state(1, 1), _state(2, 2), _state(3, 3)
    a.flush()
    assert started.wait(10)  # the writer is inside the write of a
    b.flush()
    c.flush()
    release.set()
    assert _settings._WRITER.wait_idle(timeout=10)
    c_text = c._settings_json()
    assert written == [a._settings_json(), c_text]
    assert settings_file.read_text(encoding="utf-8") == c_text

    # a direct write (_write_settings) supersedes a queued older text as well
    started.clear()
    release.clear()
    written.clear()
    a.flush()
    assert started.wait(10)
    b.flush()  # queued behind a
    t = threading.Thread(target=c._write_settings)
    t.start()
    for _ in range(1000):  # until c has taken b's place
        if not _settings._WRITER._pending:
            break
        threading.Event().wait(0.01)
    assert not _settings._WRITER._pending
    release.set()
    t.join(10)
    assert _settings._WRITER.wait_idle(timeout=10)
    assert written == [a._settings_json(), c_text]
    assert settings_file.read_text(encoding="utf-8") == c_text


class _CrashingFile:
    """A text file whose write stores half the text, then fails (disk full)."""

    def __init__(self, f: Any) -> None:
        self._f = f

    def __enter__(self) -> _CrashingFile:
        return self

    def __exit__(self, *exc: object) -> None:
        self._f.close()

    def write(self, text: str) -> int:
        self._f.write(text[: len(text) // 2])
        self._f.flush()
        raise OSError(28, "No space left on device")

    def __getattr__(self, name: str) -> Any:
        return getattr(self._f, name)


def test_a_write_that_fails_halfway_leaves_the_previous_file(
    settings_file: Path,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    before = _state(5, 1)
    before.flush(timeout=10)
    previous = settings_file.read_bytes()

    real_open = Path.open

    def crashing_open(self: Path, mode: str = "r", *args: Any, **kwargs: Any) -> Any:
        f = real_open(self, mode, *args, **kwargs)
        return _CrashingFile(f) if "w" in mode else f

    caplog.set_level(logging.ERROR, logger=LOGGER)
    with monkeypatch.context() as m:
        m.setattr(Path, "open", crashing_open)
        _state(200, 2).flush(timeout=10)  # must not raise
    assert settings_file.read_bytes() == previous
    assert json.loads(previous)  # and it is still valid
    assert sorted(p.name for p in settings_file.parent.iterdir()) == [
        settings_file.name
    ]  # no temporary file left behind
    errors = [r for r in caplog.records if r.levelno == logging.ERROR]
    assert len(errors) == 1
    assert "previous file is unchanged" in errors[0].getMessage()
    assert errors[0].exc_info is not None  # with the traceback

    # the next write works again
    after = _state(3, 3)
    after.flush(timeout=10)
    assert settings_file.read_text(encoding="utf-8") == after._settings_json()


def test_a_flush_that_cannot_serialize_logs_and_does_not_raise(
    settings_file: Path, caplog: pytest.LogCaptureFixture
) -> None:
    s = _state(1, 1)
    s.flush(timeout=10)
    previous = settings_file.read_bytes()
    s.last_config = object()  # type: ignore[assignment]  # assignment is not validated
    caplog.set_level(logging.ERROR, logger=LOGGER)
    s.flush(timeout=10)
    assert settings_file.read_bytes() == previous
    assert any("not saved" in r.getMessage() for r in caplog.records)


def test_no_writer_thread_is_left_after_flushes_complete(settings_file: Path) -> None:
    for i in range(5):
        _state(i + 1, i).flush()
    assert _settings._WRITER.wait_idle(timeout=10)
    assert _writer_threads() == []
    _state(2, 7).flush(timeout=10)
    assert _settings._WRITER.wait_idle(timeout=10)
    assert _writer_threads() == []


# ---- the bytes written are unchanged ------------------------------------------------

# Captured from the writer before atomic writes (``SETTINGS_FILE_NAME.write_text``
# of ``model_dump_json(indent=2, exclude_defaults=True)``) for ``_rig_state()``.
PINNED = """{
  "window": {
    "geometry": "AdnQywADAAA=",
    "open_widgets": [
      "Config Groups",
      "MDA Widget",
      "Stage Control"
    ],
    "mda_viewer_keep_runs": 3
  },
  "spectral": {
    "enabled": true,
    "channels": [
      {
        "name": "mNG_488nm µ",
        "camera": "Camera-1",
        "laser_preset": "488nm",
        "rect": [
          0,
          0,
          2048,
          1000
        ]
      },
      {
        "name": "Electra_405nm",
        "camera": "Camera-1",
        "laser_preset": "405nm",
        "position": "bottom"
      },
      {
        "name": "mScarlet_561nm",
        "camera": "Camera-2",
        "laser_preset": "561nm"
      },
      {
        "name": "CF647_638nm",
        "camera": "Camera-2",
        "laser_preset": "638nm",
        "position": "bottom"
      }
    ]
  },
  "argus_stream": {
    "enabled": true,
    "gpfs_scratch_root": "/mmfs2/scratch/opm"
  },
  "focus": {
    "offsets": {
      "488nm": 0.0,
      "561nm": 0.35
    }
  },
  "spot_focus": {
    "params": {
      "kp": 0.4
    }
  },
  "spim_timing": {
    "mode": "all_rows"
  },
  "galvo": {
    "live_offset_deg": -0.31,
    "slice_calibration": {
      "slope_um_per_deg": 90.73,
      "measured_at": "2026-12-01T10:00:00+00:00",
      "method": "bead stack"
    }
  },
  "last_config": "rig.cfg",
  "auto_load_last_config": true
}"""


def _rig_state() -> SettingsV1:
    s = _fresh()
    s.auto_load_last_config = True
    s.last_config = Path("rig.cfg")
    s.window.geometry = b"\x01\xd9\xd0\xcb\x00\x03\x00\x00"
    s.window.open_widgets = {"MDA Widget", "Config Groups", "Stage Control"}
    s.window.mda_viewer_keep_runs = 3
    s.spectral.enabled = True
    s.spectral.channels[0].rect = (0, 0, 2048, 1000)
    s.spectral.channels[0].name = "mNG_488nm µ"
    s.focus.offsets = {"488nm": 0.0, "561nm": 0.35}
    s.galvo.live_offset_deg = -0.31
    s.galvo.slice_calibration = SliceCalibrationV1(
        slope_um_per_deg=90.73,
        method="bead stack",
        measured_at="2026-12-01T10:00:00+00:00",
    )
    s.spim_timing.mode = "all_rows"
    s.argus_stream.enabled = True
    s.argus_stream.gpfs_scratch_root = "/mmfs2/scratch/opm"
    s.spot_focus.params.kp = 0.4
    return s


@pytest.mark.parametrize("existing", ["none", "valid file"])
def test_a_valid_state_is_written_byte_for_byte_as_before(
    settings_file: Path, tmp_path: Path, existing: str
) -> None:
    state = _rig_state()
    if existing == "valid file":
        _state(3, 1).flush(timeout=10)
    state.flush(timeout=10)

    # the earlier writer, run on the same text in the same way
    reference = tmp_path / "reference.json"
    reference.write_text(
        state.model_dump_json(indent=2, exclude_defaults=True), errors="ignore"
    )
    assert settings_file.read_bytes() == reference.read_bytes()
    assert settings_file.read_text(errors="ignore") == PINNED


# ---- reading an unreadable file ---------------------------------------------------

CORRUPT = b'{"galvo": {"live_offset_deg": -0.31}\n}678\n  }\n}'  # two writes overlapped


def _copies(path: Path) -> list[Path]:
    return sorted(path.parent.glob("pmm_settings.corrupt-*.json"))


def test_an_unreadable_file_is_kept_aside_and_defaults_are_used(
    settings_file: Path, caplog: pytest.LogCaptureFixture
) -> None:
    caplog.set_level(logging.WARNING, logger=LOGGER)
    with pytest.warns(RuntimeWarning, match="Failed to read settings"):
        s = _start(settings_file, CORRUPT)
    assert s.galvo.live_offset_deg == -0.26  # the app still starts, on defaults
    (copy,) = _copies(settings_file)
    assert copy.read_bytes() == CORRUPT
    assert settings_file.read_bytes() == CORRUPT  # reading never changes the file
    errors = [r for r in caplog.records if r.levelno == logging.ERROR]
    assert len(errors) == 1
    assert str(copy) in errors[0].getMessage()

    # a second start with the same file: no second copy, the first is unchanged
    caplog.clear()
    with pytest.warns(RuntimeWarning, match="Failed to read settings"):
        SettingsV1()
    assert _copies(settings_file) == [copy]
    assert copy.read_bytes() == CORRUPT
    assert str(copy) in caplog.records[-1].getMessage()

    # another unreadable file, in the same second: a new copy, the first unchanged
    with pytest.warns(RuntimeWarning, match="Failed to read settings"):
        _start(settings_file, b"[]")
    copies = _copies(settings_file)
    assert len(copies) == 2
    assert copy.read_bytes() == CORRUPT
    assert {c.read_bytes() for c in copies} == {CORRUPT, b"[]"}


# ---- values the model refuses -----------------------------------------------------

KEPT = {"galvo": {"live_offset_deg": -0.31}, "auto_load_last_config": True}


@pytest.mark.parametrize(
    ("section", "message", "key"),
    [
        (
            {"window": {"mda_viewer_keep_runs": 0, "geometry": "AAAC"}},
            "Could not validate key 'mda_viewer_keep_runs'",
            "window.mda_viewer_keep_runs",
        ),
        (
            {"spectral": {"region_gap_px": -5, "enabled": True}},
            "Could not validate key 'region_gap_px'",
            "spectral.region_gap_px",
        ),
        (
            {"spot_focus": {"detector_sigma_px": 20.0, "exposure_ms": 7.5}},
            "Could not validate key 'detector_sigma_px'",
            "spot_focus.detector_sigma_px",
        ),
        ({"spot_focus": 7}, "Could not validate key 'spot_focus'", "spot_focus"),
        (
            # passes the field check, fails in the model: the migration fills
            # open_widgets with 5, so the window section falls back
            {"window": {"initial_widgets": 5, "mda_viewer_keep_runs": 4}},
            "Could not use 'window' from settings file",
            "window",
        ),
    ],
    ids=[
        "keep_runs_0",
        "region_gap_negative",
        "sigma_out_of_range",
        "section_int",
        "model_check",
    ],
)
def test_a_refused_value_falls_back_alone(
    settings_file: Path,
    caplog: pytest.LogCaptureFixture,
    section: dict[str, Any],
    message: str,
    key: str,
) -> None:
    caplog.set_level(logging.WARNING, logger=LOGGER)
    with pytest.warns(RuntimeWarning) as record:
        s = _start(settings_file, json.dumps({**KEPT, **section}))
    assert any(message in str(w.message) for w in record), [
        str(w.message) for w in record
    ]
    assert any(
        r.levelno == logging.WARNING and f"[settings key {key}]" in r.getMessage()
        for r in caplog.records
    )
    # the rest of the file is kept
    assert s.galvo.live_offset_deg == -0.31
    assert s.auto_load_last_config is True
    default = _fresh()
    if "window" in section:
        if key == "window":
            assert s.window == default.window
        else:
            assert s.window.mda_viewer_keep_runs == 2
            assert s.window.geometry == b"\x00\x00\x02"
    if "spectral" in section:
        assert s.spectral.region_gap_px == 40
        assert s.spectral.enabled is True
    if "spot_focus" in section:
        assert s.spot_focus.detector_sigma_px == 6.0
        if isinstance(section["spot_focus"], dict):
            assert s.spot_focus.exposure_ms == 7.5


# ---- keys this version does not know ----------------------------------------------


def test_unknown_keys_survive_load_and_flush(settings_file: Path) -> None:
    newer = {
        "galvo": {
            "live_offset_deg": -0.31,
            "future_field": 1,
            "slice_calibration": {"slope_um_per_deg": 90.0, "future_cal": "x"},
        },
        "spim_timing": {"future_mode": {"a": 3}},  # a section at its defaults
        "future_section": {"a": [1, 2], "b": None},
        "window": {"initial_widgets": ["MDA Widget"]},  # retired: migrated
    }
    with pytest.warns(RuntimeWarning, match="not found in model"):
        s = _start(settings_file, json.dumps(newer))
    assert s.window.open_widgets == {"MDA Widget"}
    s.galvo.live_offset_deg = -0.32
    s.flush(timeout=10)

    on_disk = json.loads(settings_file.read_text(encoding="utf-8"))
    assert on_disk["galvo"]["live_offset_deg"] == -0.32
    assert on_disk["galvo"]["future_field"] == 1
    assert on_disk["galvo"]["slice_calibration"] == {
        "slope_um_per_deg": 90.0,
        "future_cal": "x",
    }
    assert on_disk["spim_timing"] == {"future_mode": {"a": 3}}
    assert on_disk["future_section"] == {"a": [1, 2], "b": None}
    assert on_disk["window"] == {"open_widgets": ["MDA Widget"]}

    # and they survive the next start and flush too
    with pytest.warns(RuntimeWarning, match="not found in model"):
        again = SettingsV1()
    assert again.galvo.live_offset_deg == -0.32
    again.flush(timeout=10)
    assert json.loads(settings_file.read_text(encoding="utf-8")) == on_disk
