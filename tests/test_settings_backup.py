"""Rotating backups of the settings file, made just before a write replaces it."""

from __future__ import annotations

import json
import os
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import TYPE_CHECKING
from unittest.mock import patch

import pytest

from pymmcore_gui import _settings

if TYPE_CHECKING:
    from collections.abc import Iterator

T0 = datetime(2026, 12, 9, 15, 4, 36, tzinfo=timezone.utc)


@pytest.fixture
def settings_file(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Iterator[Path]:
    """The app's settings file, moved to *tmp_path*, written as in the app."""
    path = tmp_path / "pmm_settings.json"
    monkeypatch.setattr(_settings, "SETTINGS_FILE_NAME", path)
    monkeypatch.setattr(_settings, "TESTING", False)
    monkeypatch.delenv("MMGUI_NO_SETTINGS", raising=False)
    for name in list(os.environ):
        if name.upper().startswith("PMM_"):
            monkeypatch.delenv(name)
    yield path
    assert _settings._WRITER.wait_idle(timeout=10)


class Clock:
    """A settable clock for ``_backup_clock``."""

    def __init__(self, now: datetime = T0) -> None:
        self.now = now

    def __call__(self) -> datetime:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += timedelta(seconds=seconds)


@pytest.fixture
def clock(monkeypatch: pytest.MonkeyPatch) -> Clock:
    c = Clock()
    monkeypatch.setattr(_settings, "_backup_clock", c)
    return c


def d(n: float, **sections: dict) -> dict:
    """Settings JSON with known keys: a focus offset *n* plus extra sections."""
    return {"focus": {"offsets": {"p": float(n)}}, **sections}


GALVO = {"galvo": {"live_offset_deg": 0.5}}
STREAM = {"argus_stream": {"enabled": True, "ssh_host": "argus"}}


def _write(path: Path, data: dict, new: dict | None = None) -> None:
    """Make *path* hold *data*, then run a write of *new* over it."""
    path.write_text(json.dumps(data), encoding="utf-8")
    _settings._WRITER.write_now(path, json.dumps(new if new is not None else data))


def _backups(path: Path) -> list[Path]:
    folder = path.parent / "settings_backups"
    return sorted(folder.glob("*.json")) if folder.is_dir() else []


def test_first_write_over_an_existing_file_makes_a_backup(
    settings_file: Path, clock: Clock
) -> None:
    old = d(1)
    _write(settings_file, old, d(2))
    (backup,) = _backups(settings_file)
    assert backup.name == "pmm_settings.20261209-150436.json"
    assert json.loads(backup.read_text()) == old
    assert json.loads(settings_file.read_text()) == d(2)


def test_no_backup_when_there_is_no_file_yet(settings_file: Path, clock: Clock) -> None:
    _settings._WRITER.write_now(settings_file, json.dumps(d(1)))
    assert _backups(settings_file) == []
    assert json.loads(settings_file.read_text()) == d(1)


def test_a_plain_change_is_not_backed_up_again_within_ten_minutes(
    settings_file: Path, clock: Clock
) -> None:
    _write(settings_file, d(1), d(2))
    assert len(_backups(settings_file)) == 1
    clock.advance(599)
    _write(settings_file, d(2), d(3))
    assert len(_backups(settings_file)) == 1
    clock.advance(1)  # now 600 s after the first
    _write(settings_file, d(3), d(4))
    names = [p.name for p in _backups(settings_file)]
    assert names == [
        "pmm_settings.20261209-150436.json",
        "pmm_settings.20261209-151436.json",
    ]


def test_a_dropped_section_is_backed_up_inside_the_window(
    settings_file: Path, clock: Clock
) -> None:
    _write(settings_file, d(1), d(2))
    clock.advance(5)
    full = d(2, **STREAM)
    _write(settings_file, full, d(2))  # argus_stream dropped
    first, second = _backups(settings_file)
    assert json.loads(first.read_text()) == d(1)
    assert json.loads(second.read_text()) == full
    assert "argus_stream" in json.loads(second.read_text())
    assert json.loads(settings_file.read_text()) == d(2)


def test_identical_content_is_not_backed_up_twice(
    settings_file: Path, clock: Clock
) -> None:
    data = d(1)
    _write(settings_file, data, d(2))
    clock.advance(3600)
    # the file is again what the newest backup holds
    settings_file.write_text(json.dumps(data), encoding="utf-8")
    _settings._WRITER.write_now(settings_file, json.dumps({}))  # even a drop
    assert len(_backups(settings_file)) == 1


def test_two_backups_in_one_second_do_not_overwrite_each_other(
    settings_file: Path, clock: Clock
) -> None:
    _write(settings_file, d(1, **GALVO), d(2, **GALVO))
    _write(settings_file, d(2, **GALVO), d(2))  # drops galvo, same second
    _write(settings_file, d(2), {})  # drops focus, same second
    names = [p.name for p in _backups(settings_file)]
    assert len(names) == 3
    assert len(set(names)) == 3
    contents = [json.loads(p.read_text()) for p in _backups(settings_file)]
    assert {json.dumps(c, sort_keys=True) for c in contents} == {
        json.dumps(c, sort_keys=True) for c in (d(1, **GALVO), d(2, **GALVO), d(2))
    }


def test_only_the_newest_fifty_are_kept(settings_file: Path, clock: Clock) -> None:
    for i in range(_settings._BACKUP_KEEP + 7):
        _write(settings_file, d(i), d(i + 1))
        clock.advance(_settings._BACKUP_MIN_INTERVAL_S)
    backups = _backups(settings_file)
    assert len(backups) == _settings._BACKUP_KEEP
    ns = [json.loads(p.read_text())["focus"]["offsets"]["p"] for p in backups]
    assert ns == [float(i) for i in range(7, _settings._BACKUP_KEEP + 7)]


def test_prune_leaves_files_that_are_not_backups(
    settings_file: Path, clock: Clock
) -> None:
    folder = settings_file.parent / "settings_backups"
    folder.mkdir()
    mine = folder / "pmm_settings.before-reset.json"
    mine.write_text("{}")
    with patch.object(_settings, "_BACKUP_KEEP", 1):
        for i in range(3):
            _write(settings_file, d(i), d(i + 1))
            clock.advance(_settings._BACKUP_MIN_INTERVAL_S)
    assert mine.exists()
    assert len(_backups(settings_file)) == 2  # mine + one backup


def test_a_failing_backup_does_not_stop_the_write(
    settings_file: Path, clock: Clock, caplog: pytest.LogCaptureFixture
) -> None:
    settings_file.write_text(json.dumps(d(1)), encoding="utf-8")
    with patch.object(Path, "mkdir", side_effect=OSError("disk full")):
        _settings._WRITER.write_now(settings_file, json.dumps(d(2)))
    assert json.loads(settings_file.read_text()) == d(2)
    assert _backups(settings_file) == []
    assert "Could not back up" in caplog.text


def test_an_unexpected_error_in_the_helper_does_not_stop_the_write(
    settings_file: Path, clock: Clock
) -> None:
    settings_file.write_text(json.dumps(d(1)), encoding="utf-8")
    with patch.object(_settings, "_list_backups", side_effect=RuntimeError("boom")):
        # the folder must exist for _list_backups to be reached
        (settings_file.parent / "settings_backups").mkdir()
        _settings._WRITER.write_now(settings_file, json.dumps(d(2)))
    assert json.loads(settings_file.read_text()) == d(2)


@pytest.mark.parametrize("content", [b"{not json", b"[1, 2]", b"", b"\xff\xfe"])
def test_an_invalid_existing_file_makes_no_backup(
    settings_file: Path, clock: Clock, content: bytes
) -> None:
    settings_file.write_bytes(content)
    _settings._WRITER.write_now(settings_file, json.dumps(d(2)))
    assert _backups(settings_file) == []
    assert json.loads(settings_file.read_text()) == d(2)
