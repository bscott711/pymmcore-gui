"""The galvo slice slope: one persisted setting, validated at the accessor."""

from __future__ import annotations

import json
import logging
import math
import os
import re
import warnings
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np
import pytest

from pymmcore_gui import _settings
from pymmcore_gui._settings import (
    NOMINAL_SLICE_METHOD,
    NOMINAL_SLICE_SLOPE_UM_PER_DEG,
    SLICE_SLOPE_PLAUSIBLE_FACTOR,
    SettingsV1,
    SliceCalibrationV1,
)
from pymmcore_gui.asi_z_stack import slice_calibration as sc_module
from pymmcore_gui.asi_z_stack.slice_calibration import (
    UNKNOWN_SLICE_METHOD,
    effective_slope,
    is_nominal,
    reported_method,
    reset_slice_calibration,
    save_slice_calibration,
    slice_calibration,
    slice_slope_um_per_deg,
    valid_uncertainty,
)

if TYPE_CHECKING:
    from pymmcore_gui._settings import Settings

LOGGER = "pymmcore_gui.asi_z_stack.slice_calibration"


@pytest.fixture(autouse=True)
def _fresh_warning_memory(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(sc_module, "_WARNED", set())


def _measured(**kw: Any) -> SliceCalibrationV1:
    fields: dict[str, Any] = {
        "slope_um_per_deg": 90.73,
        "uncertainty_um_per_deg": 0.4,
        "measured_at": "2026-12-01T10:00:00+00:00",
        "method": "bead stack",
        "sample": "beads",
        "raw_data_path": "/data/cal",
    }
    fields.update(kw)
    return SliceCalibrationV1(**fields)


def test_default_is_the_nominal_record(settings: Settings) -> None:
    cal = slice_calibration()
    assert cal.slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG == 100.0
    assert cal.method == NOMINAL_SLICE_METHOD == "nominal, never measured"
    assert cal.uncertainty_um_per_deg is None
    assert cal.measured_at == ""
    assert slice_slope_um_per_deg() == 100.0
    assert is_nominal()


def test_slice_calibration_returns_a_copy(settings: Settings) -> None:
    cal = slice_calibration()
    cal.slope_um_per_deg = 1.0
    assert slice_slope_um_per_deg() == 100.0


def test_the_accessor_follows_the_setting(settings: Settings) -> None:
    settings.galvo.slice_calibration.slope_um_per_deg = 90.73
    assert slice_slope_um_per_deg() == 90.73
    assert not is_nominal()


# Outside the plausible window: unit slips (9.073, 1.0), absurd values, and
# just outside either edge of NOMINAL/3 .. NOMINAL*3.
IMPLAUSIBLE = [1.0, 9.073, 1e-9, 33.3, 300.1, 1e6]


@pytest.mark.parametrize(
    "bad", [0.0, -5.0, math.nan, math.inf, -math.inf, "abc", None, *IMPLAUSIBLE]
)
def test_a_bad_stored_slope_degrades_to_nominal_with_a_warning(
    settings: Settings, caplog: pytest.LogCaptureFixture, bad: Any
) -> None:
    settings.galvo.slice_calibration.slope_um_per_deg = bad
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        assert slice_slope_um_per_deg() == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    warned = [r for r in caplog.records if r.levelno == logging.WARNING]
    assert len(warned) == 1
    assert "nominal" in warned[0].getMessage()
    assert repr(bad) in warned[0].getMessage()  # names the stored value
    assert is_nominal()


@pytest.mark.parametrize(
    "good",
    [
        NOMINAL_SLICE_SLOPE_UM_PER_DEG / SLICE_SLOPE_PLAUSIBLE_FACTOR,
        NOMINAL_SLICE_SLOPE_UM_PER_DEG * SLICE_SLOPE_PLAUSIBLE_FACTOR,
        48.39,  # the lowest slope this rig has had
        90,  # an int is a real number
        np.float64(90.73),
        np.float32(90.73),
    ],
)
def test_a_plausible_stored_slope_is_used(settings: Settings, good: Any) -> None:
    cal = _measured()
    cal.slope_um_per_deg = good  # no validation on assignment: kept as given
    assert effective_slope(cal) == (float(good), True)
    assert type(effective_slope(cal)[0]) is float

    # Saved, it is stored as a plain float (a numpy scalar could not be written).
    assert save_slice_calibration(cal)
    assert type(settings.galvo.slice_calibration.slope_um_per_deg) is float
    slope = slice_slope_um_per_deg()
    assert type(slope) is float
    assert slope == float(good)


class _Unconvertible(float):
    """A real number whose ``float()`` raises, as a broken numeric type might."""

    def __new__(cls, exc: type[Exception]) -> _Unconvertible:
        return super().__new__(cls, 90.0)

    def __init__(self, exc: type[Exception]) -> None:
        self.exc = exc

    def __float__(self) -> float:
        raise self.exc("no float")


@pytest.mark.parametrize(
    "value",
    [
        10**400,  # an int too large for a float: OverflowError
        _Unconvertible(ValueError),
        _Unconvertible(TypeError),
        _Unconvertible(OverflowError),
    ],
    ids=["huge-int", "ValueError", "TypeError", "OverflowError"],
)
def test_values_float_cannot_convert_are_refused_without_raising(
    settings: Settings, value: Any
) -> None:
    with pytest.raises((OverflowError, ValueError, TypeError)):
        float(value)
    assert _settings.plausible_slice_slope(value) is None
    assert valid_uncertainty(value) is None

    cal = _measured()
    cal.slope_um_per_deg = value
    assert effective_slope(cal) == (NOMINAL_SLICE_SLOPE_UM_PER_DEG, False)
    assert save_slice_calibration(cal) is False
    cal = _measured()
    cal.uncertainty_um_per_deg = value
    assert save_slice_calibration(cal) is False
    assert slice_calibration() == SliceCalibrationV1()


def test_the_plausible_window_is_a_factor_of_three() -> None:
    assert SLICE_SLOPE_PLAUSIBLE_FACTOR == 3.0


def test_a_bad_slope_warns_once_per_value(
    settings: Settings, caplog: pytest.LogCaptureFixture
) -> None:
    settings.galvo.slice_calibration.slope_um_per_deg = -1.0
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        slice_slope_um_per_deg()
        slice_slope_um_per_deg()
        assert len(caplog.records) == 1
        settings.galvo.slice_calibration.slope_um_per_deg = 0.0
        slice_slope_um_per_deg()
    assert len(caplog.records) == 2


def test_a_bool_is_not_a_slope(settings: Settings) -> None:
    settings.galvo.slice_calibration.slope_um_per_deg = True
    assert slice_slope_um_per_deg() == NOMINAL_SLICE_SLOPE_UM_PER_DEG


# ---- one read: the slope comes from the record it is recorded with -------------


def test_effective_slope_reads_only_its_argument(
    settings: Settings, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The slope of a record read earlier is that record's, whatever is saved later."""
    assert save_slice_calibration(_measured())
    cal = slice_calibration()
    assert reset_slice_calibration()  # a save lands between the read and the use

    def _no_settings() -> SettingsV1:
        raise AssertionError("effective_slope must not read the setting")

    monkeypatch.setattr(type(settings), "instance", _no_settings)
    assert effective_slope(cal) == (90.73, True)
    assert cal.method == "bead stack"
    assert effective_slope(SliceCalibrationV1()) == (100.0, True)
    bad = _measured(slope_um_per_deg=9.073)
    assert effective_slope(bad) == (NOMINAL_SLICE_SLOPE_UM_PER_DEG, False)


@pytest.mark.parametrize(
    ("value", "expected"),
    [
        (None, None),
        (0.0, 0.0),
        (0.4, 0.4),
        (1, 1.0),
        (np.float32(0.5), 0.5),
        (-0.1, None),
        (math.nan, None),
        (math.inf, None),
        (True, None),
        ("0.4", None),
    ],
)
def test_valid_uncertainty(value: Any, expected: float | None) -> None:
    assert valid_uncertainty(value) == expected


def test_save_stores_flushes_and_logs(
    settings: Settings,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    flushed: list[bool] = []
    monkeypatch.setattr(type(settings), "flush", lambda self: flushed.append(True))
    with caplog.at_level(logging.INFO, logger=LOGGER):
        assert save_slice_calibration(_measured()) is True
    assert flushed == [True]
    assert slice_slope_um_per_deg() == 90.73
    assert slice_calibration().method == "bead stack"
    assert slice_calibration().raw_data_path == "/data/cal"
    msg = " ".join(r.getMessage() for r in caplog.records if r.levelno == logging.INFO)
    assert "100.0" in msg
    assert "nominal, never measured" in msg
    assert "90.73" in msg
    assert "bead stack" in msg


def test_save_keeps_its_own_copy(settings: Settings) -> None:
    cal = _measured()
    assert save_slice_calibration(cal)
    cal.slope_um_per_deg = 1.0
    assert slice_slope_um_per_deg() == 90.73


@pytest.mark.parametrize(
    "bad",
    [
        {"slope_um_per_deg": 0.0},
        {"slope_um_per_deg": -3.0},
        {"slope_um_per_deg": math.nan},
        {"slope_um_per_deg": math.inf},
        {"uncertainty_um_per_deg": -0.1},
        {"uncertainty_um_per_deg": math.nan},
        {"uncertainty_um_per_deg": math.inf},
        *({"slope_um_per_deg": v} for v in IMPLAUSIBLE),
        {"slope_um_per_deg": True},  # pydantic makes it 1.0
    ],
)
def test_save_rejects_bad_values_and_keeps_the_old_record(
    settings: Settings, bad: dict[str, float]
) -> None:
    assert save_slice_calibration(_measured())
    assert save_slice_calibration(_measured(**bad)) is False
    assert slice_calibration() == _measured()


def test_save_rejects_a_bool_slope_set_after_construction(settings: Settings) -> None:
    cal = _measured()
    cal.slope_um_per_deg = True
    assert save_slice_calibration(cal) is False
    assert slice_calibration() == SliceCalibrationV1()


def test_save_accepts_the_edges_of_the_plausible_window(settings: Settings) -> None:
    lo = NOMINAL_SLICE_SLOPE_UM_PER_DEG / SLICE_SLOPE_PLAUSIBLE_FACTOR
    hi = NOMINAL_SLICE_SLOPE_UM_PER_DEG * SLICE_SLOPE_PLAUSIBLE_FACTOR
    assert save_slice_calibration(_measured(slope_um_per_deg=lo))
    assert save_slice_calibration(_measured(slope_um_per_deg=hi))


def test_save_accepts_a_zero_uncertainty_and_none(settings: Settings) -> None:
    assert save_slice_calibration(_measured(uncertainty_um_per_deg=0.0))
    assert save_slice_calibration(_measured(uncertainty_um_per_deg=None))


def test_save_never_raises(
    settings: Settings,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    def _boom(*_: Any, **__: Any) -> None:
        raise OSError("disk full")

    monkeypatch.setattr(type(settings), "flush", _boom)
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        assert save_slice_calibration(_measured()) is False
    assert any(r.levelno == logging.WARNING for r in caplog.records)


def test_reset_puts_the_nominal_record_back(settings: Settings) -> None:
    assert save_slice_calibration(_measured())
    assert not is_nominal()
    assert reset_slice_calibration() is True
    assert slice_calibration() == SliceCalibrationV1()
    assert is_nominal()


# ---- a slope with the nominal method: a contradiction ---------------------------


def test_save_refuses_a_non_nominal_slope_with_the_nominal_method(
    settings: Settings,
) -> None:
    assert save_slice_calibration(_measured())
    assert save_slice_calibration(SliceCalibrationV1(slope_um_per_deg=90.73)) is False
    assert save_slice_calibration(_measured(method=NOMINAL_SLICE_METHOD)) is False
    assert slice_calibration() == _measured()
    # the nominal slope with the nominal method is the reset, still accepted
    assert save_slice_calibration(SliceCalibrationV1(slope_um_per_deg=100.0))
    assert slice_calibration() == SliceCalibrationV1()


def test_a_stored_non_nominal_slope_with_the_nominal_method_is_used_as_unknown(
    settings: Settings,
) -> None:
    """A hand-edited file: the slope is used, but never reported as nominal."""
    settings.galvo.slice_calibration = SliceCalibrationV1(slope_um_per_deg=90.73)
    cal = slice_calibration()
    slope, used_stored = effective_slope(cal)
    assert (slope, used_stored) == (90.73, True)
    assert reported_method(cal, used_stored) == UNKNOWN_SLICE_METHOD
    assert UNKNOWN_SLICE_METHOD == "unknown (slope set without provenance)"
    assert not is_nominal()


@pytest.mark.parametrize(
    ("cal", "used_stored", "expected"),
    [
        (SliceCalibrationV1(), True, NOMINAL_SLICE_METHOD),
        (SliceCalibrationV1(), False, NOMINAL_SLICE_METHOD),
        (_measured(), True, "bead stack"),
        (_measured(), False, NOMINAL_SLICE_METHOD),
        (SliceCalibrationV1(slope_um_per_deg=90.73), True, UNKNOWN_SLICE_METHOD),
        (SliceCalibrationV1(slope_um_per_deg=90.73), False, NOMINAL_SLICE_METHOD),
        (_measured(slope_um_per_deg=100.0), True, "bead stack"),
    ],
)
def test_reported_method(
    cal: SliceCalibrationV1, used_stored: bool, expected: str
) -> None:
    assert reported_method(cal, used_stored) == expected


def test_a_measurement_of_exactly_the_nominal_slope_is_not_nominal(
    settings: Settings,
) -> None:
    assert save_slice_calibration(_measured(slope_um_per_deg=100.0))
    assert not is_nominal()


# ---- persistence: the settings model -------------------------------------------


def test_the_record_round_trips_through_json() -> None:
    s = SettingsV1()
    s.galvo.slice_calibration = _measured()
    s2 = SettingsV1.model_validate_json(s.model_dump_json())
    assert s2.galvo.slice_calibration == _measured()


def test_a_stored_bad_slope_loads_and_degrades_to_nominal(
    settings: Settings,
) -> None:
    for stored in (0, -5.0):
        s = SettingsV1.model_validate(
            {"galvo": {"slice_calibration": {"slope_um_per_deg": stored}}}
        )
        settings.galvo.slice_calibration = s.galvo.slice_calibration
        assert slice_slope_um_per_deg() == NOMINAL_SLICE_SLOPE_UM_PER_DEG


def test_good_data_only_drops_an_unparsable_slope_and_its_provenance() -> None:
    """A dropped slope takes its provenance with it: never "100.0 by method x"."""
    data = {
        "galvo": {
            "live_offset_deg": -0.3,
            "slice_calibration": {"slope_um_per_deg": "banana", "method": "x"},
        }
    }
    with pytest.warns(RuntimeWarning, match="Could not validate key"):
        cleaned = _settings._good_data_only(SettingsV1, data)
    with pytest.warns(RuntimeWarning, match="no slope but has provenance"):
        s = SettingsV1.model_validate(cleaned)
    assert s.galvo.live_offset_deg == -0.3
    assert s.galvo.slice_calibration == SliceCalibrationV1()


# ---- persistence: through the real settings file --------------------------------

PROVENANCE: dict[str, Any] = {
    "uncertainty_um_per_deg": 0.3,
    "measured_at": "2026-12-01T10:00:00+00:00",
    "method": "bead stack",
}


@pytest.fixture
def settings_file(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """The app's settings file, moved to *tmp_path* and read as at startup."""
    path = tmp_path / "pmm_settings.json"
    monkeypatch.setattr(_settings, "SETTINGS_FILE_NAME", path)
    monkeypatch.setattr(_settings, "TESTING", False)
    monkeypatch.delenv("MMGUI_NO_SETTINGS", raising=False)
    for name in list(os.environ):
        if name.upper().startswith("PMM_"):
            monkeypatch.delenv(name)
    return path


def _load(path: Path, text: str) -> tuple[SettingsV1, list[str]]:
    """Write *text* as the settings file and load the app settings from it."""
    path.write_text(text, encoding="utf-8")
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        loaded = SettingsV1()
    return loaded, [str(w.message) for w in caught]


def _file_with_slope(slope_json: str) -> str:
    cal = json.dumps(PROVENANCE)[:-1] + f', "slope_um_per_deg": {slope_json}}}'
    return f'{{"galvo": {{"live_offset_deg": -0.31, "slice_calibration": {cal}}}}}'


@pytest.mark.parametrize("slope_json", ["null", '"banana"', "[90.73]"])
def test_a_stored_record_without_a_valid_slope_loads_as_nominal(
    settings_file: Path, slope_json: str
) -> None:
    loaded, messages = _load(settings_file, _file_with_slope(slope_json))
    assert loaded.galvo.slice_calibration == SliceCalibrationV1()
    assert loaded.galvo.live_offset_deg == -0.31  # the rest of the file is kept
    assert len([m for m in messages if "no slope but has provenance" in m]) == 1
    assert any("bead stack" in m for m in messages)


def test_a_stored_record_with_no_slope_key_loads_as_nominal_with_one_warning(
    settings_file: Path,
) -> None:
    text = json.dumps({"galvo": {"slice_calibration": PROVENANCE}})
    loaded, messages = _load(settings_file, text)
    assert loaded.galvo.slice_calibration == SliceCalibrationV1()
    assert len(messages) == 1
    assert "no slope but has provenance" in messages[0]


def test_a_stored_record_with_a_slope_keeps_its_provenance(
    settings_file: Path,
) -> None:
    loaded, _ = _load(settings_file, _file_with_slope("90.73"))
    assert loaded.galvo.slice_calibration.slope_um_per_deg == 90.73
    assert loaded.galvo.slice_calibration.method == "bead stack"


def test_a_measurement_equal_to_the_nominal_slope_round_trips_as_measured(
    settings_file: Path, settings: Settings
) -> None:
    s = SettingsV1()
    s.galvo.slice_calibration = SliceCalibrationV1(slope_um_per_deg=100.0, **PROVENANCE)
    s._write_settings()  # what flush() runs on its thread
    on_disk = json.loads(settings_file.read_text(encoding="utf-8"))
    assert on_disk["galvo"]["slice_calibration"]["slope_um_per_deg"] == 100.0

    loaded, messages = _load(settings_file, settings_file.read_text(encoding="utf-8"))
    assert messages == []
    assert loaded.galvo.slice_calibration == s.galvo.slice_calibration
    settings.galvo.slice_calibration = loaded.galvo.slice_calibration
    assert not is_nominal()


def test_a_nan_slope_in_memory_reloads_as_the_nominal_record(
    settings_file: Path,
) -> None:
    s = SettingsV1()
    s.galvo.slice_calibration = SliceCalibrationV1(slope_um_per_deg=90.73, **PROVENANCE)
    s.galvo.slice_calibration.slope_um_per_deg = math.nan
    s._write_settings()
    on_disk = json.loads(settings_file.read_text(encoding="utf-8"))
    assert on_disk["galvo"]["slice_calibration"]["slope_um_per_deg"] is None

    loaded, messages = _load(settings_file, settings_file.read_text(encoding="utf-8"))
    assert loaded.galvo.slice_calibration == SliceCalibrationV1()
    assert len([m for m in messages if "no slope but has provenance" in m]) == 1


@pytest.mark.parametrize(
    "provenance",
    [
        {"measured_at": "2026-12-01T10:00:00+00:00"},
        {"uncertainty_um_per_deg": 0.3},
        {"sample": "beads"},
        {"raw_data_path": "/data/cal"},
        {"method": "bead stack"},
    ],
    ids=lambda p: next(iter(p)),
)
@pytest.mark.parametrize("slope", ["missing", "null"])
def test_any_one_provenance_field_without_a_slope_loads_as_nominal(
    settings_file: Path, provenance: dict[str, Any], slope: str
) -> None:
    """Every field but the slope counts as provenance, not only ``method``."""
    record = dict(provenance)
    if slope == "null":
        record["slope_um_per_deg"] = None
    loaded, messages = _load(
        settings_file, json.dumps({"galvo": {"slice_calibration": record}})
    )
    assert loaded.galvo.slice_calibration == SliceCalibrationV1()
    assert len([m for m in messages if "no slope but has provenance" in m]) == 1


def test_a_stored_slope_alone_is_used_and_reported_as_unknown(
    settings_file: Path,
) -> None:
    loaded, messages = _load(
        settings_file, '{"galvo": {"slice_calibration": {"slope_um_per_deg": 90.73}}}'
    )
    assert messages == []
    cal = loaded.galvo.slice_calibration
    assert effective_slope(cal) == (90.73, True)
    assert reported_method(cal, True) == UNKNOWN_SLICE_METHOD


@pytest.mark.parametrize("field", ["slope_um_per_deg", "uncertainty_um_per_deg"])
def test_a_saved_numpy_float32_is_written_and_later_writes_still_work(
    settings_file: Path,
    settings: Settings,
    monkeypatch: pytest.MonkeyPatch,
    field: str,
) -> None:
    """A numpy scalar set by assignment is stored as a float the file can hold."""
    # flush() runs _write_settings on a thread; run it here so a failure shows.
    monkeypatch.setattr(
        type(settings), "flush", lambda self, timeout=None: self._write_settings()
    )
    cal = _measured()
    setattr(cal, field, np.float32(getattr(cal, field)))
    assert save_slice_calibration(cal) is True
    stored = getattr(settings.galvo.slice_calibration, field)
    assert type(stored) is float
    assert stored == float(np.float32(getattr(_measured(), field)))

    on_disk = json.loads(settings_file.read_text(encoding="utf-8"))
    assert on_disk["galvo"]["slice_calibration"][field] == stored
    loaded, messages = _load(settings_file, settings_file.read_text(encoding="utf-8"))
    assert messages == []
    assert loaded.galvo.slice_calibration == settings.galvo.slice_calibration

    # a later, unrelated change is still written
    settings.galvo.live_offset_deg = -0.31
    settings.flush()
    on_disk = json.loads(settings_file.read_text(encoding="utf-8"))
    assert on_disk["galvo"]["live_offset_deg"] == -0.31


_FIELD_ENV = {
    "SLOPE_UM_PER_DEG": "50",
    "UNCERTAINTY_UM_PER_DEG": "1.5",
    "MEASURED_AT": "2026-01-01",
    "METHOD": "from the environment",
    "SAMPLE": "beads",
    "RAW_DATA_PATH": "/env",
}


def test_the_environment_cannot_set_the_slice_calibration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """This record sets hardware: variables named like its fields are ignored."""
    for name, value in _FIELD_ENV.items():
        monkeypatch.setenv(name, value)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        fresh = SettingsV1()
        default = SliceCalibrationV1()
        built = SliceCalibrationV1(slope_um_per_deg=90.73, method="bead stack")
    assert fresh.galvo.slice_calibration == default
    assert default.slope_um_per_deg == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    assert default.method == NOMINAL_SLICE_METHOD
    assert default.sample == ""
    assert (built.sample, built.measured_at, built.raw_data_path) == ("", "", "")
    assert built.uncertainty_um_per_deg is None


def test_the_nominal_record_writes_nothing(settings_file: Path) -> None:
    SettingsV1()._write_settings()
    assert json.loads(settings_file.read_text(encoding="utf-8")) == {}


def test_a_stored_json_true_slope_is_not_used(
    settings_file: Path, settings: Settings, caplog: pytest.LogCaptureFixture
) -> None:
    """Pydantic loads ``true`` as 1.0; the plausible window refuses it at use."""
    loaded, _ = _load(settings_file, _file_with_slope("true"))
    assert loaded.galvo.slice_calibration.slope_um_per_deg == 1.0
    settings.galvo.slice_calibration = loaded.galvo.slice_calibration
    with caplog.at_level(logging.WARNING, logger=LOGGER):
        assert slice_slope_um_per_deg() == NOMINAL_SLICE_SLOPE_UM_PER_DEG
    assert "1.0" in caplog.records[0].getMessage()
    assert is_nominal()


# ---- guard: the slope is written down once --------------------------------------

_SRC = Path(__file__).resolve().parent.parent / "src" / "pymmcore_gui"
_SLOPE_WORDS = re.compile(r"slope|um_per_deg", re.IGNORECASE)
_LITERAL_100 = re.compile(r"(?<![\w.])100\.0(?![\w])")
_DEFINITION = "NOMINAL_SLICE_SLOPE_UM_PER_DEG = 100.0"
# Built from parts so this file does not match its own search.
_REMOVED_FIELD = "slice_calibration_slope" + "_um_per_deg"
_FALLBACK = "or " + "100.0"


def _slope_literal_offences(files: dict[str, str]) -> list[str]:
    offences = []
    for name, text in files.items():
        for n, line in enumerate(text.splitlines(), 1):
            where = f"{name}:{n}: {line.strip()}"
            if _REMOVED_FIELD in line or _FALLBACK in line:
                offences.append(where)
            elif (
                _LITERAL_100.search(line)
                and _SLOPE_WORDS.search(line)
                and _DEFINITION not in line
            ):
                offences.append(where)
    return offences


def _src_files() -> dict[str, str]:
    return {
        p.relative_to(_SRC).as_posix(): p.read_text(encoding="utf-8")
        for p in _SRC.rglob("*.py")
    }


def test_no_literal_slope_or_fallback_remains_in_src() -> None:
    """Tripwire for the removed spellings of the slope, not a proof.

    It catches the old field name, ``or 100.0`` and ``100.0`` on a line that
    names a slope; it misses other spellings (``100``, ``1e2``, ``100.00``, a
    constant on a line without the word "slope", ...).
    """
    files = _src_files()
    assert "_settings.py" in files
    assert _slope_literal_offences(files) == []


def test_the_nominal_slope_is_defined_exactly_once() -> None:
    hits = [
        name
        for name, text in _src_files().items()
        if _DEFINITION in text.replace("\n", " ")
    ]
    assert hits == ["_settings.py"]


@pytest.mark.parametrize(
    "line",
    [
        f"slope = HardwareConstants().{_REMOVED_FIELD} {_FALLBACK}",
        f"slope = settings.slope {_FALLBACK}",
        "slope_um_per_deg = 100.0",
        "um_per_deg = 100.0  # nominal",
    ],
)
def test_the_guard_catches_a_reintroduced_fallback(line: str) -> None:
    """Negative control: the scan flags each way the literal used to appear."""
    files = _src_files()
    files["engine.py"] = files["asi_z_stack/engine.py"] + "\n" + line + "\n"
    assert _slope_literal_offences(files)
