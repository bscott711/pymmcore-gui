"""Per-mode pixel size: OPM (Kinetix) reads the core, EPI (Orca) reads a setting.

The cfg holds the OPM value (0.136 um); EPI shares that cfg and the main core cannot
tell the modes apart, so EPI readers take ``epi.camera.pixel_size_um`` (default
0.065 um). Hardware-free: the core is a ``MagicMock``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING
from unittest.mock import MagicMock

import pytest
from pydantic import ValidationError

from pymmcore_gui._acquisition_record import _pixel_size_part
from pymmcore_gui._settings import EpiCameraSettingsV1, SettingsV1
from pymmcore_gui._snapshot_save import collect_scope_state
from pymmcore_gui.epi._mode import ScopeMode, set_active_controller
from pymmcore_gui.epi._pixel_size import epi_pixel_size_um, mode_pixel_size_um

if TYPE_CHECKING:
    from collections.abc import Iterator

    from pymmcore_gui._settings import Settings


class _Ctrl:
    def __init__(self, mode: ScopeMode) -> None:
        self.mode = mode


@pytest.fixture(autouse=True)
def _no_controller() -> Iterator[None]:
    set_active_controller(None)
    yield
    set_active_controller(None)


def _core(pixel_size: float) -> MagicMock:
    core = MagicMock()
    core.getLoadedDevices.return_value = ()
    core.getPixelSizeUm.return_value = pixel_size
    return core


# ------------------------------------------------------------------- settings


def test_the_setting_defaults_to_the_orca_65nm() -> None:
    assert EpiCameraSettingsV1().pixel_size_um == 0.065
    assert SettingsV1().epi.camera.pixel_size_um == 0.065


def test_the_setting_round_trips() -> None:
    s = SettingsV1()
    s.epi.camera.pixel_size_um = 0.0647
    restored = SettingsV1.model_validate_json(s.model_dump_json(exclude_defaults=True))
    assert restored.epi.camera.pixel_size_um == 0.0647
    # the default is omitted from a default dump (additive field)
    assert SettingsV1().model_dump_json(exclude_defaults=True) == "{}"


@pytest.mark.parametrize("bad", [0, 0.0, -0.065])
def test_the_setting_rejects_a_nonpositive_value(bad: float) -> None:
    with pytest.raises(ValidationError):
        EpiCameraSettingsV1(pixel_size_um=bad)


def test_an_old_settings_file_without_the_field_loads_with_the_default() -> None:
    old = '{"epi": {"camera": {"label": "Orca", "width": 1024}}}'
    restored = SettingsV1.model_validate_json(old)
    assert restored.epi.camera.width == 1024
    assert restored.epi.camera.pixel_size_um == 0.065


def test_the_pixel_size_is_not_an_entry_requirement() -> None:
    """A field that is_configured() checks would refuse EPI entry when emptied."""
    assert EpiCameraSettingsV1().is_configured()
    # the validator rejects 0, so no valid camera is unconfigured through this field
    assert EpiCameraSettingsV1(pixel_size_um=0.07).is_configured()


# --------------------------------------------------------------------- helper


def test_the_helper_reads_the_global_or_a_given_setting(settings: Settings) -> None:
    assert epi_pixel_size_um() == 0.065
    settings.epi.camera.pixel_size_um = 0.0647
    assert epi_pixel_size_um() == 0.0647
    other = SettingsV1()
    other.epi.camera.pixel_size_um = 0.07
    assert epi_pixel_size_um(other) == 0.07
    assert epi_pixel_size_um(other.epi) == 0.07


def test_mode_pixel_size_follows_the_mode() -> None:
    assert mode_pixel_size_um(0.136) == 0.136  # no controller: OPM
    set_active_controller(_Ctrl(ScopeMode.OPM))
    assert mode_pixel_size_um(0.136) == 0.136
    assert mode_pixel_size_um(0.0) == 0.0
    set_active_controller(_Ctrl(ScopeMode.EPI))
    assert mode_pixel_size_um(0.136) == 0.065
    assert mode_pixel_size_um(0.0) == 0.065


# ------------------------------------------------------- snapshot sidecar / OME


def test_snapshot_state_in_opm_is_the_cores_value() -> None:
    assert collect_scope_state(_core(0.136))["pixel_size_um"] == 0.136
    set_active_controller(_Ctrl(ScopeMode.OPM))
    assert collect_scope_state(_core(0.136))["pixel_size_um"] == 0.136


@pytest.mark.parametrize("core_value", [0.136, 0.0])
def test_snapshot_state_in_epi_is_the_setting(core_value: float) -> None:
    set_active_controller(_Ctrl(ScopeMode.EPI))
    assert collect_scope_state(_core(core_value))["pixel_size_um"] == 0.065


# ----------------------------------------------------------- acquisition record


def _summary(value: float | None = 0.136) -> dict[str, object]:
    infos = () if value is None else ({"pixel_size_um": value},)
    return {"image_infos": infos, "pixel_size_configs": ({"name": "Pixel_OPM_136nm"},)}


def test_record_in_opm_keeps_the_summary_value() -> None:
    part = _pixel_size_part(_summary(0.136))
    assert part["value_um"] == 0.136
    assert "image_infos" in part["source"]
    assert _pixel_size_part(_summary(None))["value_um"] is None


@pytest.mark.parametrize("summary_value", [0.136, 0.0, None])
def test_record_in_epi_is_the_setting(summary_value: float | None) -> None:
    set_active_controller(_Ctrl(ScopeMode.EPI))
    part = _pixel_size_part(_summary(summary_value))
    assert part["value_um"] == 0.065
    assert "epi.camera.pixel_size_um" in part["source"]
    assert part["pixel_size_configs"] == ["Pixel_OPM_136nm"]
