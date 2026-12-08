"""The shipped cfgs must define a pixel-size preset that survives the camera handoff.

Text-level checks, no Micro-Manager needed. The preset binds to a Tiger pre-init
value (``PLogic:E:36 / PLogicMode``) because the cameras are unloaded from the main
core after the worker handoff: a preset bound to a camera, ``Core`` or the channel
group reads 0.0 at run time. See ``docs/rig-hardware-settings.md``.
"""

from __future__ import annotations

from pathlib import Path

import pytest

PROFILES = Path(__file__).parent.parent / "hardware_profiles"
OPM_CFG = PROFILES / "20260630-OPM.cfg"
EPI_CFG = PROFILES / "20261118-OPM_EPI.cfg"

PIXEL_SIZE_UM = "0.065"
# Devices that are unloaded from the main core (or never in it) at run time.
_UNSAFE_DEVICES = {"Camera-1", "Camera-2", "Multi Camera", "Core"}


def _commands(text: str) -> list[list[str]]:
    return [
        line.split(",")
        for line in text.splitlines()
        if line.strip() and not line.startswith("#")
    ]


def pixel_size_lines(text: str) -> list[str]:
    """The ``ConfigPixelSize`` and ``PixelSize_um`` lines of a cfg, in order."""
    return [
        line
        for line in text.splitlines()
        if line.startswith(("ConfigPixelSize,", "PixelSize_um,"))
    ]


def check_pixel_size_lines(text: str) -> list[str]:
    """Return the problems with the pixel-size preset in a cfg (empty list: fine)."""
    commands = _commands(text)
    presets = [(i, c) for i, c in enumerate(commands) if c[0] == "ConfigPixelSize"]
    if len(presets) != 1:
        return [f"expected exactly one ConfigPixelSize line, found {len(presets)}"]
    index, preset = presets[0]
    if len(preset) != 5:
        return [f"ConfigPixelSize has {len(preset)} tokens, expected 5"]
    _, name, device, prop, value = preset
    errors: list[str] = []
    if device in _UNSAFE_DEVICES:
        errors.append(f"preset binds {device!r}, unloaded or absent at run time")
    declared = any(c[0] == "Device" and c[1] == device for c in commands[:index])
    if not declared:
        errors.append(f"device {device!r} is not declared by an earlier Device line")
    if not any(c[:4] == ["Property", device, prop, value] for c in commands):
        errors.append(f"no 'Property,{device},{prop},{value}' line for the preset")
    sizes = [c for c in commands[index + 1 :] if c[:2] == ["PixelSize_um", name]]
    if not any(len(c) == 3 and c[2] == PIXEL_SIZE_UM for c in sizes):
        errors.append(f"no 'PixelSize_um,{name},{PIXEL_SIZE_UM}' line after the preset")
    return errors


@pytest.mark.parametrize("path", [OPM_CFG, EPI_CFG], ids=lambda p: p.name)
def test_cfg_defines_a_pixel_size_preset_that_survives_the_handoff(path: Path) -> None:
    assert check_pixel_size_lines(path.read_text(encoding="ascii")) == []


def test_both_cfgs_carry_identical_pixel_size_lines() -> None:
    opm = pixel_size_lines(OPM_CFG.read_text(encoding="ascii"))
    epi = pixel_size_lines(EPI_CFG.read_text(encoding="ascii"))
    assert len(opm) == 2
    assert opm == epi


# What the cfgs held before: an empty section, no preset.
_OLD_CFG = """\
Property,Core,Initialize,0
Device,PLogic:E:36,ASITiger,PLogic:E:36
Device,Camera-1,PVCAM,Camera-1
Property,PLogic:E:36,PLogicMode,diSPIM Shutter

# Pixel Size configurations

# Roles
Property,Core,Camera,Multi Camera
"""

_GOOD = """\
Device,PLogic:E:36,ASITiger,PLogic:E:36
Property,PLogic:E:36,PLogicMode,diSPIM Shutter
ConfigPixelSize,Px,PLogic:E:36,PLogicMode,diSPIM Shutter
PixelSize_um,Px,0.065
"""


def test_helper_flags_the_old_empty_section() -> None:
    assert check_pixel_size_lines(_OLD_CFG) != []


def test_helper_accepts_a_good_preset() -> None:
    assert check_pixel_size_lines(_GOOD) == []


@pytest.mark.parametrize(
    "bad",
    [
        # bound to a camera that is unloaded after the handoff
        "Device,Camera-1,PVCAM,Camera-1\nProperty,Camera-1,Binning,1\n"
        "ConfigPixelSize,Px,Camera-1,Binning,1\nPixelSize_um,Px,0.065\n",
        # bound to the Core device
        _GOOD.replace(
            "ConfigPixelSize,Px,PLogic:E:36,PLogicMode,diSPIM Shutter",
            "ConfigPixelSize,Px,Core,Camera,Multi Camera",
        ),
        # wrong size
        _GOOD.replace("0.065", "0.0"),
        # size line before the preset
        "PixelSize_um,Px,0.065\n" + _GOOD.replace("PixelSize_um,Px,0.065\n", ""),
        # device not declared before the preset
        _GOOD.replace("Device,PLogic:E:36,ASITiger,PLogic:E:36\n", ""),
        # value the device never gets from the cfg
        _GOOD.replace("Property,PLogic:E:36,PLogicMode,diSPIM Shutter\n", ""),
    ],
    ids=["camera", "core", "size", "order", "undeclared", "no-property"],
)
def test_helper_flags_broken_presets(bad: str) -> None:
    assert check_pixel_size_lines(bad) != []
