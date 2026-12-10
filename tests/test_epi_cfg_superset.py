"""20261118-OPM_EPI.cfg must stay a pure superset of 20260630-OPM.cfg.

Micro-Manager config rules used here (MMCore ``loadSystemConfigurationImpl``):
a line starting with ``#`` is a comment, other non-empty lines are
comma-separated commands. ``Device`` takes exactly 4 tokens, ``Parent`` and
``Property`` 3-4, ``ConfigGroup`` 6 (or 5/2).
"""

from __future__ import annotations

from pathlib import Path

import pytest

PROFILES = Path(__file__).parent.parent / "hardware_profiles"
OPM_CFG = PROFILES / "20260630-OPM.cfg"
EPI_CFG = PROFILES / "20261118-OPM_EPI.cfg"

# The Multi Shutter device the EPI LEDs presets use purely as a selector.
SELECTOR = "EPI LED Selector"
SELECTOR_PROP = "Physical Shutter 1"

# Marker the added comment block carries on every line.
_ADDED_COMMENT = "# EPI "

# Comment block above the System/Startup defaults added on the rig (2026-12-10).
_STARTUP_COMMENT = "# Startup defaults"


def _lines(path: Path) -> list[str]:
    return path.read_text(encoding="ascii").splitlines()


def _is_added_led_line(line: str) -> bool:
    tokens = line.split(",")
    if tokens[0] in ("Device", "Parent"):
        return tokens[1].startswith("LED:") or tokens[1] == SELECTOR
    return tokens[0] == "ConfigGroup" and tokens[1] == "EPI LEDs"


def _preset_rows(epi: list[str]) -> set[tuple[str, ...]]:
    """(device, property, value) of every preset row outside the System group."""
    rows = set()
    for line in epi:
        tokens = line.split(",")
        if tokens[0] == "ConfigGroup" and len(tokens) == 6 and tokens[1] != "System":
            rows.add(tuple(tokens[3:]))
    return rows


def _is_startup_mirror(line: str, epi: list[str]) -> bool:
    """A System/Startup line that repeats one row of an existing preset exactly.

    Those make the selection groups (Joystick Wheels, EPI LEDs, Lasers) start
    matched instead of pink; they set nothing a preset click would not.
    """
    tokens = line.split(",")
    return (
        tokens[:3] == ["ConfigGroup", "System", "Startup"]
        and len(tokens) == 6
        and tuple(tokens[3:]) in _preset_rows(epi)
    )


def _startup_comment_block(epi: list[str]) -> list[str]:
    """The comment lines from the _STARTUP_COMMENT marker to the next non-comment."""
    if not any(line.startswith(_STARTUP_COMMENT) for line in epi):
        return []
    start = next(i for i, ln in enumerate(epi) if ln.startswith(_STARTUP_COMMENT))
    block = []
    for line in epi[start:]:
        if not line.startswith("#"):
            break
        block.append(line)
    return block


def _added(epi: list[str], opm: list[str]) -> list[str]:
    """Lines of the EPI cfg that are not part of the OPM cfg (in order)."""
    startup_comments = set(_startup_comment_block(epi))
    return [
        line
        for line in epi
        if line.startswith(_ADDED_COMMENT)
        or line in startup_comments
        or (
            line
            and not line.startswith("#")
            and (_is_added_led_line(line) or _is_startup_mirror(line, epi))
        )
    ]


def test_epi_cfg_minus_additions_equals_opm_cfg_line_for_line() -> None:
    opm = _lines(OPM_CFG)
    epi = _lines(EPI_CFG)
    added = set(_added(epi, opm))
    rest = [line for line in epi if line not in added or line in opm]
    assert rest == opm


def test_original_cfg_has_no_led_lines() -> None:
    # the OPM cfg stays untouched: no LED device, no EPI group
    for line in _lines(OPM_CFG):
        assert not line.startswith(_ADDED_COMMENT)
        assert "LED:" not in line
        assert "EPI LEDs" not in line


def test_added_lines_are_only_comments_led_devices_selector_and_epi_group() -> None:
    opm = _lines(OPM_CFG)
    epi = _lines(EPI_CFG)
    opm_set = set(opm)
    extra = [line for line in epi if line not in opm_set]
    assert extra  # something was added
    assert [line for line in extra if line in _added(epi, opm)] == extra


def test_added_lines_name_only_address_37() -> None:
    epi = _lines(EPI_CFG)
    opm = set(_lines(OPM_CFG))
    led_lines = [
        line
        for line in epi
        if line not in opm and not line.startswith("#") and "LED:" in line
    ]
    assert led_lines
    for line in led_lines:
        tokens = line.split(",")
        labels = [t for t in tokens if t.startswith("LED:")]
        assert labels, line
        for label in labels:
            parts = label.split(":")
            assert len(parts) == 4, line
            assert parts[2] == "37", line
    assert not any("LED:X:31" in line for line in epi)


def test_added_lines_do_not_touch_core_and_startup_only_mirrors_presets() -> None:
    epi = _lines(EPI_CFG)
    opm = set(_lines(OPM_CFG))
    for line in epi:
        if line in opm or line.startswith("#"):
            continue
        tokens = line.split(",")
        assert "Core" not in tokens, line
        assert tokens[0] != "Property", line  # no property writes at all
        if "System" in tokens or "Startup" in tokens:
            assert _is_startup_mirror(line, epi), line


def test_startup_defaults_select_z_p_led488_and_405() -> None:
    epi = _lines(EPI_CFG)
    opm = set(_lines(OPM_CFG))
    added = {
        tuple(line.split(",")[3:])
        for line in epi
        if line not in opm and line.startswith("ConfigGroup,System,Startup,")
    }

    def preset(group: str, name: str) -> set[tuple[str, ...]]:
        prefix = f"ConfigGroup,{group},{name},"
        return {tuple(ln.split(",")[3:]) for ln in epi if ln.startswith(prefix)}

    expected = (
        preset("Joystick Wheels", "Z_P")
        | preset("EPI LEDs", "LED488")
        | preset("Lasers", "405nm")
    )
    assert len(expected) == 6
    assert added == expected


def test_startup_mirror_check_rejects_a_value_no_preset_uses() -> None:
    epi = _lines(EPI_CFG)
    bogus = "ConfigGroup,System,Startup,PLogic:E:36,OutputChannel,output 99 only"
    assert not any(
        ln.endswith(",PLogic:E:36,OutputChannel,output 99 only") for ln in epi
    )
    assert not _is_startup_mirror(bogus, epi)
    assert _is_startup_mirror(
        "ConfigGroup,System,Startup,EPI LED Selector,Physical Shutter 1,LED:L:37:1", epi
    )


def _epi_rows() -> list[list[str]]:
    return [
        line.split(",")
        for line in _lines(EPI_CFG)
        if line.startswith("ConfigGroup,EPI LEDs,")
    ]


def test_epi_group_has_the_three_presets_and_no_405() -> None:
    group = [
        line.split(",")
        for line in _lines(EPI_CFG)
        if line.startswith("ConfigGroup,EPI")
    ]
    assert group == [
        ["ConfigGroup", "EPI LEDs", "LED488", SELECTOR, SELECTOR_PROP, "LED:L:37:1"],
        ["ConfigGroup", "EPI LEDs", "LED561", SELECTOR, SELECTOR_PROP, "LED:L:37:2"],
        ["ConfigGroup", "EPI LEDs", "LED642", SELECTOR, SELECTOR_PROP, "LED:L:37:3"],
    ]


def test_epi_presets_all_set_the_same_device_and_property() -> None:
    # pymmcore-widgets PresetsWidget deletes rows whose (device, property) is not in
    # the first preset, and getCurrentConfig returns the first matching preset: so
    # every preset must set the identical (device, property) set.
    rows = _epi_rows()
    assert len(rows) == 3
    assert {(r[3], r[4]) for r in rows} == {(SELECTOR, SELECTOR_PROP)}
    per_preset: dict[str, set[tuple[str, str]]] = {}
    for r in rows:
        per_preset.setdefault(r[2], set()).add((r[3], r[4]))
    assert len({frozenset(v) for v in per_preset.values()}) == 1


def test_epi_preset_values_are_distinct() -> None:
    values = [r[5] for r in _epi_rows()]
    assert len(values) == len(set(values)) == 3


def test_epi_presets_never_target_an_led_core_or_intensity() -> None:
    for row in _epi_rows():
        assert not row[3].startswith("LED:"), row
        assert row[3] != "Core", row
        assert "LED Intensity(%)" not in row[4], row
        assert row[4] != "State", row
        assert "LED:X:31" not in row, row
        assert "LED:L:37:4" not in row, row


def test_selector_device_line_exists_after_the_led_device_lines() -> None:
    epi = _lines(EPI_CFG)
    line = f"Device,{SELECTOR},Utilities,Multi Shutter"
    assert epi.count(line) == 1
    led_idx = [i for i, ln in enumerate(epi) if ln.startswith("Device,LED:L:37:")]
    assert len(led_idx) == 4
    assert epi.index(line) > max(led_idx)
    # loaded before the devices are initialised
    assert epi.index(line) < epi.index("Property,Core,Initialize,1")
    # preset values are labels of loaded LED devices
    for row in _epi_rows():
        assert f"Device,{row[5]},ASITiger,{row[5]}" in epi


def test_all_four_led_channels_are_loaded_with_a_hub_parent() -> None:
    epi = _lines(EPI_CFG)
    for n in range(1, 5):
        assert f"Device,LED:L:37:{n},ASITiger,LED:L:37:{n}" in epi
        assert f"Parent,LED:L:37:{n},TigerCommHub" in epi


def test_comment_block_records_the_placeholders() -> None:
    comments = "\n".join(
        line for line in _lines(EPI_CFG) if line.startswith(_ADDED_COMMENT)
    )
    assert "Confirmed channel map" in comments
    assert "1/X = 488, 2/Y = 561, 3/Z = 642, 4/F = 405" in comments
    assert "PLACEHOLDER (O2)" in comments
    assert "20260630-OPM.cfg" in comments


# Expected token counts per MMCore's parser, for every line in both files.
_TOKEN_COUNTS: dict[str, set[int]] = {
    "Device": {4},
    "Property": {3, 4},
    "Parent": {3},
    "Delay": {3},
    "FocusDirection": {3},
    "Label": {4},
    "ConfigGroup": {2, 5, 6},
    "ImageSynchro": {3},
    "PixelSize_um": {3},
    "PixelSizeAffine": {8},
    "PixelSizeConfig": {3},
    "ConfigPixelSize": {5},
    "Equipment": {2},
}


@pytest.mark.parametrize("path", [OPM_CFG, EPI_CFG], ids=lambda p: p.name)
def test_every_line_parses_like_mmcore(path: Path) -> None:
    for line in _lines(path):
        if not line or line.startswith("#"):
            continue
        tokens = line.split(",")
        assert tokens[0] in _TOKEN_COUNTS, line
        assert len(tokens) in _TOKEN_COUNTS[tokens[0]], line
