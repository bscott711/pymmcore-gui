"""Stroboscopic EPI illumination: a hardware-timed LED pulse inside an Orca exposure.

Two wirings (``settings.epi.strobe.wiring``, see ``docs/epi_mode.md`` for the
cabling). **Direct** (the default)::

    Orca programmable output n (TIMING 1)  --BNC-->  TGLED TTL IN

The Orca's output does both timing jobs: ``OUTPUT TRIGGER DELAY[n]`` places the
pulse inside the all-rows window and ``OUTPUT TRIGGER PERIOD[n]`` is its width
(TGLED firmware 3.30+, ``TTL X=22``: the LED follows TTL IN). On firmware 3.14 to
3.29 (``TTL X=20``) the Orca gives the delay and a short edge pulse and the card's
``RT Y`` (whole ms) is the width. No PLogic command is sent in this wiring.

**PLogic** (needs two free PLogic BNCs)::

    Orca programmable output n  --SMA->BNC-->  PLogic BNC2 (input, address 34)
        PLogic cell 6: delay (NRT)  ->  cell 7: one-shot (NRT, ``width_ms``)
        cell 7  ->  PLogic BNC4 (output, address 36)  --BNC-->  TGLED TTL IN

The Orca's programmable output rises when its all-rows-exposing window starts (the
end of readout of the last line). The PLogic delay places the pulse inside the
window and the one-shot sets its width; the TGLED lights the chosen channel while
its TTL input is high (``TTL X=22``, firmware 3.30+) or for ``RT Y`` ms after each
rising edge (``TTL X=20``, older firmware, 1 ms resolution).

Nothing here is used unless ``settings.epi.strobe.enabled`` is on. A
:class:`StrobeSession` programs the three devices, and :meth:`StrobeSession.stop`
puts every one of them back (TGLED percents to 0, then ``TTL X=0``; with PLogic
wiring the cells cleared and BNC2/BNC4 returned to what they were; the Orca output
returned to its previous values). The programming is never saved to the cards (no
``SS Z``), so a power cycle also clears it. OPM's PLogic cells 9-12 and BNCs 1, 3,
5-8 are never touched, and in direct wiring no PLogic command is sent at all.
"""

from __future__ import annotations

import logging
import re
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Protocol

from pymmcore_gui import _exceptions
from pymmcore_gui._settings import (
    STROBE_DIRECT_RESOLUTION_MS,
    STROBE_TICK_MS,
    SettingsV1,
    round_strobe_ms,
)
from pymmcore_gui.epi._led import resolve_led_channels
from pymmcore_gui.epi._mode import ScopeMode, current_mode

if TYPE_CHECKING:
    from collections.abc import Iterator, Sequence

    from pymmcore_plus import CMMCorePlus

    from pymmcore_gui._settings import EpiStrobeSettingsV1

logger = logging.getLogger("pymmcore_gui")

# ----------------------------------------------------------------- constants

#: PLogic logic cells owned by the strobe. OPM uses 9-12 (laser delay, laser on,
#: camera pulse, always high) and the diSPIM Shutter preset 1, 8, 10, 12; cells 6
#: and 7 are blank in both.
CELL_DELAY = 6
CELL_WIDTH = 7
#: PLogic front-panel BNC addresses (BNC n = 32 + n). BNC2 takes the Orca's pulse
#: (set as an input), BNC4 drives the TGLED's TTL IN. OPM uses BNC1 (camera
#: trigger), BNC3 (global shutter) and BNC5-8 (lasers); BNC2 and BNC4 are free.
BNC_IN_ADDR = 34
BNC_OUT_ADDR = 36
#: Edge-sensitive flag for a cell input address, and the 4 kHz clock input.
RISING_EDGE = 128
CLOCK_4KHZ = 192
#: PLogic cell types: non-retriggerable one-shot / non-retriggerable delay.
CELL_TYPE_ONE_SHOT_NRT = 14
CELL_TYPE_DELAY_NRT = 15
#: Front-panel I/O types for ``CCA Y`` on a BNC address.
IO_INPUT = 0
IO_PUSH_PULL = 2

#: ASI LED command letters for TGLED channel 1..4.
LED_LETTERS = {1: "X", 2: "Y", 3: "Z", 4: "F"}
#: TGLED TTL modes. 22: LED on while TTL IN is high (firmware 3.30+). 20: LED on at
#: ``RT Y`` ms after each rising edge (firmware 3.14+).
TTL_FOLLOW = 22
TTL_TIMED = 20
FW_FOLLOW = 3.30
FW_TIMED = 3.14

#: Orca output pulse width (ms) when only its rising edge matters (PLogic wiring,
#: and direct wiring in TTL mode 20): it must fall before the next frame's pulse.
ORCA_PULSE_MS = 1.0
WIRING_DIRECT = "direct"
WIRING_PLOGIC = "plogic"
#: Hamamatsu row timing (SCAS0098E): about 9.7 us per line (ScanMode 2, fast) and
#: 30 us (ScanMode 1, slow / low noise). The sensor reads from the middle outwards,
#: so the readout spans about half the rows.
LINE_TIME_FAST_US = 9.7
LINE_TIME_SLOW_US = 30.0

_SERIAL_SETTLE_S = 0.01
_HUB_ONLY_ON_CHANGE = "OnlySendSerialCommandOnChange"


class StrobeUnavailable(RuntimeError):
    """The strobe cannot be used now (user text); nothing was left changed."""


class StrobeHardwareError(RuntimeError):
    """A device refused or failed a strobe command."""


class StrobeNotRestoredError(RuntimeError):
    """Part of the strobe could not be undone: the sample or a card may be affected."""

    #: Keep the notification on screen until the user dismisses it.
    persistent_notice = True


# ------------------------------------------------------------- pure timing


def ticks(ms: float) -> int:
    """PLogic clock ticks (0.25 ms) for *ms*, rounded to the nearest."""
    return round(ms / STROBE_TICK_MS)


def estimate_readout_ms(rows: int, scan_mode: str | None = None) -> float:
    """Rolling-shutter readout time of the Flash4.0 for *rows* rows, from row timing.

    About ``rows / 2`` line times, since the sensor reads from the middle outwards.
    """
    slow = scan_mode is not None and scan_mode.strip() in ("1", "1.0", "Slow", "slow")
    line_us = LINE_TIME_SLOW_US if slow else LINE_TIME_FAST_US
    return max(0, rows) / 2.0 * line_us / 1000.0


def readout_from_property(raw: str | None, model_ms: float) -> float | None:
    """The camera's ``ReadoutTime`` in ms, or ``None`` if it cannot be used.

    The adapter's unit is not documented: *raw* is taken as seconds or as
    milliseconds, whichever is closer to the row-timing estimate *model_ms*.
    """
    if raw is None:
        return None
    try:
        value = float(raw)
    except ValueError:
        return None
    if value <= 0:
        return None
    as_ms = value * 1000.0
    return as_ms if abs(as_ms - model_ms) <= abs(value - model_ms) else value


def window_ms(exposure_ms: float, readout_ms: float) -> float:
    """Length of the all-rows-exposing window (exposure minus readout), at least 0."""
    return max(0.0, exposure_ms - readout_ms)


def step_ms(wiring: str) -> float:
    """Resolution of the strobe times: a PLogic tick, or the Orca's 0.01 ms."""
    return STROBE_TICK_MS if wiring == WIRING_PLOGIC else STROBE_DIRECT_RESOLUTION_MS


def centred_delay_ms(
    window: float, width_ms: float, step: float = STROBE_TICK_MS
) -> float | None:
    """Delay centring a pulse of *width_ms* in *window*; ``None`` if it does not fit.

    Floored to *step* (a PLogic tick by default; 0.01 ms for direct wiring).
    """
    if window < width_ms:
        return None
    # a small epsilon keeps exact multiples (e.g. 3.25 / 0.25) from flooring down
    return round(int((window - width_ms) / 2.0 / step + 1e-9) * step, 6)


def edge_pulse_ms(exposure_ms: float, readout_ms: float) -> float:
    """Orca output width when only its rising edge matters: short, below the frame.

    One millisecond, or half the frame period (the longer of exposure and readout)
    when that is shorter, so the output always falls before the next frame's edge.
    """
    frame = max(exposure_ms, readout_ms)
    return round(max(STROBE_DIRECT_RESOLUTION_MS, min(ORCA_PULSE_MS, frame / 2.0)), 2)


def frame_warning(
    exposure_ms: float, readout_ms: float, delay_ms: float, pulse_ms: float
) -> str | None:
    """A warning when delay + pulse do not fit before the next frame's trigger."""
    frame = max(exposure_ms, readout_ms)
    if frame > 0 and delay_ms + pulse_ms >= frame:
        return (
            f"The Orca output (delay {delay_ms:g} ms + pulse {pulse_ms:g} ms) does not "
            f"fit in the frame period (about {frame:g} ms): the next frame's pulse "
            "can be lost."
        )
    return None


def window_warning(
    window: float, delay_ms: float, width_ms: float, *, plogic: bool = True
) -> str | None:
    """A warning (never a refusal) when the pulse is not inside the window.

    The PLogic and the LED add a small delay of their own (one to two 0.25 ms
    evaluation cycles per cell, plus the LED's rise), so a pulse that ends within
    about 0.5 ms of the window's end can spill into the rows' readout. With direct
    wiring only the LED's own rise and the Orca output's timing remain.
    """
    if window <= 0:
        return (
            "No all-rows-exposing window: the exposure is not longer than the "
            "readout, so a pulse lights only part of the rows. Lengthen the exposure "
            "or reduce the ROI."
        )
    end = delay_ms + width_ms
    if end > window:
        return (
            f"The pulse ({delay_ms:g} to {end:g} ms) ends after the all-rows window "
            f"({window:.2f} ms): rows are lit unevenly (banding)."
        )
    if end > window - 0.5:
        cause = (
            "the card's own delay (0.25 to 1 ms)"
            if plogic
            else "the LED's own rise time"
        )
        return (
            f"The pulse ends {window - end:.2f} ms before the all-rows window does; "
            f"{cause} may push it outside."
        )
    return None


def ttl_plan(firmware: float | None, width_ms: float) -> tuple[int, float, str]:
    """``(TTL mode, width applied in ms, note)`` for the TGLED firmware.

    Raises
    ------
    StrobeUnavailable
        The firmware is known and too old for any TTL pulse mode.
    """
    if firmware is not None and firmware < FW_TIMED:
        raise StrobeUnavailable(
            f"TGLED firmware {firmware:g} is too old for strobing (TTL mode 20 needs "
            f"{FW_TIMED:g}+)."
        )
    if firmware is not None and firmware >= FW_FOLLOW:
        return TTL_FOLLOW, width_ms, ""
    applied = float(max(1, round(width_ms)))
    why = (
        "its firmware could not be read"
        if firmware is None
        else f"its firmware is {firmware:g}, older than {FW_FOLLOW:g}"
    )
    note = (
        f"TGLED {why}: using TTL mode 20, so the width is the card's own timer "
        f"(whole milliseconds, +-0.25 to 0.5 ms): {applied:g} ms."
    )
    return TTL_TIMED, applied, note


def read_tgled_firmware(mmc: CMMCorePlus, labels: Sequence[str]) -> float | None:
    """The TGLED card's ``FirmwareVersion`` (read only), or ``None`` if unreadable."""
    for label in labels:
        try:
            if mmc.hasProperty(label, "FirmwareVersion"):
                return float(mmc.getProperty(label, "FirmwareVersion"))
        except Exception:
            logger.warning(
                "Could not read the TGLED firmware from %s", label, exc_info=True
            )
    return None


# ------------------------------------------------------------------- plan


@dataclass
class StrobePlan:
    """What a strobe run will program, frozen from settings at its start."""

    channel: int
    width_ms: float
    """Width applied (whole ms in TTL mode 20)."""
    requested_width_ms: float
    delay_ms: float
    auto_delay: bool
    ttl_mode: int
    firmware: float | None
    orca_output: int
    exposure_ms: float
    readout_ms: float
    readout_source: str
    note: str = ""
    warning: str | None = None
    wiring: str = WIRING_DIRECT
    orca_period_ms: float = ORCA_PULSE_MS
    """Direct wiring: the Orca's ``OUTPUT TRIGGER PERIOD`` as applied (the pulse
    width in TTL mode 22, a short edge pulse in mode 20). Unused with PLogic."""

    @property
    def direct(self) -> bool:
        """Whether the Orca drives the TGLED directly (no PLogic)."""
        return self.wiring != WIRING_PLOGIC

    @property
    def step_ms(self) -> float:
        """Resolution of this plan's times."""
        return step_ms(self.wiring)

    def _update_timing(self) -> None:
        """Refresh the Orca pulse and the warning for the current delay and exposure."""
        warnings: list[str] = []
        if self.direct:
            self.orca_period_ms = (
                self.width_ms
                if self.ttl_mode == TTL_FOLLOW
                else edge_pulse_ms(self.exposure_ms, self.readout_ms)
            )
            if (
                frame := frame_warning(
                    self.exposure_ms,
                    self.readout_ms,
                    self.delay_ms,
                    self.orca_period_ms,
                )
            ) is not None:
                warnings.append(frame)
        if (
            win := window_warning(
                self.window_ms, self.delay_ms, self.width_ms, plogic=not self.direct
            )
        ) is not None:
            warnings.append(win)
        self.warning = " ".join(warnings) or None

    @property
    def window_ms(self) -> float:
        """The all-rows-exposing window for this plan's exposure and readout."""
        return window_ms(self.exposure_ms, self.readout_ms)

    def retime(self, exposure_ms: float) -> bool:
        """Recompute for a new exposure; return whether the programmed delay changed."""
        self.exposure_ms = exposure_ms
        old, old_period = self.delay_ms, self.orca_period_ms
        if self.auto_delay:
            centred = centred_delay_ms(self.window_ms, self.width_ms, self.step_ms)
            if centred is not None:
                self.delay_ms = centred
        self._update_timing()
        if self.direct:
            return old != self.delay_ms or old_period != self.orca_period_ms
        return ticks(old) != ticks(self.delay_ms)

    def metadata(self) -> dict[str, Any]:
        """The settings actually applied, as plain JSON-friendly values.

        The PLogic cells, BNCs and tick appear only with PLogic wiring; direct
        wiring records the Orca's delay and period instead.
        """
        out: dict[str, Any] = {
            "wiring": self.wiring,
            "width_ms": self.width_ms,
            "requested_width_ms": self.requested_width_ms,
            "delay_ms": self.delay_ms,
            "auto_delay": self.auto_delay,
            "ttl_mode": self.ttl_mode,
            "tgled_firmware": self.firmware,
            "orca_output": self.orca_output,
            "exposure_ms": self.exposure_ms,
            "readout_ms": self.readout_ms,
            "readout_source": self.readout_source,
            "window_ms": self.window_ms,
        }
        if self.direct:
            out["orca_delay_ms"] = self.delay_ms
            out["orca_period_ms"] = self.orca_period_ms
            out["resolution_ms"] = STROBE_DIRECT_RESOLUTION_MS
        else:
            out["plogic_cells"] = [CELL_DELAY, CELL_WIDTH]
            out["plogic_bnc_in"] = BNC_IN_ADDR - 32
            out["plogic_bnc_out"] = BNC_OUT_ADDR - 32
            out["tick_ms"] = STROBE_TICK_MS
        out["warning"] = self.warning
        return out


def make_plan(
    settings: EpiStrobeSettingsV1,
    *,
    channel: int,
    firmware: float | None,
    exposure_ms: float,
    readout_ms: float,
    readout_source: str,
) -> StrobePlan:
    """Build the plan for *settings* at this exposure and readout.

    Raises
    ------
    StrobeUnavailable
        The TGLED firmware cannot do a TTL pulse.
    """
    wiring = settings.wiring
    step = step_ms(wiring)
    # The settings are rounded for the wiring they were saved with; round again
    # for this one (a PLogic pulse is never shorter than one tick).
    width_in = max(step, round_strobe_ms(settings.width_ms, wiring))
    mode, width, note = ttl_plan(firmware, width_in)
    delay = round_strobe_ms(settings.delay_ms, wiring)
    window = window_ms(exposure_ms, readout_ms)
    if (
        settings.auto_delay
        and (centred := centred_delay_ms(window, width, step)) is not None
    ):
        delay = centred
    plan = StrobePlan(
        channel=channel,
        width_ms=width,
        requested_width_ms=settings.width_ms,
        delay_ms=delay,
        auto_delay=settings.auto_delay,
        ttl_mode=mode,
        firmware=firmware,
        orca_output=settings.orca_output,
        exposure_ms=exposure_ms,
        readout_ms=readout_ms,
        readout_source=readout_source,
        note=note,
        wiring=wiring,
    )
    plan._update_timing()
    return plan


# ----------------------------------------------------------- Tiger serial


class TigerLink:
    """Raw Tiger serial through the comm hub (``SerialCommand`` / ``SerialResponse``).

    The same pattern as ``asi_controller._send_tiger_command``, on the core given
    here, with the reply checked: a ``:N`` answer raises.
    """

    def __init__(self, mmc: CMMCorePlus, hub_label: str) -> None:
        self._mmc = mmc
        self._hub = hub_label

    def available(self) -> bool:
        """Whether the comm hub is loaded."""
        try:
            return self._hub in self._mmc.getLoadedDevices()
        except Exception:
            return False

    def send(self, cmd: str, *, check: bool = True) -> str:
        """Send *cmd* and return the reply (empty if the hub gives none).

        Raises
        ------
        StrobeHardwareError
            The controller answered with an error (``:N-n``).
        """
        mmc = self._mmc
        logger.debug("strobe -> %s", cmd)
        mmc.setProperty(self._hub, "SerialCommand", cmd)
        time.sleep(_SERIAL_SETTLE_S)
        reply = ""
        if mmc.hasProperty(self._hub, "SerialResponse"):
            reply = str(mmc.getProperty(self._hub, "SerialResponse")).strip()
        logger.debug("strobe <- %s", reply)
        if check and reply.startswith(":N"):
            raise StrobeHardwareError(f"Tiger refused {cmd!r}: {reply}")
        return reply

    def query_int(self, cmd: str, key: str) -> int | None:
        """Send a query and return the integer after ``<key>=`` in the reply."""
        reply = self.send(cmd, check=False)
        match = re.search(rf"\b{key}\s*=\s*(-?\d+)", reply)
        return int(match.group(1)) if match else None

    @contextmanager
    def every_command(self) -> Iterator[None]:
        """Make the hub send every command, even a repeat; restore its setting after."""
        mmc = self._mmc
        original: str | None = None
        try:
            if mmc.hasProperty(self._hub, _HUB_ONLY_ON_CHANGE):
                original = str(mmc.getProperty(self._hub, _HUB_ONLY_ON_CHANGE))
        except Exception:
            original = None
        if original == "Yes":
            mmc.setProperty(self._hub, _HUB_ONLY_ON_CHANGE, "No")
        try:
            yield
        finally:
            if original == "Yes":
                mmc.setProperty(self._hub, _HUB_ONLY_ON_CHANGE, "Yes")


# ---------------------------------------------------------------- the Orca


class OrcaPort(Protocol):
    """The Orca's property access (implemented by the EPI camera service)."""

    def read_orca_properties(
        self, names: Sequence[str]
    ) -> dict[str, tuple[str, tuple[str, ...]]]:
        """``{name: (value, allowed values)}`` for the names the camera has."""
        ...

    def write_orca_properties(self, values: Sequence[tuple[str, str]]) -> None:
        """Set properties in order (raises on failure)."""
        ...

    # Optional: ``camera_rows() -> int`` (the ROI height, for the readout estimate).


def orca_property_names(n: int) -> dict[str, str]:
    """The Orca property names of output connector *n*."""
    return {
        "kind": f"OUTPUT TRIGGER KIND[{n}]",
        "polarity": f"OUTPUT TRIGGER POLARITY[{n}]",
        "delay": f"OUTPUT TRIGGER DELAY[{n}]",
        "period": f"OUTPUT TRIGGER PERIOD[{n}]",
        "delay_units": "OUTPUT TRIGGER DELAY UNITS",
        "period_units": "OUTPUT TRIGGER PERIOD UNITS",
        "source": "OUTPUT TRIGGER SOURCE",
    }


def _pick(allowed: Sequence[str], needle: str) -> str | None:
    """The allowed value containing *needle* (case-insensitive), or ``None``."""
    return next((v for v in allowed if needle in v.upper()), None)


@dataclass
class OrcaProgram:
    """What to write to the Orca, and what to write back."""

    program: list[tuple[str, str]]
    restore: list[tuple[str, str]]


def _ms_text(value: float) -> str:
    """A time for an Orca property: ms rounded to 0.01, no trailing zeros."""
    return f"{round(value, 2):g}"


def plan_orca_output(
    current: dict[str, tuple[str, tuple[str, ...]]],
    n: int,
    *,
    delay_ms: float = 0.0,
    period_ms: float = ORCA_PULSE_MS,
) -> OrcaProgram:
    """Work out the Orca writes (programmable output, positive, ms) and their undo.

    *delay_ms* and *period_ms* are the output's delay (after the source event) and
    pulse width; the defaults (no delay, 1 ms) are the PLogic wiring's edge.

    Raises
    ------
    StrobeUnavailable
        The camera lacks a needed property or value.
    """
    names = orca_property_names(n)
    for key in ("kind", "polarity", "delay", "period", "delay_units", "period_units"):
        if names[key] not in current:
            raise StrobeUnavailable(
                f"The Orca has no property {names[key]!r}: cannot program its output "
                "(see the log for the properties it does have)."
            )
    kind = _pick(current[names["kind"]][1], "PROGRAM")
    pol = _pick(current[names["polarity"]][1], "POSITIVE")
    units = {
        key: _pick(current[names[key]][1], "MILLI")
        for key in ("delay_units", "period_units")
    }
    if kind is None or pol is None or None in units.values():
        raise StrobeUnavailable(
            "The Orca does not offer a programmable output with positive polarity "
            "and millisecond units."
        )
    program: list[tuple[str, str]] = [
        (names["delay_units"], units["delay_units"] or ""),
        (names["period_units"], units["period_units"] or ""),
    ]
    source = names["source"]
    if source in current and (src := _pick(current[source][1], "READOUT")) is not None:
        program.append((source, src))
    program += [
        (names["polarity"], pol),
        (names["delay"], _ms_text(delay_ms)),
        (names["period"], _ms_text(period_ms)),
        (names["kind"], kind),
    ]
    restore_keys = ["delay_units", "period_units"]
    if source in current:
        restore_keys.append("source")
    restore_keys += ["polarity", "delay", "period", "kind"]
    restore = [(names[k], current[names[k]][0]) for k in restore_keys]
    return OrcaProgram(program, restore)


#: Orca properties read for the strobe (the output connector's, and the readout).
def orca_read_names(n: int) -> tuple[str, ...]:
    """Every Orca property the strobe reads (output *n*'s, and the readout time)."""
    return (*orca_property_names(n).values(), "ReadoutTime", "ScanMode")


# ------------------------------------------------------------------ session


@dataclass
class _IoState:
    """A PLogic front-panel BNC's type and source before the strobe took it."""

    io_type: int | None
    source: int | None


@dataclass
class StrobeSession:
    """One strobe run: programs the Tiger and the Orca, and puts them back.

    Not thread-safe; used from the thread that runs Snap, Live or the MDA.
    """

    mmc: CMMCorePlus
    plan: StrobePlan
    orca: OrcaPort | None
    card_address: str
    plogic_prefix: str
    hub_label: str
    led_channels: dict[int, str]
    rows: int = 2048
    orca_restore: list[tuple[str, str]] = field(default_factory=list)
    _link: TigerLink = field(init=False)
    _io_before: dict[int, _IoState] = field(default_factory=dict)
    # parts still to undo; each is cleared only when its undo succeeded
    _leds_dirty: bool = False
    _ttl_on: bool = False
    _orca_on: bool = False
    _plogic_on: bool = False
    _failures: list[str] = field(default_factory=list)

    def __post_init__(self) -> None:
        self._link = TigerLink(self.mmc, self.hub_label)

    # ---- state

    @property
    def applied(self) -> dict[str, Any]:
        """The strobe settings in effect (for the run's metadata)."""
        return self.plan.metadata()

    @property
    def needs_restore(self) -> bool:
        """Whether anything is still programmed."""
        return self._leds_dirty or self._ttl_on or self._orca_on or self._plogic_on

    # ---- commands

    def _card(self, cmd: str) -> str:
        return self._link.send(f"{self.card_address}{cmd}")

    def _plogic(self, cmd: str) -> str:
        return self._link.send(f"{self.plogic_prefix}{cmd}")

    def _snapshot_io(self) -> None:
        for addr in (BNC_IN_ADDR, BNC_OUT_ADDR):
            try:
                self._link.send(f"M E={addr}")
                self._io_before[addr] = _IoState(
                    self._link.query_int(f"{self.plogic_prefix}CCA Y?", "Y"),
                    self._link.query_int(f"{self.plogic_prefix}CCA Z?", "Z"),
                )
            except StrobeHardwareError:
                self._io_before[addr] = _IoState(None, None)

    def _program_cells(self) -> None:
        """Delay cell -> width cell -> BNC4; BNC2 as the trigger input."""
        plan = self.plan
        delay_ticks = ticks(plan.delay_ms)
        width_ticks = max(1, ticks(plan.width_ms))
        trigger = BNC_IN_ADDR + RISING_EDGE
        if delay_ticks > 0:
            self._link.send(f"M E={CELL_DELAY}")
            self._plogic(f"CCA Y={CELL_TYPE_DELAY_NRT} Z={delay_ticks}")
            self._plogic(f"CCB X={trigger} Y={CLOCK_4KHZ} Z=0")
            width_trigger = CELL_DELAY
        else:
            self._clear_cell(CELL_DELAY)
            width_trigger = trigger
        self._link.send(f"M E={CELL_WIDTH}")
        self._plogic(f"CCA Y={CELL_TYPE_ONE_SHOT_NRT} Z={width_ticks}")
        self._plogic(f"CCB X={width_trigger} Y={CLOCK_4KHZ} Z=0")

    def _clear_cell(self, cell: int) -> None:
        self._link.send(f"M E={cell}")
        self._plogic("CCA Y=0 Z=0")
        self._plogic("CCB X=0 Y=0 Z=0 F=0")

    def _program_plogic(self) -> None:
        self._snapshot_io()
        self._plogic_on = True
        self._link.send(f"M E={BNC_IN_ADDR}")
        self._plogic(f"CCA Y={IO_INPUT}")
        self._program_cells()
        self._link.send(f"M E={BNC_OUT_ADDR}")
        self._plogic(f"CCA Y={IO_PUSH_PULL}")
        self._plogic(f"CCA Z={CELL_WIDTH}")

    def _led_levels(self, channel: int | None, pct: int) -> str:
        parts = []
        for ch, letter in LED_LETTERS.items():
            parts.append(f"{letter}={pct if ch == channel else 0}")
        return f"LED {' '.join(parts)}"

    # ---- start

    def start(self) -> None:
        """Program the PLogic, the TGLED and the Orca. Undone and re-raised on failure.

        Raises
        ------
        StrobeUnavailable
            The strobe cannot run (EPI mode off, comm hub missing, the Orca lacks
            the property); nothing is left changed.
        """
        if current_mode() is not ScopeMode.EPI:
            raise StrobeUnavailable("Refusing to strobe: the app is not in EPI mode.")
        if not self._link.available():
            raise StrobeUnavailable(
                f"The Tiger comm hub {self.hub_label!r} is not loaded."
            )
        plan = self.plan
        if plan.direct and self.orca is None:
            raise StrobeUnavailable(
                "Direct strobe wiring needs the Orca: its output times the pulse."
            )
        orca_program: OrcaProgram | None = None
        if self.orca is not None:
            props = self.orca.read_orca_properties(orca_read_names(plan.orca_output))
            # The worker is idle now: the camera's own readout time beats an estimate.
            plan.readout_ms, plan.readout_source = readout_from_props(props, self.rows)
            plan.retime(plan.exposure_ms)
            orca_program = plan_orca_output(
                props,
                plan.orca_output,
                **(
                    {"delay_ms": plan.delay_ms, "period_ms": plan.orca_period_ms}
                    if plan.direct
                    else {}
                ),
            )
        global _active
        if _active is not None and _active is not self:
            _active.stop("a new strobe run started")
        _active = self
        try:
            with self._link.every_command():
                if not self.plan.direct:
                    self._program_plogic()
                # LED percents to 0 first, then TTL mode (which starts dark), then the
                # chosen channel's percent in select_led.
                self._leds_dirty = True
                self._card(self._led_levels(None, 0))
                if self.plan.ttl_mode == TTL_TIMED:
                    self._card(f"RT Y={round(self.plan.width_ms)}")
                self._ttl_on = True
                self._card(f"TTL X={self.plan.ttl_mode}")
            if orca_program is not None and self.orca is not None:
                self._orca_on = True
                self.orca_restore = orca_program.restore
                self.orca.write_orca_properties(orca_program.program)
        except BaseException:
            self.stop("strobe start failed")
            raise
        logger.info("Strobe started: %s", self.plan.metadata())

    def select_led(self, channel: int, pct: int) -> None:
        """Set the LED percent of *channel* only; every other channel to 0."""
        self.plan.channel = channel
        with self._link.every_command():
            self._leds_dirty = True
            self._card(self._led_levels(channel, pct))

    def dark(self) -> None:
        """All TGLED percents to 0 (the strobe stays programmed). Raises on failure."""
        with self._link.every_command():
            self._card(self._led_levels(None, 0))

    def set_exposure(self, exposure_ms: float) -> None:
        """Re-time the pulse for a new exposure (auto delay only)."""
        if self.plan.retime(exposure_ms):
            if self.plan.direct:
                self._write_orca_timing()
                return
            with self._link.every_command():
                self._program_cells()

    def _write_orca_timing(self) -> None:
        """Direct wiring: put the re-timed delay and period on the Orca's output."""
        if self.orca is None:
            return
        names = orca_property_names(self.plan.orca_output)
        self.orca.write_orca_properties(
            [
                (names["delay"], _ms_text(self.plan.delay_ms)),
                (names["period"], _ms_text(self.plan.orca_period_ms)),
            ]
        )

    # ---- stop

    def stop(self, context: str, *, report: bool = True) -> list[str]:
        """Put everything back; return what could not be undone. Never raises.

        Order: LED percents to 0, ``TTL X=0``, the Orca output, the PLogic. A part
        that fails stays marked so a later call retries it, and ``report`` raises
        one notice that stays naming it.
        """
        failed: list[str] = []

        def attempt(what: str, fn: Any) -> bool:
            try:
                fn()
            except Exception:
                logger.exception("Strobe restore failed: %s (%s)", what, context)
                failed.append(what)
                return False
            return True

        link = self._link
        with link.every_command():
            if self._leds_dirty and attempt(
                "TGLED percents to 0", lambda: self._card(self._led_levels(None, 0))
            ):
                self._leds_dirty = False
            if self._ttl_on and attempt(
                "TGLED TTL mode off", lambda: self._card("TTL X=0")
            ):
                self._ttl_on = False
            if self._orca_on and self.orca is not None:
                orca = self.orca
                if attempt(
                    "Orca output trigger settings",
                    lambda: orca.write_orca_properties(self.orca_restore),
                ):
                    self._orca_on = False
            if self._plogic_on and attempt(
                "PLogic cells and BNC2/BNC4", self._restore_plogic
            ):
                self._plogic_on = False
        if failed:
            self._failures = failed
            if report:
                report_strobe_not_restored(failed, context)
        else:
            self._failures = []
            global _active
            if _active is self:
                _active = None
        return failed

    def _restore_plogic(self) -> None:
        errors: list[str] = []
        for addr in (BNC_OUT_ADDR, BNC_IN_ADDR):
            before = self._io_before.get(addr, _IoState(None, None))
            io_type = IO_PUSH_PULL if before.io_type is None else before.io_type
            source = 0 if before.source is None else before.source
            try:
                self._link.send(f"M E={addr}")
                self._plogic(f"CCA Y={io_type}")
                self._plogic(f"CCA Z={source}")
            except StrobeHardwareError as exc:
                errors.append(str(exc))
        for cell in (CELL_WIDTH, CELL_DELAY):
            try:
                self._clear_cell(cell)
            except StrobeHardwareError as exc:
                errors.append(str(exc))
        if errors:
            raise StrobeHardwareError("; ".join(errors))


# ------------------------------------------------------- active session API

_active: StrobeSession | None = None


def active_session() -> StrobeSession | None:
    """The strobe session that still has something programmed, or ``None``."""
    return _active if _active is not None and _active.needs_restore else None


def restore_active(context: str, *, report: bool = True) -> list[str]:
    """Undo the active strobe session, if any. Never raises; returns what failed."""
    session = _active
    if session is None:
        return []
    try:
        return session.stop(context, report=report)
    except Exception:
        logger.exception("Strobe restore crashed (%s)", context)
        return ["strobe"]


def report_strobe_not_restored(parts: Sequence[str], context: str) -> None:
    """Tell the user, in a notice that stays, which strobe parts are still set."""
    if not parts:
        return
    plogic = (
        "PLogic cells 6-7 and BNC2/BNC4 may stay programmed, "
        if any("PLogic" in p for p in parts)
        else ""
    )
    err = StrobeNotRestoredError(
        f"Could not undo the strobe ({context}): {', '.join(parts)}. The TGLED may "
        f"still be in TTL mode, {plogic}or the Orca output may stay on programmable. "
        "Press 'All off' in the LED panel to retry, then check the TGLED card."
    )
    _exceptions.report_background_exception(err, "EPI strobe")


# ----------------------------------------------------------- build a session


def strobe_enabled() -> bool:
    """Whether the strobe setting is on."""
    return bool(SettingsV1.instance().epi.strobe.enabled)


def readout_from_props(
    props: dict[str, tuple[str, tuple[str, ...]]], rows: int
) -> tuple[float, str]:
    """``(readout ms, source)``: the camera's ``ReadoutTime``, else the row model."""
    scan = props.get("ScanMode", (None,))[0]
    estimate = estimate_readout_ms(rows, scan)
    from_prop = readout_from_property(props.get("ReadoutTime", (None,))[0], estimate)
    if from_prop is not None:
        return from_prop, "camera ReadoutTime"
    return estimate, "estimated from row timing"


def read_orca_timing(orca: OrcaPort | None, rows: int) -> tuple[float, str]:
    """``(readout ms, source)`` for the Orca; a failed read gives the estimate."""
    if orca is None:
        return estimate_readout_ms(rows), "estimated (no camera)"
    try:
        props = orca.read_orca_properties(("ReadoutTime", "ScanMode"))
    except Exception:
        logger.info("Could not read the Orca readout time", exc_info=True)
        return estimate_readout_ms(rows), "estimated (camera not readable now)"
    return readout_from_props(props, rows)


def prepare_session(
    mmc: CMMCorePlus,
    *,
    channel: int,
    exposure_ms: float,
    orca: OrcaPort | None,
    rows: int | None = None,
) -> StrobeSession | None:
    """Build a session from settings, or ``None`` when the strobe is off.

    Reads only (the TGLED firmware, the Orca readout time); nothing is written
    until :meth:`StrobeSession.start`.

    Raises
    ------
    StrobeUnavailable
        The strobe is on but cannot run (no TGLED, firmware too old).
    """
    from pymmcore_gui.asi_z_stack.common import HardwareConstants

    settings = SettingsV1.instance().epi
    if not settings.strobe.enabled:
        return None
    hw = HardwareConstants()
    leds = resolve_led_channels(mmc, settings.card_address)
    if not leds:
        raise StrobeUnavailable(
            f"No TGLED at address {settings.card_address} is loaded."
        )
    if rows is None:
        rows_of: Any = getattr(orca, "camera_rows", None)
        n_rows = rows_of() if callable(rows_of) else None
        rows = n_rows if isinstance(n_rows, int) else settings.camera.height
    readout, source = read_orca_timing(orca, rows)
    plan = make_plan(
        settings.strobe,
        channel=channel,
        firmware=read_tgled_firmware(mmc, list(leds.values())),
        exposure_ms=exposure_ms,
        readout_ms=readout,
        readout_source=source,
    )
    return StrobeSession(
        mmc=mmc,
        plan=plan,
        orca=orca,
        card_address=settings.card_address,
        plogic_prefix=hw.plogic_label.split(":")[-1],
        hub_label=hw.tiger_comm_hub_label,
        led_channels=leds,
        rows=rows,
    )
