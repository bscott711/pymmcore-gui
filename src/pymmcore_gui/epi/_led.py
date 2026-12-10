"""Hardware-free helpers for the ASI TGLED epifluorescence LEDs.

The TGLED card (Tiger address ``37``) appears in Micro-Manager as one
``ASITiger`` shutter device per channel, labelled ``LED:<axis>:<addr>:<n>``.
Everything in EPI code finds LEDs through :func:`resolve_led_channels` only, so
an unrelated LED such as ``LED:X:31`` (an X-axis LED on the XY card) can never
be shown, opened or closed.
"""

from __future__ import annotations

import logging
from contextlib import suppress
from typing import TYPE_CHECKING

from pymmcore_plus import DeviceType

from pymmcore_gui import _exceptions
from pymmcore_gui.epi._mode import ScopeMode, current_mode

if TYPE_CHECKING:
    from collections.abc import Sequence

    from pymmcore_plus import CMMCorePlus

    from pymmcore_gui._settings import EpiLedChannel

logger = logging.getLogger("pymmcore_gui")

#: Device library that provides the TGLED shutter devices.
LED_LIBRARY = "ASITiger"
#: Per-channel intensity property: MM Integer, limits 1..100, default 50
#: (ASITiger ``ASILED.cpp:106-109``). 0 is not legal; closing the shutter turns the
#: LED off. # O2: confirm name/limits on the rig
LED_INTENSITY_PROP = "LED Intensity(%)"
#: Default Tiger card address of the TGLED.
DEFAULT_CARD_ADDRESS = "37"
#: Channel numbers a TGLED card can have.
LED_CHANNELS = (1, 2, 3, 4)
#: Config-preset prefix: preset ``LED488`` maps to the settings channel named "488".
LED_PRESET_PREFIX = "LED"


def classify_led_label(
    label: str, card_address: str = DEFAULT_CARD_ADDRESS
) -> int | None:
    """Return the TGLED channel number for *label*, or ``None``.

    A label qualifies only if it is exactly four ``:``-separated tokens
    ``LED``, ``<axis>``, ``<addr>``, ``<n>`` with ``<addr>`` equal to
    *card_address* (exact string match) and ``<n>`` a digit 1-4. The axis
    letter is not checked. So ``LED:X:31`` (three tokens) and ``LED:L:38:1``
    (another card) are rejected.
    """
    tokens = label.split(":")
    if len(tokens) != 4:
        return None
    prefix, _axis, addr, num = tokens
    if prefix != "LED" or addr != card_address:
        return None
    if len(num) != 1 or num not in "1234":
        return None
    return int(num)


def resolve_led_channels(
    mmc: CMMCorePlus, card_address: str = DEFAULT_CARD_ADDRESS
) -> dict[int, str]:
    """Map TGLED channel number to device label for the loaded devices."""
    found: dict[int, str] = {}
    for label in mmc.getLoadedDevicesOfType(DeviceType.ShutterDevice):
        channel = classify_led_label(label, card_address)
        if channel is None:
            continue
        with suppress(RuntimeError):
            if mmc.getDeviceLibrary(label) == LED_LIBRARY:
                found[channel] = label
    return dict(sorted(found.items()))


def pct_to_prop(p: float) -> int:
    """Round *p* to the card's integer percent, clamped to [1, 100]."""
    return max(1, min(100, round(p)))


def channel_for_preset(
    preset: str, leds: Sequence[EpiLedChannel]
) -> EpiLedChannel | None:
    """Return the settings channel for config preset ``LED<name>``, else ``None``."""
    if not preset.startswith(LED_PRESET_PREFIX):
        return None
    name = preset[len(LED_PRESET_PREFIX) :]
    for led in leds:
        if led.name == name:
            return led
    return None


def apply_led(mmc: CMMCorePlus, label: str, pct: float) -> None:
    """Write the intensity, then open the LED *label*. EPI mode only.

    The percent is written first so the LED never lights at a stale value.
    """
    if current_mode() is not ScopeMode.EPI:
        raise RuntimeError(
            f"Refusing to switch on LED {label!r}: the app is not in EPI mode."
        )
    mmc.setProperty(label, LED_INTENSITY_PROP, pct_to_prop(pct))
    mmc.setShutterOpen(label, True)


class LedNotClosedError(RuntimeError):
    """An LED could not be closed: the sample may still be lit."""

    #: Keep the notification on screen until the user dismisses it.
    persistent_notice = True


#: Stands in for the labels when the TGLED channels cannot even be listed.
ALL_LEDS = "all LEDs"


def close_led(mmc: CMMCorePlus, label: str) -> bool:
    """Close the LED *label*; on failure log it and try once more.

    Returns ``True`` when the LED was closed, ``False`` when both tries raised.
    Never raises. The retry only runs after a failure, so the normal sequence of
    device writes is unchanged.
    """
    for attempt in (1, 2):
        try:
            mmc.setShutterOpen(label, False)
        except Exception:
            logger.exception("Could not close LED %s (try %d of 2)", label, attempt)
        else:
            return True
    return False


def report_led_not_closed(labels: Sequence[str], context: str) -> None:
    """Tell the user, in a notice that stays, that *labels* may still be lit.

    Stopping a running acquisition because of it stays the user's choice.
    Never raises.

    Parameters
    ----------
    labels : Sequence[str]
        The LED device labels (or :data:`ALL_LEDS`) that could not be closed.
    context : str
        Where it happened (``"EPI Snap"``, ``"EPI run"``, ...).
    """
    if not labels:
        return
    err = LedNotClosedError(
        f"Could not close {', '.join(labels)} ({context}); the sample may still "
        "be lit. Close the LED from the LED panel, or check the TGLED card."
    )
    _exceptions.report_background_exception(err, "EPI LEDs")


def all_leds_off(
    mmc: CMMCorePlus,
    card_address: str = DEFAULT_CARD_ADDRESS,
    *,
    report: str | None = None,
) -> list[str]:
    """Close every TGLED channel (including hidden ones). Allowed in any mode.

    Only closes shutters: the intensity property is never written. A device that
    is missing or unloaded is logged and skipped. A failed close is retried once.
    Never raises.

    Parameters
    ----------
    mmc : CMMCorePlus
        The main-process core.
    card_address : str
        The TGLED card's Tiger address.
    report : str | None
        When given and some LED could not be closed, raise one sticky notice that
        names them, with this text as the place (see :func:`report_led_not_closed`).

    Returns
    -------
    list[str]
        The labels that could not be closed (empty on success; ``[ALL_LEDS]`` when
        the channels could not be listed).
    """
    try:
        channels = resolve_led_channels(mmc, card_address)
    except Exception:
        logger.exception("Could not enumerate TGLED channels")
        failed = [ALL_LEDS]
    else:
        failed = [label for label in channels.values() if not close_led(mmc, label)]
    if report is not None:
        report_led_not_closed(failed, report)
    return failed
