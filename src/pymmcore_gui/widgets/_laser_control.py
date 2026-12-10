"""Dock widget for the Oxxius laser power set points.

The rig's Oxxius laser combiner (``OxxiusCombiner`` hub, serial port from the
hardware config) shows up in Micro-Manager as one laser-source device per
occupied slot (``LBX laser source 1``, ``LCX laser source 2``, ...), each with a
``Power set point`` and an ``Emission`` property. The standalone Oxxius GUI sets
the same values over the same serial link; this panel lets you do it from inside
pymmcore-gui instead.

Discovery is by device library and property name only (no hard-coded labels), so
it also finds the standalone ``Oxxius`` LaserBoxx adapter (``Power set point
(%)``). The hardware profiles load only the combiner hub and its two shutters, so
when no laser-source device is loaded the panel offers a *Detect lasers* button
that loads the hub's installed peripherals into the running core and lists the
``Device,`` / ``Parent,`` lines to add to the config to make them permanent.

Writes are immediate and go straight to the laser (the laser remembers its own
set point; nothing is saved to the app settings). A power edit writes once, on
slider release or spinbox commit. The panel locks itself while an MDA is
running so it cannot interleave serial commands with the engine.

The "now ... mW" readback is polled while the panel is visible: every
``POLL_FAST_MS`` after a write, an emission change or whenever a reading is still
moving, and every ``POLL_SLOW_MS`` once ``_STABLE_POLLS`` polls in a row agree.
Polling only reads the monitored power; it never writes a set point, never touches
the emission check box, and stops for the length of an acquisition.
"""

from __future__ import annotations

import logging
from contextlib import suppress
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from pymmcore_gui._qt.QtCore import Qt, QTimer
from pymmcore_gui._qt.QtWidgets import (
    QCheckBox,
    QDoubleSpinBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence

    from pymmcore_plus import CMMCorePlus

logger = logging.getLogger(__name__)

#: Device libraries that provide Oxxius laser sources.
OXXIUS_LIBRARIES = ("OxxiusCombiner", "Oxxius")
#: Library of the combiner hub (the device that owns the serial port).
COMBINER_LIBRARY = "OxxiusCombiner"
#: Power set-point property names, in order of preference. The LaserBoxx adapter
#: names its unit (percent); the combiner adapter's set point is in the laser's
#: own units, taken from the property limits.
POWER_PROPS = ("Power set point", "Power set point (%)")
#: Optional read-only monitored-power property (combiner adapter).
POWER_READBACK_PROPS = ("Read Power point", "Monitored power (mW)")
EMISSION_PROP = "Emission"
MODEL_PROP = "Model"
#: Power range (mW) the panel offers for each laser head, keyed by the laser's own
#: ``Model`` property. Maximums are the ones written on the combiner (given by the
#: rig's owner); the 561 LCX cannot go below 65 mW. The panel sets power with the
#: laser's raw ``p <mW>`` command and reads it with ``?sp``, because the
#: LaserBoxx adapter only exposes a percentage that is relative to the nominal
#: rating in the model name (150/200/300/200 mW) and stops at 110 % of it.
#: ``p <mW>`` replies ``P=<mW>``; ``?sp`` replies the set point in mW (both
#: checked on the rig 2026-12-09 for the 638).
POWER_RANGE_MW = {
    "LBX-405": (0.0, 350.0),
    "LBX-488": (0.0, 240.0),
    "LCX-561": (65.0, 240.0),
    "LBX-638": (0.0, 180.0),
}
_SERIAL_TERM = "\r"
_SERIAL_REPLY_TERM = "\r\n"
#: Substring that marks a combiner peripheral as a laser (vs. shutter/flip mirror).
_LASER_NAME_HINT = "laser"

_SLIDER_STEPS = 1000

#: Readback polling: fast while the power is moving, slow once it has settled.
POLL_FAST_MS = 750
POLL_SLOW_MS = 5000
#: Consecutive polls with no movement before polling slows down.
_STABLE_POLLS = 3
#: Two readings closer than this (mW, or 1 % of the reading, whichever is larger)
#: count as "not moving"; the diode's own noise is about a milliwatt.
_STABLE_TOL_MW = 1.0
#: Replies a laser gives to ``p <mW>`` when it accepted the set point: the LBX
#: heads answer ``P=<mW>``, the 561 LCX answers ``OK`` (seen on the rig 2026-12-09).
_ACCEPT_REPLIES = ("P=", "OK")


@dataclass(frozen=True)
class LaserInfo:
    """What the panel needs to know about one loaded laser device."""

    label: str
    power_prop: str
    readback_prop: str | None
    has_emission: bool
    minimum: float
    maximum: float
    has_limits: bool
    unit: str
    model: str = ""
    #: serial port label for raw mW commands (None: use the property)
    port: str | None = None


def _safe(fn: Callable[..., Any], *args: Any, default: Any = None) -> Any:
    try:
        return fn(*args)
    except Exception:
        return default


def find_laser_devices(mmc: CMMCorePlus) -> list[LaserInfo]:
    """Return every loaded Oxxius laser device that has a power set point."""
    lasers: list[LaserInfo] = []
    for label in _safe(mmc.getLoadedDevices, default=()):
        if _safe(mmc.getDeviceLibrary, label) not in OXXIUS_LIBRARIES:
            continue
        props = set(_safe(mmc.getDevicePropertyNames, label, default=()))
        power = next((p for p in POWER_PROPS if p in props), None)
        if power is None:
            continue  # the hub itself, Shutter 1/2, flip mirrors
        readback = next((p for p in POWER_READBACK_PROPS if p in props), None)
        has_limits = bool(_safe(mmc.hasPropertyLimits, label, power, default=False))
        lo = hi = 0.0
        if has_limits:
            lo = float(_safe(mmc.getPropertyLowerLimit, label, power, default=0.0))
            hi = float(_safe(mmc.getPropertyUpperLimit, label, power, default=0.0))
            has_limits = hi > lo
        model = str(_safe(mmc.getProperty, label, MODEL_PROP, default=""))
        unit = "%" if "(%)" in power else ""
        port: str | None = None
        if model in POWER_RANGE_MW and unit == "%":
            # LaserBoxx laser we know: edit mW through the laser's own command
            port = str(_safe(mmc.getProperty, label, "Port", default="")) or None
        if port is not None:
            lo, hi = POWER_RANGE_MW[model]
            has_limits = True
            unit = "mW"
        lasers.append(
            LaserInfo(
                label=label,
                power_prop=power,
                readback_prop=readback,
                has_emission=EMISSION_PROP in props,
                minimum=lo,
                maximum=hi,
                has_limits=has_limits,
                unit=unit,
                port=port,
                model=model,
            )
        )
    return lasers


def find_combiner_hubs(mmc: CMMCorePlus) -> list[str]:
    """Labels of the loaded OxxiusCombiner hub device(s)."""
    return [
        label
        for label in _safe(mmc.getLoadedDevices, default=())
        if _safe(mmc.getDeviceLibrary, label) == COMBINER_LIBRARY
        and _safe(mmc.getParentLabel, label, default="") == ""
    ]


def detect_laser_peripherals(mmc: CMMCorePlus, hub: str) -> tuple[list[str], list[str]]:
    """Load the hub's installed laser peripherals into the running core.

    Returns ``(loaded_labels, errors)``. Peripherals that are already loaded are
    skipped; shutters and flip mirrors are never loaded here. The device name is
    used as the label (the same convention as ``Shutter 1`` in the profiles).
    """
    loaded: list[str] = []
    errors: list[str] = []
    already = set(mmc.getLoadedDevices())
    library = mmc.getDeviceLibrary(hub)
    for name in mmc.getInstalledDevices(hub):
        if _LASER_NAME_HINT not in name.lower() or name in already:
            continue
        try:
            mmc.loadDevice(name, library, name)
            mmc.setParentLabel(name, hub)
            mmc.initializeDevice(name)
        except Exception as e:
            errors.append(f"{name}: {e}")
            with suppress(Exception):
                mmc.unloadDevice(name)
        else:
            loaded.append(name)
    return loaded, errors


def config_lines(hub: str, library: str, labels: Sequence[str]) -> str:
    """The profile (``.cfg``) lines that make the detected lasers permanent."""
    lines = [f"Device,{label},{library},{label}" for label in labels]
    lines += [f"Parent,{label},{hub}" for label in labels]
    return "\n".join(lines)


class _LaserRow:
    """The controls for one laser."""

    def __init__(self, info: LaserInfo) -> None:
        self.info = info
        self.name = QLabel(info.label)
        self.emission = QCheckBox("Emission")
        self.emission.setToolTip(
            "Laser emission (the laser's own on/off). Leave on when the lasers "
            "are gated by the PLogic TTL lines."
        )
        self.emission.setVisible(info.has_emission)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, _SLIDER_STEPS)
        self.slider.setTracking(False)  # one serial write per drag, on release
        self.slider.setVisible(info.has_limits)
        self.spin = QDoubleSpinBox()
        self.spin.setDecimals(1)
        self.spin.setKeyboardTracking(False)
        if info.has_limits:
            self.spin.setRange(info.minimum, info.maximum)
            self.spin.setToolTip(
                f"Power set point ({info.minimum:g} to {info.maximum:g})"
            )
        else:
            self.spin.setRange(0.0, 100000.0)
        if info.unit:
            self.spin.setSuffix(f" {info.unit}")
        self.readback = QLabel("")
        self.readback.setToolTip("Power the laser reports")
        self.readback.setVisible(info.readback_prop is not None)
        #: last monitored power read by the poller (None: nothing read yet)
        self.last_reading: float | None = None

    def widgets(self) -> tuple[QWidget, ...]:
        return (self.name, self.emission, self.slider, self.spin, self.readback)

    # slider <-> value mapping (only when the property has limits)
    def value_to_slider(self, value: float) -> int:
        span = self.info.maximum - self.info.minimum
        if span <= 0:
            return 0
        frac = (value - self.info.minimum) / span
        return round(min(1.0, max(0.0, frac)) * _SLIDER_STEPS)

    def slider_to_value(self, pos: int) -> float:
        span = self.info.maximum - self.info.minimum
        return self.info.minimum + span * pos / _SLIDER_STEPS


class LaserControlWidget(QWidget):
    """Power set point (and emission) control for the Oxxius lasers."""

    def __init__(self, *, mmcore: CMMCorePlus, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._mmc = mmcore
        self._rows: dict[str, _LaserRow] = {}
        self._syncing = False
        self._mda_running = False
        self._hint = ""
        self._stable_polls = 0
        self._poll_timer = QTimer(self)
        self._poll_timer.setSingleShot(True)
        self._poll_timer.timeout.connect(self._poll)

        self._grid = QGridLayout()
        self._status = QLabel()
        self._status.setWordWrap(True)
        self._status.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )
        self.refresh_button = QPushButton("Refresh")
        self.refresh_button.setToolTip("Re-read emission and power from the lasers")
        self.refresh_button.clicked.connect(self.refresh)
        self.detect_button = QPushButton("Detect lasers")
        self.detect_button.setToolTip(
            "Load the combiner's installed lasers into the running session. "
            "Add the listed lines to the hardware config to keep them."
        )
        self.detect_button.clicked.connect(self.detect)

        buttons = QHBoxLayout()
        buttons.addWidget(self.refresh_button)
        buttons.addWidget(self.detect_button)
        buttons.addStretch()

        self._controls = QWidget()
        controls_layout = QVBoxLayout(self._controls)
        controls_layout.setContentsMargins(0, 0, 0, 0)
        controls_layout.addLayout(self._grid)

        self._buttons = QWidget()
        buttons_layout = QVBoxLayout(self._buttons)
        buttons_layout.setContentsMargins(0, 0, 0, 0)
        buttons_layout.addLayout(buttons)

        layout = QVBoxLayout(self)
        layout.addWidget(self._controls)
        layout.addWidget(self._buttons)
        layout.addWidget(self._status)
        layout.addStretch()

        mmc = self._mmc
        mmc.events.systemConfigurationLoaded.connect(self.rebuild)
        mmc.mda.events.sequenceStarted.connect(self._on_mda_started)
        mmc.mda.events.sequenceFinished.connect(self._on_mda_finished)
        self.destroyed.connect(self._disconnect)
        self.rebuild()

    # ------------------------------------------------------------------ build

    def laser_labels(self) -> Sequence[str]:
        """Labels of the laser devices currently shown."""
        return list(self._rows)

    def rebuild(self) -> None:
        """Re-resolve the laser devices and rebuild the control rows."""
        for row in self._rows.values():
            for w in row.widgets():
                self._grid.removeWidget(w)
                w.deleteLater()
        self._rows.clear()

        lasers = find_laser_devices(self._mmc)
        hubs = find_combiner_hubs(self._mmc)
        for i, info in enumerate(lasers):
            row = _LaserRow(info)
            self._rows[info.label] = row
            self._grid.addWidget(row.name, i, 0)
            self._grid.addWidget(row.emission, i, 1)
            self._grid.addWidget(row.slider, i, 2)
            self._grid.addWidget(row.spin, i, 3)
            self._grid.addWidget(row.readback, i, 4)
            self._grid.setColumnStretch(2, 1)
            label = info.label
            row.emission.toggled.connect(
                lambda on, lb=label: self._set_emission(lb, on)
            )
            row.slider.valueChanged.connect(
                lambda v, lb=label: self._slider_changed(lb, v)
            )
            row.spin.valueChanged.connect(lambda v, lb=label: self._set_power(lb, v))
            if info.has_limits:
                row.slider.sliderMoved.connect(
                    lambda v, lb=label: self._show_slider(lb, v)
                )

        if lasers:
            self._hint = ""
        elif hubs:
            self._hint = (
                "No Oxxius laser devices are loaded (only the combiner hub "
                f"{hubs[0]!r}). Press Detect lasers."
            )
        else:
            self._hint = (
                "No Oxxius combiner or laser is loaded. Load a hardware config "
                "that includes the OxxiusCombiner hub."
            )
        self._controls.setVisible(bool(lasers))
        self.detect_button.setVisible(bool(hubs) and not lasers)
        self._status.setText(self._hint)
        self._update_enabled()
        if lasers:
            self.refresh()
            self._kick_polling()
        else:
            self._poll_timer.stop()

    def detect(self) -> None:
        """Load the combiner's installed lasers into the running core."""
        hubs = find_combiner_hubs(self._mmc)
        if not hubs:
            self._status.setText(self._hint)
            return
        hub = hubs[0]
        try:
            loaded, errors = detect_laser_peripherals(self._mmc, hub)
        except Exception as e:
            logger.exception("Oxxius laser detection failed")
            self._status.setText(f"Could not query {hub!r} for lasers: {e}")
            return
        self.rebuild()
        parts: list[str] = []
        if loaded:
            library = self._mmc.getDeviceLibrary(hub)
            text = config_lines(hub, library, loaded)
            logger.info(
                "Detected Oxxius lasers; to keep them add to the cfg:\n%s", text
            )
            parts.append(
                f"Loaded {len(loaded)} laser(s). To keep them, add to the "
                f"hardware config:\n{text}"
            )
        elif not errors:
            parts.append(f"{hub!r} reports no installed lasers.")
        if errors:
            parts.append("Failed: " + "; ".join(errors))
        self._status.setText("\n".join(parts))

    # ----------------------------------------------------------------- state

    def _update_enabled(self) -> None:
        enabled = not self._mda_running
        self._controls.setEnabled(enabled)
        self._buttons.setEnabled(enabled)
        if self._mda_running:
            self._status.setText("Locked while an acquisition is running.")
        elif self._status.text().startswith("Locked"):
            self._status.setText(self._hint)

    def refresh(self) -> None:
        """Show each laser's current set point, emission state and readback."""
        if self._mda_running:
            return
        self._syncing = True
        try:
            for row in self._rows.values():
                self._read_row(row)
        finally:
            self._syncing = False

    def _read_row(self, row: _LaserRow) -> None:
        info = row.info
        mmc = self._mmc
        try:
            self._show_power(row, self._read_power(info))
            if info.has_emission:
                row.emission.setChecked(
                    self._emission_is_on(mmc.getProperty(info.label, EMISSION_PROP))
                )
            self._read_back(row)
        except Exception as e:
            self._status.setText(f"Could not read {info.label}: {e}")

    def _read_power(self, info: LaserInfo) -> float:
        """The laser's power set point in the panel's unit (mW or the property)."""
        if info.port is None:
            return float(self._mmc.getProperty(info.label, info.power_prop))
        self._mmc.setSerialPortCommand(info.port, "?sp", _SERIAL_TERM)
        return float(self._mmc.getSerialPortAnswer(info.port, _SERIAL_REPLY_TERM))

    def _set_power_value(self, info: LaserInfo, value: float) -> None:
        if info.port is None:
            self._mmc.setProperty(info.label, info.power_prop, value)
            return
        self._mmc.setSerialPortCommand(info.port, f"p {value:.1f}", _SERIAL_TERM)
        reply = str(self._mmc.getSerialPortAnswer(info.port, _SERIAL_REPLY_TERM))
        if not reply.strip().upper().startswith(_ACCEPT_REPLIES):
            msg = f"laser replied {reply.strip()!r} to p {value:.1f}"
            raise RuntimeError(msg)

    def _read_back(self, row: _LaserRow) -> float | None:
        """Show the monitored power; return it (None when it cannot be read)."""
        info = row.info
        if info.readback_prop is None:
            return None
        try:
            raw = float(self._mmc.getProperty(info.label, info.readback_prop))
        except Exception:
            row.readback.setText("")
            row.last_reading = None
            return None
        unit = " mW" if "(mW)" in info.readback_prop else ""
        row.readback.setText(f"now {raw:.1f}{unit}")
        row.last_reading = raw
        return raw

    # --------------------------------------------------------------- polling

    def _kick_polling(self) -> None:
        """(Re)start fast polling: something just changed, watch it settle."""
        self._stable_polls = 0
        if not self._mda_running and self._rows:
            self._poll_timer.start(POLL_FAST_MS)

    def showEvent(self, event: Any) -> None:
        super().showEvent(event)
        self._kick_polling()  # a tab that was hidden has stale readbacks

    def _poll(self) -> None:
        """Re-read every laser's monitored power, then schedule the next poll."""
        if self._mda_running or not self._rows:
            return  # restarted by _on_mda_finished / rebuild
        if not self.isVisible():
            self._poll_timer.start(POLL_SLOW_MS)  # no serial traffic while hidden
            return
        moved = False
        for row in self._rows.values():
            previous = row.last_reading
            value = self._read_back(row)
            if value is None or previous is None:
                continue
            if abs(value - previous) > max(_STABLE_TOL_MW, 0.01 * abs(value)):
                moved = True
                row.readback.setText(f"{row.readback.text()} (settling)")
        self._stable_polls = 0 if moved else self._stable_polls + 1
        slow = self._stable_polls >= _STABLE_POLLS
        self._poll_timer.start(POLL_SLOW_MS if slow else POLL_FAST_MS)

    @staticmethod
    def _emission_is_on(value: str) -> bool:
        return str(value).strip().lower() in {"on", "1", "true", "emission on", "open"}

    def _emission_values(self, label: str) -> tuple[str, str]:
        """The (on, off) strings the device accepts for ``Emission``."""
        allowed = [
            str(v)
            for v in _safe(
                self._mmc.getAllowedPropertyValues, label, EMISSION_PROP, default=()
            )
        ]
        on = next((v for v in allowed if self._emission_is_on(v)), "On")
        off = next(
            (
                v
                for v in allowed
                if v.strip().lower() in {"off", "0", "false", "closed"}
            ),
            "Off",
        )
        return on, off

    def _show_power(self, row: _LaserRow, value: float) -> None:
        row.spin.blockSignals(True)
        row.slider.blockSignals(True)
        try:
            row.spin.setValue(value)
            if row.info.has_limits:
                row.slider.setValue(row.value_to_slider(value))
        finally:
            row.spin.blockSignals(False)
            row.slider.blockSignals(False)

    def _show_slider(self, label: str, pos: int) -> None:
        """Mirror a slider drag in the spinbox without writing the laser."""
        row = self._rows[label]
        row.spin.blockSignals(True)
        try:
            row.spin.setValue(row.slider_to_value(pos))
        finally:
            row.spin.blockSignals(False)

    def _slider_changed(self, label: str, pos: int) -> None:
        # fires on release / key steps (tracking is off)
        if self._syncing:
            return
        row = self._rows[label]
        value = row.slider_to_value(pos)
        self._show_slider(label, pos)
        self._write_power(row, value)

    def _set_power(self, label: str, value: float) -> None:
        if self._syncing:
            return
        row = self._rows[label]
        if row.info.has_limits:
            row.slider.blockSignals(True)
            try:
                row.slider.setValue(row.value_to_slider(value))
            finally:
                row.slider.blockSignals(False)
        self._write_power(row, value)

    def _write_power(self, row: _LaserRow, value: float) -> None:
        info = row.info
        try:
            self._set_power_value(info, value)
        except Exception as e:
            logger.warning("Could not set %s %s: %s", info.label, info.power_prop, e)
            self._status.setText(f"Could not set {info.label} power: {e}")
            self._syncing = True
            try:
                self._read_row(row)  # snap back to what the laser reports
            finally:
                self._syncing = False
        else:
            self._status.setText(self._hint)
            self._read_back(row)
            self._kick_polling()

    def _set_emission(self, label: str, on: bool) -> None:
        if self._syncing:
            return
        row = self._rows[label]
        on_value, off_value = self._emission_values(label)
        try:
            self._mmc.setProperty(label, EMISSION_PROP, on_value if on else off_value)
        except Exception as e:
            logger.warning("Could not switch %s emission: %s", label, e)
            self._status.setText(f"Could not switch {label} emission: {e}")
            self._syncing = True
            try:
                self._read_row(row)
            finally:
                self._syncing = False
        else:
            self._status.setText(self._hint)
            self._kick_polling()

    # ------------------------------------------------------------------- MDA

    def _on_mda_started(self, *_: object) -> None:
        self._mda_running = True
        self._poll_timer.stop()
        self._update_enabled()

    def _on_mda_finished(self, *_: object) -> None:
        self._mda_running = False
        self._update_enabled()
        self.refresh()
        self._kick_polling()

    def _disconnect(self) -> None:
        mmc = self._mmc
        with suppress(RuntimeError, TypeError):
            mmc.events.systemConfigurationLoaded.disconnect(self.rebuild)
        with suppress(RuntimeError, TypeError):
            mmc.mda.events.sequenceStarted.disconnect(self._on_mda_started)
        with suppress(RuntimeError, TypeError):
            mmc.mda.events.sequenceFinished.disconnect(self._on_mda_finished)
