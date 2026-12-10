"""Dock widget for the ASI TGLED epifluorescence LEDs (EPI mode only).

The TGLED card (Tiger address ``37``) shows up in Micro-Manager as one
``ASITiger`` shutter device per channel, ``LED:<axis>:37:<n>``. This panel shows
one row per channel in ``settings.epi.leds`` (hidden channels are skipped): an
on/off toggle plus an integer percent slider/spinbox (1-100, the card's native
unit). Discovery goes only through
:func:`~pymmcore_gui.epi._led.resolve_led_channels`, so an unrelated LED such as
``LED:X:31`` never gets a row.

Every control is disabled unless the app is in EPI mode. Percent edits are saved
to settings; the property is written to the card only while that channel is on
(in :func:`~pymmcore_gui.epi._led.apply_led`, right before the shutter opens).
Opening the panel never writes to the hardware. The panel locks itself while an
MDA is running so it cannot interleave serial commands with the engine.
"""

from __future__ import annotations

from contextlib import suppress
from typing import TYPE_CHECKING, Any

from pymmcore_gui._qt.QtCore import Qt, QTimer
from pymmcore_gui._qt.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)
from pymmcore_gui._settings import SettingsV1, round_strobe_ms
from pymmcore_gui.epi._led import (
    DEFAULT_CARD_ADDRESS,
    all_leds_off,
    apply_led,
    resolve_led_channels,
)
from pymmcore_gui.epi._mode import ScopeMode, active_controller, current_mode
from pymmcore_gui.epi._strobe import (
    StrobeUnavailable,
    active_session,
    centred_delay_ms,
    edge_pulse_ms,
    frame_warning,
    read_orca_timing,
    read_tgled_firmware,
    step_ms,
    ttl_plan,
    window_ms,
    window_warning,
)

#: Spin box step per wiring (arrow keys): one PLogic tick, or 0.1 ms for direct
#: wiring (the Orca takes any value; times are rounded to 0.01 ms).
_STEP_PLOGIC_MS = 0.25
_STEP_DIRECT_MS = 0.1

if TYPE_CHECKING:
    from collections.abc import Sequence

    from pymmcore_plus import CMMCorePlus

    from pymmcore_gui._settings import EpiLedChannel

_FLUSH_DELAY_MS = 500


def find_led_devices(
    mmc: CMMCorePlus, card_address: str = DEFAULT_CARD_ADDRESS
) -> list[str]:
    """Return the labels of the TGLED channels (thin wrapper, address-checked)."""
    return list(resolve_led_channels(mmc, card_address).values())


class _LedRow:
    """The controls for one settings channel."""

    def __init__(self, led: EpiLedChannel, label: str | None) -> None:
        self.led = led
        self.label = label  # None => not loaded
        text = f"{led.name}  ({label})" if label else f"{led.name}  (not loaded)"
        self.name = QLabel(text)
        self.power = QPushButton("Off")
        self.power.setCheckable(True)
        self.power.setToolTip(f"Turn the {led.name} LED on/off")
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(1, 100)
        self.slider.setTracking(False)  # one hardware write per drag, on release
        self.spin = QSpinBox()
        self.spin.setRange(1, 100)
        self.spin.setSuffix(" %")
        self.spin.setKeyboardTracking(False)
        self.slider.setValue(led.percent)
        self.spin.setValue(led.percent)
        if label is None:
            for w in self.widgets():
                w.setEnabled(False)

    def widgets(self) -> tuple[QWidget, ...]:
        return (self.name, self.power, self.slider, self.spin)


class LedControlWidget(QWidget):
    """On/off and percent control for the TGLED LED channels (EPI mode)."""

    def __init__(self, *, mmcore: CMMCorePlus, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._mmc = mmcore
        self._rows: dict[int, _LedRow] = {}
        self._syncing = False
        self._epi_active = current_mode() is ScopeMode.EPI
        self._mda_running = False
        self._no_leds_hint = ""

        self._grid = QGridLayout()
        self._status = QLabel()
        self._status.setWordWrap(True)
        self.all_off = QPushButton("All off")
        self.all_off.clicked.connect(self.turn_all_off)
        self.refresh_button = QPushButton("Refresh")
        self.refresh_button.setToolTip("Re-read LED on/off state from the controller")
        self.refresh_button.clicked.connect(self.refresh)

        buttons = QHBoxLayout()
        buttons.addWidget(self.all_off)
        buttons.addWidget(self.refresh_button)
        buttons.addStretch()

        self._controls = QWidget()
        controls_layout = QVBoxLayout(self._controls)
        controls_layout.setContentsMargins(0, 0, 0, 0)
        controls_layout.addLayout(self._grid)
        controls_layout.addLayout(buttons)
        controls_layout.addWidget(self._build_strobe_box())

        layout = QVBoxLayout(self)
        layout.addWidget(self._controls)
        layout.addWidget(self._status)
        layout.addStretch()

        # Deliberately unparented: a parented QTimer that is still pending when the
        # widget is torn down crashed PyQt at garbage collection in the test suite.
        self._flush_timer = QTimer()
        self._flush_timer.setSingleShot(True)
        self._flush_timer.setInterval(_FLUSH_DELAY_MS)
        self._flush_timer.timeout.connect(lambda: SettingsV1.instance().flush())

        mmc = self._mmc
        mmc.events.systemConfigurationLoaded.connect(self.rebuild)
        mmc.mda.events.sequenceStarted.connect(self._on_mda_started)
        mmc.mda.events.sequenceFinished.connect(self._on_mda_finished)
        self.destroyed.connect(self._disconnect)
        # Follow the app's OPM/EPI switch (the controller outlives this panel).
        if (ctrl := active_controller()) is not None and hasattr(ctrl, "modeChanged"):
            ctrl.modeChanged.connect(self._on_mode_changed)
        self.rebuild()

    # ----------------------------------------------------------------- strobe

    def _build_strobe_box(self) -> QGroupBox:
        """The stroboscopic-illumination controls (settings ``epi.strobe``)."""
        strobe = SettingsV1.instance().epi.strobe
        box = QGroupBox("Strobe (hardware-timed pulse in the exposure)")
        self.strobe_enable = QCheckBox("Strobe")
        self.strobe_enable.setToolTip(
            "Snap, Live and MDA light the LED with a short pulse timed by the Orca "
            "(direct wiring) or by the Orca and the PLogic instead of keeping it on. "
            "Needs the strobe cabling."
        )
        self.strobe_wiring = QComboBox()
        self.strobe_wiring.addItem("Direct (Orca TIMING 1 to TGLED TTL IN)", "direct")
        self.strobe_wiring.addItem(
            "PLogic (Orca to PLogic BNC2, BNC4 to TTL IN)", "plogic"
        )
        self.strobe_wiring.setToolTip(
            "Direct: the Orca's output times the pulse, no PLogic is touched. "
            "PLogic: needs two free PLogic BNCs (2 and 4)."
        )
        self.strobe_width = QDoubleSpinBox()
        self.strobe_width.setDecimals(2)
        self.strobe_width.setSuffix(" ms")
        self.strobe_width.setKeyboardTracking(False)
        self.strobe_auto = QCheckBox("Centre in the all-rows window")
        self.strobe_delay = QDoubleSpinBox()
        self.strobe_delay.setRange(0.0, 1000.0)
        self.strobe_delay.setDecimals(2)
        self.strobe_delay.setSuffix(" ms")
        self.strobe_delay.setKeyboardTracking(False)
        self.strobe_info = QLabel()
        self.strobe_info.setWordWrap(True)
        self._strobe_readout: tuple[float, str] | None = None
        self._hooked_service: object | None = None
        self._service_links: list[tuple[Any, Any]] = []

        grid = QGridLayout(box)
        grid.addWidget(self.strobe_enable, 0, 0, 1, 2)
        grid.addWidget(QLabel("Wiring"), 1, 0)
        grid.addWidget(self.strobe_wiring, 1, 1)
        grid.addWidget(QLabel("Width"), 2, 0)
        grid.addWidget(self.strobe_width, 2, 1)
        grid.addWidget(self.strobe_auto, 3, 0, 1, 2)
        grid.addWidget(QLabel("Delay"), 4, 0)
        grid.addWidget(self.strobe_delay, 4, 1)
        grid.addWidget(self.strobe_info, 5, 0, 1, 2)

        self._syncing_strobe = True
        self.strobe_wiring.setCurrentIndex(
            max(0, self.strobe_wiring.findData(strobe.wiring))
        )
        self._apply_wiring_steps(strobe.wiring)
        self.strobe_enable.setChecked(strobe.enabled)
        self.strobe_width.setValue(strobe.width_ms)
        self.strobe_auto.setChecked(strobe.auto_delay)
        self.strobe_delay.setValue(strobe.delay_ms)
        self.strobe_delay.setEnabled(not strobe.auto_delay)
        self._syncing_strobe = False
        self.strobe_enable.toggled.connect(self._strobe_changed)
        self.strobe_wiring.currentIndexChanged.connect(self._strobe_wiring_changed)
        self.strobe_width.valueChanged.connect(self._strobe_changed)
        self.strobe_auto.toggled.connect(self._strobe_changed)
        self.strobe_delay.valueChanged.connect(self._strobe_changed)
        self._update_strobe_info(read_camera=False)
        return box

    def _apply_wiring_steps(self, wiring: str) -> None:
        """Set the width and delay spin boxes' range and step for *wiring*."""
        plogic = wiring == "plogic"
        self.strobe_width.setRange(step_ms(wiring), 1000.0)
        self.strobe_width.setSingleStep(_STEP_PLOGIC_MS if plogic else _STEP_DIRECT_MS)
        self.strobe_delay.setSingleStep(_STEP_PLOGIC_MS if plogic else _STEP_DIRECT_MS)

    def _strobe_wiring_changed(self, *_: object) -> None:
        """Switch wiring: new steps, the times rounded for it, saved to settings."""
        if self._syncing_strobe:
            return
        wiring = str(self.strobe_wiring.currentData() or "direct")
        self._syncing_strobe = True
        try:
            self._apply_wiring_steps(wiring)
            self.strobe_width.setValue(
                round_strobe_ms(self.strobe_width.value(), wiring)
            )
            self.strobe_delay.setValue(
                round_strobe_ms(self.strobe_delay.value(), wiring)
            )
        finally:
            self._syncing_strobe = False
        self._strobe_changed()

    def _strobe_changed(self, *_: object) -> None:
        """Save the strobe controls to settings and refresh the window readout."""
        if self._syncing_strobe:
            return
        strobe = SettingsV1.instance().epi.strobe
        strobe.enabled = self.strobe_enable.isChecked()
        strobe.wiring = self.strobe_wiring.currentData() or "direct"
        strobe.width_ms = round_strobe_ms(self.strobe_width.value(), strobe.wiring)
        strobe.auto_delay = self.strobe_auto.isChecked()
        strobe.delay_ms = round_strobe_ms(self.strobe_delay.value(), strobe.wiring)
        self.strobe_delay.setEnabled(not strobe.auto_delay)
        self._flush_timer.start()
        self._update_strobe_info(read_camera=strobe.enabled)

    def _update_strobe_info(self, *, read_camera: bool) -> None:
        """Show the all-rows window and where the pulse falls in it, with warnings.

        *read_camera* asks the Orca for its readout time (only possible while it is
        idle); otherwise the last reading, or the row-timing estimate, is used.
        """
        from pymmcore_gui.epi._camera_service import get_epi_service

        strobe = SettingsV1.instance().epi.strobe
        epi = SettingsV1.instance().epi
        if not strobe.enabled:
            self.strobe_info.setText("Off: the LED stays on for the whole exposure.")
            return
        svc = get_epi_service()
        self._hook_service(svc)
        if read_camera or self._strobe_readout is None:
            rows_of: Any = getattr(svc, "camera_rows", None)
            n_rows = rows_of() if callable(rows_of) else None
            rows = n_rows if isinstance(n_rows, int) else epi.camera.height
            self._strobe_readout = read_orca_timing(svc, rows)
        readout, source = self._strobe_readout
        exposure = float(getattr(svc, "last_known_exposure_ms", 0.0) or 0.0) or 10.0
        window = window_ms(exposure, readout)
        width = strobe.width_ms
        step = step_ms(strobe.wiring)
        lines = []
        try:
            labels = list(resolve_led_channels(self._mmc, epi.card_address).values())
            mode, applied, note = ttl_plan(
                read_tgled_firmware(self._mmc, labels), width
            )
            mode_follows = mode == 22
        except StrobeUnavailable as exc:
            applied, note, mode_follows = width, str(exc), True
        except Exception:
            applied, note, mode_follows = width, "", True
        if note:
            lines.append(note)
        delay = strobe.delay_ms
        if (
            strobe.auto_delay
            and (c := centred_delay_ms(window, applied, step)) is not None
        ):
            delay = c
        lines.append(
            f"All-rows window {window:.2f} ms (exposure {exposure:g} ms - readout "
            f"{readout:.2f} ms, {source}). Pulse {delay:g} to {delay + applied:g} ms."
        )
        plogic = strobe.wiring == "plogic"
        if warn := window_warning(window, delay, applied, plogic=plogic):
            lines.append(f"Warning: {warn}")
        if not plogic:
            period = applied if mode_follows else edge_pulse_ms(exposure, readout)
            if warn := frame_warning(exposure, readout, delay, period):
                lines.append(f"Warning: {warn}")
        self.strobe_info.setText("\n".join(lines))

    def _hook_service(self, svc: object | None) -> None:
        """Follow the Orca's exposure and ROI so the window readout stays current."""
        if svc is None or svc is self._hooked_service:
            return
        self._hooked_service = svc
        with suppress(AttributeError, TypeError, RuntimeError):
            for signal, slot in (
                (svc.exposureChanged, self._on_exposure_changed),  # type: ignore[attr-defined]
                (svc.roiChanged, self._on_roi_changed),  # type: ignore[attr-defined]
            ):
                signal.connect(slot)
                self._service_links.append((signal, slot))

    def _on_exposure_changed(self, *_: object) -> None:
        self._update_strobe_info(read_camera=False)

    def _on_roi_changed(self, *_: object) -> None:
        self._update_strobe_info(read_camera=True)

    # ------------------------------------------------------------------ build

    def led_labels(self) -> Sequence[str]:
        """Labels of the loaded LED devices currently shown."""
        return [r.label for r in self._rows.values() if r.label is not None]

    def rebuild(self) -> None:
        """Re-resolve the TGLED channels and rebuild the control rows."""
        for row in self._rows.values():
            for w in row.widgets():
                self._grid.removeWidget(w)
                w.deleteLater()
        self._rows.clear()

        epi = SettingsV1.instance().epi
        resolved = resolve_led_channels(self._mmc, epi.card_address)
        for i, led in enumerate(epi.leds):
            if not led.visible:
                continue
            row = _LedRow(led, resolved.get(led.channel))
            self._rows[led.channel] = row
            self._grid.addWidget(row.name, i, 0)
            self._grid.addWidget(row.power, i, 1)
            self._grid.addWidget(row.slider, i, 2)
            self._grid.addWidget(row.spin, i, 3)
            ch = led.channel
            row.power.toggled.connect(lambda on, c=ch: self._set_power(c, on))
            row.slider.sliderMoved.connect(lambda v, c=ch: self._show_slider(c, v))
            row.slider.valueChanged.connect(lambda v, c=ch: self._slider_changed(c, v))
            row.spin.valueChanged.connect(lambda v, c=ch: self._set_percent(c, v))

        self._no_leds_hint = (
            ""
            if resolved
            else (
                f"No TGLED channels at Tiger address {epi.card_address} are loaded. "
                "Load the EPI hardware config (20261118-OPM_EPI.cfg)."
            )
        )
        self._controls.setVisible(bool(resolved) and bool(self._rows))
        self._status.clear()
        self._update_enabled()
        if self._epi_active_now():
            self.refresh()

    # ------------------------------------------------------------------ mode

    def _epi_active_now(self) -> bool:
        return self._epi_active and current_mode() is ScopeMode.EPI

    def set_epi_active(self, active: bool) -> None:
        """Enable the controls in EPI, disable them in OPM. Never writes hardware."""
        self._epi_active = bool(active)
        self._update_enabled()
        if self._epi_active_now():
            self.refresh()

    def _on_mode_changed(self, mode: object) -> None:
        self.set_epi_active(mode is ScopeMode.EPI)

    def _update_enabled(self) -> None:
        epi = self._epi_active_now()
        self._controls.setEnabled(epi and not self._mda_running)
        if self._no_leds_hint:
            self._status.setText(self._no_leds_hint)
        elif not epi:
            self._status.setText("The LED panel is only active in EPI mode.")
        elif self._status.text().startswith("The LED panel"):
            self._status.clear()

    # ----------------------------------------------------------------- state

    def refresh(self) -> None:
        """Show the controller's current on/off state for every loaded LED."""
        if not self._epi_active_now():
            return
        self._update_strobe_info(read_camera=self.strobe_enable.isChecked())
        self._syncing = True
        try:
            for row in self._rows.values():
                if row.label is None:
                    continue
                try:
                    is_open = bool(self._mmc.getShutterOpen(row.label))
                except Exception as e:
                    self._status.setText(f"Could not read {row.label}: {e}")
                    continue
                self._show_power(row, is_open)
        finally:
            self._syncing = False

    @staticmethod
    def _show_power(row: _LedRow, is_open: bool) -> None:
        row.power.setChecked(is_open)
        row.power.setText("On" if is_open else "Off")

    def _set_power(self, channel: int, on: bool) -> None:
        row = self._rows[channel]
        row.power.setText("On" if on else "Off")
        if self._syncing or row.label is None:
            return
        if on and active_session() is not None:
            self._status.setText(
                "A strobe run is active: stop Live (or press All off) before "
                "switching an LED on by hand."
            )
            self._resync(row)
            return
        try:
            if on:
                apply_led(self._mmc, row.label, row.led.percent)
            else:
                self._mmc.setShutterOpen(row.label, False)
        except Exception as e:
            self._status.setText(f"Could not switch {row.label}: {e}")
            self._resync(row)
        else:
            self._status.clear()

    def _resync(self, row: _LedRow) -> None:
        """Snap the toggle back to what the device reports (after an error)."""
        if row.label is None:
            return
        self._syncing = True
        try:
            try:
                is_open = bool(self._mmc.getShutterOpen(row.label))
            except Exception:
                is_open = False
            self._show_power(row, is_open)
        finally:
            self._syncing = False

    def _show_slider(self, channel: int, value: int) -> None:
        """Mirror a slider drag in the spinbox without any side effects."""
        spin = self._rows[channel].spin
        spin.blockSignals(True)
        try:
            spin.setValue(value)
        finally:
            spin.blockSignals(False)

    def _slider_changed(self, channel: int, value: int) -> None:
        # fires on release / key steps; the spinbox may already show the value
        # (see _show_slider), so save and write explicitly.
        self._show_slider(channel, value)
        self._set_percent(channel, value)

    def _set_percent(self, channel: int, value: int) -> None:
        row = self._rows[channel]
        slider = row.slider
        if slider.value() != value:
            slider.blockSignals(True)
            try:
                slider.setValue(value)
            finally:
                slider.blockSignals(False)
        if self._syncing:
            return
        row.led.percent = value
        self._flush_timer.start()
        if row.label is None or not row.power.isChecked():
            return  # remembered only; written when the channel is switched on
        try:
            apply_led(self._mmc, row.label, value)
        except Exception as e:
            self._status.setText(f"Could not set {row.label} intensity: {e}")
            self._resync(row)
        else:
            self._status.clear()

    def turn_all_off(self) -> None:
        """Close every TGLED channel (also allowed outside EPI).

        Also undoes a strobe that is still programmed (TTL mode, PLogic, Orca output).
        """
        if active_session() is not None:
            from pymmcore_gui.epi._camera_service import restore_strobe

            restore_strobe("LED panel")
        failed = all_leds_off(
            self._mmc, SettingsV1.instance().epi.card_address, report="LED panel"
        )
        if failed:
            self.refresh()  # show what the card reports, not what we asked for
            return
        self._syncing = True
        try:
            for row in self._rows.values():
                self._show_power(row, False)
        finally:
            self._syncing = False

    # ------------------------------------------------------------------- MDA

    def _on_mda_started(self, *_: object) -> None:
        self._mda_running = True
        self._update_enabled()

    def _on_mda_finished(self, *_: object) -> None:
        self._mda_running = False
        self._update_enabled()
        self.refresh()  # no-op outside EPI

    def _disconnect(self) -> None:
        for signal, slot in self._service_links:
            with suppress(RuntimeError, TypeError):
                signal.disconnect(slot)
        self._service_links.clear()
        mmc = self._mmc
        with suppress(RuntimeError, TypeError):
            mmc.events.systemConfigurationLoaded.disconnect(self.rebuild)
        with suppress(RuntimeError, TypeError):
            mmc.mda.events.sequenceStarted.disconnect(self._on_mda_started)
        with suppress(RuntimeError, TypeError):
            mmc.mda.events.sequenceFinished.disconnect(self._on_mda_finished)
