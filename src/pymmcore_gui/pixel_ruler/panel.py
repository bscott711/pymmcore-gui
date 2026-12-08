"""Dock panel of the stage-ruler pixel-size measurement.

Read-only toward the hardware: it stores the latest Live or Snap frame of a camera
and the XY stage position when the user clicks Capture A and Capture B, never moves a
stage, never writes a device property and does no device I/O when it is built. Every
source of data is a provider passed to the constructor (the plugin supplies the real
ones), so the panel runs without Micro-Manager in tests.

The one write the panel can make is ``epi.camera.pixel_size_um`` in EPI mode, after
a confirmation dialog that names the old and the new value
(:func:`write_epi_pixel_size`).
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import numpy as np

from pymmcore_gui._qt.QtCore import Qt, Slot
from pymmcore_gui._qt.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QTextBrowser,
    QToolButton,
    QVBoxLayout,
    QWidget,
)
from pymmcore_gui._settings import SettingsV1
from pymmcore_gui.pixel_ruler.analysis import (
    Measurement,
    measure,
    percent_difference,
    phase_correlate,
    shift_from_clicks,
    summary,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence

    from pymmcore_gui._qt.QtGui import QShowEvent

__all__ = ["HELP_TEXT", "PixelRulerPanel", "write_epi_pixel_size"]

logger = logging.getLogger(__name__)

OPM = "OPM"
EPI = "EPI"
SOURCES = {
    OPM: "OPM: core.getPixelSizeUm(), from the cfg preset",
    EPI: "EPI: setting epi.camera.pixel_size_um",
}
COLUMNS = ["Axis", "Move (um)", "Shift x, y (px)", "nm/px", "Diff."]
NO_CONFIG = "Configured pixel size: click Capture A to read it."

HELP_TEXT = (
    "Workflow. Snap or start Live on a frame with beads, click Capture A (stores a "
    "copy of the frame and the XY stage position), move the stage yourself with the "
    "stage widget (this plugin never moves anything or writes a device), Snap or Live "
    "again, click Capture B. nm/px = |stage displacement um| x 1000 / |image shift px| "
    "along the axis that carries the shift.\n\n"
    "Frames. The latest Live or Snap frame of the chosen camera, taken from the "
    "viewer: no camera is opened. During an acquisition there is none.\n\n"
    "Sign. The shift is B relative to A: a feature at (x, y) in A is at "
    "(x + dx, y + dy) in B, x the column and y the row. The stage move is B minus "
    "A.\n\n"
    "OPM. A raw frame is (plane, row, column); sample x lies along the columns with "
    "no cos or sin factor for a column shift. The stage axis that scans (nominally Y) "
    "moves no pixels; only a height change moves features along rows. So use the "
    "stage axis that shifts features along the columns (nominally X; which one it is "
    "on this rig is the 'image axis' line of the result, and a shift on rows is "
    "flagged). The OPM size 0.136 um lives in the cfg presets and in opym: it is only "
    "reported here, never written.\n\n"
    "EPI. No stage-to-image mapping is documented for the Orca, so the shift vector "
    "and its angle are shown. Apply to EPI setting writes only "
    "epi.camera.pixel_size_um, after a confirmation, and only in EPI mode.\n\n"
    "ROI does not change shifts. Binning would change the value: both frames must "
    "have the same shape (checked), and use the binning you want measured.\n\n"
    "Manual mode. Hover the same feature in the viewer before and after the move, "
    "read its x, y from the readout below the image and enter them in A and B."
)


def write_epi_pixel_size(value_um: float) -> None:
    """Set ``epi.camera.pixel_size_um`` (the only thing the panel ever writes)."""
    if not math.isfinite(value_um) or value_um <= 0.0:
        raise ValueError(f"pixel size must be a positive number, got {value_um!r}")
    settings = SettingsV1.instance()
    settings.epi.camera.pixel_size_um = float(value_um)
    settings.flush()


@dataclass
class _Capture:
    """One captured side: the frame copy (``None`` in manual mode without one)."""

    camera: str | None
    frame: np.ndarray | None
    stage: tuple[float, float]


@dataclass
class _Kept:
    measurement: Measurement
    mode: str
    configured_um: float


def _spin() -> QDoubleSpinBox:
    box = QDoubleSpinBox()
    box.setRange(-1e6, 1e6)
    box.setDecimals(2)
    box.setEnabled(False)
    return box


class PixelRulerPanel(QWidget):
    """Measure the pixel size from two frames and the stage move between them.

    Parameters
    ----------
    frame_provider
        ``() -> [(camera_label, 2-D array), ...]``: the latest frames, called on a
        Capture click and when the panel is first shown, never in ``__init__``.
    stage_provider
        ``() -> (x_um, y_um)``: the XY stage position, called only in a Capture
        click handler.
    configured_provider
        ``() -> ("OPM" | "EPI", pixel_size_um)``: the mode and its configured size.
    apply_provider
        ``(pixel_size_um) -> None``: the EPI write, by default
        :func:`write_epi_pixel_size`.
    mode_changed
        Optional signal-like object with ``connect``: a mode change clears the
        captures and the list (a value of one mode must not be applied to the other).
    """

    def __init__(
        self,
        frame_provider: Callable[[], Sequence[tuple[str, np.ndarray]]],
        stage_provider: Callable[[], tuple[float, float]],
        configured_provider: Callable[[], tuple[str, float]],
        apply_provider: Callable[[float], None] | None = None,
        mode_changed: Any = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._frames = frame_provider
        self._stage = stage_provider
        self._configured = configured_provider
        self._apply = apply_provider or write_epi_pixel_size
        self._a: _Capture | None = None
        self._b: _Capture | None = None
        self._current: Measurement | None = None
        self._kept: list[_Kept] = []
        self._mode: str | None = None
        self._configured_um: float | None = None
        self._used = False
        self._cameras_listed = False

        # camera and captures
        self.camera_combo = QComboBox()
        self.camera_combo.setToolTip("Camera whose latest frame is captured")
        self.camera_row = QWidget()
        cam_layout = QHBoxLayout(self.camera_row)
        cam_layout.setContentsMargins(0, 0, 0, 0)
        cam_layout.addWidget(QLabel("Camera"))
        cam_layout.addWidget(self.camera_combo, 1)
        self.camera_row.setVisible(False)

        self.capture_a_btn = QPushButton("Capture A")
        self.capture_b_btn = QPushButton("Capture B")
        self.capture_a_btn.setToolTip("Store the latest frame and the stage position")
        self.capture_b_btn.setToolTip(
            "Store a second frame and position, then compute the pixel size"
        )
        self.a_label = QLabel("A: not captured")
        self.b_label = QLabel("B: not captured")
        for lab in (self.a_label, self.b_label):
            lab.setWordWrap(True)

        self.manual_check = QCheckBox("Manual: enter the clicked feature position")
        self.manual_check.setToolTip(
            "Use the x, y read from the hover readout instead of phase correlation"
        )
        self.a_x, self.a_y, self.b_x, self.b_y = _spin(), _spin(), _spin(), _spin()
        manual = QGridLayout()
        manual.setContentsMargins(0, 0, 0, 0)
        for row, (name, sx, sy) in enumerate(
            (("A", self.a_x, self.a_y), ("B", self.b_x, self.b_y))
        ):
            manual.addWidget(QLabel(f"{name} x"), row, 0)
            manual.addWidget(sx, row, 1)
            manual.addWidget(QLabel("y"), row, 2)
            manual.addWidget(sy, row, 3)

        self.compute_btn = QPushButton("Compute")
        self.keep_btn = QPushButton("Keep measurement")
        self.clear_btn = QPushButton("Clear list")
        self.keep_btn.setEnabled(False)
        self.clear_btn.setEnabled(False)

        self.status_label = QLabel("")
        self.status_label.setWordWrap(True)
        self.result_label = QLabel("No measurement yet.")
        self.result_label.setWordWrap(True)
        self.result_label.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )
        self.configured_label = QLabel(NO_CONFIG)
        self.configured_label.setWordWrap(True)
        self.warnings_label = QLabel("")
        self.warnings_label.setWordWrap(True)

        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.verticalHeader().setVisible(False)
        self.table.setWordWrap(False)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        header.setStretchLastSection(True)
        self.table.setMinimumHeight(110)
        self.summary_label = QLabel("No kept measurements.")
        self.summary_label.setWordWrap(True)
        self.apply_btn = QPushButton("Apply to EPI setting")
        self.apply_btn.setEnabled(False)

        self.help_btn = QToolButton()
        self.help_btn.setText("Help")
        self.help_btn.setCheckable(True)
        self.help_btn.setArrowType(Qt.ArrowType.RightArrow)
        self.help_btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.help_label = QTextBrowser()
        self.help_label.setPlainText(HELP_TEXT)
        self.help_label.setMinimumHeight(140)
        self.help_label.setMaximumHeight(240)
        self.help_label.setVisible(False)

        # layout
        capture_box = QGroupBox("Capture")
        cl = QVBoxLayout(capture_box)
        cl.addWidget(self.camera_row)
        buttons = QHBoxLayout()
        buttons.addWidget(self.capture_a_btn)
        buttons.addWidget(self.capture_b_btn)
        cl.addLayout(buttons)
        cl.addWidget(self.a_label)
        cl.addWidget(self.b_label)
        cl.addWidget(self.manual_check)
        cl.addLayout(manual)
        actions = QHBoxLayout()
        actions.addWidget(self.compute_btn)
        actions.addWidget(self.keep_btn)
        actions.addWidget(self.clear_btn)
        cl.addLayout(actions)

        result_box = QGroupBox("Result")
        rl = QVBoxLayout(result_box)
        rl.addWidget(self.result_label)
        rl.addWidget(self.configured_label)
        rl.addWidget(self.warnings_label)

        list_box = QGroupBox("Kept measurements")
        ll = QVBoxLayout(list_box)
        ll.addWidget(self.table)
        ll.addWidget(self.summary_label)
        ll.addWidget(self.apply_btn)

        root = QVBoxLayout(self)
        root.addWidget(capture_box)
        root.addWidget(self.status_label)
        root.addWidget(result_box)
        root.addWidget(list_box, 1)
        root.addWidget(self.help_btn)
        root.addWidget(self.help_label)

        self.capture_a_btn.clicked.connect(self._capture_a)
        self.capture_b_btn.clicked.connect(self._capture_b)
        self.compute_btn.clicked.connect(self._compute)
        self.keep_btn.clicked.connect(self._keep)
        self.clear_btn.clicked.connect(self._clear)
        self.apply_btn.clicked.connect(self._apply_clicked)
        self.manual_check.toggled.connect(self._on_manual_toggled)
        self.help_btn.toggled.connect(self._on_help_toggled)
        if mode_changed is not None:
            mode_changed.connect(self._on_mode_changed)
        self._update_buttons()

    # ------------------------------------------------------------------ #
    # frames and stage (the only reads, all in click handlers)
    # ------------------------------------------------------------------ #

    def showEvent(self, event: QShowEvent) -> None:
        """List the cameras that have a frame the first time the panel is shown."""
        super().showEvent(event)
        if not self._cameras_listed:
            self._cameras_listed = True
            try:
                self._list_cameras(list(self._frames()))
            except Exception:
                logger.debug("Could not list the cameras", exc_info=True)

    def _list_cameras(self, frames: Sequence[tuple[str, np.ndarray]]) -> None:
        labels = [label for label, _ in frames]
        current = self.camera_combo.currentText()
        self.camera_combo.blockSignals(True)
        self.camera_combo.clear()
        self.camera_combo.addItems(labels)
        if current in labels:
            self.camera_combo.setCurrentText(current)
        self.camera_combo.blockSignals(False)
        self.camera_row.setVisible(len(labels) > 1)

    def _take_frame(self, want: str | None) -> tuple[str, np.ndarray] | None:
        """Return ``(camera, copy of its latest frame)`` or ``None`` with a message."""
        try:
            frames = list(self._frames())
        except Exception as exc:
            self._say(f"Could not read the latest frame: {exc}")
            return None
        if not frames:
            self._say(
                "No frame yet: Snap or start Live first (there is no frame during "
                "an acquisition)."
            )
            return None
        self._list_cameras(frames)
        by_label = dict(frames)
        label = want or self.camera_combo.currentText()
        if label not in by_label:
            if want is not None:
                self._say(f"Camera {want} has no frame now; Snap or start Live on it.")
                return None
            label = frames[0][0]
        arr = np.array(by_label[label], copy=True)
        if arr.ndim != 2:
            self._say(f"The frame of {label} is not 2-D (shape {arr.shape}).")
            return None
        return label, arr

    def _read_stage(self) -> tuple[float, float] | None:
        try:
            x, y = self._stage()
            return float(x), float(y)
        except Exception as exc:
            self._say(f"Could not read the XY stage position: {exc}")
            return None

    def _refresh_configured(self) -> None:
        try:
            mode, size = self._configured()
        except Exception as exc:
            self._say(f"Could not read the configured pixel size: {exc}")
            return
        self._mode = str(mode)
        self._configured_um = float(size)
        self._used = True
        self._show_configured()
        self._update_buttons()

    # ------------------------------------------------------------------ #
    # slots
    # ------------------------------------------------------------------ #

    def _capture(self, want: str | None) -> _Capture | None:
        manual = self.manual_check.isChecked()
        taken = self._take_frame(want)
        if taken is None and not manual:
            return None
        stage = self._read_stage()
        if stage is None:
            return None
        camera, frame = taken if taken is not None else (want, None)
        return _Capture(camera, frame, stage)

    def _describe(self, name: str, cap: _Capture) -> str:
        cam = (
            f"{cap.camera} {cap.frame.shape[1]}x{cap.frame.shape[0]}, "
            if (cap.frame is not None and cap.camera)
            else "no frame, "
        )
        return f"{name}: {cam}stage X {cap.stage[0]:.3f} um, Y {cap.stage[1]:.3f} um"

    @Slot()
    def _capture_a(self) -> None:
        self._say("")
        cap = self._capture(None)
        if cap is None:
            return
        self._a = cap
        self._b = None
        self._current = None
        self.a_label.setText(self._describe("A", cap))
        self.b_label.setText("B: not captured")
        self._refresh_configured()
        self._say("A stored. Move the stage, update the image, then Capture B.")
        self._update_buttons()

    @Slot()
    def _capture_b(self) -> None:
        self._say("")
        if self._a is None:
            self._say("Capture A first.")
            return
        cap = self._capture(self._a.camera)
        if cap is None:
            return
        self._b = cap
        self.b_label.setText(self._describe("B", cap))
        if self.manual_check.isChecked():
            self._say("B stored. Enter the clicked x, y of A and B, then Compute.")
            self._update_buttons()
            return
        self._compute()

    @Slot()
    def _compute(self) -> None:
        if self._a is None or self._b is None:
            self._say("Capture A and B first.")
            return
        if self.manual_check.isChecked():
            shift: Any = shift_from_clicks(
                (self.a_x.value(), self.a_y.value()),
                (self.b_x.value(), self.b_y.value()),
            )
        else:
            fa, fb = self._a.frame, self._b.frame
            if fa is None or fb is None:
                self._say("A frame is missing: capture again, or use manual mode.")
                return
            if fa.shape != fb.shape:
                self._say(
                    f"The frames differ in shape ({fa.shape} and {fb.shape}): ROI or "
                    "binning changed between A and B, capture both again."
                )
                return
            try:
                shift = phase_correlate(fa, fb)
            except ValueError as exc:
                self._say(f"Could not correlate the frames: {exc}")
                return
        self._current = measure(self._a.stage, self._b.stage, shift)
        self._refresh_configured()
        self._show_result()
        self._update_buttons()

    @Slot()
    def _keep(self) -> None:
        m = self._current
        if m is None or m.nm_per_px is None:
            self._say("Nothing usable to keep.")
            return
        self._kept.append(_Kept(m, self._mode or OPM, self._configured_um or math.nan))
        self._rebuild_table()
        self._say(f"Kept measurement {len(self._kept)}.")
        self._update_buttons()

    @Slot()
    def _clear(self) -> None:
        self._kept.clear()
        self._rebuild_table()
        self._update_buttons()

    @Slot(object)
    def _on_mode_changed(self, _mode: object = None) -> None:
        self._a = self._b = self._current = None
        self._kept.clear()
        self.a_label.setText("A: not captured")
        self.b_label.setText("B: not captured")
        self.result_label.setText("No measurement yet.")
        self.warnings_label.setText("")
        self._rebuild_table()
        if self._used:
            self._refresh_configured()
        self._say("Mode changed: captures and list cleared.")
        self._update_buttons()

    @Slot(bool)
    def _on_manual_toggled(self, on: bool) -> None:
        for box in (self.a_x, self.a_y, self.b_x, self.b_y):
            box.setEnabled(on)

    @Slot(bool)
    def _on_help_toggled(self, on: bool) -> None:
        self.help_label.setVisible(on)
        self.help_btn.setArrowType(
            Qt.ArrowType.DownArrow if on else Qt.ArrowType.RightArrow
        )

    @Slot()
    def _apply_clicked(self) -> None:
        self._refresh_configured()
        if self._mode != EPI:
            self._say("Apply is only available in EPI mode.")
            return
        values = [k.measurement.nm_per_px for k in self._kept if k.mode == EPI]
        _, mean, *_ = summary([v for v in values if v is not None])
        new_um = float(f"{mean / 1000.0:.4g}")
        if not math.isfinite(new_um) or new_um <= 0.0:
            self._say("The mean is not a usable pixel size; nothing written.")
            return
        old = self._configured_um
        answer = QMessageBox.question(
            self,
            "Apply pixel size",
            f"Set the EPI (Orca) pixel size from {old:.5g} um to {new_um:.5g} um "
            f"(mean of {len(values)} measurement(s), {mean:.2f} nm/px)?\n\n"
            "Only the setting epi.camera.pixel_size_um is written. Nothing else "
            "changes: not the stage, not a device property, not the OPM 0.136 um.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if answer != QMessageBox.StandardButton.Yes:
            self._say("Nothing written.")
            return
        try:
            self._apply(new_um)
        except Exception as exc:
            self._say(f"Could not write the setting: {exc}")
            return
        self._refresh_configured()
        self._say(f"Wrote epi.camera.pixel_size_um = {new_um:.5g} um.")

    # ------------------------------------------------------------------ #
    # display
    # ------------------------------------------------------------------ #

    def _say(self, text: str) -> None:
        self.status_label.setText(text)

    def _show_configured(self) -> None:
        if self._mode is None or self._configured_um is None:
            self.configured_label.setText(NO_CONFIG)
            return
        src = SOURCES.get(self._mode, self._mode)
        text = f"Configured pixel size: {self._configured_um:.5g} um ({src})"
        m = self._current
        if m is not None and m.nm_per_px is not None:
            pct = percent_difference(m.nm_per_px, self._configured_um)
            if math.isfinite(pct):
                text += f"; this measurement differs by {pct:+.2f} %"
        self.configured_label.setText(text)

    def _show_result(self) -> None:
        m = self._current
        if m is None:
            return
        lines = [
            f"Stage move: dX {m.stage_dx_um:.3f} um, dY {m.stage_dy_um:.3f} um "
            f"(axis {m.stage_axis or 'none'})",
            f"Image shift: dx {m.shift_x_px:.2f} px (columns), "
            f"dy {m.shift_y_px:.2f} px (rows); image axis: {m.image_axis or 'none'}"
            + (f", angle {m.angle_deg:+.2f} deg" if m.angle_deg is not None else ""),
        ]
        if m.nm_per_px_axis is not None:
            lines.append(
                f"Pixel size: {m.nm_per_px_axis:.2f} nm/px along {m.image_axis}"
            )
        if m.nm_per_px_total is not None:
            lines.append(
                f"Pixel size from the vector lengths: {m.nm_per_px_total:.2f} nm/px"
            )
        if m.nm_per_px is None:
            lines.append("Pixel size: not available (see the warnings)")
        self.result_label.setText("\n".join(lines))
        self.warnings_label.setText("\n".join(f"Warning: {w}" for w in m.warnings))
        self._show_configured()

    def _rebuild_table(self) -> None:
        self.table.setRowCount(len(self._kept))
        for row, k in enumerate(self._kept):
            m = k.measurement
            if m.stage_axis == "X":
                move = f"{m.stage_dx_um:.3f}"
            elif m.stage_axis == "Y":
                move = f"{m.stage_dy_um:.3f}"
            else:
                move = f"{m.stage_dx_um:.2f}, {m.stage_dy_um:.2f}"
            nm = m.nm_per_px
            pct = (
                percent_difference(nm, k.configured_um) if nm is not None else math.nan
            )
            cells = [
                m.stage_axis or "-",
                move,
                f"{m.shift_x_px:.1f}, {m.shift_y_px:.1f}",
                f"{nm:.2f}" if nm is not None else "-",
                f"{pct:+.2f} %" if math.isfinite(pct) else "-",
            ]
            for col, text in enumerate(cells):
                self.table.setItem(row, col, QTableWidgetItem(text))
        values = [k.measurement.nm_per_px for k in self._kept]
        n, mean, std, lo, hi = summary([v for v in values if v is not None])
        if n == 0:
            self.summary_label.setText("No kept measurements.")
            return
        text = f"n = {n}, mean {mean:.2f} nm/px"
        if n > 1:
            text += f", std {std:.2f}, range {lo:.2f} to {hi:.2f}"
        if self._configured_um is not None:
            pct = percent_difference(mean, self._configured_um)
            if math.isfinite(pct):
                text += f"; mean differs from configured by {pct:+.2f} %"
        self.summary_label.setText(text)

    def _update_buttons(self) -> None:
        self.keep_btn.setEnabled(
            self._current is not None and self._current.nm_per_px is not None
        )
        self.clear_btn.setEnabled(bool(self._kept))
        self.compute_btn.setEnabled(self._a is not None and self._b is not None)
        self.capture_b_btn.setEnabled(self._a is not None)
        epi_rows = any(k.mode == EPI for k in self._kept)
        self.apply_btn.setEnabled(self._mode == EPI and epi_rows)
        if self._mode != EPI:
            self.apply_btn.setToolTip(
                "Only in EPI mode: the OPM pixel size (0.136 um) lives in the cfg "
                "presets and opym and is only reported here"
                if self._mode == OPM
                else "Capture a measurement first; Apply is only available in EPI mode"
            )
        elif not epi_rows:
            self.apply_btn.setToolTip("Keep a measurement first")
        else:
            self.apply_btn.setToolTip(
                "Write the mean as epi.camera.pixel_size_um (asks for confirmation)"
            )
