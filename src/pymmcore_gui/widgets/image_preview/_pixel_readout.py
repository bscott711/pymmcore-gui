"""Hover readout: image x, y and pixel value under the mouse.

The pure helpers (`pixel_from_world`, `readout_text`) need no GPU or Qt, so the
formatting and the coordinate maths are testable on their own.

What the shown x, y mean
------------------------
They are indices into the frame that is on screen. A frame from a camera set to
a region of interest starts at the ROI origin, so the sensor pixel is the shown
index plus the ROI origin (``x = col + roi_x``, ``y = row + roi_y``). With
binning the index counts binned pixels. Only differences between two shown
positions (as in a stage-ruler measurement) are independent of both.
"""

from __future__ import annotations

import logging
import math
import re
from typing import TYPE_CHECKING, Any

import numpy as np

from pymmcore_gui._qt.QtCore import Qt
from pymmcore_gui._qt.QtGui import QFont, QFontDatabase
from pymmcore_gui._qt.QtWidgets import QLabel, QSizePolicy

if TYPE_CHECKING:
    from pymmcore_gui._qt.QtWidgets import QWidget

logger = logging.getLogger(__name__)

# ndv's hover text is "[row, col] value"; see ndv ArrayViewer._highlight_values.
_NDV_HOVER_RE = re.compile(r"^\[(-?\d+),\s*(-?\d+)\]\s*(.*)$")


def pixel_from_world(wx: float, wy: float) -> tuple[int, int]:
    """Return the ``(col, row)`` pixel under world point ``(wx, wy)``.

    Pixel ``i`` is centred at world ``i`` (it spans ``i - 0.5`` to ``i + 0.5``),
    so the pixel index is ``floor(w + 0.5)``.
    """
    return math.floor(wx + 0.5), math.floor(wy + 0.5)


def _format_scalar(v: Any) -> str:
    if isinstance(v, bool | np.bool_):
        return str(bool(v))
    if isinstance(v, int | np.integer):
        return str(int(v))
    return f"{float(v):.4g}"


def _format_value(v: Any) -> str:
    arr = np.asarray(v)
    if arr.ndim == 0:
        return _format_scalar(arr.item())
    return "(" + ", ".join(_format_scalar(x) for x in arr.reshape(-1)) + ")"


def readout_text(col: int, row: int, data: np.ndarray | None) -> str:
    """Return ``"x=<col>  y=<row>  value=<v>"``, or ``""`` if off the image.

    ``data`` is the displayed frame, indexed ``[row, col]`` (``h, w =
    data.shape[:2]``). Integers print as integers, floats with 4 significant
    digits, a multi-component pixel (RGB) as a tuple.
    """
    if data is None:
        return ""
    h, w = data.shape[:2]
    if not (0 <= col < w and 0 <= row < h):
        return ""
    return f"x={col}  y={row}  value={_format_value(data[row, col])}"


class PixelReadoutLabel(QLabel):
    """A left-aligned monospace label showing the pixel under the pointer."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__("", parent)
        font = QFont(QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont))
        self.setFont(font)
        self.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        # one text row: take no more height than that, so the image keeps the rest
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        # keep the row height stable whether or not there is text
        self.setFixedHeight(self.fontMetrics().height() + 4)
        self.setContentsMargins(4, 0, 4, 0)

    def show_pixel(self, col: int, row: int, data: np.ndarray | None) -> None:
        """Show the pixel at ``(col, row)`` of ``data``; blank if off the image."""
        self.setText(readout_text(col, row, data))

    def clear_pixel(self) -> None:
        """Blank the label."""
        self.setText("")


def attach_array_viewer_readout(viewer: Any, label: PixelReadoutLabel) -> None:
    """Mirror an ``ndv.ArrayViewer``'s hover position and value into ``label``.

    Connects after ndv's own handlers to the canvas ``mouseMoved`` / ``mouseLeft``
    signals (private ``viewer._canvas``, as elsewhere in this repo), so ndv has
    already set its own hover text (``viewer.widget().hover_info_label``, shown
    above the canvas as ``[row, col] value``) when we run. We reformat that text
    as ``x=<col>  y=<row>  value=<v>``, which keeps the value identical to ndv's
    for the displayed z, t and channel plane. ndv rounds values to 2 decimals.

    Never raises into Qt. If the signals are missing it logs once and returns.
    """
    try:
        canvas = viewer._canvas
        moved = canvas.mouseMoved
        left = canvas.mouseLeft
        hover = viewer.widget().hover_info_label
    except Exception:
        logger.warning(
            "Pixel readout not attached: ndv ArrayViewer has no canvas hover "
            "signals or hover_info_label (ndv changed?)",
            exc_info=True,
        )
        return

    def _on_moved(*_args: Any) -> None:
        try:
            m = _NDV_HOVER_RE.match(hover.text())
            if m is None:
                label.clear_pixel()
                return
            row, col, value = m.group(1), m.group(2), m.group(3)
            label.setText(f"x={col}  y={row}  value={value}")
        except Exception:
            logger.debug("Pixel readout update failed", exc_info=True)

    def _on_left(*_args: Any) -> None:
        try:
            label.clear_pixel()
        except Exception:
            logger.debug("Pixel readout clear failed", exc_info=True)

    moved.connect(_on_moved)
    left.connect(_on_left)
