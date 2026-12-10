"""Hover pixel readout: helpers, label, pygfx preview and ndv viewer."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any
from unittest.mock import MagicMock

import numpy as np
import pytest

from pymmcore_gui.widgets.image_preview._pixel_readout import (
    PixelReadoutLabel,
    attach_array_viewer_readout,
    pixel_from_world,
    readout_text,
)

if TYPE_CHECKING:
    from pytestqt.qtbot import QtBot

# ---------------------------------------------------------------- pure helpers


def test_pixel_from_world_rounding() -> None:
    # pixel i is centred at world i: it spans [i - 0.5, i + 0.5)
    assert pixel_from_world(0.0, 0.0) == (0, 0)
    assert pixel_from_world(0.49, 0.49) == (0, 0)
    assert pixel_from_world(0.5, 0.5) == (1, 1)
    assert pixel_from_world(-0.5, -0.5) == (0, 0)
    assert pixel_from_world(-0.51, -0.51) == (-1, -1)
    assert pixel_from_world(29.5, 19.5) == (30, 20)
    assert pixel_from_world(29.49, 19.51) == (29, 20)


def test_pixel_from_world_x_is_column_y_is_row() -> None:
    assert pixel_from_world(3.0, 7.0) == (3, 7)


def test_readout_text_uint16() -> None:
    data = np.zeros((4, 6), dtype=np.uint16)
    data[2, 5] = 65535
    assert readout_text(5, 2, data) == "x=5  y=2  value=65535"
    assert readout_text(0, 0, data) == "x=0  y=0  value=0"


def test_readout_text_does_not_swap_row_and_col() -> None:
    # non-square, every pixel distinct: value = 100 * row + col
    h, w = 3, 5
    data = (100 * np.arange(h)[:, None] + np.arange(w)[None, :]).astype(np.uint16)
    assert readout_text(4, 1, data) == "x=4  y=1  value=104"
    assert readout_text(1, 2, data) == "x=1  y=2  value=201"


def test_readout_text_float_four_significant_digits() -> None:
    data = np.full((2, 2), 3.14159265, dtype=np.float32)
    assert readout_text(1, 0, data) == "x=1  y=0  value=3.142"
    big = np.full((2, 2), 12345.678, dtype=np.float64)
    assert readout_text(0, 1, big) == "x=0  y=1  value=1.235e+04"


def test_readout_text_edges_and_out_of_range() -> None:
    data = np.arange(12, dtype=np.uint8).reshape(3, 4)
    assert readout_text(3, 2, data) == "x=3  y=2  value=11"  # last pixel
    assert readout_text(4, 0, data) == ""  # col == w
    assert readout_text(0, 3, data) == ""  # row == h
    assert readout_text(-1, 0, data) == ""
    assert readout_text(0, -1, data) == ""


def test_readout_text_none_data() -> None:
    assert readout_text(0, 0, None) == ""


def test_readout_text_multi_component_pixel() -> None:
    rgb = np.zeros((2, 3, 3), dtype=np.uint8)
    rgb[1, 2] = (10, 20, 30)
    assert readout_text(2, 1, rgb) == "x=2  y=1  value=(10, 20, 30)"


# ----------------------------------------------------------------------- label


def test_label_show_and_clear(qtbot: QtBot) -> None:
    label = PixelReadoutLabel()
    qtbot.addWidget(label)
    data = np.arange(6, dtype=np.uint16).reshape(2, 3)
    label.show_pixel(2, 1, data)
    assert label.text() == "x=2  y=1  value=5"
    label.show_pixel(3, 1, data)  # off the image
    assert label.text() == ""
    label.show_pixel(0, 0, data)
    label.clear_pixel()
    assert label.text() == ""


# ------------------------------------------------------------- pygfx preview


@pytest.fixture
def preview(qtbot: QtBot) -> Any:
    from pymmcore_gui.widgets.image_preview._pygfx_image import PygfxImagePreview

    p = PygfxImagePreview(None, MagicMock())
    qtbot.addWidget(p)
    p.resize(300, 300)
    p.show()
    qtbot.wait(50)
    return p


def _hover(p: Any, col: float, row: float) -> None:
    """Send a pointer_move over pixel (col, row) through the canvas event path."""
    w, h = p._renderer.logical_size
    # the ortho camera maps screen -> world linearly; solve per axis from two probes
    x0, y0 = p._screen_to_world_xy(0, 0)
    x1, y1 = p._screen_to_world_xy(w, h)
    sx = (col - x0) / (x1 - x0) * w
    sy = (row - y0) / (y1 - y0) * h
    p._canvas.submit_event(
        {
            "event_type": "pointer_move",
            "x": sx,
            "y": sy,
            "button": 0,
            "buttons": (),
            "modifiers": (),
            "ntouches": 0,
            "touches": {},
        }
    )
    p._canvas._events.flush()


@pytest.mark.requires_gpu
def test_preview_hover_shows_pixel_and_leave_clears(preview: Any) -> None:
    h, w = 40, 60
    data = (100 * np.arange(h)[:, None] + np.arange(w)[None, :]).astype(np.uint16)
    preview.append(data)
    assert preview._readout is not None
    assert preview._readout.text() == ""

    _hover(preview, 10, 20)
    assert preview._readout.text() == "x=10  y=20  value=2010"
    _hover(preview, 59, 0)
    assert preview._readout.text() == "x=59  y=0  value=59"

    preview._canvas.submit_event({"event_type": "pointer_leave"})
    preview._canvas._events.flush()
    assert preview._readout.text() == ""


@pytest.mark.requires_gpu
def test_preview_hover_rounds_to_nearest_pixel_centre(preview: Any) -> None:
    data = (100 * np.arange(40)[:, None] + np.arange(60)[None, :]).astype(np.uint16)
    preview.append(data)
    _hover(preview, 10.4, 20.4)  # still inside pixel (10, 20)
    assert preview._readout.text() == "x=10  y=20  value=2010"
    _hover(preview, 10.6, 20.6)  # past the half-pixel edge: pixel (11, 21)
    assert preview._readout.text() == "x=11  y=21  value=2111"
    _hover(preview, 9.6, 19.6)
    assert preview._readout.text() == "x=10  y=20  value=2010"


@pytest.mark.requires_gpu
def test_preview_hover_off_image_is_blank(preview: Any) -> None:
    preview.append(np.ones((40, 60), dtype=np.uint16))
    _hover(preview, 10, 20)
    assert preview._readout.text() != ""
    _hover(preview, 61, 20)  # right of the last column
    assert preview._readout.text() == ""
    _hover(preview, 10, -3)  # above the first row
    assert preview._readout.text() == ""


@pytest.mark.requires_gpu
def test_preview_hover_before_first_frame_is_blank(preview: Any) -> None:
    # the placeholder texture is 1x1 float; no frame has arrived yet
    preview._readout.setText("stale")
    preview._on_readout_leave()
    assert preview._readout.text() == ""
    assert preview.data is None or preview.data.size == 1


@pytest.mark.requires_gpu
def test_preview_readout_can_be_disabled(qtbot: QtBot) -> None:
    from pymmcore_gui.widgets.image_preview._pygfx_image import PygfxImagePreview

    p = PygfxImagePreview(None, MagicMock(), show_pixel_readout=False)
    qtbot.addWidget(p)
    assert p._readout is None
    p._on_readout_leave()  # no-op, no error


# ------------------------------------------------------------------ ndv viewer


def _ndv_viewer(qtbot: QtBot, data: np.ndarray) -> Any:
    import ndv

    viewer = ndv.ArrayViewer(data)
    widget = viewer.widget()
    qtbot.addWidget(widget)
    widget.resize(400, 300)
    widget.show()
    qtbot.wait(50)
    return viewer


def test_ndv_readout_mirrors_hover(qtbot: QtBot) -> None:
    from ndv.views.bases._graphics._mouseable import (  # type: ignore[attr-defined]
        MouseMoveEvent,
    )

    h, w = 20, 30
    data = (100 * np.arange(h)[:, None] + np.arange(w)[None, :]).astype(np.uint16)
    viewer = _ndv_viewer(qtbot, data)
    label = PixelReadoutLabel()
    qtbot.addWidget(label)
    attach_array_viewer_readout(viewer, label)

    canvas = viewer._canvas
    # find the canvas position over pixel col 7, row 12 by inverting canvas_to_world
    size_w, size_h = viewer.widget().size().width(), viewer.widget().size().height()
    best = None
    for sx in range(0, size_w, 2):
        for sy in range(0, size_h, 2):
            x, y, _ = canvas.canvas_to_world((sx, sy))
            if int(x) == 7 and int(y) == 12:
                best = (sx, sy)
                break
        if best:
            break
    assert best is not None
    canvas.mouseMoved.emit(MouseMoveEvent(x=best[0], y=best[1]))
    assert label.text() == "x=7  y=12  value=1207"  # x first, then y: not swapped

    canvas.mouseLeft.emit()
    assert label.text() == ""


def test_ndv_readout_off_image_is_blank(qtbot: QtBot) -> None:
    from ndv.views.bases._graphics._mouseable import (  # type: ignore[attr-defined]
        MouseMoveEvent,
    )

    viewer = _ndv_viewer(qtbot, np.ones((20, 30), dtype=np.uint16))
    label = PixelReadoutLabel()
    qtbot.addWidget(label)
    attach_array_viewer_readout(viewer, label)
    label.setText("stale")
    # far outside the rendered image (negative canvas coordinates)
    viewer._canvas.mouseMoved.emit(MouseMoveEvent(x=-500, y=-500))
    assert label.text() == ""


def test_attach_logs_and_does_nothing_without_signals(
    qtbot: QtBot, caplog: pytest.LogCaptureFixture
) -> None:
    label = PixelReadoutLabel()
    qtbot.addWidget(label)
    with caplog.at_level("WARNING"):
        attach_array_viewer_readout(object(), label)  # no _canvas
    assert "Pixel readout not attached" in caplog.text
    assert label.text() == ""
