"""A deleted pygfx preview must not leave a live canvas in rendercanvas' loop.

Qt deletes a child widget without a close event when its parent is deleted (e.g.
CRISPy's focus-curve image window, deleted with its panel). The preview's pygfx
renderer keeps the canvas' Python wrapper alive, so without an explicit close the
canvas stays registered with rendercanvas, and the loop's ``aboutToQuit`` handler
later raises ``RuntimeError: wrapped C/C++ object of type QRenderWidget has been
deleted`` while closing it.
"""

from __future__ import annotations

import gc
from typing import TYPE_CHECKING, Any, cast
from unittest.mock import MagicMock

import pytest
from PyQt6 import sip

from pymmcore_gui._qt.QtCore import QCoreApplication, QEvent
from pymmcore_gui._qt.QtWidgets import QVBoxLayout, QWidget
from pymmcore_gui.widgets.camera_alignment._overlay_canvas import OverlayCanvas
from pymmcore_gui.widgets.image_preview._pygfx_image import PygfxImagePreview

if TYPE_CHECKING:
    from pytestqt.qtbot import QtBot

pytestmark = pytest.mark.requires_gpu


def _assert_deleting_host_closes_canvas(
    qtbot: QtBot, host: QWidget, canvas: Any
) -> None:
    host.show()  # not given to qtbot: the test deletes it itself
    qtbot.wait(100)

    group = canvas._rc_canvas_group
    assert canvas in group.get_canvases()

    host.setParent(None)
    host.deleteLater()
    QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    gc.collect()

    assert sip.isdeleted(canvas)
    assert canvas.get_closed()
    # what the loop does on quit: neither lists it nor touches its dead widget
    assert canvas not in group.get_canvases()
    group.get_canvases(close_closed=True)


def test_deleting_a_preview_closes_its_canvas(qtbot: QtBot) -> None:
    host = QWidget()
    preview = PygfxImagePreview(cast("Any", host), MagicMock())
    QVBoxLayout(host).addWidget(cast("Any", preview))
    canvas = preview._canvas
    del preview
    _assert_deleting_host_closes_canvas(qtbot, host, canvas)


def test_deleting_an_overlay_canvas_closes_its_canvas(qtbot: QtBot) -> None:
    host = QWidget()
    overlay = OverlayCanvas(host)
    QVBoxLayout(host).addWidget(overlay)
    canvas = overlay._canvas
    del overlay
    _assert_deleting_host_closes_canvas(qtbot, host, canvas)
