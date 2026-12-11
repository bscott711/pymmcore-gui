from __future__ import annotations

import weakref
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from collections.abc import Callable

    import rendercanvas.qt

    from pymmcore_gui._qt.QtWidgets import QWidget

    class QRenderWidget(rendercanvas.qt.QRenderWidget, QWidget): ...  # pyright: ignore [reportIncompatibleMethodOverride]


# Strong references to the pending `destroyed` slots, see close_canvas_when_destroyed.
_DESTROYED_SLOTS: set[Callable[..., None]] = set()


def close_canvas_when_destroyed(canvas: QRenderWidget) -> None:
    """Mark *canvas* closed in rendercanvas once Qt deletes its widget.

    Deleting a parent deletes the canvas widget without a close event, so the
    canvas stays registered in rendercanvas' loop, kept alive by its pygfx renderer.
    At application quit the loop closes every registered canvas, and closing one
    whose widget is gone raises ``RuntimeError: wrapped C/C++ object ... has been
    deleted`` out of ``aboutToQuit``. Marking it closed here makes the loop skip
    it and, via ``get_canvases(close_closed=True)``, run rendercanvas' own
    Python-side ``close()`` later and drop it.

    ``close()`` is deliberately not called here: ``destroyed`` is emitted from
    inside the C++ destructor, and ``close()`` would release the wgpu context right
    there. rendercanvas does that itself, outside the destructor, for a canvas it
    finds closed.

    Parameters
    ----------
    canvas : QRenderWidget
        A rendercanvas Qt canvas widget that is (or will be) owned by a Qt parent.
    """
    ref = weakref.ref(canvas)

    def _on_destroyed(*_: object) -> None:
        _DESTROYED_SLOTS.discard(_on_destroyed)
        if (cv := ref()) is not None:
            # Only mark it closed; don't call close() from inside Qt's destructor.
            cv._is_closed = True

    # sip exposes the slot to the garbage collector only through the widget, so a
    # slot that holds state (a closure) looks like part of the widget's garbage
    # cycle: the GC clears it before the widget's C++ destructor emits `destroyed`,
    # and calling it then crashes natively. Keep it reachable until it has run.
    _DESTROYED_SLOTS.add(_on_destroyed)
    canvas.destroyed.connect(_on_destroyed)
