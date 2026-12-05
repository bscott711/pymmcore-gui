"""Surface exceptions caught on background threads to the user.

The app installs a custom ``sys.excepthook`` (see :mod:`pymmcore_gui._app`) that
turns unhandled exceptions into an error notification, but that only covers the
main thread. Worker threads that catch their own exceptions (to stay alive) --
or, with :func:`install_threading_excepthook`, ones that don't -- route here so a
background failure is never silent.
"""

from __future__ import annotations

import logging
import traceback
import weakref
from collections import deque
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import threading
    from types import TracebackType

    from pymmcore_plus import CMMCorePlus

logger = logging.getLogger(__name__)
# Its RotatingFileHandler (``pymmcore-plus-pid*.log``) survives relaunches,
# unlike stderr, so background failures are also written there.
_plus_logger = logging.getLogger("pymmcore-plus")


# How many exceptions the Exception Log keeps; the oldest are dropped first.
EXCEPTION_LOG_MAX = 200
# How many causes (``raise ... from``) are written into one record.
_MAX_CAUSE_DEPTH = 5


@dataclass(frozen=True)
class LoggedException:
    """One Exception Log entry, as text so no traceback (frames, locals) is pinned."""

    type_name: str
    message: str
    details: str  # the type, message and formatted traceback
    key: int  # ``id()`` of the exception when it was logged, see :func:`find_logged`

    @property
    def summary(self) -> str:
        """One line for the log's list."""
        return f"{self.type_name}: {self.message}"


# Used by the ExceptionLog widget. Be aware that the widget can clear it, and that
# it is bounded: appended from any thread, read as a snapshot (``tuple(...)``).
EXCEPTION_LOG: deque[LoggedException] = deque(maxlen=EXCEPTION_LOG_MAX)


def format_exception_text(
    exc_type: type[BaseException],
    exc_value: BaseException,
    exc_traceback: TracebackType | None,
) -> str:
    """Return the type, message and traceback of an exception as plain text.

    The ``__cause__`` chain is followed (at most ``_MAX_CAUSE_DEPTH`` deep, cycle
    safe), so the wrapper that :func:`report_background_exception` builds still
    shows the traceback of the exception it wraps.
    """
    text = f"{exc_type.__name__}: {exc_value}\n\n"
    if exc_traceback:
        text += "".join(traceback.format_tb(exc_traceback))
    seen = {id(exc_value)}
    cause = exc_value.__cause__
    for _ in range(_MAX_CAUSE_DEPTH):
        if cause is None or id(cause) in seen:
            break
        seen.add(id(cause))
        text += f"\nCaused by {type(cause).__name__}: {cause}\n\n"
        if cause.__traceback__:
            text += "".join(traceback.format_tb(cause.__traceback__))
        cause = cause.__cause__
    return text


def record_exception(
    exc_type: type[BaseException],
    exc_value: BaseException,
    exc_traceback: TracebackType | None,
) -> LoggedException:
    """Format an exception and add it to :data:`EXCEPTION_LOG`.

    Only text is kept, so the traceback's frames and their locals can be freed. It
    never raises: an exception whose ``str()`` or traceback cannot be formatted is
    still logged, with a fallback text.
    """
    try:
        message = str(exc_value)
    except Exception:
        try:
            message = repr(exc_value)
        except Exception:
            message = "<unprintable exception>"
    try:
        details = format_exception_text(exc_type, exc_value, exc_traceback)
    except Exception:
        details = f"{exc_type.__name__}: {message}\n\n(could not format traceback)\n"
    record = LoggedException(
        type_name=exc_type.__name__,
        message=message,
        details=details,
        key=id(exc_value),
    )
    EXCEPTION_LOG.append(record)
    return record


def find_logged(key: int) -> LoggedException | None:
    """Return the newest log entry made for the exception with ``id() == key``.

    The newest wins because an ``id`` can be reused once an exception is freed.
    """
    for record in reversed(tuple(EXCEPTION_LOG)):
        if record.key == key:
            return record
    return None


class _StickyReport(RuntimeError):
    """A reported exception whose notice stays until dismissed."""

    persistent_notice = True


# Cores whose ``run_mda`` thread is tracked (see ``_mmcore_shutdown.track_mda_thread``),
# so an exception that ends that thread can be told apart from other threads'.
_mda_cores: weakref.WeakSet[CMMCorePlus] = weakref.WeakSet()


def register_mda_core(mmc: CMMCorePlus) -> None:
    """Treat an exception ending *mmc*'s tracked ``run_mda`` thread as a run error."""
    _mda_cores.add(mmc)


def is_mda_thread(thread: threading.Thread | None) -> bool:
    """Return True if *thread* is the last ``run_mda`` thread of a registered core."""
    if thread is None:
        return False
    from pymmcore_gui._mmcore_shutdown import _LAST_MDA_THREAD_ATTR

    return any(
        getattr(mmc, _LAST_MDA_THREAD_ATTR, None) is thread for mmc in tuple(_mda_cores)
    )


def is_persistent_notice(exc: BaseException) -> bool:
    """Return True if *exc* (or an exception it chains to) asks for a sticky toast.

    An exception class opts in with a ``persistent_notice = True`` attribute. The
    ``__cause__`` / ``__context__`` chain is followed (cycle-safe, at most 10 deep)
    so a wrapper such as the one :func:`report_background_exception` builds, or a
    ``RuntimeError`` raised from the opted-in one, is still recognised.
    """
    seen: set[int] = set()
    cur: BaseException | None = exc
    for _ in range(10):
        if cur is None or id(cur) in seen:
            return False
        if getattr(cur, "persistent_notice", False):
            return True
        seen.add(id(cur))
        cur = cur.__cause__ or cur.__context__
    return False


def report_background_exception(
    exc: BaseException, context: str = "", *, sticky: bool = False
) -> None:
    """Log *exc* and raise it to the GUI as an error notification.

    Safe to call from any thread: the notification is delivered via the
    ``MMQApplication.exceptionRaised`` Qt signal, which Qt auto-queues onto the
    GUI thread. Never raises.

    Parameters
    ----------
    exc : BaseException
        The exception that was caught.
    context : str
        Optional human-readable prefix (e.g. ``"MDA save"``) shown before the
        exception message in the notification.
    sticky : bool
        Keep the notification until the user dismisses it (the same effect as the
        exception class setting ``persistent_notice``).
    """
    message = f"{context}: {exc}" if context else (str(exc) or repr(exc))
    logger.error("background exception (%s)", context or "?", exc_info=exc)
    try:
        _plus_logger.error(
            "background exception (%s): %s", context or "?", message, exc_info=exc
        )
    except Exception:  # pragma: no cover - reporting must never itself raise
        pass
    try:
        from pymmcore_gui._qt.QtWidgets import QApplication

        # Wrap so the notification carries a meaningful message even for
        # exception types with an empty ``str()`` (e.g. MemoryError), while
        # keeping the original as ``__cause__`` for the traceback view.
        reported: BaseException = exc
        if sticky and not is_persistent_notice(exc):
            reported = _StickyReport(message)
            reported.__cause__ = exc
        elif message != str(exc):
            reported = RuntimeError(message)
            reported.__cause__ = exc

        record_exception(type(reported), reported, reported.__traceback__)
        app = QApplication.instance()
        if app is not None and (sig := getattr(app, "exceptionRaised", None)):
            sig.emit(reported)
    except Exception:  # pragma: no cover - reporting must never itself raise
        logger.exception("failed to surface background exception")


def _threading_hook(args: threading.ExceptHookArgs) -> None:
    exc = args.exc_value
    if exc is None or isinstance(exc, SystemExit):
        return
    try:
        sticky = is_mda_thread(args.thread)
    except Exception:
        # Never lose the thread's own exception to a failure of the classification.
        logger.exception("could not tell whether the dying thread ran the MDA")
        sticky = False
    if sticky:
        # The acquisition thread died: say so in a notice that stays on screen.
        report_background_exception(
            exc, context="Acquisition ended with an error", sticky=True
        )
        return
    name = args.thread.name if args.thread is not None else "?"
    report_background_exception(exc, context=f"thread {name}")


def install_threading_excepthook() -> None:
    """Route otherwise-unhandled worker-thread exceptions through the app hook.

    Mirrors :func:`pymmcore_gui._app._install_excepthook` for ``threading`` --
    without this, a thread that dies on an unhandled exception only prints to
    stderr (invisible when the app is launched from a shortcut). An exception
    that ends the MDA thread (see :func:`register_mda_core`) is reported sticky.
    """
    import threading

    if getattr(threading, "_pmm_excepthook_installed", False):
        return

    threading.excepthook = _threading_hook
    threading._pmm_excepthook_installed = True  # type: ignore[attr-defined]
