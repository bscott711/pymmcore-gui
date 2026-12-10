import gc
import sys
import threading
import traceback

import pytest
from pins import _p


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    if call.when == "call" and call.excinfo is not None and "mda_dock" in item.nodeid:
        names = {t.ident: t.name for t in threading.enumerate()}
        _p(f"##PINS FAIL {item.nodeid}")
        for ident, frame in sys._current_frames().items():
            st = traceback.format_stack(frame)[-5:]
            _p(f"##PINS thread {names.get(ident)} {ident}:")
            for line in st:
                for ln in line.strip().splitlines()[:2]:
                    _p("##PINS     " + ln.strip()[:200])
    yield
