import gc

import pytest
from pins import _p, _short


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    if call.when == "call" and call.excinfo is not None and "mda_dock" in item.nodeid:
        from ndv.views._qt import _main_thread as mt

        from pymmcore_gui._numpy_display_store import NumpyDisplayStore

        gc.collect()
        n = sum(isinstance(o, NumpyDisplayStore) for o in gc.get_objects())
        _p(f"##PINS {item.nodeid}: {n} live stores; _INVOKERS={len(mt._INVOKERS)}")
        for o in gc.get_objects():
            if isinstance(o, mt.MainThreadInvoker):
                refs = [_short(r) for r in gc.get_referrers(o)]
                _p(
                    f"##PINS invoker cb_set={o._current_callable is not None} "
                    f"in_INVOKERS={o in mt._INVOKERS} refs={refs[:6]}"
                )
    yield
