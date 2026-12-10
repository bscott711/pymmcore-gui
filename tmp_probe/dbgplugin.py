import pytest
from pins import dump_pins


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    if call.when == "call" and call.excinfo is not None and "mda_dock" in item.nodeid:
        from pymmcore_gui._numpy_display_store import NumpyDisplayStore

        dump_pins(NumpyDisplayStore, item.nodeid)
    yield
