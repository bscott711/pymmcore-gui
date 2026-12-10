from __future__ import annotations

import os

from pymmcore_gui._settings import Settings

# This is a temporary fix due to a `DeprecationWarning` from the `qtconsole` package:
# """DeprecationWarning: Jupyter is migrating its paths to use standard platformdirs
# given by the platformdirs library.  To remove this warning and
# see the appropriate new directories, set the environment variable
# `JUPYTER_PLATFORM_DIRS=1` and then run `jupyter --paths`.
# The use of platformdirs will be the default in `jupyter_core` v6"""
os.environ["JUPYTER_PLATFORM_DIRS"] = "1"

from pathlib import Path
from typing import TYPE_CHECKING
from unittest.mock import patch

import pytest
from pymmcore_plus import CMMCorePlus, configure_logging, find_micromanager
from pymmcore_plus.core import _mmcore_plus

from pymmcore_gui import _app

if TYPE_CHECKING:
    from collections.abc import Iterator

    from pytest import FixtureRequest

    from pymmcore_gui._qt.QtWidgets import QApplication

TEST_CONFIG = str(Path(__file__).parent / "test_config.cfg")

configure_logging(stderr_level="CRITICAL")

# A compatible Micro-Manager install (at least the test device adapters) is needed by
# every test that uses the real core. Without one those tests are SKIPPED, not errored,
# so `uv run pytest` is usable on a machine without Micro-Manager (Argus). CI sets
# PMM_REQUIRE_MM=1 so a broken adapter install fails the run instead of skipping the
# tests (TEST-14).
HAS_MM = bool(find_micromanager())
REQUIRE_MM = os.environ.get("PMM_REQUIRE_MM", "") not in ("", "0")
NO_MM_REASON = "needs a Micro-Manager install (mmcore install --test-adapters)"


def _gpu_device_available() -> bool:
    """True if wgpu can open a device (pygfx previews and the alignment overlay)."""
    try:
        import wgpu

        wgpu.utils.get_default_device()
    except Exception:
        return False
    return True


def pytest_configure(config: pytest.Config) -> None:
    config.addinivalue_line(
        "markers",
        "requires_mm: test needs a Micro-Manager install; skipped without one",
    )
    config.addinivalue_line(
        "markers",
        "requires_gpu: test renders with pygfx and needs a wgpu device; skipped "
        "without one (the Linux CI runner has none)",
    )
    if REQUIRE_MM and not HAS_MM:
        raise pytest.UsageError(
            "PMM_REQUIRE_MM is set but no compatible Micro-Manager was found"
        )


def pytest_collection_modifyitems(items: list[pytest.Item]) -> None:
    if not HAS_MM:
        skip = pytest.mark.skip(reason=NO_MM_REASON)
        for item in items:
            if item.get_closest_marker("requires_mm") is not None:
                item.add_marker(skip)
    gpu_items = [i for i in items if i.get_closest_marker("requires_gpu")]
    if gpu_items and not _gpu_device_available():
        skip = pytest.mark.skip(reason="needs a wgpu (GPU or software Vulkan) device")
        for item in gpu_items:
            item.add_marker(skip)


@pytest.fixture(scope="session")
def qapp_cls() -> type[QApplication]:
    return _app.MMQApplication


# a new CMMCorePlus() for every test, loaded with the test config
@pytest.fixture()
def mmcore() -> Iterator[CMMCorePlus]:
    if not HAS_MM:
        pytest.skip(NO_MM_REASON)
    # Clear the singleton so the new instance auto-registers via __init__
    _mmcore_plus._instance = None
    mmc = CMMCorePlus()
    mmc.loadSystemConfiguration(TEST_CONFIG)
    yield mmc
    mmc.waitForSystem()
    _mmcore_plus._instance = None


@pytest.fixture(autouse=True)
def _fresh_mmcore(request: FixtureRequest) -> None:
    """Make every test start from a fresh core, as the old autouse `mmcore` did.

    With Micro-Manager the `mmcore` fixture (loaded with the test config) is created
    for every test, exactly as before. Without it only the singleton is cleared, and a
    test that asks for `mmcore` (directly or through another fixture) is skipped by
    that fixture.
    """
    if HAS_MM:
        request.getfixturevalue("mmcore")
    else:
        _mmcore_plus._instance = None


# fresh default settings for every test
@pytest.fixture(autouse=True)
def settings() -> Iterator[Settings]:
    settings = Settings()
    with patch("pymmcore_gui._settings._GLOBAL_SETTINGS", settings):
        yield settings


@pytest.fixture()
def check_leaks(request: FixtureRequest, qapp: QApplication) -> Iterator[None]:
    """Run after each test to ensure no widgets have been left around.

    When this test fails, it means that a widget being tested has an issue closing
    cleanly. Perhaps a strong reference has leaked somewhere.  Look for
    `functools.partial(self._method)` or `lambda: self._method` being used in that
    widget's code.
    """
    nbefore = len(qapp.topLevelWidgets())
    failures_before = request.session.testsfailed
    yield
    # if the test failed, don't worry about checking widgets
    if request.session.testsfailed - failures_before:
        return

    remaining = qapp.topLevelWidgets()

    if len(remaining) > nbefore:
        print()
        for r in remaining:
            print(r, r.parent())
        test = f"{request.node.path.name}::{request.node.originalname}"
        raise AssertionError(f"topLevelWidgets remaining after {test!r}: {remaining}")


@pytest.fixture(autouse=True)
def _mock_pyconify(
    tmp_path_factory: pytest.TempPathFactory, monkeypatch: pytest.MonkeyPatch
) -> Iterator[None]:
    """Mock pyconify.svg_path to avoid network requests in tests."""
    # not in the test's own tmp_path: tests assert what is in that folder
    svg_dir = tmp_path_factory.mktemp("icons")
    _counter = 0

    def mock_svg_path(*key: str, color: str | None = None, **kwargs: object) -> Path:
        nonlocal _counter
        fill = color or "currentColor"
        svg_content = (
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24">'
            f'<rect width="24" height="24" fill="{fill}"/></svg>'
        )
        svg_file = svg_dir / f"icon_{_counter}.svg"
        _counter += 1
        svg_file.write_text(svg_content)
        return svg_file

    monkeypatch.setattr(
        "pymmcore_widgets.control._stage_widget.svg_path", mock_svg_path
    )
    monkeypatch.setattr("superqt.iconify.svg_path", mock_svg_path)
    yield
