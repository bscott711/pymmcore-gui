"""Closing the main window must end ``app.exec()`` deterministically.

Each scenario in ``_quit_scenarios.py`` runs in a child interpreter. An ``app.exec()``
that ends in ``aboutToQuit`` is not contained in one test: rendercanvas' handler closes
every canvas still registered in the process (including ones from earlier tests whose
widgets were deleted), and a quit landing after ``exec()`` ended leaves Qt's quit flag
set so later ``QEventLoop``s return at once.

The child is judged by the scenario's own outcome (a ``--junitxml`` report that must
show exactly that one test passed), not by the interpreter's exit code. A fresh
interpreter that has loaded ndv/GPU code can die with a native access violation
(0xC0000005) during teardown after the scenario already passed; that crash class is
out of scope here. A hang (watchdog/timeout), a failed scenario or a child that dies
before writing its report still fail the test. Each child gets its own ``--basetemp``
so it never touches the shared ``pytest-of-<user>/pytest-current`` link.
"""

from __future__ import annotations

import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

# Each scenario builds the main window, whose pygfx camera previews need a wgpu device.
pytestmark = pytest.mark.requires_gpu

SCENARIOS = Path(__file__).with_name("_quit_scenarios.py")
CHILD_TIMEOUT_S = 240


def _tail(text: str | bytes | None, n: int) -> str:
    if isinstance(text, bytes):
        text = text.decode(errors="replace")
    return (text or "")[-n:]


@pytest.mark.parametrize(
    "scenario",
    [
        "test_close_main_window_ends_exec",
        "test_close_main_window_ends_exec_with_other_window",
        "test_cancelled_close_does_not_quit",
    ],
)
def test_quit_scenario(scenario: str, tmp_path: Path) -> None:
    report = tmp_path / "child.xml"
    try:
        proc = subprocess.run(
            [
                sys.executable,
                "-m",
                "pytest",
                f"{SCENARIOS}::{scenario}",
                "-p",
                "no:cacheprovider",
                "-q",
                "--basetemp",
                str(tmp_path / "child"),
                "--junitxml",
                str(report),
            ],
            capture_output=True,
            text=True,
            timeout=CHILD_TIMEOUT_S,
            cwd=SCENARIOS.parent.parent,
        )
    except subprocess.TimeoutExpired as exc:
        raise AssertionError(
            f"child timed out after {CHILD_TIMEOUT_S}s\n"
            + _tail(exc.stdout, 4000)
            + _tail(exc.stderr, 2000)
        ) from exc

    output = f"exit code {proc.returncode:#x}\n" + _tail(proc.stdout, 4000)
    output += _tail(proc.stderr, 2000)
    if not report.exists():
        pytest.fail("child wrote no junit report\n" + output)

    cases = list(ET.parse(report).getroot().iter("testcase"))
    assert len(cases) == 1, output
    case = cases[0]
    assert case.get("name") == scenario, output
    bad = [c.tag for c in case if c.tag in ("failure", "error", "skipped")]
    assert not bad, f"scenario did not pass: {bad}\n" + output
