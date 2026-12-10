"""Re-analyse a galvo calibration run folder.

Usage: ``python -m pymmcore_gui.galvo_calibration <run folder> [--json]``.
Prints the result recomputed from the folder's projections and read-back stage
positions alone (no rig, no settings), as text or, with ``--json``, as JSON.
Exit status 0 when a fit was obtained, 1 otherwise. The JSON is strict: a number
that is not finite is ``null``, never ``NaN`` or ``Infinity``.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from typing import TYPE_CHECKING, Any

from pymmcore_gui.galvo_calibration.analysis import (
    SINGLE_MOVE_MODE,
    CalibrationFit,
    strict_json,
    to_json_dict,
)
from pymmcore_gui.galvo_calibration.storage import RunAnalysis, analyze_run_folder

if TYPE_CHECKING:
    from collections.abc import Sequence


def _num(value: float, fmt: str = ".4f") -> str:
    return "n/a" if not math.isfinite(value) else format(value, fmt)


def format_text(res: RunAnalysis) -> str:
    """Plain-text report of a re-analysis."""
    lines = [
        f"Run folder: {res.run_dir}",
        f"Stored run status: {res.run_status or '?'}",
        f"Measured at: {res.measured_at or '?'}",
    ]
    lines.append(
        f"Volumes: {len(res.volumes)}; galvo step {_num(res.deg_per_plane, '.6f')} "
        f"deg/plane; nominal step {_num(res.nominal_step_um)} um"
    )
    for cam, got in sorted(res.per_camera.items()):
        state = "fit" if isinstance(got, CalibrationFit) else f"failed: {got}"
        lines.append(f"  camera {cam}: {state}")
    fit = res.fit
    if fit is None:
        lines.append(f"No calibration: {res.error}")
    else:
        p = fit.geometry.pixel_um
        if fit.mode == SINGLE_MOVE_MODE:
            lines.append("Mode: single move (fallback; see the warnings)")
        lines += [
            f"Camera used: {res.camera}",
            f"Step: {fit.step_um:.5f} +/- {fit.step_se_um:.5f} um per plane "
            f"({100 * (fit.ratio_to_nominal - 1):+.2f} % against the nominal "
            f"{fit.nominal_step_um:g} um; "
            f"{'consistent' if fit.nominal_consistent else 'NOT consistent'} with it)",
            f"Slope: {fit.slope_um_per_deg:.3f} +/- {fit.slope_se_um_per_deg:.3f} "
            "um/deg (stage ruler)",
            f"Pixel cross-check: measured {_num(fit.pixel_um_measured, '.5f')} um "
            f"against {p:g} um; step with the camera pixel as ruler "
            f"{_num(fit.step_um_pixel_ref, '.5f')} um, slope "
            f"{_num(fit.slope_um_per_deg_pixel_ref, '.3f')} um/deg",
            f"Angles: scan axis to stage X "
            f"{_num(fit.scan_axis_to_stage_x_deg, '.2f')} deg, stage rotation "
            f"{_num(fit.stage_rotation_deg, '+.2f')} deg, axes "
            f"{_num(fit.axes_orthogonality_deg, '.2f')} deg apart, stage tilt "
            f"{fit.stage_tilt_deg:.2f} deg",
            f"Residuals: rms {_num(fit.residual_rms_planes, '.3f')} planes, "
            f"{_num(fit.residual_rms_px, '.3f')} px; return-to-start drift "
            f"{_num(fit.repeat_position_disagreement, '.3f')}",
        ]
    for w in res.warnings:
        lines.append(f"Warning: {w}")
    for m in res.missing:
        lines.append(f"Missing: {m}")
    return "\n".join(lines)


def to_json(res: RunAnalysis) -> dict[str, Any]:
    """JSON-ready dict of a re-analysis (no non-finite number: those are None)."""
    out: dict[str, Any] = {
        "run_dir": str(res.run_dir),
        "status": res.status,
        "error": res.error,
        "run_status": res.run_status,
        "measured_at": res.measured_at,
        "camera": res.camera,
        "deg_per_plane": res.deg_per_plane,
        "nominal_step_um": res.nominal_step_um,
        "fit": None if res.fit is None else to_json_dict(res.fit),
        "per_camera": {
            cam: (
                {"fit": to_json_dict(got)}
                if isinstance(got, CalibrationFit)
                else {"error": got}
            )
            for cam, got in res.per_camera.items()
        },
        "volumes": [v.to_json() for v in res.volumes],
        "warnings": list(res.warnings),
        "missing": list(res.missing),
    }
    strict: dict[str, Any] = strict_json(out)
    return strict


def main(argv: Sequence[str] | None = None) -> int:
    """Command-line entry point."""
    parser = argparse.ArgumentParser(
        prog="python -m pymmcore_gui.galvo_calibration",
        description="Re-analyse a galvo slice calibration run folder.",
    )
    parser.add_argument("run_dir", help="the run folder (or its run.json)")
    parser.add_argument("--json", action="store_true", help="print JSON")
    parser.add_argument("--camera", default=None, help="analyse this camera only")
    args = parser.parse_args(argv)
    res = analyze_run_folder(args.run_dir, camera=args.camera)
    if args.json:
        print(json.dumps(to_json(res), indent=2, allow_nan=False))
    else:
        print(format_text(res))
    return 0 if res.fit is not None else 1


if __name__ == "__main__":
    sys.exit(main())
