#!/usr/bin/env python3
"""Sweep smoothing limiter values against reference motions."""

from __future__ import annotations

import argparse
import json
import pickle
import sys
from pathlib import Path
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import smooth_gmr_motion


def _load_motion(path: Path) -> dict[str, Any]:
    with path.open("rb") as f:
        return pickle.load(f)


def _parse_values(raw: str) -> list[float]:
    values = [float(item) for item in raw.split(",") if item.strip()]
    if not values:
        raise ValueError("at least one sweep value is required")
    return values


def _measure(motion: dict[str, Any], step: float, accel: float) -> dict[str, float]:
    _, summary = smooth_gmr_motion.smooth_motion(
        motion,
        window=1,
        polyorder=0,
        smooth_root_pos=False,
        max_joint_step=step,
        max_joint_accel=accel,
        max_source_deviation=0.0,
    )
    diff = summary["diff"]["dof_pos"]
    return {
        "rmse": float(diff["rmse"]),
        "mean_abs": float(diff["mean_abs"]),
        "max_abs": float(diff["max_abs"]),
    }


def _sweep(
    motions: dict[str, dict[str, Any]],
    kind: str,
    values: list[float],
    max_allowed_rmse: float,
) -> list[dict[str, Any]]:
    rows = []
    for value in values:
        step = value if kind == "step" else 0.0
        accel = value if kind == "accel" else 0.0
        per_motion = {name: _measure(motion, step, accel) for name, motion in motions.items()}
        max_rmse = max(stats["rmse"] for stats in per_motion.values())
        rows.append(
            {
                "kind": kind,
                "value": value,
                "passes": max_rmse <= max_allowed_rmse,
                "max_allowed_rmse": max_allowed_rmse,
                "max_rmse": max_rmse,
                "motions": per_motion,
            }
        )
    return rows


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--gmr-dir", type=Path, required=True)
    parser.add_argument(
        "--reference-motion",
        action="append",
        default=[],
        help="Reference motion base name without _smpl.pkl; may be repeated",
    )
    parser.add_argument("--max-allowed-rmse", type=float, default=0.05)
    parser.add_argument(
        "--step-values",
        default="0.30,0.35,0.40,0.45,0.47,0.48,0.49,0.50,0.52,0.55,0.60,0.70,0.80",
    )
    parser.add_argument(
        "--accel-values",
        default="0.25,0.30,0.35,0.40,0.45,0.50,0.55,0.60,0.65,0.70,0.75,0.80,0.85,0.90,1.00",
    )
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    references = args.reference_motion or ["dance_heart111", "dance_maimai"]
    motions = {
        name: _load_motion(args.gmr_dir / f"{name}_smpl.pkl")
        for name in references
    }

    rows = []
    rows.extend(_sweep(motions, "step", _parse_values(args.step_values), args.max_allowed_rmse))
    rows.extend(_sweep(motions, "accel", _parse_values(args.accel_values), args.max_allowed_rmse))

    first_passing = {}
    for kind in ("step", "accel"):
        passing = [row for row in rows if row["kind"] == kind and row["passes"]]
        first_passing[kind] = passing[0] if passing else None

    result = {
        "gmr_dir": str(args.gmr_dir.resolve()),
        "reference_motions": references,
        "max_allowed_rmse": args.max_allowed_rmse,
        "first_passing": first_passing,
        "rows": rows,
    }

    text = json.dumps(result, indent=2)
    if args.output_json:
        args.output_json.parent.mkdir(parents=True, exist_ok=True)
        args.output_json.write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
