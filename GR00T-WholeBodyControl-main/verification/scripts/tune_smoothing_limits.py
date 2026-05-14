#!/usr/bin/env python3
"""Sweep smoothing limiter values against reference motions."""

from __future__ import annotations

import argparse
import json
import pickle
import sys
from pathlib import Path
from typing import Any

import numpy as np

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
        max_joint_accel_profile=None,
        max_source_deviation=0.0,
    )
    diff = summary["diff"]["dof_pos"]
    return {
        "rmse": float(diff["rmse"]),
        "mean_abs": float(diff["mean_abs"]),
        "max_abs": float(diff["max_abs"]),
    }


def _measure_accel_profile(
    motion: dict[str, Any],
    max_joint_accel_profile,
) -> dict[str, float]:
    _, summary = smooth_gmr_motion.smooth_motion(
        motion,
        window=1,
        polyorder=0,
        smooth_root_pos=False,
        max_joint_step=0.0,
        max_joint_accel=0.0,
        max_joint_accel_profile=max_joint_accel_profile,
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


def _build_per_joint_accel_profile(
    motions: dict[str, dict[str, Any]],
    values: list[float],
    max_allowed_joint_rmse: float,
) -> dict[str, Any]:
    first_motion = next(iter(motions.values()))
    joint_count = len(first_motion["dof_pos"][0])
    thresholds = []
    per_joint = []
    for joint_index in range(joint_count):
        chosen = values[-1]
        chosen_stats = {}
        for value in values:
            stats = {}
            passes = True
            for name, motion in motions.items():
                source = np.asarray(motion["dof_pos"], dtype=float)[:, joint_index : joint_index + 1]
                smoothed = smooth_gmr_motion._limit_accel(source, value)
                diff = smoothed - source
                rmse = float((diff * diff).mean() ** 0.5)
                stats[name] = {
                    "rmse": rmse,
                    "mean_abs": float(abs(diff).mean()),
                    "max_abs": float(abs(diff).max()),
                }
                if rmse > max_allowed_joint_rmse:
                    passes = False
            if passes:
                chosen = value
                chosen_stats = stats
                break
        thresholds.append(chosen)
        per_joint.append(
            {
                "joint_index": joint_index,
                "value": chosen,
                "motions": chosen_stats,
            }
        )
    profile_stats = {
        name: _measure_accel_profile(motion, thresholds)
        for name, motion in motions.items()
    }
    return {
        "kind": "per_joint_accel",
        "values": thresholds,
        "max_allowed_joint_rmse": max_allowed_joint_rmse,
        "profile_stats": profile_stats,
        "per_joint": per_joint,
    }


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
    parser.add_argument("--include-per-joint-accel-profile", action="store_true")
    parser.add_argument("--max-allowed-joint-rmse", type=float, default=0.05)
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
    if args.include_per_joint_accel_profile:
        result["per_joint_accel_profile"] = _build_per_joint_accel_profile(
            motions,
            _parse_values(args.accel_values),
            args.max_allowed_joint_rmse,
        )

    text = json.dumps(result, indent=2)
    if args.output_json:
        args.output_json.parent.mkdir(parents=True, exist_ok=True)
        args.output_json.write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
