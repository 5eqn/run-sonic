#!/usr/bin/env python3
"""Smooth GMR motion pickles and optionally install/render SONIC references."""

from __future__ import annotations

import argparse
import json
import pickle
import sys
from pathlib import Path
from typing import Any

import numpy as np
from scipy.signal import savgol_filter

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import make_motion_variant
import sonic_motion_pipeline as pipeline


def _is_generated_dance(name: str) -> bool:
    return name.startswith("dance_")


def _smooth_array(values: np.ndarray, window: int, polyorder: int) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if window <= 1:
        return values.copy()
    if window % 2 == 0:
        raise ValueError("--window must be odd")
    if polyorder >= window:
        raise ValueError("--polyorder must be less than --window")
    if len(values) < window:
        return values.copy()
    return savgol_filter(values, window_length=window, polyorder=polyorder, axis=0, mode="interp")


def _diff_stats(before: np.ndarray, after: np.ndarray) -> dict[str, Any]:
    before = np.asarray(before, dtype=np.float64)
    after = np.asarray(after, dtype=np.float64)
    diff = after - before
    return {
        "shape": list(before.shape),
        "rmse": float(np.sqrt(np.mean(diff * diff))),
        "mean_abs": float(np.mean(np.abs(diff))),
        "max_abs": float(np.max(np.abs(diff))),
    }


def _limit_steps(values: np.ndarray, max_step: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if max_step <= 0.0:
        return values.copy()
    out = values.copy()
    for i in range(1, len(out)):
        delta = values[i] - out[i - 1]
        out[i] = out[i - 1] + np.clip(delta, -max_step, max_step)
    return out


def _limit_accel(values: np.ndarray, max_accel: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if max_accel <= 0.0 or len(values) < 3:
        return values.copy()
    out = values.copy()
    for i in range(2, len(out)):
        prev_step = out[i - 1] - out[i - 2]
        desired_step = values[i] - out[i - 1]
        accel = desired_step - prev_step
        out[i] = out[i - 1] + prev_step + np.clip(accel, -max_accel, max_accel)
    return out


def _limit_accel_profile(values: np.ndarray, max_accel_by_joint: np.ndarray) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    max_accel_by_joint = np.asarray(max_accel_by_joint, dtype=np.float64)
    if len(values) < 3:
        return values.copy()
    if values.ndim != 2 or max_accel_by_joint.shape != (values.shape[1],):
        raise ValueError("acceleration profile length must match joint dimension")
    out = values.copy()
    limits = np.maximum(max_accel_by_joint, 0.0)
    for i in range(2, len(out)):
        prev_step = out[i - 1] - out[i - 2]
        desired_step = values[i] - out[i - 1]
        accel = desired_step - prev_step
        out[i] = out[i - 1] + prev_step + np.clip(accel, -limits, limits)
    return out


def _limit_source_deviation(source: np.ndarray, values: np.ndarray, max_deviation: float) -> np.ndarray:
    source = np.asarray(source, dtype=np.float64)
    values = np.asarray(values, dtype=np.float64)
    if max_deviation <= 0.0:
        return values.copy()
    return source + np.clip(values - source, -max_deviation, max_deviation)


def smooth_motion(
    motion: dict[str, Any],
    window: int,
    polyorder: int,
    smooth_root_pos: bool,
    max_joint_step: float,
    max_joint_accel: float,
    max_joint_accel_profile: np.ndarray | None,
    max_source_deviation: float,
) -> tuple[dict[str, Any], dict[str, Any]]:
    out = dict(motion)
    source_root_pos = np.asarray(motion["root_pos"], dtype=np.float64)
    source_dof = np.asarray(motion["dof_pos"], dtype=np.float64)

    out_root_pos = _smooth_array(source_root_pos, window, polyorder) if smooth_root_pos else source_root_pos.copy()
    out_dof = _smooth_array(source_dof, window, polyorder)
    if max_joint_accel_profile is not None:
        out_dof = _limit_accel_profile(out_dof, max_joint_accel_profile)
    else:
        out_dof = _limit_accel(out_dof, max_joint_accel)
    out_dof = _limit_steps(out_dof, max_joint_step)
    out_dof = _limit_source_deviation(source_dof, out_dof, max_source_deviation)

    out["root_pos"] = out_root_pos.astype(np.float32)
    out["dof_pos"] = out_dof.astype(np.float32)

    summary = {
        "variant": "savgol_smoothing",
        "fps": float(motion["fps"]),
        "frames": int(len(source_dof)),
        "window": int(window),
        "polyorder": int(polyorder),
        "smooth_root_pos": bool(smooth_root_pos),
        "max_joint_step": float(max_joint_step),
        "max_joint_accel": float(max_joint_accel),
        "max_joint_accel_profile": (
            None if max_joint_accel_profile is None else [float(x) for x in max_joint_accel_profile]
        ),
        "max_source_deviation": float(max_source_deviation),
        "diff": {
            "root_pos": _diff_stats(source_root_pos, out_root_pos),
            "dof_pos": _diff_stats(source_dof, out_dof),
        },
    }
    return out, summary


def _parse_float_list(raw: str) -> np.ndarray:
    values = [float(item) for item in raw.split(",") if item.strip()]
    if not values:
        raise ValueError("expected a non-empty comma-separated float list")
    return np.asarray(values, dtype=np.float64)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source-gmr", type=Path, required=True)
    parser.add_argument("--motion-name", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--window", type=int, default=5)
    parser.add_argument("--polyorder", type=int, default=3)
    parser.add_argument("--smooth-root-pos", action="store_true")
    parser.add_argument(
        "--max-joint-step",
        type=float,
        default=0.0,
        help="Clamp per-frame per-joint deltas in GMR joint space; 0 disables",
    )
    parser.add_argument(
        "--max-joint-accel",
        type=float,
        default=0.0,
        help="Clamp per-frame per-joint delta changes in GMR joint space; 0 disables",
    )
    parser.add_argument(
        "--max-joint-accel-profile",
        help="Comma-separated per-joint acceleration limits; overrides --max-joint-accel",
    )
    parser.add_argument(
        "--max-source-deviation",
        type=float,
        default=0.0,
        help="Clamp each output joint sample to this many radians from the source; 0 disables",
    )
    parser.add_argument("--neutral-ramp", action="store_true")
    parser.add_argument("--transition-seconds", type=float, default=2.0)
    parser.add_argument("--hold-seconds", type=float, default=0.5)
    parser.add_argument(
        "--allow-raw-generated-dance",
        action="store_true",
        help=(
            "Bypass the generated-dance neutral2s gate. Use only for deliberate "
            "raw beginning-fall diagnostics, not comparable sim tests."
        ),
    )
    parser.add_argument("--install", action="store_true")
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args()

    if (
        _is_generated_dance(args.motion_name)
        and not args.allow_raw_generated_dance
        and (not args.neutral_ramp or abs(args.transition_seconds - 2.0) > 1e-6)
    ):
        raise SystemExit(
            "Generated dance smoothing tests must include the standard 2.0s "
            "neutral intro/outro. Pass --neutral-ramp --transition-seconds 2.0, "
            "or use --allow-raw-generated-dance only for deliberate beginning-fall diagnostics."
        )

    args.source_gmr = args.source_gmr.resolve()
    args.output_dir = args.output_dir.resolve()
    with args.source_gmr.open("rb") as f:
        motion = pickle.load(f)
    accel_profile = _parse_float_list(args.max_joint_accel_profile) if args.max_joint_accel_profile else None

    smoothed, summary = smooth_motion(
        motion,
        window=args.window,
        polyorder=args.polyorder,
        smooth_root_pos=args.smooth_root_pos,
        max_joint_step=args.max_joint_step,
        max_joint_accel=args.max_joint_accel,
        max_joint_accel_profile=accel_profile,
        max_source_deviation=args.max_source_deviation,
    )
    if args.neutral_ramp:
        smoothed, ramp_summary = make_motion_variant.neutral_ramp_variant(
            smoothed,
            transition_seconds=args.transition_seconds,
            hold_seconds=args.hold_seconds,
            speed_scale=1.0,
            joint_scales={},
        )
        summary["neutral_ramp"] = ramp_summary

    gmr_out = args.output_dir / "04_gmr_robot" / f"{args.motion_name}_smpl.pkl"
    gmr_out.parent.mkdir(parents=True, exist_ok=True)
    with gmr_out.open("wb") as f:
        pickle.dump(smoothed, f)

    sonic_dir = pipeline.convert_gmr_to_sonic(
        gmr_out,
        args.motion_name,
        args.output_dir / "sonic_reference",
        args.install,
    )
    summary.update(
        {
            "source_gmr": str(args.source_gmr),
            "variant_gmr": str(gmr_out),
            "sonic_motion_name": args.motion_name,
            "sonic_motion_dir": str(sonic_dir),
            "neutral_gate": {
                "generated_dance": _is_generated_dance(args.motion_name),
                "required_transition_seconds": 2.0
                if _is_generated_dance(args.motion_name)
                else None,
                "allow_raw_generated_dance": bool(args.allow_raw_generated_dance),
            },
        }
    )
    if args.render:
        render_path = pipeline.render_gmr_motion(
            gmr_out,
            args.output_dir / "renders" / f"{args.motion_name}_g1.mp4",
        )
        summary["g1_render_mp4"] = str(render_path)

    manifest = args.output_dir / f"{args.motion_name}_smooth.json"
    manifest.write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
