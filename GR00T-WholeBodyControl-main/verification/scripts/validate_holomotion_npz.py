#!/usr/bin/env python3
"""Validate HoloMotion NPZ reference clip shape and metadata."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

REQUIRED = {
    "metadata": (),
    "ref_dof_pos": ("T", 29),
    "ref_dof_vel": ("T", 29),
    "ref_global_translation": ("T", 30, 3),
    "ref_global_rotation_quat": ("T", 30, 4),
    "ref_global_velocity": ("T", 30, 3),
    "ref_global_angular_velocity": ("T", 30, 3),
}


def _is_generated_dance(name: str | None) -> bool:
    return bool(name and name.startswith("dance_"))


def _validate_generated_dance_neutral_gate(path: Path, metadata: dict, require: bool) -> None:
    motion_key = metadata.get("motion_key")
    if not require or not _is_generated_dance(motion_key):
        return
    summary = metadata.get("neutral_ramp_summary") or {}
    transition_seconds = float(summary.get("transition_seconds", -1.0))
    if not metadata.get("neutral_ramp") or abs(transition_seconds - 2.0) > 1e-6:
        raise ValueError(
            f"{path}: generated dance clip {motion_key!r} must include the standard "
            "2.0s neutral intro/outro for comparable sim evidence"
        )


def validate(path: Path, require_generated_dance_neutral2s: bool = True) -> dict:
    with np.load(path, allow_pickle=False) as data:
        missing = [key for key in REQUIRED if key not in data.files]
        if missing:
            raise ValueError(f"{path}: missing keys {missing}")
        metadata_raw = data["metadata"]
        metadata = json.loads(str(metadata_raw.item() if metadata_raw.shape == () else metadata_raw))
        _validate_generated_dance_neutral_gate(
            path, metadata, require_generated_dance_neutral2s
        )
        frames = int(metadata["num_frames"])
        fps = float(metadata["motion_fps"])
        if frames <= 0 or fps <= 0:
            raise ValueError(f"{path}: invalid metadata frames={frames}, fps={fps}")
        arrays: dict[str, list[int]] = {}
        for key, expected in REQUIRED.items():
            if key == "metadata":
                continue
            arr = data[key]
            target = tuple(frames if dim == "T" else dim for dim in expected)
            if arr.shape != target:
                raise ValueError(f"{path}: {key} shape {arr.shape} != {target}")
            if arr.dtype != np.float32:
                raise ValueError(f"{path}: {key} dtype {arr.dtype} != float32")
            if not np.isfinite(arr).all():
                raise ValueError(f"{path}: {key} contains NaN/Inf")
            arrays[key] = list(arr.shape)
        quat = data["ref_global_rotation_quat"].astype(np.float64)
        quat_norm_err = float(np.max(np.abs(np.linalg.norm(quat, axis=-1) - 1.0)))
        if quat_norm_err > 1e-3:
            raise ValueError(f"{path}: quaternion norm error too high: {quat_norm_err}")
        return {
            "path": str(path),
            "motion_key": metadata.get("motion_key"),
            "frames": frames,
            "fps": fps,
            "duration_s": float((frames - 1) / fps) if frames > 1 else 0.0,
            "arrays": arrays,
            "quat_norm_max_error": quat_norm_err,
        }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("npz", type=Path, nargs="+")
    parser.add_argument("--manifest", type=Path)
    parser.add_argument(
        "--allow-raw-generated-dance",
        action="store_true",
        help=(
            "Do not require generated dance NPZs to carry neutral_ramp metadata. "
            "Use only for deliberate raw beginning-fall diagnostics."
        ),
    )
    args = parser.parse_args()

    results = [
        validate(
            path.resolve(),
            require_generated_dance_neutral2s=not args.allow_raw_generated_dance,
        )
        for path in args.npz
    ]
    if args.manifest:
        args.manifest.parent.mkdir(parents=True, exist_ok=True)
        args.manifest.write_text(json.dumps({"clips": results}, indent=2) + "\n")
    print(json.dumps({"clips": results}, indent=2))


if __name__ == "__main__":
    main()
