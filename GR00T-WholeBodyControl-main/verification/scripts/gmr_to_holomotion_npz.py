#!/usr/bin/env python3
"""Convert cached GMR G1 pickles to HoloMotion NPZ clips.

This is an overlay helper for verification. It intentionally bypasses
HoloMotion's default slicing/padding pipeline so SONIC and HoloMotion can be
fed the same reference semantics: raw GMR plus the standard 2s neutral
intro/outro when requested.
"""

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

import make_motion_variant
import motion_preprocess
import sonic_motion_pipeline as sonic

REPO_ROOT = Path(__file__).resolve().parents[3]
HOLOMOTION_ROOT = REPO_ROOT / "HoloMotion"
HOLO_ROBOT_CONFIG = (
    HOLOMOTION_ROOT
    / "holomotion"
    / "config"
    / "robot"
    / "unitree"
    / "G1"
    / "29dof"
    / "29dof_training_isaaclab.yaml"
)

HOLO_BODY_NAMES = [
    "pelvis",
    "left_hip_pitch_link",
    "left_hip_roll_link",
    "left_hip_yaw_link",
    "left_knee_link",
    "left_ankle_pitch_link",
    "left_ankle_roll_link",
    "right_hip_pitch_link",
    "right_hip_roll_link",
    "right_hip_yaw_link",
    "right_knee_link",
    "right_ankle_pitch_link",
    "right_ankle_roll_link",
    "waist_yaw_link",
    "waist_roll_link",
    "torso_link",
    "left_shoulder_pitch_link",
    "left_shoulder_roll_link",
    "left_shoulder_yaw_link",
    "left_elbow_link",
    "left_wrist_roll_link",
    "left_wrist_pitch_link",
    "left_wrist_yaw_link",
    "right_shoulder_pitch_link",
    "right_shoulder_roll_link",
    "right_shoulder_yaw_link",
    "right_elbow_link",
    "right_wrist_roll_link",
    "right_wrist_pitch_link",
    "right_wrist_yaw_link",
]


def _is_generated_dance(name: str) -> bool:
    return name.startswith("dance_")


def _check_generated_dance_neutral_gate(
    *,
    motion_key: str,
    neutral_ramp: bool,
    transition_seconds: float,
    allow_raw_generated_dance: bool,
) -> None:
    if not _is_generated_dance(motion_key) or allow_raw_generated_dance:
        return
    if not neutral_ramp or abs(transition_seconds - 2.0) > 1e-6:
        raise ValueError(
            "Generated dance HoloMotion clips must use the standard 2.0s neutral "
            "intro/outro. Pass --neutral-ramp --transition-seconds 2.0, or use "
            "--allow-raw-generated-dance only for deliberate beginning-fall diagnostics."
        )


def _load_motion(path: Path) -> dict[str, Any]:
    with path.open("rb") as f:
        return pickle.load(f)


def _quat_xyzw_to_wxyz(q: np.ndarray) -> np.ndarray:
    return motion_preprocess.quat_xyzw_to_wxyz(q)


def _quat_wxyz_to_xyzw(q: np.ndarray) -> np.ndarray:
    return motion_preprocess.quat_wxyz_to_xyzw(q)


def _motion_to_arrays(motion: dict[str, Any], target_fps: float) -> tuple[dict[str, np.ndarray], motion_preprocess.ReferenceArrays]:
    ref = motion_preprocess.build_reference_arrays(
        motion,
        model_xml=str(sonic.GMR_G1_XML),
        body_names=HOLO_BODY_NAMES,
        target_fps=target_fps,
    )
    return {
        "ref_dof_pos": ref.dof_pos.astype(np.float32),
        "ref_dof_vel": ref.dof_vel.astype(np.float32),
        "ref_global_translation": ref.body_pos.astype(np.float32),
        "ref_global_rotation_quat": ref.body_quat_xyzw.astype(np.float32),
        "ref_global_velocity": ref.body_lin_vel.astype(np.float32),
        "ref_global_angular_velocity": ref.body_ang_vel.astype(np.float32),
        "frame_flag": _frame_flags(ref.frames),
    }, ref


def _frame_flags(frames: int) -> np.ndarray:
    flags = np.ones((frames,), dtype=np.int32)
    if frames:
        flags[0] = 0
        flags[-1] = 2
    return flags


def convert_motion(
    source_gmr: Path,
    out_npz: Path,
    motion_key: str,
    neutral_ramp: bool,
    transition_seconds: float,
    hold_seconds: float,
    neutral_root_strategy: str = "stationary",
    target_fps: float = 50.0,
    allow_raw_generated_dance: bool = False,
) -> dict[str, Any]:
    _check_generated_dance_neutral_gate(
        motion_key=motion_key,
        neutral_ramp=neutral_ramp,
        transition_seconds=transition_seconds,
        allow_raw_generated_dance=allow_raw_generated_dance,
    )
    motion = _load_motion(source_gmr)
    source_frames = int(len(motion["dof_pos"]))
    ramp_summary: dict[str, Any] | None = None
    if neutral_ramp:
        motion, ramp_summary = make_motion_variant.neutral_ramp_variant(
            motion,
            transition_seconds=transition_seconds,
            hold_seconds=hold_seconds,
            speed_scale=1.0,
            joint_scales={},
            root_strategy=neutral_root_strategy,
        )

    arrays, ref = _motion_to_arrays(motion, target_fps)
    frames = int(arrays["ref_dof_pos"].shape[0])
    fps = float(ref.fps)
    metadata = {
        "motion_key": motion_key,
        "raw_motion_key": source_gmr.stem,
        "motion_fps": fps,
        "source_motion_fps": ref.source_fps,
        "target_motion_fps": float(target_fps),
        "num_frames": frames,
        "wallclock_len": float((frames - 1) / fps) if frames > 1 else 0.0,
        "num_dofs": int(arrays["ref_dof_pos"].shape[1]),
        "num_bodies": int(arrays["ref_global_translation"].shape[1]),
        "clip_length": frames,
        "valid_prefix_len": frames,
        "source_gmr": str(source_gmr),
        "neutral_ramp": bool(neutral_ramp),
        "neutral_root_strategy": neutral_root_strategy if neutral_ramp else None,
        "resampled_to_target_fps": ref.resampled_to_target_fps,
        "preprocess_semantics": "shared_gmr_reference_v1_holomotion_fk_then_interpolate",
        "neutral_gate": {
            "generated_dance": _is_generated_dance(motion_key),
            "required_transition_seconds": 2.0 if _is_generated_dance(motion_key) else None,
            "allow_raw_generated_dance": bool(allow_raw_generated_dance),
        },
    }
    if ramp_summary is not None:
        metadata["neutral_ramp_summary"] = ramp_summary

    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out_npz, metadata=json.dumps(metadata), **arrays)
    return {
        "motion_key": motion_key,
        "source_gmr": str(source_gmr),
        "output_npz": str(out_npz),
        "source_frames": source_frames,
        "output_frames": frames,
        "fps": fps,
        "source_fps": ref.source_fps,
        "target_fps": float(target_fps),
        "neutral_ramp": bool(neutral_ramp),
        "neutral_root_strategy": neutral_root_strategy if neutral_ramp else None,
        "robot_config": str(HOLO_ROBOT_CONFIG),
        "arrays": {k: list(v.shape) for k, v in arrays.items()},
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source-gmr", type=Path, required=True)
    parser.add_argument("--motion-key", required=True)
    parser.add_argument("--out-npz", type=Path, required=True)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--neutral-ramp", action="store_true")
    parser.add_argument("--transition-seconds", type=float, default=2.0)
    parser.add_argument("--hold-seconds", type=float, default=0.5)
    parser.add_argument(
        "--neutral-root-strategy",
        choices=["stationary", "grounded"],
        default="stationary",
        help=(
            "Root placement for generated neutral intro/outro. The default "
            "matches HoloMotion's built-in padding by keeping root position "
            "stationary at clip boundaries."
        ),
    )
    parser.add_argument(
        "--target-fps",
        type=float,
        default=50.0,
        help="Resample the HoloMotion NPZ reference to this policy/control FPS",
    )
    parser.add_argument(
        "--allow-raw-generated-dance",
        action="store_true",
        help=(
            "Bypass the generated-dance neutral2s gate. Use only for deliberate "
            "raw beginning-fall diagnostics, not comparable SONIC/HoloMotion tests."
        ),
    )
    args = parser.parse_args()

    result = convert_motion(
        source_gmr=args.source_gmr.resolve(),
        out_npz=args.out_npz.resolve(),
        motion_key=args.motion_key,
        neutral_ramp=args.neutral_ramp,
        transition_seconds=args.transition_seconds,
        hold_seconds=args.hold_seconds,
        neutral_root_strategy=args.neutral_root_strategy,
        target_fps=args.target_fps,
        allow_raw_generated_dance=args.allow_raw_generated_dance,
    )
    if args.manifest:
        args.manifest.parent.mkdir(parents=True, exist_ok=True)
        args.manifest.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
