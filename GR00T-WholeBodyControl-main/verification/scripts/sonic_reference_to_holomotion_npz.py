#!/usr/bin/env python3
"""Convert SONIC CSV reference folders to HoloMotion NPZ references.

This is for SONIC-native reference motions that are already shipped as CSV
folders rather than cached GMR pickles.  It keeps the same verification standard
as the GMR path: no internal cutting, optional 2s neutral intro/outro, 50 Hz
references, MuJoCo FK for the 30 HoloMotion bodies, and HoloMotion-style
velocity fields.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import gmr_to_holomotion_npz
import make_motion_variant
import motion_preprocess
import sonic_motion_pipeline
import validate_holomotion_npz

REPO_ROOT = Path(__file__).resolve().parents[3]
SONIC_ROOT = REPO_ROOT / "GR00T-WholeBodyControl-main"
DEFAULT_OUTPUT_DIR = REPO_ROOT / "motion_pipeline_out" / "sonic_native_holomotion_npz"
SONIC_PLAYBACK_HZ = 50.0

MUJOCO_FROM_SONIC_JOINT = np.argsort(sonic_motion_pipeline.SONIC_JOINT_FROM_MUJOCO)


def _read_csv_matrix(path: Path) -> np.ndarray:
    with path.open(newline="") as f:
        rows = list(csv.reader(f))
    if len(rows) <= 1:
        raise ValueError(f"{path}: no data rows")
    return np.asarray([[float(v) for v in row] for row in rows[1:]], dtype=np.float64)


def _write_csv(path: Path, values: np.ndarray, headers: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    flat = np.asarray(values, dtype=np.float64).reshape(values.shape[0], -1)
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(headers)
        writer.writerows([[f"{value:.9f}" for value in row] for row in flat])


def _read_reference_motion(reference_dir: Path) -> dict:
    joint_pos_sonic = _read_csv_matrix(reference_dir / "joint_pos.csv")
    root_pos = _read_csv_matrix(reference_dir / "body_pos.csv").reshape(len(joint_pos_sonic), -1, 3)[:, 0]
    root_quat_wxyz = _read_csv_matrix(reference_dir / "body_quat.csv").reshape(len(joint_pos_sonic), -1, 4)[:, 0]
    return {
        "fps": SONIC_PLAYBACK_HZ,
        "root_pos": root_pos,
        "root_rot": motion_preprocess.quat_wxyz_to_xyzw(root_quat_wxyz),
        "dof_pos": joint_pos_sonic[:, MUJOCO_FROM_SONIC_JOINT],
    }


def _apply_neutral_ramp(
    motion: dict,
    transition_seconds: float,
    root_strategy: str,
) -> tuple[dict, dict]:
    return make_motion_variant.neutral_ramp_variant(
        motion,
        transition_seconds=transition_seconds,
        hold_seconds=0.0,
        speed_scale=1.0,
        joint_scales={},
        root_strategy=root_strategy,
    )


def _arrays_from_motion(motion: dict) -> motion_preprocess.ReferenceArrays:
    ref = motion_preprocess.build_reference_arrays(
        motion,
        model_xml=str(sonic_motion_pipeline.GMR_G1_XML),
        body_names=gmr_to_holomotion_npz.HOLO_BODY_NAMES,
        target_fps=SONIC_PLAYBACK_HZ,
    )
    return ref


def _write_sonic_reference(
    out_dir: Path,
    motion_name: str,
    ref: motion_preprocess.ReferenceArrays,
    source_reference_dir: Path,
    ramp_summary: dict | None,
) -> None:
    dof_pos_sonic = ref.dof_pos[:, sonic_motion_pipeline.SONIC_JOINT_FROM_MUJOCO]
    joint_vel_sonic = ref.dof_vel[:, sonic_motion_pipeline.SONIC_JOINT_FROM_MUJOCO]
    _write_csv(out_dir / "joint_pos.csv", dof_pos_sonic, [f"joint_{i}" for i in range(29)])
    _write_csv(out_dir / "joint_vel.csv", joint_vel_sonic, [f"joint_vel_{i}" for i in range(29)])
    _write_csv(
        out_dir / "body_pos.csv",
        ref.body_pos,
        [f"body_{i//3}_{'xyz'[i%3]}" for i in range(ref.body_pos.shape[1] * 3)],
    )
    _write_csv(
        out_dir / "body_quat.csv",
        ref.body_quat_wxyz,
        [f"body_{i//4}_{'wxyz'[i%4]}" for i in range(ref.body_quat_wxyz.shape[1] * 4)],
    )
    _write_csv(
        out_dir / "body_lin_vel.csv",
        ref.body_lin_vel,
        [f"body_{i//3}_vel_{'xyz'[i%3]}" for i in range(ref.body_lin_vel.shape[1] * 3)],
    )
    _write_csv(
        out_dir / "body_ang_vel.csv",
        ref.body_ang_vel,
        [f"body_{i//3}_angvel_{'xyz'[i%3]}" for i in range(ref.body_ang_vel.shape[1] * 3)],
    )
    (out_dir / "metadata.txt").write_text(
        f"Metadata for: {motion_name}\n"
        "==============================\n\n"
        f"Total timesteps: {ref.frames}\n\n"
        "Data arrays summary:\n"
        f"  joint_pos: {dof_pos_sonic.shape} (float64, SONIC policy joint order)\n"
        f"  joint_vel: {joint_vel_sonic.shape} (float64)\n"
        f"  body_pos_w: {ref.body_pos.shape} (float64)\n"
        f"  body_quat_w: {ref.body_quat_wxyz.shape} (float64)\n"
        f"  body_lin_vel_w: {ref.body_lin_vel.shape} (float64)\n"
        f"  body_ang_vel_w: {ref.body_ang_vel.shape} (float64)\n"
    )
    info = {
        "motion_name": motion_name,
        "source_reference_dir": str(source_reference_dir),
        "frames": int(ref.frames),
        "sonic_playback_hz": SONIC_PLAYBACK_HZ,
        "preprocess_semantics": "shared_sonic_csv_reference_v2_optional_neutral_intro_outro",
        "neutral_ramp_summary": ramp_summary,
    }
    (out_dir / "info.txt").write_text(json.dumps(info, indent=2) + "\n")


def _write_holomotion_npz(
    out_npz: Path,
    motion_key: str,
    source_reference_dir: Path,
    ref: motion_preprocess.ReferenceArrays,
    ramp_summary: dict | None,
) -> dict:
    arrays = {
        "ref_dof_pos": ref.dof_pos.astype(np.float32),
        "ref_dof_vel": ref.dof_vel.astype(np.float32),
        "ref_global_translation": ref.body_pos.astype(np.float32),
        "ref_global_rotation_quat": ref.body_quat_xyzw.astype(np.float32),
        "ref_global_velocity": ref.body_lin_vel.astype(np.float32),
        "ref_global_angular_velocity": ref.body_ang_vel.astype(np.float32),
        "frame_flag": gmr_to_holomotion_npz._frame_flags(ref.frames),
    }
    frames = int(ref.frames)
    metadata = {
        "motion_key": motion_key,
        "raw_motion_key": source_reference_dir.name,
        "motion_fps": SONIC_PLAYBACK_HZ,
        "source_motion_fps": SONIC_PLAYBACK_HZ,
        "target_motion_fps": SONIC_PLAYBACK_HZ,
        "num_frames": frames,
        "wallclock_len": float((frames - 1) / SONIC_PLAYBACK_HZ) if frames > 1 else 0.0,
        "num_dofs": 29,
        "num_bodies": len(gmr_to_holomotion_npz.HOLO_BODY_NAMES),
        "clip_length": frames,
        "valid_prefix_len": frames,
        "source_reference_dir": str(source_reference_dir),
        "neutral_ramp": ramp_summary is not None,
        "neutral_root_strategy": None if ramp_summary is None else ramp_summary.get("root_strategy"),
        "resampled_to_target_fps": ref.resampled_to_target_fps,
        "preprocess_semantics": "shared_sonic_csv_reference_v2_optional_neutral_intro_outro",
    }
    if ramp_summary is not None:
        metadata["neutral_ramp_summary"] = ramp_summary
    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out_npz, metadata=json.dumps(metadata), **arrays)
    return {
        "motion_key": motion_key,
        "source_reference_dir": str(source_reference_dir),
        "output_npz": str(out_npz),
        "frames": frames,
        "fps": SONIC_PLAYBACK_HZ,
        "arrays": {key: list(value.shape) for key, value in arrays.items()},
    }


def convert_reference(
    reference_dir: Path,
    out_npz: Path,
    motion_key: str,
    neutral_ramp: bool = False,
    transition_seconds: float = 2.0,
    root_strategy: str = "stationary",
    out_sonic_dir: Path | None = None,
) -> dict:
    motion = _read_reference_motion(reference_dir)
    ramp_summary = None
    if neutral_ramp:
        motion, ramp_summary = _apply_neutral_ramp(
            motion,
            transition_seconds=transition_seconds,
            root_strategy=root_strategy,
        )
    ref = _arrays_from_motion(motion)
    result = _write_holomotion_npz(out_npz, motion_key, reference_dir, ref, ramp_summary)
    if out_sonic_dir is not None:
        _write_sonic_reference(out_sonic_dir, motion_key, ref, reference_dir, ramp_summary)
        result["output_sonic_reference_dir"] = str(out_sonic_dir)
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference-dir", type=Path, required=True)
    parser.add_argument("--motion-key")
    parser.add_argument("--out-npz", type=Path)
    parser.add_argument("--out-sonic-dir", type=Path)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--neutral-ramp", action="store_true")
    parser.add_argument("--transition-seconds", type=float, default=2.0)
    parser.add_argument(
        "--root-strategy",
        choices=["stationary", "grounded"],
        default="stationary",
        help="Root placement for neutral intro/outro. stationary matches HoloMotion built-in padding.",
    )
    args = parser.parse_args()

    reference_dir = args.reference_dir.resolve()
    motion_key = args.motion_key or reference_dir.name
    out_npz = args.out_npz.resolve() if args.out_npz else DEFAULT_OUTPUT_DIR / f"{motion_key}_holomotion.npz"
    result = convert_reference(
        reference_dir,
        out_npz,
        motion_key,
        neutral_ramp=args.neutral_ramp,
        transition_seconds=args.transition_seconds,
        root_strategy=args.root_strategy,
        out_sonic_dir=args.out_sonic_dir.resolve() if args.out_sonic_dir else None,
    )
    result["validation"] = validate_holomotion_npz.validate(out_npz)
    if args.manifest:
        args.manifest.parent.mkdir(parents=True, exist_ok=True)
        args.manifest.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
