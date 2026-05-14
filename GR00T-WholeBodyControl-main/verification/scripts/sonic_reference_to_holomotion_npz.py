#!/usr/bin/env python3
"""Convert SONIC CSV reference folders to HoloMotion NPZ references.

This is for SONIC-native reference motions that are already shipped as CSV
folders rather than cached GMR pickles.  It keeps the same verification standard
as the GMR path: no internal cutting, 50 Hz references, MuJoCo FK for the 30
HoloMotion bodies, and HoloMotion-style velocity fields.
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


def convert_reference(reference_dir: Path, out_npz: Path, motion_key: str) -> dict:
    joint_pos_sonic = _read_csv_matrix(reference_dir / "joint_pos.csv")
    root_pos = _read_csv_matrix(reference_dir / "body_pos.csv").reshape(len(joint_pos_sonic), -1, 3)[:, 0]
    root_quat_wxyz = _read_csv_matrix(reference_dir / "body_quat.csv").reshape(len(joint_pos_sonic), -1, 4)[:, 0]
    dof_pos_mujoco = joint_pos_sonic[:, MUJOCO_FROM_SONIC_JOINT]
    ref = motion_preprocess.build_reference_arrays(
        {
            "fps": SONIC_PLAYBACK_HZ,
            "root_pos": root_pos,
            "root_rot": motion_preprocess.quat_wxyz_to_xyzw(root_quat_wxyz),
            "dof_pos": dof_pos_mujoco,
        },
        model_xml=str(sonic_motion_pipeline.GMR_G1_XML),
        body_names=gmr_to_holomotion_npz.HOLO_BODY_NAMES,
        target_fps=SONIC_PLAYBACK_HZ,
    )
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
        "raw_motion_key": reference_dir.name,
        "motion_fps": SONIC_PLAYBACK_HZ,
        "source_motion_fps": SONIC_PLAYBACK_HZ,
        "target_motion_fps": SONIC_PLAYBACK_HZ,
        "num_frames": frames,
        "wallclock_len": float((frames - 1) / SONIC_PLAYBACK_HZ) if frames > 1 else 0.0,
        "num_dofs": 29,
        "num_bodies": len(gmr_to_holomotion_npz.HOLO_BODY_NAMES),
        "clip_length": frames,
        "valid_prefix_len": frames,
        "source_reference_dir": str(reference_dir),
        "neutral_ramp": False,
        "resampled_to_target_fps": ref.resampled_to_target_fps,
        "preprocess_semantics": "shared_sonic_csv_reference_v1_holomotion_fk_then_interpolate",
    }
    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out_npz, metadata=json.dumps(metadata), **arrays)
    return {
        "motion_key": motion_key,
        "source_reference_dir": str(reference_dir),
        "output_npz": str(out_npz),
        "frames": frames,
        "fps": SONIC_PLAYBACK_HZ,
        "arrays": {key: list(value.shape) for key, value in arrays.items()},
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference-dir", type=Path, required=True)
    parser.add_argument("--motion-key")
    parser.add_argument("--out-npz", type=Path)
    parser.add_argument("--manifest", type=Path)
    args = parser.parse_args()

    reference_dir = args.reference_dir.resolve()
    motion_key = args.motion_key or reference_dir.name
    out_npz = args.out_npz.resolve() if args.out_npz else DEFAULT_OUTPUT_DIR / f"{motion_key}_holomotion.npz"
    result = convert_reference(reference_dir, out_npz, motion_key)
    result["validation"] = validate_holomotion_npz.validate(out_npz)
    if args.manifest:
        args.manifest.parent.mkdir(parents=True, exist_ok=True)
        args.manifest.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
