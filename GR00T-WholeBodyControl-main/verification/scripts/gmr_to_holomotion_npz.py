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

import mujoco
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import make_motion_variant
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


def _finite_diff(values: np.ndarray, fps: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if len(values) <= 1:
        return np.zeros_like(values)
    return np.gradient(values, 1.0 / fps, axis=0, edge_order=1)


def _resample_linear(values: np.ndarray, source_fps: float, target_fps: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if len(values) <= 1 or abs(source_fps - target_fps) < 1e-9:
        return values.copy()
    duration_s = (len(values) - 1) / source_fps
    new_frames = int(round(duration_s * target_fps)) + 1
    old_t = np.arange(len(values), dtype=np.float64) / source_fps
    new_t = np.arange(new_frames, dtype=np.float64) / target_fps
    new_t[-1] = old_t[-1]
    flat = values.reshape(len(values), -1)
    out = np.empty((new_frames, flat.shape[1]), dtype=np.float64)
    for col in range(flat.shape[1]):
        out[:, col] = np.interp(new_t, old_t, flat[:, col])
    return out.reshape((new_frames,) + values.shape[1:])


def _resample_quat_xyzw(quat_xyzw: np.ndarray, source_fps: float, target_fps: float) -> np.ndarray:
    from scipy.spatial.transform import Rotation as R, Slerp

    quat_xyzw = np.asarray(quat_xyzw, dtype=np.float64)
    if len(quat_xyzw) <= 1 or abs(source_fps - target_fps) < 1e-9:
        return quat_xyzw.copy()
    duration_s = (len(quat_xyzw) - 1) / source_fps
    new_frames = int(round(duration_s * target_fps)) + 1
    old_t = np.arange(len(quat_xyzw), dtype=np.float64) / source_fps
    new_t = np.arange(new_frames, dtype=np.float64) / target_fps
    new_t[-1] = old_t[-1]
    q = quat_xyzw.copy()
    for i in range(1, len(q)):
        dots = np.sum(q[i - 1] * q[i], axis=-1)
        q[i, dots < 0.0] *= -1.0
    flat = q.reshape(len(q), -1, 4)
    out = np.empty((new_frames, flat.shape[1], 4), dtype=np.float64)
    for body in range(flat.shape[1]):
        out[:, body] = Slerp(old_t, R.from_quat(flat[:, body]))(new_t).as_quat()
    return out.reshape((new_frames,) + quat_xyzw.shape[1:])


def _resample_motion(motion: dict[str, Any], target_fps: float) -> tuple[dict[str, Any], float]:
    source_fps = float(motion["fps"])
    if abs(source_fps - target_fps) < 1e-9:
        return motion, source_fps
    out = dict(motion)
    out["root_pos"] = _resample_linear(np.asarray(motion["root_pos"]), source_fps, target_fps)
    out["root_rot"] = _resample_quat_xyzw(np.asarray(motion["root_rot"]), source_fps, target_fps)
    out["dof_pos"] = _resample_linear(np.asarray(motion["dof_pos"]), source_fps, target_fps)
    out["fps"] = float(target_fps)
    return out, source_fps


def _quat_xyzw_to_wxyz(q: np.ndarray) -> np.ndarray:
    return np.asarray(q)[..., [3, 0, 1, 2]]


def _quat_wxyz_to_xyzw(q: np.ndarray) -> np.ndarray:
    return np.asarray(q)[..., [1, 2, 3, 0]]


def _angular_velocity_xyzw(quat_xyzw: np.ndarray, fps: float) -> np.ndarray:
    from scipy.spatial.transform import Rotation as R

    quat_xyzw = np.asarray(quat_xyzw, dtype=np.float64).copy()
    if len(quat_xyzw) <= 1:
        return np.zeros((len(quat_xyzw),) + quat_xyzw.shape[1:-1] + (3,), dtype=np.float64)
    for i in range(1, len(quat_xyzw)):
        dots = np.sum(quat_xyzw[i - 1] * quat_xyzw[i], axis=-1)
        quat_xyzw[i, dots < 0.0] *= -1.0
    rots = R.from_quat(quat_xyzw.reshape(-1, 4)).as_matrix().reshape(
        *quat_xyzw.shape[:-1], 3, 3
    )
    out = np.zeros((*quat_xyzw.shape[:-1], 3), dtype=np.float64)
    dt = 1.0 / fps
    for i in range(len(quat_xyzw)):
        i0 = max(0, i - 1)
        i1 = min(len(quat_xyzw) - 1, i + 1)
        delta = R.from_matrix(rots[i1] @ np.swapaxes(rots[i0], -1, -2))
        out[i] = delta.as_rotvec() / ((i1 - i0) * dt)
    return out


def _motion_to_arrays(motion: dict[str, Any]) -> dict[str, np.ndarray]:
    fps = float(motion["fps"])
    root_pos = np.asarray(motion["root_pos"], dtype=np.float64)
    root_rot_xyzw = np.asarray(motion["root_rot"], dtype=np.float64)
    dof_pos = np.asarray(motion["dof_pos"], dtype=np.float64)

    model = mujoco.MjModel.from_xml_path(str(sonic.GMR_G1_XML))
    data = mujoco.MjData(model)
    body_ids = np.asarray([model.body(name).id for name in HOLO_BODY_NAMES], dtype=np.int32)
    body_pos = np.zeros((len(dof_pos), len(HOLO_BODY_NAMES), 3), dtype=np.float64)
    body_quat_xyzw = np.zeros((len(dof_pos), len(HOLO_BODY_NAMES), 4), dtype=np.float64)

    root_quat_wxyz = _quat_xyzw_to_wxyz(root_rot_xyzw)
    for i in range(len(dof_pos)):
        data.qpos[:3] = root_pos[i]
        data.qpos[3:7] = root_quat_wxyz[i]
        data.qpos[7 : 7 + dof_pos.shape[1]] = dof_pos[i]
        mujoco.mj_forward(model, data)
        body_pos[i] = data.xpos[body_ids]
        body_quat_xyzw[i] = _quat_wxyz_to_xyzw(data.xquat[body_ids])

    dof_vel = _finite_diff(dof_pos, fps)
    body_vel = _finite_diff(body_pos, fps)
    body_ang_vel = _angular_velocity_xyzw(body_quat_xyzw, fps)
    return {
        "ref_dof_pos": dof_pos.astype(np.float32),
        "ref_dof_vel": dof_vel.astype(np.float32),
        "ref_global_translation": body_pos.astype(np.float32),
        "ref_global_rotation_quat": body_quat_xyzw.astype(np.float32),
        "ref_global_velocity": body_vel.astype(np.float32),
        "ref_global_angular_velocity": body_ang_vel.astype(np.float32),
        "frame_flag": _frame_flags(len(dof_pos)),
    }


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
        )

    motion, source_fps = _resample_motion(motion, target_fps)
    arrays = _motion_to_arrays(motion)
    frames = int(arrays["ref_dof_pos"].shape[0])
    fps = float(motion["fps"])
    metadata = {
        "motion_key": motion_key,
        "raw_motion_key": source_gmr.stem,
        "motion_fps": fps,
        "source_motion_fps": source_fps,
        "target_motion_fps": float(target_fps),
        "num_frames": frames,
        "wallclock_len": float((frames - 1) / fps) if frames > 1 else 0.0,
        "num_dofs": int(arrays["ref_dof_pos"].shape[1]),
        "num_bodies": int(arrays["ref_global_translation"].shape[1]),
        "clip_length": frames,
        "valid_prefix_len": frames,
        "source_gmr": str(source_gmr),
        "neutral_ramp": bool(neutral_ramp),
        "resampled_to_target_fps": abs(source_fps - fps) > 1e-9,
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
        "source_fps": source_fps,
        "target_fps": float(target_fps),
        "neutral_ramp": bool(neutral_ramp),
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
        target_fps=args.target_fps,
        allow_raw_generated_dance=args.allow_raw_generated_dance,
    )
    if args.manifest:
        args.manifest.parent.mkdir(parents=True, exist_ok=True)
        args.manifest.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
