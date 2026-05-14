#!/usr/bin/env python3
"""Shared GMR reference preprocessing for SONIC and HoloMotion verification.

The comparison scripts intentionally keep clip selection outside this module.
This module consumes one complete GMR motion and applies the common reference
semantics used by both exporters: optional 2s neutral intro/outro, source-rate
MuJoCo FK, HoloMotion-style velocity derivation, then tensor interpolation to
the target policy/playback rate.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation as R, Slerp


@dataclass(frozen=True)
class ReferenceArrays:
    fps: float
    source_fps: float
    source_frames: int
    frames: int
    root_pos: np.ndarray
    root_rot_xyzw: np.ndarray
    root_rot_wxyz: np.ndarray
    dof_pos: np.ndarray
    dof_vel: np.ndarray
    body_pos: np.ndarray
    body_quat_xyzw: np.ndarray
    body_quat_wxyz: np.ndarray
    body_lin_vel: np.ndarray
    body_ang_vel: np.ndarray
    resampled_to_target_fps: bool


def quat_xyzw_to_wxyz(q: np.ndarray) -> np.ndarray:
    return np.asarray(q)[..., [3, 0, 1, 2]]


def quat_wxyz_to_xyzw(q: np.ndarray) -> np.ndarray:
    return np.asarray(q)[..., [1, 2, 3, 0]]


def _interp_linear_frames(values: np.ndarray, target_frames: int, source_fps: float, target_fps: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if len(values) == target_frames and abs(source_fps - target_fps) < 1e-9:
        return values.copy()
    if len(values) <= 1:
        return np.repeat(values, target_frames, axis=0)
    old_t = np.arange(len(values), dtype=np.float64) / source_fps
    new_t = np.arange(target_frames, dtype=np.float64) / target_fps
    new_t[-1] = old_t[-1]
    flat = values.reshape(len(values), -1)
    out = np.empty((target_frames, flat.shape[1]), dtype=np.float64)
    for col in range(flat.shape[1]):
        out[:, col] = np.interp(new_t, old_t, flat[:, col])
    return out.reshape((target_frames,) + values.shape[1:])


def _interp_quat_frames(quat_xyzw: np.ndarray, target_frames: int, source_fps: float, target_fps: float) -> np.ndarray:
    quat_xyzw = np.asarray(quat_xyzw, dtype=np.float64)
    if len(quat_xyzw) == target_frames and abs(source_fps - target_fps) < 1e-9:
        return quat_xyzw.copy()
    if len(quat_xyzw) <= 1:
        return np.repeat(quat_xyzw, target_frames, axis=0)
    old_t = np.arange(len(quat_xyzw), dtype=np.float64) / source_fps
    new_t = np.arange(target_frames, dtype=np.float64) / target_fps
    new_t[-1] = old_t[-1]
    q = quat_xyzw.copy()
    for i in range(1, len(q)):
        dots = np.sum(q[i - 1] * q[i], axis=-1)
        q[i, dots < 0.0] *= -1.0
    flat = q.reshape(len(q), -1, 4)
    out = np.empty((target_frames, flat.shape[1], 4), dtype=np.float64)
    for item in range(flat.shape[1]):
        out[:, item] = Slerp(old_t, R.from_quat(flat[:, item]))(new_t).as_quat()
    return out.reshape((target_frames,) + quat_xyzw.shape[1:])


def _target_frame_count(source_frames: int, source_fps: float, target_fps: float) -> int:
    if source_frames <= 1:
        return source_frames
    wallclock_len = (source_frames - 1) / source_fps
    # Match HoloMotion fast_interpolate_motion: int(wallclock_len * target_fps) + 1.
    return int(wallclock_len * target_fps) + 1


def _holo_linear_velocity(values: np.ndarray, fps: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if len(values) <= 1:
        return np.zeros_like(values)
    vel = np.gradient(values, axis=0) / (1.0 / fps)
    return gaussian_filter1d(vel, 2, axis=0, mode="nearest")


def _holo_dof_velocity(dof_pos: np.ndarray, fps: float) -> np.ndarray:
    dof_pos = np.asarray(dof_pos, dtype=np.float64)
    if len(dof_pos) <= 1:
        return np.zeros_like(dof_pos)
    diff = (dof_pos[1:] - dof_pos[:-1]) / (1.0 / fps)
    pad = diff[-2:-1] if len(diff) >= 2 else diff[-1:]
    return np.concatenate([diff, pad], axis=0)


def _holo_angular_velocity_xyzw(quat_xyzw: np.ndarray, fps: float) -> np.ndarray:
    quat_xyzw = np.asarray(quat_xyzw, dtype=np.float64).copy()
    out = np.zeros((*quat_xyzw.shape[:-1], 3), dtype=np.float64)
    if len(quat_xyzw) <= 1:
        return out
    for i in range(1, len(quat_xyzw)):
        dots = np.sum(quat_xyzw[i - 1] * quat_xyzw[i], axis=-1)
        quat_xyzw[i, dots < 0.0] *= -1.0
    q_next = R.from_quat(quat_xyzw[1:].reshape(-1, 4))
    q_prev_inv = R.from_quat(quat_xyzw[:-1].reshape(-1, 4)).inv()
    rotvec = (q_next * q_prev_inv).as_rotvec().reshape(quat_xyzw.shape[0] - 1, *quat_xyzw.shape[1:-1], 3)
    out[:-1] = rotvec / (1.0 / fps)
    return gaussian_filter1d(out, 2, axis=0, mode="nearest")


def build_reference_arrays(
    motion: dict[str, Any],
    *,
    model_xml: str,
    body_names: list[str],
    target_fps: float,
) -> ReferenceArrays:
    source_fps = float(motion["fps"])
    root_pos_src = np.asarray(motion["root_pos"], dtype=np.float64)
    root_rot_xyzw_src = np.asarray(motion["root_rot"], dtype=np.float64)
    dof_pos_src = np.asarray(motion["dof_pos"], dtype=np.float64)
    source_frames = int(len(dof_pos_src))

    model = mujoco.MjModel.from_xml_path(str(model_xml))
    data = mujoco.MjData(model)
    body_ids = np.asarray([model.body(name).id for name in body_names], dtype=np.int32)
    body_pos_src = np.zeros((source_frames, len(body_names), 3), dtype=np.float64)
    body_quat_wxyz_src = np.zeros((source_frames, len(body_names), 4), dtype=np.float64)
    root_rot_wxyz_src = quat_xyzw_to_wxyz(root_rot_xyzw_src)
    for i in range(source_frames):
        data.qpos[:3] = root_pos_src[i]
        data.qpos[3:7] = root_rot_wxyz_src[i]
        data.qpos[7 : 7 + dof_pos_src.shape[1]] = dof_pos_src[i]
        mujoco.mj_forward(model, data)
        body_pos_src[i] = data.xpos[body_ids]
        body_quat_wxyz_src[i] = data.xquat[body_ids]
    body_quat_xyzw_src = quat_wxyz_to_xyzw(body_quat_wxyz_src)

    dof_vel_src = _holo_dof_velocity(dof_pos_src, source_fps)
    body_lin_vel_src = _holo_linear_velocity(body_pos_src, source_fps)
    body_ang_vel_src = _holo_angular_velocity_xyzw(body_quat_xyzw_src, source_fps)

    target_frames = _target_frame_count(source_frames, source_fps, target_fps)
    resampled = target_frames != source_frames or abs(source_fps - target_fps) > 1e-9
    root_pos = _interp_linear_frames(root_pos_src, target_frames, source_fps, target_fps)
    root_rot_xyzw = _interp_quat_frames(root_rot_xyzw_src, target_frames, source_fps, target_fps)
    dof_pos = _interp_linear_frames(dof_pos_src, target_frames, source_fps, target_fps)
    dof_vel = _interp_linear_frames(dof_vel_src, target_frames, source_fps, target_fps)
    body_pos = _interp_linear_frames(body_pos_src, target_frames, source_fps, target_fps)
    body_quat_xyzw = _interp_quat_frames(body_quat_xyzw_src, target_frames, source_fps, target_fps)
    body_lin_vel = _interp_linear_frames(body_lin_vel_src, target_frames, source_fps, target_fps)
    body_ang_vel = _interp_linear_frames(body_ang_vel_src, target_frames, source_fps, target_fps)

    return ReferenceArrays(
        fps=float(target_fps),
        source_fps=source_fps,
        source_frames=source_frames,
        frames=int(target_frames),
        root_pos=root_pos,
        root_rot_xyzw=root_rot_xyzw,
        root_rot_wxyz=quat_xyzw_to_wxyz(root_rot_xyzw),
        dof_pos=dof_pos,
        dof_vel=dof_vel,
        body_pos=body_pos,
        body_quat_xyzw=body_quat_xyzw,
        body_quat_wxyz=quat_xyzw_to_wxyz(body_quat_xyzw),
        body_lin_vel=body_lin_vel,
        body_ang_vel=body_ang_vel,
        resampled_to_target_fps=bool(resampled),
    )
