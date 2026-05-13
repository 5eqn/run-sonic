#!/usr/bin/env python3
"""Create a sanitized SONIC reference-motion directory.

This is a verification/pipeline-side helper. It does not modify deploy or
controller code. The output is a new reference clip directory that can be
selected by the stock deploy binary.
"""

from __future__ import annotations

import argparse
import csv
import re
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp


REPO_ROOT = Path(__file__).resolve().parents[3]
SONIC_ROOT = REPO_ROOT / "GR00T-WholeBodyControl-main"
SONIC_G1_XML = SONIC_ROOT / "gear_sonic_deploy" / "g1" / "g1_29dof.xml"
GMR_G1_XML = REPO_ROOT / "external_GMR" / "assets" / "unitree_g1" / "g1_mocap_29dof.xml"
BODY_INDEXES = np.array([0, 4, 10, 18, 5, 11, 19, 9, 16, 22, 28, 17, 23, 29], dtype=np.int64)


def sonic_body_names() -> list[str]:
    text = SONIC_G1_XML.read_text()
    names = re.findall(r'<body[^>]*name="([^"]+)"', text)
    return [names[i] for i in BODY_INDEXES]


def read_csv_matrix(path: Path) -> tuple[list[str], np.ndarray]:
    with path.open(newline="") as f:
        reader = csv.reader(f)
        headers = next(reader)
        rows = [[float(v) for v in row] for row in reader]
    return headers, np.asarray(rows, dtype=np.float64)


def write_csv_matrix(path: Path, headers: list[str], values: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(headers)
        writer.writerows([[f"{float(v):.6f}" for v in row] for row in values])


def resample_linear(values: np.ndarray, new_frames: int) -> np.ndarray:
    if new_frames == len(values):
        return values.copy()
    old_t = np.arange(len(values), dtype=np.float64)
    new_t = np.linspace(0.0, float(len(values) - 1), new_frames)
    out = np.empty((new_frames, values.shape[1]), dtype=np.float64)
    for col in range(values.shape[1]):
        out[:, col] = np.interp(new_t, old_t, values[:, col])
    return out


def resample_quat_wxyz(flat_quat: np.ndarray, new_frames: int) -> np.ndarray:
    if new_frames == len(flat_quat):
        out = flat_quat.copy()
    else:
        bodies = flat_quat.shape[1] // 4
        old_t = np.arange(len(flat_quat), dtype=np.float64)
        new_t = np.linspace(0.0, float(len(flat_quat) - 1), new_frames)
        out = np.empty((new_frames, bodies * 4), dtype=np.float64)
        for body in range(bodies):
            q_wxyz = flat_quat[:, body * 4 : (body + 1) * 4].copy()
            for i in range(1, len(q_wxyz)):
                if np.dot(q_wxyz[i - 1], q_wxyz[i]) < 0.0:
                    q_wxyz[i] *= -1.0
            rots = R.from_quat(q_wxyz[:, [1, 2, 3, 0]])
            interp = Slerp(old_t, rots)(new_t).as_quat()[:, [3, 0, 1, 2]]
            out[:, body * 4 : (body + 1) * 4] = interp
    norm = np.linalg.norm(out.reshape(len(out), -1, 4), axis=2, keepdims=True)
    norm[norm <= 1e-12] = 1.0
    return (out.reshape(len(out), -1, 4) / norm).reshape(out.shape)


def moving_average(values: np.ndarray, window: int) -> np.ndarray:
    if window <= 1:
        return values
    if window % 2 == 0:
        raise ValueError("--joint-smooth-window must be odd")
    pad = window // 2
    padded = np.pad(values, ((pad, pad), (0, 0)), mode="edge")
    kernel = np.ones(window, dtype=np.float64) / float(window)
    out = np.empty_like(values)
    for col in range(values.shape[1]):
        out[:, col] = np.convolve(padded[:, col], kernel, mode="valid")
    return out


def finite_diff(values: np.ndarray, fps: float) -> np.ndarray:
    # Preserve the motion-data convention used by the pipeline CSVs.
    if len(values) <= 1:
        return np.zeros_like(values)
    return np.gradient(values, 1.0 / fps, axis=0, edge_order=1)


def angular_velocity_wxyz(quat_wxyz: np.ndarray, fps: float) -> np.ndarray:
    frames, bodies, _ = quat_wxyz.shape
    quat_xyzw = quat_wxyz[..., [1, 2, 3, 0]].copy()
    for i in range(1, frames):
        dots = np.sum(quat_xyzw[i - 1] * quat_xyzw[i], axis=-1)
        quat_xyzw[i, dots < 0.0] *= -1.0
    rots = R.from_quat(quat_xyzw.reshape(-1, 4)).as_matrix().reshape(frames, bodies, 3, 3)
    ang = np.zeros((frames, bodies, 3), dtype=np.float64)
    dt = 1.0 / fps
    for i in range(frames):
        i0 = max(0, i - 1)
        i1 = min(frames - 1, i + 1)
        if i0 == i1:
            continue
        delta = R.from_matrix(rots[i1] @ np.swapaxes(rots[i0], -1, -2))
        ang[i] = delta.as_rotvec() / ((i1 - i0) * dt)
    return ang


def recompute_body_kinematics(
    root_pos: np.ndarray,
    root_quat_wxyz: np.ndarray,
    joint_pos: np.ndarray,
    xml_path: Path,
) -> tuple[np.ndarray, np.ndarray]:
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    body_ids = np.array([model.body(name).id for name in sonic_body_names()], dtype=np.int32)
    body_pos = np.zeros((len(joint_pos), len(BODY_INDEXES), 3), dtype=np.float64)
    body_quat = np.zeros((len(joint_pos), len(BODY_INDEXES), 4), dtype=np.float64)
    for i in range(len(joint_pos)):
        data.qpos[:3] = root_pos[i]
        data.qpos[3:7] = root_quat_wxyz[i]
        data.qpos[7 : 7 + joint_pos.shape[1]] = joint_pos[i]
        mujoco.mj_forward(model, data)
        body_pos[i] = data.xpos[body_ids]
        body_quat[i] = data.xquat[body_ids]
    return body_pos, body_quat


def copy_text_with_note(src: Path, dst: Path, note: str) -> None:
    text = src.read_text() if src.exists() else ""
    dst.write_text(text.rstrip() + "\n\nSanitizer note:\n" + note + "\n")


def sanitize(args: argparse.Namespace) -> None:
    source = args.source
    output = args.output
    joint_headers, joint_pos = read_csv_matrix(source / "joint_pos.csv")
    _, body_pos = read_csv_matrix(source / "body_pos.csv")
    _, body_quat = read_csv_matrix(source / "body_quat.csv")
    frames = len(joint_pos)
    new_frames = int(round(frames * args.time_scale))
    if new_frames < 2:
        raise ValueError("sanitized clip must have at least two frames")

    joint_pos = resample_linear(joint_pos, new_frames)
    body_pos = resample_linear(body_pos, new_frames)
    body_quat = resample_quat_wxyz(body_quat, new_frames)

    if args.joint_smooth_window > 1:
        joint_pos = moving_average(joint_pos, args.joint_smooth_window)

    if args.joint_scale != 1.0:
        if args.joint_scale_anchor == "first":
            anchor = joint_pos[0:1]
        else:
            anchor = np.zeros((1, joint_pos.shape[1]), dtype=np.float64)
        joint_pos = anchor + (joint_pos - anchor) * args.joint_scale

    body_quat_3d = body_quat.reshape(new_frames, -1, 4)
    body_pos_3d = body_pos.reshape(new_frames, -1, 3)
    if args.recompute_body_kinematics or args.joint_scale != 1.0:
        body_pos_3d, body_quat_3d = recompute_body_kinematics(
            body_pos_3d[:, 0, :],
            body_quat_3d[:, 0, :],
            joint_pos,
            args.kinematic_xml,
        )

    if args.root_xy == "freeze":
        root_xy = body_pos_3d[:, 0, 0:2].copy()
        delta_xy = root_xy - root_xy[0]
        body_pos_3d[:, :, 0] -= delta_xy[:, 0:1]
        body_pos_3d[:, :, 1] -= delta_xy[:, 1:2]
    elif args.root_xy == "scale":
        root_xy = body_pos_3d[:, 0, 0:2].copy()
        delta_xy = (root_xy - root_xy[0]) * args.root_xy_scale
        correction = (root_xy - root_xy[0]) - delta_xy
        body_pos_3d[:, :, 0] -= correction[:, 0:1]
        body_pos_3d[:, :, 1] -= correction[:, 1:2]

    if args.root_z == "scale":
        root_z = body_pos_3d[:, 0, 2].copy()
        scaled_delta = (root_z - root_z[0]) * args.root_z_scale
        correction = (root_z - root_z[0]) - scaled_delta
        body_pos_3d[:, :, 2] -= correction[:, None]
    if args.root_z_offset != 0.0:
        body_pos_3d[:, :, 2] += args.root_z_offset
    if args.root_height_target is not None:
        body_pos_3d[:, :, 2] += args.root_height_target - body_pos_3d[0, 0, 2]

    body_pos = body_pos_3d.reshape(new_frames, -1)
    body_quat = body_quat_3d.reshape(new_frames, -1)
    joint_vel = finite_diff(joint_pos, args.velocity_hz)
    body_lin_vel = finite_diff(body_pos_3d, args.velocity_hz).reshape(new_frames, -1)
    body_ang_vel = angular_velocity_wxyz(body_quat_3d, args.velocity_hz).reshape(new_frames, -1)

    write_csv_matrix(output / "joint_pos.csv", joint_headers, joint_pos)
    write_csv_matrix(output / "joint_vel.csv", [f"joint_vel_{i}" for i in range(joint_vel.shape[1])], joint_vel)
    write_csv_matrix(output / "body_pos.csv", [f"body_{i//3}_{'xyz'[i%3]}" for i in range(body_pos.shape[1])], body_pos)
    write_csv_matrix(output / "body_quat.csv", [f"body_{i//4}_{'wxyz'[i%4]}" for i in range(body_quat.shape[1])], body_quat)
    write_csv_matrix(output / "body_lin_vel.csv", [f"body_{i//3}_vel_{'xyz'[i%3]}" for i in range(body_lin_vel.shape[1])], body_lin_vel)
    write_csv_matrix(output / "body_ang_vel.csv", [f"body_{i//3}_angvel_{'xyz'[i%3]}" for i in range(body_ang_vel.shape[1])], body_ang_vel)

    note = (
        f"source: {source}\n"
        f"time_scale: {args.time_scale}\n"
        f"root_xy: {args.root_xy}\n"
        f"root_xy_scale: {args.root_xy_scale}\n"
        f"root_z: {args.root_z}\n"
        f"root_z_scale: {args.root_z_scale}\n"
        f"root_z_offset: {args.root_z_offset}\n"
        f"root_height_target: {args.root_height_target}\n"
        f"joint_scale: {args.joint_scale}\n"
        f"joint_scale_anchor: {args.joint_scale_anchor}\n"
        f"joint_smooth_window: {args.joint_smooth_window}\n"
        f"velocity_hz: {args.velocity_hz}\n"
        f"recompute_body_kinematics: {args.recompute_body_kinematics or args.joint_scale != 1.0}\n"
        f"frames: {frames} -> {new_frames}"
    )
    copy_text_with_note(source / "metadata.txt", output / "metadata.txt", note)
    copy_text_with_note(source / "info.txt", output / "info.txt", note)
    print(note)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--time-scale", type=float, default=1.0)
    parser.add_argument("--root-xy", choices=["keep", "freeze", "scale"], default="keep")
    parser.add_argument("--root-xy-scale", type=float, default=1.0)
    parser.add_argument("--root-z", choices=["keep", "scale"], default="keep")
    parser.add_argument("--root-z-scale", type=float, default=1.0)
    parser.add_argument("--root-z-offset", type=float, default=0.0)
    parser.add_argument("--root-height-target", type=float, default=None)
    parser.add_argument("--joint-scale", type=float, default=1.0)
    parser.add_argument("--joint-scale-anchor", choices=["first", "zero"], default="first")
    parser.add_argument("--joint-smooth-window", type=int, default=1)
    parser.add_argument("--velocity-hz", type=float, default=50.0)
    parser.add_argument("--source-fps", type=float, default=30.0, help="Deprecated; kept for old command compatibility")
    parser.add_argument("--recompute-body-kinematics", action="store_true")
    parser.add_argument("--kinematic-xml", type=Path, default=GMR_G1_XML)
    args = parser.parse_args()
    sanitize(args)


if __name__ == "__main__":
    main()
