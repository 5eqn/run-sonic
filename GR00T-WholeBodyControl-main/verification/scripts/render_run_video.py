#!/usr/bin/env python3
"""Render an MP4 replay from verification CSV logs."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import cv2
import mujoco
import numpy as np


BODY_JOINT_NAMES = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]


def read_named(path: Path) -> np.ndarray:
    return np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8")


def read_motion_names(path: Path) -> list[str]:
    with path.open(newline="") as f:
        return [row["motion_name"] for row in csv.DictReader(f)]


def active_joint_rows(run_dir: Path, mode: str) -> tuple[np.ndarray, np.ndarray]:
    q_log = read_named(run_dir / "csv" / "q.csv")
    q = np.column_stack([q_log[f"q_{i}"] for i in range(29)]).astype(float)
    t = np.asarray(q_log["time_ms"], dtype=float) / 1000.0
    mask = np.ones(len(q), dtype=bool)
    if mode == "motion":
        playing_path = run_dir / "csv" / "motion_playing.csv"
        if playing_path.exists():
            playing = read_named(playing_path)
            n = min(len(mask), len(playing))
            mask[:n] = np.asarray(playing["playing_0"][:n], dtype=float) > 0.5
            mask[n:] = False
    else:
        names_path = run_dir / "csv" / "motion_name.csv"
        if names_path.exists():
            names = read_motion_names(names_path)
            n = min(len(mask), len(names))
            mask[:n] = np.asarray([name == "planner_motion" for name in names[:n]], dtype=bool)
            mask[n:] = False
    if not mask.any():
        mask[:] = True
    return t[mask] - t[mask][0], q[mask]


def active_root_rows(run_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    root = read_named(run_dir / "sim_root_qpos.csv")
    support = np.asarray(root["support_active"], dtype=int)
    cmd = np.asarray(root["cmd_received"], dtype=int)
    mask = (support == 0) & (cmd == 1)
    if not mask.any():
        mask = np.ones(len(root), dtype=bool)
    t = np.asarray(root["time_s"], dtype=float)[mask]
    qpos = np.column_stack(
        [
            root["root_x"],
            root["root_y"],
            root["root_z"],
            root["root_qw"],
            root["root_qx"],
            root["root_qy"],
            root["root_qz"],
        ]
    ).astype(float)[mask]
    return t - t[0], qpos


def interp_rows(src_t: np.ndarray, src_v: np.ndarray, out_t: np.ndarray) -> np.ndarray:
    if len(src_t) == 1:
        return np.repeat(src_v[:1], len(out_t), axis=0)
    cols = [np.interp(out_t, src_t, src_v[:, i]) for i in range(src_v.shape[1])]
    return np.column_stack(cols)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--mode", choices=["motion", "velocity"], required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--frame-output", type=Path)
    parser.add_argument(
        "--scene",
        type=Path,
        help="MJCF scene to render; defaults to the SONIC bundled G1 43-DOF scene",
    )
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--max-seconds", type=float, default=0.0)
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[2]
    scene = args.scene or (
        repo_root
        / "gear_sonic"
        / "data"
        / "robot_model"
        / "model_data"
        / "g1"
        / "scene_43dof.xml"
    )
    out = args.output or args.run_dir / f"{args.mode}_tracking.mp4"
    frame_out = args.frame_output or args.run_dir / f"{args.mode}_tracking_frame.png"
    out.parent.mkdir(parents=True, exist_ok=True)

    root_t, root_q = active_root_rows(args.run_dir)
    joint_t, joints = active_joint_rows(args.run_dir, args.mode)
    duration = min(float(root_t[-1]), float(joint_t[-1]))
    if args.max_seconds > 0:
        duration = min(duration, args.max_seconds)
    frame_count = max(2, int(duration * args.fps))
    out_t = np.linspace(0.0, duration, frame_count)
    root_frames = interp_rows(root_t, root_q, out_t)
    joint_frames = interp_rows(
        joint_t,
        joints,
        out_t / max(duration, 1e-6) * max(float(joint_t[-1]), 1e-6),
    )

    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    joint_adrs = []
    for name in BODY_JOINT_NAMES:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise RuntimeError(f"missing joint in scene: {name}")
        joint_adrs.append(int(model.jnt_qposadr[jid]))

    renderer = mujoco.Renderer(model, height=args.height, width=args.width)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.azimuth = 135
    camera.elevation = -18
    camera.distance = 3.0
    option = mujoco.MjvOption()
    writer = cv2.VideoWriter(
        str(out),
        cv2.VideoWriter_fourcc(*"mp4v"),
        args.fps,
        (args.width, args.height),
    )
    if not writer.isOpened():
        raise RuntimeError(f"failed to open video writer: {out}")

    middle_frame = frame_count // 2
    for i, (root, q) in enumerate(zip(root_frames, joint_frames)):
        data.qpos[:7] = root
        for adr, value in zip(joint_adrs, q):
            data.qpos[adr] = value
        data.qvel[:] = 0.0
        mujoco.mj_forward(model, data)
        camera.lookat[:] = [root[0], root[1], max(0.55, root[2] - 0.05)]
        camera.distance = 3.0 if args.mode == "motion" else 4.0
        renderer.update_scene(data, camera=camera, scene_option=option)
        rgb = renderer.render()
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        label = f"{args.mode} replay | t={out_t[i]:.2f}s | run={args.run_dir.name}"
        cv2.putText(bgr, label, (28, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (20, 20, 20), 3, cv2.LINE_AA)
        cv2.putText(bgr, label, (28, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (245, 245, 245), 1, cv2.LINE_AA)
        writer.write(bgr)
        if i == middle_frame:
            cv2.imwrite(str(frame_out), bgr)
    writer.release()
    print(out)
    print(frame_out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
