#!/usr/bin/env python3
"""Render side-by-side SONIC/HoloMotion replay videos from verification logs."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
from dataclasses import dataclass
from pathlib import Path

import cv2
import mujoco
import numpy as np

import sim_time_metrics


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


@dataclass
class Replay:
    label: str
    t: np.ndarray
    root: np.ndarray
    q: np.ndarray
    rmse: float
    falls: int
    resets: int
    sim_duration: float
    phase_duration: float
    timing_source: str


def _read_csv_dicts(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def _read_named(path: Path) -> np.ndarray:
    return np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8")


def _window_bounds(run_dir: Path) -> tuple[float | None, float | None, str]:
    window = sim_time_metrics.motion_window(run_dir)
    source = str(window.get("source", "unknown"))
    lowcmd_path = run_dir / "lowcmd.csv"
    if lowcmd_path.exists():
        lowcmd = _read_named(lowcmd_path)
        names = set(lowcmd.dtype.names or ())
        if (
            isinstance(window.get("wall_time_s_start"), float)
            and isinstance(window.get("wall_time_s_end"), float)
            and {"wall_time_s", "time_s"}.issubset(names)
        ):
            wall = np.asarray(lowcmd["wall_time_s"], dtype=float)
            sim = np.asarray(lowcmd["time_s"], dtype=float)
            start = float(np.interp(float(window["wall_time_s_start"]), wall, sim))
            end = float(np.interp(float(window["wall_time_s_end"]), wall, sim))
            return start, end, f"{source} + lowcmd.csv:wall_time_s"
        if isinstance(window.get("sim_time_s_start"), float) and isinstance(window.get("sim_time_s_end"), float):
            return float(window["sim_time_s_start"]), float(window["sim_time_s_end"]), source

    path = run_dir / "sequence_events.csv"
    if not path.exists():
        return None, None, source
    start = None
    end = None
    for row in _read_csv_dicts(path):
        if row.get("event") == "motion_playing_observed" and row.get("sim_time_s"):
            start = float(row["sim_time_s"])
        if row.get("event") == "motion_completed" and row.get("sim_time_s"):
            end = float(row["sim_time_s"])
    return start, end, "sequence_events.csv"


def _root_at(run_dir: Path, out_t_abs: np.ndarray) -> np.ndarray:
    root = _read_named(run_dir / "sim_root_qpos.csv")
    t = np.asarray(root["time_s"], dtype=float)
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
    ).astype(float)
    return _interp(t, qpos, out_t_abs)


def _lowcmd_window(run_dir: Path, start: float | None, end: float | None) -> tuple[np.ndarray, np.ndarray]:
    lowcmd = _read_named(run_dir / "lowcmd.csv")
    t = np.asarray(lowcmd["time_s"], dtype=float)
    q_all = np.column_stack([lowcmd[f"measured_q_{i}"] for i in range(29)]).astype(float)
    mask = np.ones(len(t), dtype=bool)
    if start is not None:
        mask &= t >= start
    if end is not None:
        mask &= t <= end
    if not mask.any():
        mask = (np.asarray(lowcmd["support_active"], dtype=int) == 0) & (
            np.asarray(lowcmd["cmd_received"], dtype=int) == 1
        )
    if not mask.any():
        mask = np.ones(len(t), dtype=bool)
    t_used = t[mask]
    q_used = q_all[mask]
    if start is not None and end is not None and len(t) > 1:
        interior = t_used[(t_used > start) & (t_used < end)]
        t_used = np.unique(np.concatenate([[start], interior, [end]])).astype(float)
        q_used = _interp(t, q_all, t_used)
    return t_used, q_used


def _sonic_phase_duration(run_dir: Path) -> tuple[float | None, str]:
    playing_path = run_dir / "csv" / "motion_playing.csv"
    q_path = run_dir / "csv" / "q.csv"
    if playing_path.exists() and q_path.exists():
        playing = _read_named(playing_path)
        q_log = _read_named(q_path)
        n = min(len(playing), len(q_log))
        mask = np.asarray(playing["playing_0"][:n], dtype=float) > 0.5
        if mask.any():
            t = np.asarray(q_log["time_ms"][:n], dtype=float) / 1000.0
            return float(t[mask][-1] - t[mask][0]), "csv/motion_playing.csv"
    return None, ""


def _holomotion_phase_duration(run_dir: Path) -> tuple[float | None, str]:
    log_path = run_dir / "holomotion_policy_log.csv"
    if not log_path.exists():
        return None, ""
    rows = [
        row
        for row in _read_csv_dicts(log_path)
        if int(row.get("policy_frame", "-1")) >= 0 and int(row.get("step_idx_input", "-1")) >= 0
    ]
    if len(rows) < 2:
        return None, ""
    meta_path = run_dir / "holomotion_policy_meta.json"
    policy_hz = 50.0
    if meta_path.exists():
        meta = json.loads(meta_path.read_text())
        policy_hz = float(meta.get("policy_hz", policy_hz))
    first = int(rows[0]["policy_frame"])
    last = int(rows[-1]["policy_frame"])
    return float((last - first) / policy_hz), "holomotion_policy_log.csv:policy_frame"


def _phase_duration(run_dir: Path, kind: str, fallback: float) -> tuple[float, str]:
    metrics_path = run_dir / "metrics_summary.json"
    if metrics_path.exists():
        metrics = json.loads(metrics_path.read_text())
        timing = metrics.get("timing_alignment") or {}
        phase_duration = timing.get("phase_duration_s")
        if isinstance(phase_duration, (int, float)) and phase_duration > 0.0:
            return float(phase_duration), "metrics_summary.json:timing_alignment.phase_duration_s"
    if kind == "sonic":
        duration, source = _sonic_phase_duration(run_dir)
    elif kind == "holomotion":
        duration, source = _holomotion_phase_duration(run_dir)
    else:
        raise ValueError(f"unknown kind: {kind}")
    if duration is None or duration <= 0.0:
        return fallback, "lowcmd.csv:sim_time_fallback"
    return duration, source


def _metrics(run_dir: Path) -> tuple[float, int, int]:
    metrics = json.loads((run_dir / "metrics_summary.json").read_text())
    analysis = json.loads((run_dir / "analysis_summary.json").read_text())
    sim = analysis.get("sim_root", analysis)
    return (
        float(metrics["joint_rmse_mean_rad"]),
        int(sim.get("fall_warning_count", 0)),
        int(sim.get("time_reset_count", 0)),
    )


def load_replay(run_dir: Path, kind: str, label: str) -> Replay:
    start, end, window_source = _window_bounds(run_dir)
    sim_t_abs, q = _lowcmd_window(run_dir, start, end)
    sim_duration = float(sim_t_abs[-1] - sim_t_abs[0]) if len(sim_t_abs) > 1 else 0.0
    phase_duration, timing_source = _phase_duration(run_dir, kind, sim_duration)
    t = sim_t_abs - sim_t_abs[0] if sim_duration > 0.0 else np.zeros(len(sim_t_abs), dtype=float)
    root = _root_at(run_dir, sim_t_abs)
    rmse, falls, resets = _metrics(run_dir)
    return Replay(
        label=label,
        t=t,
        root=root,
        q=q,
        rmse=rmse,
        falls=falls,
        resets=resets,
        sim_duration=sim_duration,
        phase_duration=phase_duration,
        timing_source=f"{timing_source}; window={window_source}",
    )


def _interp(src_t: np.ndarray, src_v: np.ndarray, out_t: np.ndarray) -> np.ndarray:
    if len(src_t) == 1:
        return np.repeat(src_v[:1], len(out_t), axis=0)
    out = [np.interp(out_t, src_t, src_v[:, i]) for i in range(src_v.shape[1])]
    return np.column_stack(out)


def _frame_at(replay: Replay, t: float) -> tuple[np.ndarray, np.ndarray]:
    return _interp(replay.t, replay.root, np.asarray([t]))[0], _interp(replay.t, replay.q, np.asarray([t]))[0]


def _shorten(text: str, max_chars: int = 38) -> str:
    if len(text) <= max_chars:
        return text
    return text[: max_chars - 3] + "..."


def _put_label(img: np.ndarray, lines: list[str]) -> None:
    y = 26
    for line in lines:
        line = _shorten(line)
        cv2.putText(img, line, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (20, 20, 20), 2, cv2.LINE_AA)
        cv2.putText(img, line, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (245, 245, 245), 1, cv2.LINE_AA)
        y += 21


def _open_h264_writer(output: Path, fps: float, width: int, height: int) -> subprocess.Popen:
    cmd = [
        "ffmpeg",
        "-y",
        "-hide_banner",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "bgr24",
        "-s:v",
        f"{width}x{height}",
        "-r",
        f"{fps:.6f}",
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-preset",
        "medium",
        "-crf",
        "18",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(output),
    ]
    try:
        return subprocess.Popen(cmd, stdin=subprocess.PIPE)
    except FileNotFoundError as exc:
        raise RuntimeError("ffmpeg is required to render playable H.264 MP4 comparison videos") from exc


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sonic-run", type=Path, required=True)
    parser.add_argument("--holomotion-run", type=Path, required=True)
    parser.add_argument("--motion-name", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--frame-output", type=Path)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--max-seconds", type=float, default=12.0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--scene", type=Path)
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
    sonic = load_replay(args.sonic_run, "sonic", "SONIC")
    holo = load_replay(args.holomotion_run, "holomotion", "HoloMotion")
    duration = min(float(sonic.t[-1]), float(holo.t[-1]))
    if args.max_seconds > 0:
        duration = min(duration, args.max_seconds)
    frame_count = max(2, int(duration * args.fps))
    times = np.linspace(0.0, duration, frame_count)

    model = mujoco.MjModel.from_xml_path(str(scene))
    joint_adrs = []
    for name in BODY_JOINT_NAMES:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise RuntimeError(f"missing joint in scene: {name}")
        joint_adrs.append(int(model.jnt_qposadr[jid]))

    renderers = [mujoco.Renderer(model, height=args.height, width=args.width) for _ in range(2)]
    datas = [mujoco.MjData(model), mujoco.MjData(model)]
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.azimuth = 135
    camera.elevation = -18
    camera.distance = 3.0
    option = mujoco.MjvOption()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    frame_out = args.frame_output or args.output.with_name(args.output.stem + "_frame.png")
    timing_out = args.output.with_name(args.output.stem + "_timing.json")
    timing_out.write_text(
        json.dumps(
            {
                "motion_name": args.motion_name,
                "render_timebase": "mujoco_sim_time_seconds",
                "sonic": {
                    "run": str(args.sonic_run),
                    "timing_source": sonic.timing_source,
                    "sim_duration_s": sonic.sim_duration,
                    "phase_duration_s": sonic.phase_duration,
                    "phase_to_sim_ratio": sonic.phase_duration / sonic.sim_duration
                    if sonic.sim_duration > 0
                    else 1.0,
                    "duration_error_sim_minus_phase_s": sonic.sim_duration - sonic.phase_duration,
                },
                "holomotion": {
                    "run": str(args.holomotion_run),
                    "timing_source": holo.timing_source,
                    "sim_duration_s": holo.sim_duration,
                    "phase_duration_s": holo.phase_duration,
                    "phase_to_sim_ratio": holo.phase_duration / holo.sim_duration
                    if holo.sim_duration > 0
                    else 1.0,
                    "duration_error_sim_minus_phase_s": holo.sim_duration - holo.phase_duration,
                },
                "render_duration_s": duration,
            },
            indent=2,
        )
        + "\n"
    )
    writer = _open_h264_writer(args.output, args.fps, args.width * 2, args.height)
    if writer.stdin is None:
        raise RuntimeError(f"failed to open ffmpeg video writer: {args.output}")

    for frame_idx, t in enumerate(times):
        panels = []
        for replay, renderer, data in zip([sonic, holo], renderers, datas):
            root, q = _frame_at(replay, float(t))
            data.qpos[:] = 0.0
            data.qpos[:7] = root
            for adr, value in zip(joint_adrs, q):
                data.qpos[adr] = value
            data.qvel[:] = 0.0
            mujoco.mj_forward(model, data)
            camera.lookat[:] = [root[0], root[1], max(0.55, root[2] - 0.05)]
            renderer.update_scene(data, camera=camera, scene_option=option)
            bgr = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
            _put_label(
                bgr,
                [
                    f"{replay.label} | {args.motion_name}",
                    f"RMSE {replay.rmse:.4f} rad | falls {replay.falls} | resets {replay.resets}",
                    f"sim={t:.2f}s",
                ],
            )
            panels.append(bgr)
        frame = np.concatenate(panels, axis=1)
        writer.stdin.write(frame.tobytes())
        if frame_idx == frame_count // 2:
            cv2.imwrite(str(frame_out), frame)
    writer.stdin.close()
    rc = writer.wait()
    if rc != 0:
        raise RuntimeError(f"ffmpeg exited with status {rc} while writing {args.output}")
    for renderer in renderers:
        renderer.close()
    print(args.output)
    print(frame_out)
    print(timing_out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
