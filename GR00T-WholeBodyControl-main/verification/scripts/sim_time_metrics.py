#!/usr/bin/env python3
"""Shared sim-time motion-tracking metrics for verification artifacts."""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np


def read_csv_dicts(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def motion_window(run_dir: Path) -> dict[str, float | bool]:
    holomotion_policy = run_dir / "holomotion_policy_log.csv"
    if holomotion_policy.exists():
        rows = [
            row
            for row in read_csv_dicts(holomotion_policy)
            if int(row.get("step_idx_input", "-1")) >= 0
        ]
        if len(rows) >= 2:
            first = rows[0]
            last = rows[-1]
            return {
                "present": True,
                "source": "holomotion_policy_log.csv",
                "wall_time_s_start": float(first["wall_time_s"]),
                "wall_time_s_end": float(last["wall_time_s"]),
                "wall_time_s_duration": float(last["wall_time_s"]) - float(first["wall_time_s"]),
            }

    sonic_playing = run_dir / "csv" / "motion_playing.csv"
    if sonic_playing.exists():
        rows = [
            row
            for row in read_csv_dicts(sonic_playing)
            if float(row.get("playing_0", "0") or 0.0) > 0.5
        ]
        if len(rows) >= 2:
            first = rows[0]
            last = rows[-1]
            start_wall = float(first["time_realtime_ms"]) / 1000.0
            end_wall = float(last["time_realtime_ms"]) / 1000.0
            return {
                "present": True,
                "source": "csv/motion_playing.csv",
                "wall_time_s_start": start_wall,
                "wall_time_s_end": end_wall,
                "wall_time_s_duration": end_wall - start_wall,
            }

    path = run_dir / "sequence_events.csv"
    if not path.exists():
        return {"present": False}
    start = None
    end = None
    for row in read_csv_dicts(path):
        if row.get("event") == "motion_playing_observed":
            start = row
        elif row.get("event") == "motion_completed":
            end = row
    if start is None or end is None:
        return {"present": False}
    out: dict[str, float | bool] = {"present": True, "source": "sequence_events.csv"}
    for key in ("sim_time_s", "wall_time_s", "monotonic_s"):
        if start.get(key) and end.get(key):
            out[f"{key}_start"] = float(start[key])
            out[f"{key}_end"] = float(end[key])
            out[f"{key}_duration"] = float(end[key]) - float(start[key])
    return out


def _read_named(path: Path) -> np.ndarray:
    return np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8")


def lowcmd_measured_window(
    run_dir: Path,
    start_sim_s: float | None,
    end_sim_s: float | None,
    start_wall_s: float | None = None,
    end_wall_s: float | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    lowcmd = _read_named(run_dir / "lowcmd.csv")
    t = np.asarray(lowcmd["time_s"], dtype=np.float64)
    mask = np.ones(t.shape, dtype=bool)
    if (
        start_wall_s is not None
        and end_wall_s is not None
        and "wall_time_s" in (lowcmd.dtype.names or ())
    ):
        wall = np.asarray(lowcmd["wall_time_s"], dtype=np.float64)
        mask = (wall >= start_wall_s) & (wall <= end_wall_s)
    elif start_sim_s is not None:
        mask &= t >= start_sim_s
    if end_sim_s is not None and not (
        start_wall_s is not None
        and end_wall_s is not None
        and "wall_time_s" in (lowcmd.dtype.names or ())
    ):
        mask &= t <= end_sim_s
    if not mask.any() and {"support_active", "cmd_received"}.issubset(lowcmd.dtype.names or ()):
        mask = (np.asarray(lowcmd["support_active"], dtype=int) == 0) & (
            np.asarray(lowcmd["cmd_received"], dtype=int) == 1
        )
    if not mask.any():
        raise ValueError(f"{run_dir}: no lowcmd rows in active motion window")
    q = np.column_stack([lowcmd[f"measured_q_{i}"] for i in range(29)]).astype(np.float64)
    return t[mask], q[mask]


def sample_reference(ref: np.ndarray, fps: float, clip_t: np.ndarray) -> np.ndarray:
    frame_t = np.arange(len(ref), dtype=np.float64) / float(fps)
    out = [np.interp(clip_t, frame_t, ref[:, i]) for i in range(ref.shape[1])]
    return np.column_stack(out)


def rmse_by_frame(q: np.ndarray, target: np.ndarray) -> np.ndarray:
    err = q - target
    return np.sqrt(np.mean(err * err, axis=1))


def sim_time_tracking(
    run_dir: Path,
    ref_joints: np.ndarray,
    ref_fps: float,
    sample_hz: float = 10.0,
    max_offset_s: float = 0.5,
    offset_step_s: float = 0.02,
) -> dict:
    window = motion_window(run_dir)
    start_sim_value = window.get("sim_time_s_start")
    end_sim_value = window.get("sim_time_s_end")
    start_wall_value = window.get("wall_time_s_start")
    end_wall_value = window.get("wall_time_s_end")
    t_abs, q_log = lowcmd_measured_window(
        run_dir,
        float(start_sim_value) if isinstance(start_sim_value, float) else None,
        float(end_sim_value) if isinstance(end_sim_value, float) else None,
        float(start_wall_value) if isinstance(start_wall_value, float) else None,
        float(end_wall_value) if isinstance(end_wall_value, float) else None,
    )
    lowcmd = _read_named(run_dir / "lowcmd.csv")
    if (
        isinstance(start_wall_value, float)
        and isinstance(end_wall_value, float)
        and "wall_time_s" in (lowcmd.dtype.names or ())
    ):
        all_wall = np.asarray(lowcmd["wall_time_s"], dtype=np.float64)
        all_sim = np.asarray(lowcmd["time_s"], dtype=np.float64)
        t0 = float(np.interp(start_wall_value, all_wall, all_sim))
        t1 = float(np.interp(end_wall_value, all_wall, all_sim))
    else:
        t0 = float(t_abs[0])
        t1 = float(t_abs[-1])
    sim_duration = t1 - t0 if len(t_abs) > 1 else 0.0
    phase_duration = float((len(ref_joints) - 1) / float(ref_fps)) if len(ref_joints) > 1 else 0.0
    common_duration = min(sim_duration, phase_duration)
    if common_duration <= 0.0:
        raise ValueError(f"{run_dir}: cannot compute sim-time RMSE with duration {common_duration}")

    sample_dt = 1.0 / float(sample_hz)
    clip_t = np.arange(0.0, common_duration + 1e-9, sample_dt, dtype=np.float64)
    q_sampled = np.column_stack(
        [np.interp(t0 + clip_t, t_abs, q_log[:, i]) for i in range(q_log.shape[1])]
    )

    target = sample_reference(ref_joints, ref_fps, clip_t)
    frame_rmse = rmse_by_frame(q_sampled, target)
    lower = rmse_by_frame(q_sampled[:, :12], target[:, :12])
    upper = rmse_by_frame(q_sampled[:, 12:], target[:, 12:])
    per_joint = np.sqrt(np.mean((q_sampled - target) ** 2, axis=0))

    best_offset = 0.0
    best_offset_rmse = float(np.mean(frame_rmse))
    if max_offset_s > 0.0 and offset_step_s > 0.0:
        offsets = np.arange(-max_offset_s, max_offset_s + 0.5 * offset_step_s, offset_step_s)
        for offset in offsets:
            shifted = clip_t + float(offset)
            valid = (shifted >= 0.0) & (shifted <= phase_duration)
            if valid.sum() < 2:
                continue
            shifted_target = sample_reference(ref_joints, ref_fps, shifted[valid])
            shifted_rmse = float(np.mean(rmse_by_frame(q_sampled[valid], shifted_target)))
            if shifted_rmse < best_offset_rmse:
                best_offset_rmse = shifted_rmse
                best_offset = float(offset)

    np.savetxt(
        run_dir / "sim_time_joint_rmse_curve.csv",
        np.column_stack([clip_t, frame_rmse, lower, upper]),
        delimiter=",",
        header="sim_time_s,joint_rmse_rad,lower_body_rmse_rad,upper_body_rmse_rad",
        comments="",
    )

    wall_duration_value = window.get("wall_time_s_duration")
    event_sim_duration_value = window.get("sim_time_s_duration")
    timing: dict[str, float | bool | str] = {
        "window_source": f"{window.get('source', 'unknown')} + lowcmd.csv",
        "phase_duration_s": phase_duration,
        "lowcmd_sim_duration_s": sim_duration,
        "common_rmse_duration_s": common_duration,
        "duration_error_sim_minus_phase_s": sim_duration - phase_duration,
        "duration_ratio_sim_over_phase": sim_duration / phase_duration if phase_duration > 0 else 0.0,
    }
    if isinstance(event_sim_duration_value, float):
        timing["event_sim_duration_s"] = event_sim_duration_value
        timing["event_duration_error_sim_minus_phase_s"] = event_sim_duration_value - phase_duration
        timing["event_duration_ratio_sim_over_phase"] = (
            event_sim_duration_value / phase_duration if phase_duration > 0 else 0.0
        )
    if isinstance(wall_duration_value, float):
        timing["wall_duration_s"] = wall_duration_value
        timing["duration_error_wall_minus_phase_s"] = wall_duration_value - phase_duration
        timing["duration_ratio_wall_over_phase"] = wall_duration_value / phase_duration if phase_duration > 0 else 0.0

    timing["phase_wall_sim_aligned_50ms"] = bool(
        abs(float(timing["duration_error_sim_minus_phase_s"])) <= 0.05
        and (
            "duration_error_wall_minus_phase_s" not in timing
            or abs(float(timing["duration_error_wall_minus_phase_s"])) <= 0.05
        )
    )

    return {
        "timebase": "mujoco_sim_time_lowcmd",
        "sample_hz": float(sample_hz),
        "rows_used": int(len(clip_t)),
        "joint_rmse_mean_rad": float(np.mean(frame_rmse)),
        "joint_rmse_median_rad": float(np.median(frame_rmse)),
        "joint_rmse_p95_rad": float(np.percentile(frame_rmse, 95)),
        "joint_rmse_max_rad": float(np.max(frame_rmse)),
        "lower_body_rmse_mean_rad": float(np.mean(lower)),
        "upper_body_rmse_mean_rad": float(np.mean(upper)),
        "best_time_offset_s": best_offset,
        "best_time_offset_joint_rmse_mean_rad": best_offset_rmse,
        "per_joint_rmse_rad": [float(x) for x in per_joint],
        "timing": timing,
    }
