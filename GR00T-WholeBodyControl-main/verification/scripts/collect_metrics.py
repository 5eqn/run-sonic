#!/usr/bin/env python3
"""Compute simple sim2sim verification metrics from deploy CSV logs."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

import sim_time_metrics


def _read_named_csv(path: Path) -> np.ndarray:
    return np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8")


def _read_matrix(path: Path) -> np.ndarray:
    data = np.genfromtxt(path, delimiter=",", dtype=float)
    if data.ndim == 1:
        data = data[None, :]
    finite_cols = np.where(np.isfinite(data).any(axis=0))[0]
    return data[:, finite_cols]


def _read_motion_names(path: Path) -> list[str]:
    with path.open(newline="") as f:
        return [row["motion_name"] for row in csv.DictReader(f)]


def _polyline(values: np.ndarray, x0: int, y0: int, width: int, height: int) -> str:
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        return ""
    lo = float(np.nanmin(values))
    hi = float(np.nanmax(values))
    if not np.isfinite(lo) or not np.isfinite(hi):
        return ""
    if abs(hi - lo) < 1e-12:
        hi = lo + 1.0
    xs = np.linspace(x0, x0 + width, values.size)
    ys = y0 + height - (values - lo) / (hi - lo) * height
    return " ".join(f"{x:.1f},{y:.1f}" for x, y in zip(xs, ys))


def _write_svg(path: Path, title: str, series: dict[str, np.ndarray]) -> None:
    width, height = 980, 560
    plot_x, plot_y, plot_w, plot_h = 80, 70, 840, 400
    colors = ["#2563eb", "#dc2626", "#16a34a", "#7c3aed"]
    lines = []
    legend = []
    for idx, (name, values) in enumerate(series.items()):
        points = _polyline(values, plot_x, plot_y, plot_w, plot_h)
        color = colors[idx % len(colors)]
        if points:
            lines.append(
                f'<polyline fill="none" stroke="{color}" stroke-width="2" '
                f'points="{points}" />'
            )
            legend.append(
                f'<text x="{plot_x + idx * 220}" y="{height - 34}" '
                f'font-size="15" fill="{color}">{name}</text>'
            )
    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">
  <rect width="100%" height="100%" fill="white"/>
  <text x="40" y="35" font-size="22" font-family="sans-serif">{title}</text>
  <rect x="{plot_x}" y="{plot_y}" width="{plot_w}" height="{plot_h}" fill="#f8fafc" stroke="#334155"/>
  <line x1="{plot_x}" y1="{plot_y + plot_h}" x2="{plot_x + plot_w}" y2="{plot_y + plot_h}" stroke="#334155"/>
  <line x1="{plot_x}" y1="{plot_y}" x2="{plot_x}" y2="{plot_y + plot_h}" stroke="#334155"/>
  <text x="{plot_x}" y="{height - 70}" font-size="14" font-family="sans-serif">sample index</text>
  {''.join(lines)}
  {''.join(legend)}
</svg>
"""
    path.write_text(svg)


def _rmse_by_frame(q: np.ndarray, target: np.ndarray) -> np.ndarray:
    err = q - target
    return np.sqrt(np.mean(err * err, axis=1))


def _best_lag(
    q: np.ndarray,
    target: np.ndarray,
    max_lag: int,
) -> tuple[int, float]:
    best_lag = 0
    best_rmse = float(np.mean(_rmse_by_frame(q, target)))
    for lag in range(-max_lag, max_lag + 1):
        if lag == 0:
            q_aligned = q
            target_aligned = target
        elif lag > 0:
            q_aligned = q[lag:]
            target_aligned = target[:-lag]
        else:
            q_aligned = q[:lag]
            target_aligned = target[-lag:]
        if len(q_aligned) < 2:
            continue
        rmse = float(np.mean(_rmse_by_frame(q_aligned, target_aligned)))
        if rmse < best_rmse:
            best_rmse = rmse
            best_lag = lag
    return best_lag, best_rmse


def _actual_speed_segment(
    sim_log_path: Path,
    desired_duration_s: float,
) -> tuple[np.ndarray, np.ndarray]:
    sim = _read_named_csv(sim_log_path)
    sim_times = np.asarray(sim["time_s"], dtype=float)
    speed = np.sqrt(
        np.asarray(sim["root_vx"], dtype=float) ** 2
        + np.asarray(sim["root_vy"], dtype=float) ** 2
    )
    valid = np.isfinite(sim_times) & np.isfinite(speed)
    sim_times = sim_times[valid]
    speed = speed[valid]
    if sim_times.size == 0:
        return np.array([], dtype=float), np.array([], dtype=float)

    if {"support_active", "cmd_received"}.issubset(set(sim.dtype.names or ())):
        support = np.asarray(sim["support_active"], dtype=int)[valid]
        cmd = np.asarray(sim["cmd_received"], dtype=int)[valid]
        active = (support == 0) & (cmd == 1)
        idx = np.flatnonzero(active)
        if idx.size >= 2:
            breaks = np.flatnonzero(
                (np.diff(idx) > 1) | (np.diff(sim_times[idx]) < 0.0)
            ) + 1
            starts = np.r_[0, breaks]
            ends = np.r_[breaks, idx.size]
            best_idx = idx[starts[0] : ends[0]]
            best_duration = -np.inf
            for start, end in zip(starts, ends):
                candidate = idx[start:end]
                duration = float(sim_times[candidate[-1]] - sim_times[candidate[0]])
                if duration > best_duration:
                    best_duration = duration
                    best_idx = candidate
            sim_times = sim_times[best_idx] - sim_times[best_idx][0]
            speed = speed[best_idx]
            if desired_duration_s > 0.0 and sim_times[-1] > desired_duration_s:
                keep = sim_times <= desired_duration_s
                sim_times = sim_times[keep]
                speed = speed[keep]
            return sim_times, speed

    reset_points = np.flatnonzero(np.diff(sim_times) < 0.0) + 1
    epoch_starts = np.r_[0, reset_points]
    epoch_ends = np.r_[reset_points, sim_times.size]
    best_score = -np.inf
    best_times = np.array([], dtype=float)
    best_speed = np.array([], dtype=float)
    window_s = desired_duration_s if desired_duration_s > 0.0 else 0.0

    for epoch_start, epoch_end in zip(epoch_starts, epoch_ends):
        epoch_times = sim_times[epoch_start:epoch_end]
        epoch_speed = speed[epoch_start:epoch_end]
        if epoch_times.size < 2:
            continue
        epoch_times = epoch_times - epoch_times[0]
        if epoch_times[-1] < 2.0:
            continue

        if window_s > 0.0 and epoch_times[-1] > window_s:
            candidate_starts = epoch_times[epoch_times >= 2.0]
        else:
            candidate_starts = np.array([min(2.0, epoch_times[-1])])

        for start in candidate_starts:
            end = start + window_s if window_s > 0.0 else epoch_times[-1]
            mask = (epoch_times >= start) & (epoch_times <= end)
            if mask.sum() < 2:
                continue
            clipped = np.minimum(epoch_speed[mask], 3.0)
            duration_score = min(float(epoch_times[mask][-1] - epoch_times[mask][0]), window_s or 10.0)
            score = float(np.mean(clipped)) + 0.001 * duration_score
            if score > best_score:
                best_score = score
                best_times = epoch_times[mask] - epoch_times[mask][0]
                best_speed = epoch_speed[mask]

    sim_times = best_times
    speed = best_speed

    # Drop startup/release transient and choose the highest sustained-speed window
    # with roughly the same duration as the deploy-side active command window.
    if desired_duration_s > 0.0 and sim_times.size and sim_times[-1] > desired_duration_s:
        earliest_start = min(2.0, max(0.0, sim_times[-1] - desired_duration_s))
        best_score = -np.inf
        best_mask = np.ones(sim_times.size, dtype=bool)
        for start in sim_times[sim_times >= earliest_start]:
            end = start + desired_duration_s
            mask = (sim_times >= start) & (sim_times <= end)
            if mask.sum() < 2:
                continue
            # Clipping prevents a short instability spike from dominating.
            score = float(np.mean(np.minimum(speed[mask], 3.0)))
            if score > best_score:
                best_score = score
                best_mask = mask
        sim_times = sim_times[best_mask]
        speed = speed[best_mask]
        sim_times = sim_times - sim_times[0]

    return sim_times, speed


def collect(run_dir: Path, mode: str) -> dict:
    csv_dir = run_dir / "csv"
    q_log = _read_named_csv(csv_dir / "q.csv")
    q = np.column_stack([q_log[f"q_{i}"] for i in range(29)])
    times = np.asarray(q_log["time_ms"], dtype=float) / 1000.0
    target = _read_matrix(run_dir / "target_motion.csv")
    n = min(len(q), len(target), len(times))
    q = q[:n]
    times = times[:n]
    target = target[:n]
    target_joints = target[:, 7:36]

    mask = np.ones(n, dtype=bool)
    motion_name_path = csv_dir / "motion_name.csv"
    playing_path = csv_dir / "motion_playing.csv"
    if mode == "motion" and playing_path.exists():
        playing = _read_named_csv(playing_path)[:n]
        mask = np.asarray(playing["playing_0"], dtype=float) > 0.5
    elif mode == "velocity" and motion_name_path.exists():
        names = _read_motion_names(motion_name_path)[:n]
        mask = np.asarray([name == "planner_motion" for name in names], dtype=bool)
        # The velocity run can spend time in planner idle before/after the video.
        # Keep the segment where the planner root target is actually moving.
        idx = np.flatnonzero(mask)
        if idx.size > 2:
            root = target[idx, :3]
            t = times[idx]
            dt = np.diff(t)
            dt[dt <= 1e-6] = np.nan
            speed = np.linalg.norm(np.diff(root[:, :2], axis=0), axis=1) / dt
            active = np.zeros(idx.size, dtype=bool)
            moving = np.isfinite(speed) & (speed > 0.02)
            active[:-1] |= moving
            active[1:] |= moving
            if active.any():
                new_mask = np.zeros(n, dtype=bool)
                new_mask[idx[active]] = True
                mask = new_mask
    if not mask.any():
        mask = np.ones(n, dtype=bool)

    q_used = q[mask]
    target_used = target_joints[mask]
    err = q_used - target_used
    rmse_by_frame = np.sqrt(np.mean(err * err, axis=1))
    rmse_by_joint = np.sqrt(np.mean(err * err, axis=0))
    used_times = times[mask]
    if used_times.size:
        used_times = used_times - used_times[0]
    sample_dt = float(np.median(np.diff(used_times))) if used_times.size > 1 else 0.0

    max_lag = min(25, max(0, len(q_used) // 4))
    best_lag_samples, best_lag_rmse = _best_lag(q_used, target_used, max_lag)

    lower_body = np.arange(12)
    upper_body = np.arange(12, 29)
    lower_rmse = _rmse_by_frame(q_used[:, lower_body], target_used[:, lower_body])
    upper_rmse = _rmse_by_frame(q_used[:, upper_body], target_used[:, upper_body])

    root_pos = target[mask, :3]
    if len(root_pos) > 1:
        dt = np.diff(used_times)
        dt[dt <= 1e-6] = np.nan
        planned_speed = np.linalg.norm(np.diff(root_pos[:, :2], axis=0), axis=1) / dt
        planned_speed = planned_speed[np.isfinite(planned_speed)]
    else:
        planned_speed = np.array([], dtype=float)

    legacy_summary = {
        "legacy_timebase": "deploy_frame_index",
        "legacy_joint_rmse_mean_rad": float(np.mean(rmse_by_frame)),
        "legacy_joint_rmse_median_rad": float(np.median(rmse_by_frame)),
        "legacy_joint_rmse_p95_rad": float(np.percentile(rmse_by_frame, 95)),
        "legacy_joint_rmse_max_rad": float(np.max(rmse_by_frame)),
        "legacy_lower_body_rmse_mean_rad": float(np.mean(lower_rmse)),
        "legacy_upper_body_rmse_mean_rad": float(np.mean(upper_rmse)),
        "legacy_best_lag_samples": int(best_lag_samples),
        "legacy_best_lag_seconds": float(best_lag_samples * sample_dt),
        "legacy_lag_aligned_joint_rmse_mean_rad": float(best_lag_rmse),
        "legacy_per_joint_rmse_rad": [float(x) for x in rmse_by_joint],
    }

    summary = {
        "run": run_dir.name,
        "mode": mode,
        "rmse_timebase": "deploy_frame_index",
        "rows_total": int(n),
        "rows_used": int(mask.sum()),
        "duration_s": float(used_times[-1]) if used_times.size else 0.0,
        "joint_rmse_mean_rad": float(np.mean(rmse_by_frame)),
        "joint_rmse_median_rad": float(np.median(rmse_by_frame)),
        "joint_rmse_p95_rad": float(np.percentile(rmse_by_frame, 95)),
        "joint_rmse_max_rad": float(np.max(rmse_by_frame)),
        "lower_body_rmse_mean_rad": float(np.mean(lower_rmse)),
        "upper_body_rmse_mean_rad": float(np.mean(upper_rmse)),
        "best_lag_samples": int(best_lag_samples),
        "best_lag_seconds": float(best_lag_samples * sample_dt),
        "lag_aligned_joint_rmse_mean_rad": float(best_lag_rmse),
        "planned_root_speed_mean_mps": float(np.mean(planned_speed)) if planned_speed.size else 0.0,
        "planned_root_speed_max_mps": float(np.max(planned_speed)) if planned_speed.size else 0.0,
        "per_joint_rmse_rad": [float(x) for x in rmse_by_joint],
        **legacy_summary,
    }

    if mode == "motion" and (run_dir / "lowcmd.csv").exists():
        sim_time = sim_time_metrics.sim_time_tracking(
            run_dir,
            target_used,
            ref_fps=50.0,
            sample_hz=10.0,
        )
        summary.update(
            {
                "rmse_timebase": sim_time["timebase"],
                "rows_used": sim_time["rows_used"],
                "duration_s": sim_time["timing"]["common_rmse_duration_s"],
                "joint_rmse_mean_rad": sim_time["joint_rmse_mean_rad"],
                "joint_rmse_median_rad": sim_time["joint_rmse_median_rad"],
                "joint_rmse_p95_rad": sim_time["joint_rmse_p95_rad"],
                "joint_rmse_max_rad": sim_time["joint_rmse_max_rad"],
                "lower_body_rmse_mean_rad": sim_time["lower_body_rmse_mean_rad"],
                "upper_body_rmse_mean_rad": sim_time["upper_body_rmse_mean_rad"],
                "best_time_offset_s": sim_time["best_time_offset_s"],
                "best_time_offset_joint_rmse_mean_rad": sim_time[
                    "best_time_offset_joint_rmse_mean_rad"
                ],
                "per_joint_rmse_rad": sim_time["per_joint_rmse_rad"],
                "sim_time_sample_hz": sim_time["sample_hz"],
                "timing_alignment": sim_time["timing"],
            }
        )

    (run_dir / "metrics_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    np.savetxt(
        run_dir / "joint_rmse_curve.csv",
        np.column_stack([used_times, rmse_by_frame]),
        delimiter=",",
        header="time_s,joint_rmse_rad",
        comments="",
    )
    if planned_speed.size:
        np.savetxt(
            run_dir / "planned_root_speed_curve.csv",
            np.column_stack([used_times[1 : 1 + len(planned_speed)], planned_speed]),
            delimiter=",",
            header="time_s,planned_root_speed_mps",
            comments="",
        )

    sim_log_path = run_dir / "sim_root_qpos.csv"
    if mode == "velocity" and sim_log_path.exists():
        actual_times, actual_speed = _actual_speed_segment(
            sim_log_path,
            float(used_times[-1]) if used_times.size else 0.0,
        )
        if actual_speed.size:
            planner_times = used_times[1 : 1 + len(planned_speed)]
            if planned_speed.size and planner_times.size:
                planner_times = planner_times - planner_times[0]
                if actual_times[-1] > 0.0 and planner_times[-1] > 0.0:
                    planner_query_times = (
                        actual_times / actual_times[-1] * planner_times[-1]
                    )
                else:
                    planner_query_times = np.zeros_like(actual_times)
                reference_speed = np.interp(
                    planner_query_times,
                    planner_times,
                    planned_speed,
                    left=planned_speed[0],
                    right=planned_speed[-1],
                )
            else:
                reference_speed = np.zeros_like(actual_speed)
            speed_error = actual_speed - reference_speed
            summary.update(
                {
                    "actual_root_speed_mean_mps": float(np.mean(actual_speed)),
                    "actual_root_speed_median_mps": float(np.median(actual_speed)),
                    "actual_root_speed_p95_mps": float(np.percentile(actual_speed, 95)),
                    "velocity_reference_speed_source": "planner_motion_root_speed",
                    "velocity_reference_speed_mean_mps": float(np.mean(reference_speed)),
                    "velocity_reference_speed_median_mps": float(np.median(reference_speed)),
                    "velocity_reference_speed_p95_mps": float(
                        np.percentile(reference_speed, 95)
                    ),
                    "velocity_speed_error_mean_mps": float(np.mean(np.abs(speed_error))),
                    "velocity_speed_error_median_mps": float(np.median(np.abs(speed_error))),
                    "velocity_speed_error_p95_mps": float(
                        np.percentile(np.abs(speed_error), 95)
                    ),
                }
            )
            (run_dir / "metrics_summary.json").write_text(
                json.dumps(summary, indent=2) + "\n"
            )
            np.savetxt(
                run_dir / "actual_root_speed_curve.csv",
                np.column_stack([actual_times, actual_speed]),
                delimiter=",",
                header="time_s,actual_root_speed_mps",
                comments="",
            )
            np.savetxt(
                run_dir / "velocity_tracking_error_curve.csv",
                np.column_stack([actual_times, reference_speed, actual_speed, np.abs(speed_error)]),
                delimiter=",",
                header="time_s,planner_root_speed_mps,actual_root_speed_mps,abs_speed_error_mps",
                comments="",
            )
            _write_svg(
                run_dir / "actual_root_speed_curve.svg",
                f"{run_dir.name} actual root speed",
                {
                    "actual speed (m/s)": actual_speed,
                    "planner speed (m/s)": reference_speed,
                },
            )
            _write_svg(
                run_dir / "velocity_tracking_error_curve.svg",
                f"{run_dir.name} velocity tracking error",
                {"abs speed error (m/s)": np.abs(speed_error)},
            )

    _write_svg(
        run_dir / "tracking_error_curve.svg",
        f"{run_dir.name} joint tracking error",
        {"joint RMSE (rad)": rmse_by_frame},
    )
    if planned_speed.size:
        _write_svg(
            run_dir / "planned_root_speed_curve.svg",
            f"{run_dir.name} planned root speed",
            {"planned speed (m/s)": planned_speed},
        )
    return summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--mode", choices=["motion", "velocity"], required=True)
    args = parser.parse_args()
    print(json.dumps(collect(args.run_dir, args.mode), indent=2))


if __name__ == "__main__":
    main()
