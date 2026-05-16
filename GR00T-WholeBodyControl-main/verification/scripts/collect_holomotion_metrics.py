#!/usr/bin/env python3
"""Compute HoloMotion DDS motion-tracking metrics from verification logs."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

import sim_time_metrics


def _read_json(path: Path) -> dict:
    return json.loads(path.read_text())


def _read_policy_rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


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
        if not points:
            continue
        lines.append(
            f'<polyline fill="none" stroke="{color}" stroke-width="2" points="{points}" />'
        )
        legend.append(
            f'<text x="{plot_x + idx * 220}" y="{height - 34}" '
            f'font-size="15" fill="{color}">{name}</text>'
        )
    path.write_text(
        f"""<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">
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
    )


def _rmse_by_frame(q: np.ndarray, target: np.ndarray) -> np.ndarray:
    err = q - target
    return np.sqrt(np.mean(err * err, axis=1))


def _best_lag(q: np.ndarray, target: np.ndarray, max_lag: int) -> tuple[int, float]:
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


def _release_order(path: Path) -> dict:
    if not path.exists():
        return {"present": False}
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    events = [row["event"] for row in rows]
    required = [
        "control_state_observed",
        "pre_release_hold_converged",
        "release_file_touched",
        "support_release_confirmed",
        "sent_key_T",
        "motion_playing_observed",
    ]
    positions = {event: events.index(event) for event in required if event in events}
    ordered = len(positions) == len(required) and all(
        positions[required[i]] < positions[required[i + 1]]
        for i in range(len(required) - 1)
    )
    support_rows = [row for row in rows if row["event"] == "support_release_confirmed"]
    support_inactive = bool(support_rows and support_rows[-1].get("support_active") == "0")
    return {
        "present": True,
        "ordered": bool(ordered),
        "support_inactive_before_motion": support_inactive,
        "events": events,
    }


def collect(run_dir: Path, motion_npz: Path | None = None) -> dict:
    meta = _read_json(run_dir / "holomotion_policy_meta.json")
    if motion_npz is None:
        motion_npz = Path(meta["motion_npz"])
    with np.load(motion_npz, allow_pickle=False) as npz:
        ref = np.asarray(npz["ref_dof_pos"], dtype=np.float64)
        motion_meta = json.loads(str(npz["metadata"].item()))

    rows = _read_policy_rows(run_dir / "holomotion_policy_log.csv")
    active = [row for row in rows if int(row["step_idx_input"]) >= 0]
    if not active:
        raise ValueError(f"{run_dir}: no active HoloMotion policy rows found")
    q = np.asarray(
        [[float(row[f"measured_q_{i}"]) for i in range(29)] for row in active],
        dtype=np.float64,
    )
    target = ref[: len(q)]
    q = q[: len(target)]
    n = min(len(q), len(target))
    q = q[:n]
    target = target[:n]
    times = np.arange(n, dtype=np.float64) / float(motion_meta["motion_fps"])

    err = q - target
    rmse_by_frame = _rmse_by_frame(q, target)
    lower_body = np.arange(12)
    upper_body = np.arange(12, 29)
    lower_rmse = _rmse_by_frame(q[:, lower_body], target[:, lower_body])
    upper_rmse = _rmse_by_frame(q[:, upper_body], target[:, upper_body])
    per_joint = np.sqrt(np.mean(err * err, axis=0))
    best_lag_samples, best_lag_rmse = _best_lag(q, target, min(25, max(0, n // 4)))

    sim_time = None
    if (run_dir / "lowcmd.csv").exists():
        sim_time = sim_time_metrics.sim_time_tracking(
            run_dir,
            ref,
            ref_fps=float(motion_meta["motion_fps"]),
            sample_hz=10.0,
        )

    with (run_dir / "joint_rmse_curve.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["sample", "time_s", "joint_rmse", "lower_body_rmse", "upper_body_rmse"])
        for i, (t, joint, lower, upper) in enumerate(
            zip(times, rmse_by_frame, lower_rmse, upper_rmse)
        ):
            writer.writerow([i, f"{t:.9f}", f"{joint:.9f}", f"{lower:.9f}", f"{upper:.9f}"])
    _write_svg(
        run_dir / "tracking_error_curve.svg",
        f"HoloMotion tracking error: {run_dir.name}",
        {
            "joint RMSE": rmse_by_frame,
            "lower body": lower_rmse,
            "upper body": upper_rmse,
        },
    )

    legacy_summary = {
        "legacy_timebase": "policy_frame_index",
        "legacy_joint_rmse_mean_rad": float(np.mean(rmse_by_frame)),
        "legacy_joint_rmse_median_rad": float(np.median(rmse_by_frame)),
        "legacy_joint_rmse_p95_rad": float(np.percentile(rmse_by_frame, 95)),
        "legacy_joint_rmse_max_rad": float(np.max(rmse_by_frame)),
        "legacy_lower_body_rmse_mean_rad": float(np.mean(lower_rmse)),
        "legacy_upper_body_rmse_mean_rad": float(np.mean(upper_rmse)),
        "legacy_best_lag_samples": int(best_lag_samples),
        "legacy_best_lag_seconds": float(best_lag_samples / float(motion_meta["motion_fps"])),
        "legacy_lag_aligned_joint_rmse_mean_rad": float(best_lag_rmse),
        "legacy_per_joint_rmse_rad": [float(x) for x in per_joint],
    }

    summary = {
        "run": run_dir.name,
        "mode": "holomotion_motion",
        "motion_npz": str(motion_npz),
        "motion_key": motion_meta.get("motion_key"),
        "rmse_timebase": "policy_frame_index",
        "rows_total": len(rows),
        "rows_used": int(n),
        "duration_s": float((n - 1) / float(motion_meta["motion_fps"])) if n > 1 else 0.0,
        "joint_rmse_mean_rad": float(np.mean(rmse_by_frame)),
        "joint_rmse_median_rad": float(np.median(rmse_by_frame)),
        "joint_rmse_p95_rad": float(np.percentile(rmse_by_frame, 95)),
        "joint_rmse_max_rad": float(np.max(rmse_by_frame)),
        "lower_body_rmse_mean_rad": float(np.mean(lower_rmse)),
        "upper_body_rmse_mean_rad": float(np.mean(upper_rmse)),
        "best_lag_samples": int(best_lag_samples),
        "best_lag_seconds": float(best_lag_samples / float(motion_meta["motion_fps"])),
        "lag_aligned_joint_rmse_mean_rad": float(best_lag_rmse),
        "per_joint_rmse_rad": [float(x) for x in per_joint],
        "release_order": _release_order(run_dir / "sequence_events.csv"),
        "providers": meta.get("providers"),
        **legacy_summary,
    }
    if sim_time is not None:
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
    return summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--motion-npz", type=Path)
    args = parser.parse_args()
    summary = collect(args.run_dir.resolve(), args.motion_npz)
    (args.run_dir.resolve() / "metrics_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
