#!/usr/bin/env python3
"""Summarize deploy timing and MuJoCo root/fall diagnostics for one run."""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np


TIMING_RE = re.compile(
    r"LowState age: (?P<low>[-+0-9.eE]+)ms.*?"
    r"IMU age: (?P<imu>[-+0-9.eE]+)ms.*?"
    r"Obs: (?P<obs>[-+0-9.eE]+)us.*?"
    r"Policy: (?P<policy>[-+0-9.eE]+)us.*?"
    r"Obs 2 Motor Command: (?P<obs2motor>[-+0-9.eE]+)us"
    r"(?:.*?Planner .*?Total: (?P<planner>[-+0-9.eE]+)us)?"
)


def _stats(values: list[float]) -> dict[str, float | int]:
    arr = np.asarray(values, dtype=float)
    arr = arr[np.isfinite(arr)]
    if arr.size == 0:
        return {"count": 0}
    return {
        "count": int(arr.size),
        "mean": float(np.mean(arr)),
        "median": float(np.median(arr)),
        "p95": float(np.percentile(arr, 95)),
        "max": float(np.max(arr)),
    }


def _analyze_timing(path: Path) -> dict:
    if not path.exists():
        return {"present": False}
    values: dict[str, list[float]] = {
        "low_state_age_ms": [],
        "imu_age_ms": [],
        "obs_us": [],
        "policy_us": [],
        "obs_to_motor_us": [],
        "planner_total_us": [],
    }
    text = path.read_text(errors="replace")
    for match in TIMING_RE.finditer(text):
        values["low_state_age_ms"].append(float(match.group("low")))
        values["imu_age_ms"].append(float(match.group("imu")))
        values["obs_us"].append(float(match.group("obs")))
        values["policy_us"].append(float(match.group("policy")))
        values["obs_to_motor_us"].append(float(match.group("obs2motor")))
        if match.group("planner") is not None:
            values["planner_total_us"].append(float(match.group("planner")))
    return {"present": True, **{name: _stats(series) for name, series in values.items()}}


def _analyze_root(path: Path, sim_console_path: Path) -> dict:
    if not path.exists():
        return {"present": False}
    data = np.genfromtxt(path, delimiter=",", names=True)
    if data.size == 0:
        return {"present": True, "rows": 0}
    t = np.asarray(data["time_s"], dtype=float)
    z = np.asarray(data["root_z"], dtype=float)
    x = np.asarray(data["root_x"], dtype=float)
    y = np.asarray(data["root_y"], dtype=float)
    reset_points = np.flatnonzero(np.diff(t) < 0.0) + 1
    threshold_reset_count = 0
    for point in reset_points:
        start = max(0, point - 3)
        end = min(len(z), point + 1)
        if np.nanmin(z[start:end]) < 0.2:
            threshold_reset_count += 1
    fall_warning_count = 0
    if sim_console_path.exists():
        fall_warning_count = sim_console_path.read_text(errors="replace").count(
            "Warning: Robot has fallen"
        )
    starts = np.r_[0, reset_points]
    ends = np.r_[reset_points, len(t)]
    epochs = []
    for start, end in zip(starts, ends):
      if end - start < 2:
          continue
      epochs.append(
          {
              "rows": int(end - start),
              "duration_s": float(t[end - 1] - t[start]),
              "min_root_z": float(np.nanmin(z[start:end])),
              "max_root_z": float(np.nanmax(z[start:end])),
              "xy_displacement_m": float(np.hypot(x[end - 1] - x[start], y[end - 1] - y[start])),
          }
      )
    longest = max(epochs, key=lambda item: item["duration_s"], default=None)
    return {
        "present": True,
        "rows": int(len(t)),
        "fall_warning_count": int(fall_warning_count),
        "height_threshold_reset_count": int(threshold_reset_count),
        "time_reset_count": int(len(reset_points)),
        "fall_reset_count": int(max(fall_warning_count, threshold_reset_count)),
        "rows_below_fall_threshold": int(np.sum(z < 0.2)),
        "min_root_z": float(np.nanmin(z)),
        "max_root_z": float(np.nanmax(z)),
        "longest_epoch": longest,
    }


def analyze(run_dir: Path) -> dict:
    result = {
        "run": run_dir.name,
        "deploy_timing": _analyze_timing(run_dir / "deploy_console.log"),
        "sim_root": _analyze_root(run_dir / "sim_root_qpos.csv", run_dir / "sim_console.log"),
    }
    payload = json.dumps(result, indent=2) + "\n"
    (run_dir / "run_diagnostics.json").write_text(payload)
    (run_dir / "analysis_summary.json").write_text(payload)
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    print(json.dumps(analyze(args.run_dir), indent=2))


if __name__ == "__main__":
    main()
