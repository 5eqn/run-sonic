#!/usr/bin/env python3
"""Verify strict timing/RMSE evidence for the SONIC vs HoloMotion table."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path


FINAL_ROWS = [
    {
        "motion": "dance_chicken_c03_neutral2s",
        "sonic": "timesync_20260516_sonic_dance_chicken_c03_neutral2s",
        "holo": "holomotion_timesync_20260516_chicken_c03",
    },
    {
        "motion": "dance_chicken_c04_neutral2s",
        "sonic": "timesync_20260516_sonic_dance_chicken_c04_neutral2s",
        "holo": "holomotion_timesync_20260516_chicken_c04",
    },
    {
        "motion": "dance_phony_c01_neutral2s",
        "sonic": "timesync_20260516_sonic_dance_phony_c01_neutral2s",
        "holo": "holomotion_phony_c01_sharedprep_50hz_holdgate",
    },
    {
        "motion": "dance_phony_c03_neutral2s",
        "sonic": "timesync_20260516_sonic_dance_phony_c03_isolated_rerun",
        "holo": "holomotion_timesync_20260516_phony_c03",
    },
    {
        "motion": "dance_phony_c04_neutral2s",
        "sonic": "timesync_20260516_sonic_dance_phony_c04_neutral2s",
        "holo": "holomotion_phony_c04_50hz_holdgate",
    },
    {
        "motion": "dance_heart111_c01_neutral2s",
        "sonic": "timesync_20260516_sonic_dance_heart111_c01_isolated_rerun",
        "holo": "holomotion_heart111_c01_sharedprep_50hz_holdgate",
    },
    {
        "motion": "macarena_001__A545_M_neutral2s",
        "sonic": "timesync_20260516_sonic_macarena_001__A545_M_neutral2s",
        "holo": "holomotion_native_macarena_neutral2s_holdgate",
    },
    {
        "motion": "squat_001__A359_neutral2s",
        "sonic": "timesync_20260516_sonic_squat_isolated_confirm",
        "holo": "holomotion_squat_timesync_phaseclock_probe",
    },
    {
        "motion": "forward_lunge_R_001__A359_M_neutral2s",
        "sonic": "timesync_20260516_sonic_forward_lunge_R_001__A359_M_neutral2s",
        "holo": "holomotion_native_forward_lunge_neutral2s_holdgate",
    },
    {
        "motion": "walking_quip_360_R_002__A428_neutral2s",
        "sonic": "timesync_20260516_sonic_walking_quip_isolated_rerun",
        "holo": "holomotion_native_walking_quip_neutral2s_holdgate",
    },
]


def read_json(path: Path) -> dict:
    if not path.exists():
        raise FileNotFoundError(str(path))
    return json.loads(path.read_text())


def read_events(path: Path) -> list[str]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return [row.get("event", "") for row in csv.DictReader(f)]


def read_event_rows(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def in_order(events: list[str], expected: list[str]) -> bool:
    pos = 0
    for event in events:
        if pos < len(expected) and event == expected[pos]:
            pos += 1
    return pos == len(expected)


def motion_sim_window(run_dir: Path) -> tuple[float | None, float | None]:
    start = None
    end = None
    for row in read_event_rows(run_dir / "sequence_events.csv"):
        if row.get("event") == "motion_playing_observed" and row.get("sim_time_s"):
            start = float(row["sim_time_s"])
        elif row.get("event") == "motion_completed" and row.get("sim_time_s"):
            end = float(row["sim_time_s"])
    return start, end


def reset_count_in_motion_window(run_dir: Path) -> int:
    start, end = motion_sim_window(run_dir)
    if start is None or end is None:
        return 999999
    path = run_dir / "sim_root_qpos.csv"
    if not path.exists():
        return 999999
    rows = read_event_rows(path)
    prev = None
    count = 0
    for row in rows:
        if not row.get("time_s"):
            continue
        t = float(row["time_s"])
        if prev is not None and t < prev and start <= prev <= end:
            count += 1
        prev = t
    return count


def analyze_run(run_dir: Path, kind: str, max_rmse: float, allow_reset: bool) -> tuple[dict, list[str]]:
    problems: list[str] = []
    metrics = read_json(run_dir / "metrics_summary.json")
    analysis = read_json(run_dir / "analysis_summary.json")
    timing = metrics.get("timing_alignment") or {}
    sim_root = analysis.get("sim_root", {})

    if metrics.get("rmse_timebase") != "mujoco_sim_time_lowcmd":
        problems.append(f"rmse_timebase={metrics.get('rmse_timebase')!r}")
    if not timing.get("phase_wall_sim_aligned_50ms"):
        problems.append("phase_wall_sim_aligned_50ms is not true")
    if metrics.get("joint_rmse_mean_rad", 999.0) > max_rmse:
        problems.append(f"joint_rmse_mean_rad={metrics.get('joint_rmse_mean_rad')} > {max_rmse}")
    if int(sim_root.get("fall_warning_count", 999999)) != 0:
        problems.append(f"fall_warning_count={sim_root.get('fall_warning_count')}")
    reset_count_total = int(sim_root.get("time_reset_count", 999999))
    reset_count_motion = reset_count_in_motion_window(run_dir)
    if not allow_reset and reset_count_motion != 0:
        problems.append(
            f"time_reset_count_in_motion_window={reset_count_motion};"
            f"total={reset_count_total}"
        )

    events = read_events(run_dir / "sequence_events.csv")
    if kind == "sonic":
        expected = [
            "control_state_observed",
            "release_file_touched",
            "support_release_confirmed",
            "sent_key_T",
            "motion_playing_observed",
            "motion_completed",
        ]
    else:
        expected = [
            "pre_release_hold_converged",
            "release_file_touched",
            "support_release_confirmed",
            "sent_key_T",
            "motion_playing_observed",
            "motion_completed",
        ]
    if not in_order(events, expected):
        problems.append(f"release/playback event order missing {expected}")

    summary = {
        "run": run_dir.name,
        "rmse": metrics.get("joint_rmse_mean_rad"),
        "legacy_rmse": metrics.get("legacy_joint_rmse_mean_rad"),
        "phase_duration_s": timing.get("phase_duration_s"),
        "sim_duration_s": timing.get("lowcmd_sim_duration_s"),
        "wall_duration_s": timing.get("wall_duration_s"),
        "sim_minus_phase_s": timing.get("duration_error_sim_minus_phase_s"),
        "wall_minus_phase_s": timing.get("duration_error_wall_minus_phase_s"),
        "falls": sim_root.get("fall_warning_count"),
        "resets_total": reset_count_total,
        "resets_motion_window": reset_count_motion,
    }
    return summary, problems


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--artifacts",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "artifacts",
    )
    parser.add_argument("--max-rmse", type=float, default=0.2)
    parser.add_argument("--allow-macarena-holomotion-reset", action="store_true")
    args = parser.parse_args()

    all_ok = True
    report: list[dict] = []
    for row in FINAL_ROWS:
        row_report = {"motion": row["motion"]}
        for kind, key in (("sonic", "sonic"), ("holomotion", "holo")):
            run_dir = args.artifacts / row[key]
            allow_reset = (
                args.allow_macarena_holomotion_reset
                and kind == "holomotion"
                and row["motion"] == "macarena_001__A545_M_neutral2s"
            )
            try:
                summary, problems = analyze_run(run_dir, kind, args.max_rmse, allow_reset)
            except Exception as exc:  # noqa: BLE001 - verifier should report all rows.
                summary, problems = {"run": run_dir.name}, [repr(exc)]
            row_report[kind] = summary
            if problems:
                all_ok = False
                row_report[f"{kind}_problems"] = problems
        report.append(row_report)

    print(json.dumps(report, indent=2))
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
