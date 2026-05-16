#!/usr/bin/env python3
"""Verify the final 10-motion comparison rendered on the unitree_mujoco scene."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
from pathlib import Path

import cv2
import numpy as np

from run_local_scene_comparison import ROWS


def read_json(path: Path) -> dict:
    if not path.exists():
        raise FileNotFoundError(path)
    return json.loads(path.read_text())


def read_rows(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def in_order(events: list[str], expected: list[str]) -> bool:
    cursor = 0
    for event in events:
        if cursor < len(expected) and event == expected[cursor]:
            cursor += 1
    return cursor == len(expected)


def motion_sim_window(run_dir: Path) -> tuple[float | None, float | None]:
    start = None
    end = None
    for row in read_rows(run_dir / "sequence_events.csv"):
        if row.get("event") == "motion_playing_observed" and row.get("sim_time_s"):
            start = float(row["sim_time_s"])
        elif row.get("event") == "motion_completed" and row.get("sim_time_s"):
            end = float(row["sim_time_s"])
    return start, end


def reset_count_in_motion_window(run_dir: Path) -> int:
    start, end = motion_sim_window(run_dir)
    if start is None or end is None:
        return 999999
    rows = read_rows(run_dir / "sim_root_qpos.csv")
    prev = None
    resets = 0
    for row in rows:
        if not row.get("time_s"):
            continue
        t = float(row["time_s"])
        if prev is not None and t < prev and start <= prev <= end:
            resets += 1
        prev = t
    return resets


def verify_run(run_dir: Path, kind: str, max_rmse: float) -> tuple[dict, list[str]]:
    problems: list[str] = []
    metrics = read_json(run_dir / "metrics_summary.json")
    analysis = read_json(run_dir / "analysis_summary.json")
    sim_root = analysis.get("sim_root", {})
    timing = metrics.get("timing_alignment") or {}

    if metrics.get("rmse_timebase") != "mujoco_sim_time_lowcmd":
        problems.append(f"rmse_timebase={metrics.get('rmse_timebase')!r}")
    if not timing.get("phase_wall_sim_aligned_50ms"):
        problems.append("phase_wall_sim_aligned_50ms is not true")
    if float(metrics.get("joint_rmse_mean_rad", 999.0)) > max_rmse:
        problems.append(f"joint_rmse_mean_rad={metrics.get('joint_rmse_mean_rad')} > {max_rmse}")
    if int(sim_root.get("fall_warning_count", 999999)) != 0:
        problems.append(f"fall_warning_count={sim_root.get('fall_warning_count')}")
    resets_motion = reset_count_in_motion_window(run_dir)
    if resets_motion != 0:
        problems.append(f"time_reset_count_in_motion_window={resets_motion}")

    events = [row.get("event", "") for row in read_rows(run_dir / "sequence_events.csv")]
    expected = (
        [
            "control_state_observed",
            "release_file_touched",
            "support_release_confirmed",
            "sent_key_T",
            "motion_playing_observed",
            "motion_completed",
        ]
        if kind == "sonic"
        else [
            "pre_release_hold_converged",
            "release_file_touched",
            "support_release_confirmed",
            "sent_key_T",
            "motion_playing_observed",
            "motion_completed",
        ]
    )
    if not in_order(events, expected):
        problems.append(f"release/playback event order missing {expected}")

    return (
        {
            "run": run_dir.name,
            "rmse": metrics.get("joint_rmse_mean_rad"),
            "phase_duration_s": timing.get("phase_duration_s"),
            "sim_duration_s": timing.get("lowcmd_sim_duration_s"),
            "wall_duration_s": timing.get("wall_duration_s"),
            "falls": sim_root.get("fall_warning_count"),
            "resets_motion_window": resets_motion,
            "providers": metrics.get("providers"),
        },
        problems,
    )


def verify_video(video: Path) -> list[str]:
    problems: list[str] = []
    if not video.exists() or video.stat().st_size == 0:
        return [f"missing video {video}"]
    ffprobe = subprocess.run(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=codec_name,pix_fmt,width,height,avg_frame_rate",
            "-of",
            "json",
            str(video),
        ],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if ffprobe.returncode != 0:
        problems.append(f"ffprobe failed: {ffprobe.stdout.strip()}")
    else:
        payload = json.loads(ffprobe.stdout)
        stream = (payload.get("streams") or [{}])[0]
        if stream.get("codec_name") != "h264":
            problems.append(f"codec_name={stream.get('codec_name')!r}")
        if stream.get("pix_fmt") != "yuv420p":
            problems.append(f"pix_fmt={stream.get('pix_fmt')!r}")

    ffmpeg = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(video), "-f", "null", "-"],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if ffmpeg.returncode != 0:
        problems.append(f"ffmpeg decode failed: {ffmpeg.stdout.strip()}")

    frame = video.with_name(video.stem + "_frame.png")
    if not frame.exists() or frame.stat().st_size == 0:
        problems.append(f"missing frame {frame}")
    else:
        img = cv2.imread(str(frame), cv2.IMREAD_COLOR)
        if img is None:
            problems.append(f"cannot read frame {frame}")
        elif float(np.std(img)) < 1.0:
            problems.append(f"blank-looking frame {frame}; std={float(np.std(img)):.6f}")

    timing = video.with_name(video.stem + "_timing.json")
    if not timing.exists():
        problems.append(f"missing timing sidecar {timing}")
    else:
        data = read_json(timing)
        for key in ("sonic", "holomotion"):
            error = abs(float(data.get(key, {}).get("duration_error_sim_minus_phase_s", 999.0)))
            if error > 0.05:
                problems.append(f"{key} video sim-minus-phase error {error:.6f}s > 0.05s")
    return problems


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--artifacts",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "artifacts",
    )
    parser.add_argument("--max-rmse", type=float, default=0.2)
    args = parser.parse_args()

    all_ok = True
    report: list[dict] = []
    video_dir = args.artifacts / "comparison_videos_local_scene"
    for row in ROWS:
        row_report: dict = {"motion": row.motion}
        for kind, run_name in (("sonic", row.sonic_run), ("holomotion", row.holo_run)):
            run_dir = args.artifacts / run_name
            try:
                summary, problems = verify_run(run_dir, kind, args.max_rmse)
            except Exception as exc:  # noqa: BLE001
                summary, problems = {"run": run_name}, [repr(exc)]
            row_report[kind] = summary
            if problems:
                all_ok = False
                row_report[f"{kind}_problems"] = problems

        video = video_dir / f"{row.motion}_side_by_side.mp4"
        video_problems = verify_video(video)
        row_report["video"] = str(video)
        if video_problems:
            all_ok = False
            row_report["video_problems"] = video_problems
        report.append(row_report)

    print(json.dumps(report, indent=2))
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
