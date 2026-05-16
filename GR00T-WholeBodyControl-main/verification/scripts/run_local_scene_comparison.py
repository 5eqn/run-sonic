#!/usr/bin/env python3
"""Run the final 10-motion comparison on the unitree_mujoco G1 scene."""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Row:
    motion: str
    sonic_run: str
    holo_run: str
    ref_rel: str
    npz_rel: str
    duration_s: int = 90
    playback_timeout_s: int = 90
    startup_timeout_s: int = 160
    holo_hold_s: float = 2.0
    holo_hold_samples: int = 20
    holo_mean_abs: float = 0.08
    holo_max_abs: float = 0.35
    holo_tensorrt: bool = False
    holo_domain: int = 1
    sonic_publish_every: int = 3
    sonic_post_release_delay: float = 0.0


ROWS = [
    Row(
        "dance_chicken_c03_neutral2s",
        "local_scene_20260516_sonic_dance_chicken_c03_neutral2s",
        "local_scene_20260516_holomotion_chicken_c03",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_chicken_c03_neutral2s",
        "motion_pipeline_out/dance_cut_clips/holomotion_npz/dance_chicken_c03_neutral2s_holomotion.npz",
        holo_domain=11,
    ),
    Row(
        "dance_chicken_c04_neutral2s",
        "local_scene_20260516_sonic_dance_chicken_c04_neutral2s",
        "local_scene_20260516_holomotion_chicken_c04",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_chicken_c04_neutral2s",
        "motion_pipeline_out/dance_cut_clips/holomotion_npz/dance_chicken_c04_neutral2s_holomotion.npz",
        holo_domain=12,
    ),
    Row(
        "dance_phony_c01_neutral2s",
        "local_scene_20260516_sonic_dance_phony_c01_neutral2s",
        "local_scene_20260516_holomotion_phony_c01",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_phony_c01_neutral2s",
        "motion_pipeline_out/dance_cut_clips/holomotion_npz/dance_phony_c01_neutral2s_holomotion.npz",
        holo_domain=13,
        sonic_post_release_delay=0.5,
    ),
    Row(
        "dance_phony_c03_neutral2s",
        "local_scene_20260516_sonic_dance_phony_c03_neutral2s",
        "local_scene_20260516_holomotion_phony_c03",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_phony_c03_neutral2s",
        "motion_pipeline_out/dance_cut_clips/holomotion_npz/dance_phony_c03_neutral2s_holomotion.npz",
        holo_domain=14,
    ),
    Row(
        "dance_phony_c04_neutral2s",
        "local_scene_20260516_sonic_dance_phony_c04_neutral2s",
        "local_scene_20260516_holomotion_phony_c04",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_phony_c04_neutral2s",
        "motion_pipeline_out/dance_cut_clips/holomotion_npz/dance_phony_c04_neutral2s_holomotion.npz",
        holo_domain=15,
    ),
    Row(
        "dance_heart111_c01_neutral2s",
        "local_scene_20260516_sonic_dance_heart111_c01_neutral2s",
        "local_scene_20260516_holomotion_heart111_c01",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_heart111_c01_neutral2s",
        "motion_pipeline_out/dance_cut_clips/holomotion_npz/dance_heart111_c01_neutral2s_holomotion.npz",
        holo_domain=16,
        sonic_post_release_delay=0.5,
    ),
    Row(
        "macarena_001__A545_M_neutral2s",
        "local_scene_20260516_sonic_macarena_001__A545_M_neutral2s",
        "local_scene_20260516_holomotion_macarena_trt_hold5",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/macarena_001__A545_M_neutral2s",
        "motion_pipeline_out/sonic_native_neutral2s/holomotion_npz/macarena_001__A545_M_neutral2s_holomotion.npz",
        duration_s=180,
        playback_timeout_s=120,
        startup_timeout_s=240,
        holo_hold_s=5.0,
        holo_hold_samples=50,
        holo_tensorrt=True,
        holo_domain=17,
    ),
    Row(
        "squat_001__A359_neutral2s",
        "local_scene_20260516_sonic_squat_001__A359_neutral2s",
        "local_scene_20260516_holomotion_squat",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/squat_001__A359_neutral2s",
        "motion_pipeline_out/sonic_native_neutral2s/holomotion_npz/squat_001__A359_neutral2s_holomotion.npz",
        holo_mean_abs=0.12,
        holo_max_abs=0.55,
        holo_domain=18,
    ),
    Row(
        "forward_lunge_R_001__A359_M_neutral2s",
        "local_scene_20260516_sonic_forward_lunge_R_001__A359_M_neutral2s",
        "local_scene_20260516_holomotion_forward_lunge",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/forward_lunge_R_001__A359_M_neutral2s",
        "motion_pipeline_out/sonic_native_neutral2s/holomotion_npz/forward_lunge_R_001__A359_M_neutral2s_holomotion.npz",
        holo_domain=19,
        sonic_post_release_delay=0.5,
    ),
    Row(
        "walking_quip_360_R_002__A428_neutral2s",
        "local_scene_20260516_sonic_walking_quip_360_R_002__A428_neutral2s",
        "local_scene_20260516_holomotion_walking_quip",
        "GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/walking_quip_360_R_002__A428_neutral2s",
        "motion_pipeline_out/sonic_native_neutral2s/holomotion_npz/walking_quip_360_R_002__A428_neutral2s_holomotion.npz",
        holo_domain=20,
        sonic_post_release_delay=0.5,
    ),
]


def run(cmd: list[str], cwd: Path, dry_run: bool) -> None:
    print("+ " + " ".join(cmd), flush=True)
    if dry_run:
        return
    subprocess.run(cmd, cwd=cwd, check=True)


def complete_run(artifact: Path, *, max_rmse: float = 0.2) -> bool:
    required = [
        artifact / "sequence_events.csv",
        artifact / "analysis_summary.json",
        artifact / "metrics_summary.json",
        artifact / "lowcmd.csv",
        artifact / "sim_root_qpos.csv",
    ]
    if not all(path.exists() and path.stat().st_size > 0 for path in required):
        return False
    try:
        metrics = json.loads((artifact / "metrics_summary.json").read_text())
        analysis = json.loads((artifact / "analysis_summary.json").read_text())
    except (OSError, json.JSONDecodeError):
        return False
    timing = metrics.get("timing_alignment") or {}
    sim_root = analysis.get("sim_root") or {}
    return bool(
        metrics.get("rmse_timebase") == "mujoco_sim_time_lowcmd"
        and timing.get("phase_wall_sim_aligned_50ms")
        and float(metrics.get("joint_rmse_mean_rad", 999.0)) <= max_rmse
        and int(sim_root.get("fall_warning_count", 999999)) == 0
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--resume", action="store_true", help="skip completed run artifacts")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--max-seconds", type=float, default=12.0)
    parser.add_argument(
        "--run-retries",
        type=int,
        default=3,
        help="number of clean attempts for a run artifact before failing",
    )
    parser.add_argument(
        "--retry-sleep",
        type=float,
        default=5.0,
        help="seconds to wait between failed clean attempts",
    )
    args = parser.parse_args()

    repo = Path(__file__).resolve().parents[2]
    workspace = repo.parent
    python = repo / ".venv_sim" / "bin" / "python"
    artifacts = repo / "verification" / "artifacts"
    scene = workspace / "unitree_mujoco" / "unitree_robots" / "g1" / "scene_29dof.xml"
    video_dir = artifacts / "comparison_videos_local_scene"
    holo_sim_args = [
        "--scene",
        str(scene),
        "--publish-every",
        "4",
        "--log-every",
        "20",
        "--cmd-log-every",
        "20",
    ]

    for row in ROWS:
        ref = workspace / row.ref_rel
        npz = workspace / row.npz_rel
        for path in (ref, npz, scene):
            if not path.exists():
                raise FileNotFoundError(path)

        sonic_dir = artifacts / row.sonic_run
        if args.resume and complete_run(sonic_dir):
            print(f"[local-scene] skip completed SONIC {row.sonic_run}", flush=True)
        else:
            for attempt in range(1, args.run_retries + 1):
                print(
                    f"[local-scene] SONIC attempt {attempt}/{args.run_retries} "
                    f"{row.sonic_run}",
                    flush=True,
                )
                shutil.rmtree(sonic_dir, ignore_errors=True)
                sonic_sim_args = [
                    "--scene",
                    str(scene),
                    "--publish-every",
                    str(row.sonic_publish_every),
                    "--log-every",
                    "20",
                    "--cmd-log-every",
                    "20",
                ]
                run(
                    [
                        str(python),
                        "verification/scripts/run_motion_sequence.py",
                        row.sonic_run,
                        "--duration",
                        str(row.duration_s),
                        "--no-viewer",
                        "--motion-name",
                        row.motion,
                        "--init-reference",
                        str(ref),
                        "--startup-timeout",
                        str(row.startup_timeout_s),
                        "--playback-timeout",
                        str(row.playback_timeout_s),
                        "--post-release-playback-delay",
                        str(row.sonic_post_release_delay),
                        *sonic_sim_args,
                    ],
                    repo,
                    args.dry_run,
                )
                run([str(python), "verification/scripts/analyze_run.py", str(sonic_dir)], repo, args.dry_run)
                run(
                    [
                        str(python),
                        "verification/scripts/collect_metrics.py",
                        str(sonic_dir),
                        "--mode",
                        "motion",
                    ],
                    repo,
                    args.dry_run,
                )
                if args.dry_run or complete_run(sonic_dir):
                    break
                if attempt == args.run_retries:
                    raise RuntimeError(f"SONIC run did not pass quality gate: {row.sonic_run}")
                print(
                    f"[local-scene] retrying failed SONIC artifact {row.sonic_run}",
                    flush=True,
                )
                time.sleep(args.retry_sleep)

        holo_dir = artifacts / row.holo_run
        if args.resume and complete_run(holo_dir):
            print(f"[local-scene] skip completed HoloMotion {row.holo_run}", flush=True)
        else:
            for attempt in range(1, args.run_retries + 1):
                print(
                    f"[local-scene] HoloMotion attempt {attempt}/{args.run_retries} "
                    f"{row.holo_run}",
                    flush=True,
                )
                shutil.rmtree(holo_dir, ignore_errors=True)
                holo_cmd = [
                    str(python),
                    "verification/scripts/run_holomotion_sequence.py",
                    row.holo_run,
                    "--motion-npz",
                    str(npz),
                    "--motion-name",
                    row.motion,
                    "--init-reference",
                    str(ref),
                    "--duration",
                    str(row.duration_s),
                    "--no-viewer",
                    "--startup-timeout",
                    str(row.startup_timeout_s),
                    "--playback-timeout",
                    str(row.playback_timeout_s),
                    "--domain",
                    str(row.holo_domain),
                    "--pre-release-hold-seconds",
                    str(row.holo_hold_s),
                    "--pre-release-hold-samples",
                    str(row.holo_hold_samples),
                    "--pre-release-mean-abs-threshold",
                    str(row.holo_mean_abs),
                    "--pre-release-max-abs-threshold",
                    str(row.holo_max_abs),
                    *holo_sim_args,
                ]
                if row.holo_tensorrt:
                    holo_cmd.append("--use-tensorrt")
                run(holo_cmd, repo, args.dry_run)
                run([str(python), "verification/scripts/analyze_run.py", str(holo_dir)], repo, args.dry_run)
                run(
                    [
                        str(python),
                        "verification/scripts/collect_holomotion_metrics.py",
                        str(holo_dir),
                        "--motion-npz",
                        str(npz),
                    ],
                    repo,
                    args.dry_run,
                )
                if args.dry_run or complete_run(holo_dir):
                    break
                if attempt == args.run_retries:
                    raise RuntimeError(f"HoloMotion run did not pass quality gate: {row.holo_run}")
                print(
                    f"[local-scene] retrying failed HoloMotion artifact {row.holo_run}",
                    flush=True,
                )
                time.sleep(args.retry_sleep)

        output = video_dir / f"{row.motion}_side_by_side.mp4"
        run(
            [
                str(python),
                "verification/scripts/render_comparison_video.py",
                "--sonic-run",
                str(sonic_dir),
                "--holomotion-run",
                str(holo_dir),
                "--motion-name",
                row.motion,
                "--output",
                str(output),
                "--scene",
                str(scene),
                "--max-seconds",
                str(args.max_seconds),
            ],
            repo,
            args.dry_run,
        )

    run(
        [
            str(python),
            "verification/scripts/verify_local_scene_comparison.py",
            "--artifacts",
            str(artifacts),
        ],
        repo,
        args.dry_run,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
