#!/usr/bin/env python3
"""Run a release-proof HoloMotion motion sequence with the shared DDS bridge."""

from __future__ import annotations

import argparse
import csv
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time


def drain_stream(stream) -> None:
    for line in iter(stream.readline, ""):
        sys.stdout.write(line)
        sys.stdout.flush()
    stream.close()


def terminate(proc: subprocess.Popen, name: str, timeout_s: float = 10.0) -> None:
    if proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        print(f"[holomotion-sequence] {name} did not terminate; sending SIGKILL", file=sys.stderr)
        proc.kill()
        proc.wait(timeout=timeout_s)


def latest_support_status(sim_root_log: Path) -> tuple[str, str]:
    if not sim_root_log.exists():
        return "", ""
    try:
        lines = sim_root_log.read_text().splitlines()
    except OSError:
        return "", ""
    for line in reversed(lines[1:]):
        parts = line.split(",")
        if len(parts) >= 18:
            return parts[1], parts[17]
    return "", ""


def wait_support_released(sim_root_log: Path, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        sim_time, support = latest_support_status(sim_root_log)
        if sim_time and support == "0":
            return
        time.sleep(0.05)
    raise TimeoutError(f"Timed out waiting for support release in {sim_root_log}")


def wait_policy_event(event_log: Path, event: str, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if event_log.exists():
            try:
                text = event_log.read_text()
            except OSError:
                text = ""
            if event in text:
                return
        time.sleep(0.05)
    raise TimeoutError(f"Timed out waiting for {event} in {event_log}")


def wait_policy_hold_converged(
    policy_log: Path,
    min_samples: int,
    mean_abs_threshold: float,
    max_abs_threshold: float,
    timeout_s: float,
) -> tuple[int, float, float]:
    def _safe_float(value: object) -> float | None:
        if value in (None, ""):
            return None
        try:
            return float(value)
        except (TypeError, ValueError):
            return None

    deadline = time.monotonic() + timeout_s
    last_error = "no policy log rows"
    while time.monotonic() < deadline:
        if policy_log.exists():
            try:
                rows = list(csv.DictReader(policy_log.open()))
            except (OSError, csv.Error):
                rows = []
            valid_rows = []
            for row in rows:
                target = [_safe_float(row.get(f"target_q_{i}")) for i in range(29)]
                measured = [_safe_float(row.get(f"measured_q_{i}")) for i in range(29)]
                if any(v is None for v in target) or any(v is None for v in measured):
                    continue
                valid_rows.append((target, measured))
            if len(valid_rows) >= min_samples:
                sample = valid_rows[-min_samples:]
                mean_errors = []
                max_errors = []
                for target, measured in sample:
                    abs_err = [abs(a - b) for a, b in zip(target, measured)]
                    mean_errors.append(sum(abs_err) / len(abs_err))
                    max_errors.append(max(abs_err))
                mean_abs = sum(mean_errors) / len(mean_errors)
                max_abs = max(max_errors)
                if mean_abs <= mean_abs_threshold and max_abs <= max_abs_threshold:
                    return len(valid_rows), mean_abs, max_abs
                last_error = (
                    f"samples={len(valid_rows)} mean_abs={mean_abs:.6f} "
                    f"max_abs={max_abs:.6f}"
                )
        time.sleep(0.1)
    raise TimeoutError(f"Timed out waiting for HoloMotion hold convergence: {last_error}")


def is_generated_dance(name: str | None) -> bool:
    return bool(name and name.startswith("dance_"))


def validate_holomotion_npz(repo_root: Path, path: Path, allow_raw: bool) -> None:
    cmd = [
        str(repo_root.parent / ".venv_motion" / "bin" / "python"),
        str(repo_root / "verification" / "scripts" / "validate_holomotion_npz.py"),
        str(path),
    ]
    if allow_raw:
        cmd.append("--allow-raw-generated-dance")
    result = subprocess.run(
        cmd,
        cwd=repo_root.parent,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if result.returncode != 0:
        message = result.stdout.rstrip()
        for line in reversed(message.splitlines()):
            if line.startswith("ValueError: "):
                message = line.removeprefix("ValueError: ")
                break
        raise SystemExit(message or f"{path}: HoloMotion NPZ validation failed")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("run_name")
    parser.add_argument("--motion-npz", type=Path, required=True)
    parser.add_argument("--motion-name")
    parser.add_argument("--init-reference", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=120.0)
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--startup-timeout", type=float, default=120.0)
    parser.add_argument("--playback-timeout", type=float, default=120.0)
    parser.add_argument("--domain", type=int, default=0)
    parser.add_argument("--interface", default="lo")
    parser.add_argument("--publish-every", type=int, default=4)
    parser.add_argument("--log-every", type=int, default=20)
    parser.add_argument("--cmd-log-every", type=int, default=20)
    parser.add_argument("--pre-release-hold-seconds", type=float, default=2.0)
    parser.add_argument("--pre-release-hold-samples", type=int, default=20)
    parser.add_argument("--pre-release-mean-abs-threshold", type=float, default=0.08)
    parser.add_argument("--pre-release-max-abs-threshold", type=float, default=0.35)
    parser.add_argument(
        "--use-tensorrt",
        action="store_true",
        help="Run HoloMotion policy through ONNX Runtime TensorRT EP when available.",
    )
    parser.add_argument("--allow-raw-generated-dance", action="store_true")
    args, sim_extra = parser.parse_known_args()

    repo_root = Path(__file__).resolve().parents[2]
    validate_holomotion_npz(repo_root, args.motion_npz, args.allow_raw_generated_dance)
    motion_label = args.motion_name or args.motion_npz.stem
    if (
        is_generated_dance(motion_label)
        and "neutral2s" not in motion_label
        and not args.allow_raw_generated_dance
    ):
        raise SystemExit(
            "Generated dance HoloMotion tests must include the standard 2s neutral transition."
        )

    artifact_dir = repo_root / "verification" / "artifacts" / args.run_name
    artifact_dir.mkdir(parents=True, exist_ok=True)
    release_file = artifact_dir / "release_support"
    start_file = artifact_dir / "start_motion"
    release_file.unlink(missing_ok=True)
    start_file.unlink(missing_ok=True)
    sim_root_log = artifact_dir / "sim_root_qpos.csv"
    event_log = artifact_dir / "sequence_events.csv"
    policy_event_log = artifact_dir / "holomotion_sequence_events.csv"
    policy_log = artifact_dir / "holomotion_policy_log.csv"
    event_f = event_log.open("w", newline="")
    writer = csv.writer(event_f)
    writer.writerow(["event", "monotonic_s", "wall_time_s", "sim_time_s", "support_active", "detail"])

    def log_event(event: str, detail: str = "") -> None:
        sim_time, support = latest_support_status(sim_root_log)
        writer.writerow([event, f"{time.monotonic():.9f}", f"{time.time():.9f}", sim_time, support, detail])
        event_f.flush()

    sim_cmd = [
        str(repo_root / "verification" / "scripts" / "run_unitree_mujoco_logged.sh"),
        args.run_name,
        "--duration",
        str(args.duration),
        "--domain",
        str(args.domain),
        "--interface",
        args.interface,
        "--release-file",
        str(release_file),
        "--publish-every",
        str(args.publish_every),
        "--log-every",
        str(args.log_every),
        "--cmd-log-every",
        str(args.cmd_log_every),
    ]
    if args.no_viewer:
        sim_cmd.append("--no-viewer")
    sim_cmd.extend(sim_extra)

    env = os.environ.copy()
    env["SONIC_INIT_REFERENCE"] = str(args.init_reference)
    sim_proc = subprocess.Popen(
        sim_cmd,
        cwd=repo_root,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    sim_thread = threading.Thread(target=drain_stream, args=(sim_proc.stdout,), daemon=True)
    sim_thread.start()

    policy_cmd = [
        str(repo_root.parent / ".venv_motion" / "bin" / "python"),
        str(repo_root / "verification" / "scripts" / "run_holomotion_policy_dds.py"),
        "--motion-npz",
        str(args.motion_npz),
        "--motion-name",
        motion_label,
        "--artifact-dir",
        str(artifact_dir),
        "--start-file",
        str(start_file),
        "--domain",
        str(args.domain),
        "--interface",
        args.interface,
        "--use-cuda",
    ]
    if args.use_tensorrt:
        policy_cmd.append("--use-tensorrt")
    cuda_lib_base = repo_root.parent / ".venv_motion" / "lib" / "python3.10" / "site-packages" / "nvidia"
    policy_env = os.environ.copy()
    cuda_libs = [
        cuda_lib_base / "cublas" / "lib",
        cuda_lib_base / "cudnn" / "lib",
        cuda_lib_base / "cuda_runtime" / "lib",
        cuda_lib_base / "cufft" / "lib",
        cuda_lib_base / "curand" / "lib",
        cuda_lib_base / "cusolver" / "lib",
        cuda_lib_base / "cusparse" / "lib",
        cuda_lib_base / "nvtx" / "lib",
    ]
    existing_ld = policy_env.get("LD_LIBRARY_PATH", "")
    policy_env["LD_LIBRARY_PATH"] = ":".join(str(p) for p in cuda_libs) + (f":{existing_ld}" if existing_ld else "")

    policy_proc = subprocess.Popen(
        policy_cmd,
        cwd=repo_root.parent,
        env=policy_env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    policy_thread = threading.Thread(target=drain_stream, args=(policy_proc.stdout,), daemon=True)
    policy_thread.start()

    try:
        log_event("sequence_start", f"run_name={args.run_name};motion={motion_label}")
        wait_policy_event(policy_event_log, "policy_ready", args.startup_timeout)
        log_event("control_state_observed", "holomotion_policy_ready")
        if args.pre_release_hold_seconds > 0:
            time.sleep(float(args.pre_release_hold_seconds))
            log_event(
                "pre_release_hold_elapsed",
                f"seconds={args.pre_release_hold_seconds}",
            )
        rows, mean_abs, max_abs = wait_policy_hold_converged(
            policy_log,
            min_samples=max(1, int(args.pre_release_hold_samples)),
            mean_abs_threshold=float(args.pre_release_mean_abs_threshold),
            max_abs_threshold=float(args.pre_release_max_abs_threshold),
            timeout_s=max(1.0, float(args.startup_timeout)),
        )
        log_event(
            "pre_release_hold_converged",
            f"rows={rows};mean_abs={mean_abs:.6f};max_abs={max_abs:.6f}",
        )
        release_file.touch()
        log_event("release_file_touched", str(release_file))
        wait_support_released(sim_root_log, timeout_s=30.0)
        log_event("support_release_confirmed")
        start_file.touch()
        log_event("sent_key_T", "start_motion_file")
        wait_policy_event(policy_event_log, "motion_start_observed", 30.0)
        log_event("motion_playing_observed")
        wait_policy_event(policy_event_log, "motion_completed", args.playback_timeout)
        log_event("motion_completed")
        terminate(policy_proc, "holomotion_policy")
        terminate(sim_proc, "simulator")
        return 0
    except Exception as exc:
        print(f"[holomotion-sequence] failed: {exc}", file=sys.stderr)
        log_event("sequence_failed", repr(exc))
        terminate(policy_proc, "holomotion_policy")
        terminate(sim_proc, "simulator")
        return 1
    finally:
        event_f.close()


if __name__ == "__main__":
    raise SystemExit(main())
