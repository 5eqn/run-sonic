#!/usr/bin/env python3
"""Run a deterministic motion-tracking MuJoCo/deploy sequence.

The stock deploy binary reads single-key commands from a TTY. This wrapper keeps
that source untouched, drives those keys through a pseudo terminal, and releases
the verification root support only after the deploy process reports CONTROL.
"""

from __future__ import annotations

import argparse
import csv
import fcntl
import os
from pathlib import Path
import pty
import re
import select
import signal
import subprocess
import sys
import threading
import time


def drain_stream(name: str, stream) -> None:
    for line in iter(stream.readline, ""):
        sys.stdout.write(line)
        sys.stdout.flush()
    stream.close()


def wait_support_released(sim_root_log: Path, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if sim_root_log.exists():
            try:
                lines = sim_root_log.read_text().splitlines()[-20:]
            except OSError:
                lines = []
            for line in lines:
                parts = line.split(",")
                if len(parts) >= 18 and parts[17] == "0":
                    return
        time.sleep(0.05)
    raise TimeoutError(f"Timed out waiting for support release in {sim_root_log}")


def terminate(proc: subprocess.Popen, name: str, timeout_s: float = 10.0) -> None:
    if proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        print(f"[sequence] {name} did not terminate; sending SIGKILL", file=sys.stderr)
        proc.kill()
        proc.wait(timeout=timeout_s)


def loaded_motion_names(console_buffer: str) -> list[str]:
    return re.findall(r"Loaded ([^\r\n]+?) \(\d+ timesteps\)", console_buffer)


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


def is_generated_dance(name: str | None) -> bool:
    return bool(name and name.startswith("dance_"))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("run_name")
    parser.add_argument("--duration", type=float, default=240.0)
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--motion-next-count", type=int, default=1)
    parser.add_argument("--motion-name", help="Select this loaded motion by name before CONTROL")
    parser.add_argument("--init-reference", type=Path, required=True)
    parser.add_argument("--startup-timeout", type=float, default=160.0)
    parser.add_argument("--playback-timeout", type=float, default=180.0)
    parser.add_argument(
        "--post-release-playback-delay",
        type=float,
        default=0.0,
        help="seconds to wait after confirmed support release before sending T",
    )
    parser.add_argument(
        "--allow-raw-generated-dance",
        action="store_true",
        help=(
            "Bypass the generated-dance neutral2s launch gate. Use only for "
            "deliberate raw beginning-fall diagnostics."
        ),
    )
    args, sim_extra = parser.parse_known_args()

    if (
        is_generated_dance(args.motion_name)
        and "neutral2s" not in args.motion_name
        and not args.allow_raw_generated_dance
    ):
        raise SystemExit(
            "Generated dance motion tests must include the standard 2s neutral "
            "transition. Select a neutral2s motion name, or pass "
            "--allow-raw-generated-dance only for deliberate beginning-fall diagnostics."
        )

    repo_root = Path(__file__).resolve().parents[2]
    artifact_dir = repo_root / "verification" / "artifacts" / args.run_name
    release_file = artifact_dir / "release_support"
    sim_root_log = artifact_dir / "sim_root_qpos.csv"
    event_log = artifact_dir / "sequence_events.csv"
    artifact_dir.mkdir(parents=True, exist_ok=True)
    event_f = event_log.open("w", newline="")
    event_writer = csv.writer(event_f)
    event_writer.writerow(
        ["event", "monotonic_s", "wall_time_s", "sim_time_s", "support_active", "detail"]
    )

    def log_event(event: str, detail: str = "") -> None:
        sim_time_s, support_active = latest_support_status(sim_root_log)
        event_writer.writerow(
            [
                event,
                f"{time.monotonic():.9f}",
                f"{time.time():.9f}",
                sim_time_s,
                support_active,
                detail,
            ]
        )
        event_f.flush()

    sim_cmd = [
        str(repo_root / "verification" / "scripts" / "run_unitree_mujoco_logged.sh"),
        args.run_name,
        "--duration",
        str(args.duration),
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
    sim_thread = threading.Thread(
        target=drain_stream, args=("sim", sim_proc.stdout), daemon=True
    )
    sim_thread.start()

    master_fd, slave_fd = pty.openpty()
    deploy_cmd = [
        str(repo_root / "verification" / "scripts" / "run_deploy_logged.sh"),
        args.run_name,
    ]
    deploy_proc = subprocess.Popen(
        deploy_cmd,
        cwd=repo_root,
        stdin=slave_fd,
        stdout=slave_fd,
        stderr=slave_fd,
        close_fds=True,
    )
    os.close(slave_fd)
    flags = fcntl.fcntl(master_fd, fcntl.F_GETFL)
    fcntl.fcntl(master_fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)

    buffer = ""
    saw_init = False
    saw_control = False
    saw_playing = False
    saw_complete = False
    deadline = time.monotonic() + args.startup_timeout
    playback_deadline: float | None = None

    def send_key(key: str, label: str) -> None:
        os.write(master_fd, key.encode())
        print(f"[sequence] sent {label}")
        log_event(f"sent_key_{label}", f"key={key!r}")

    try:
        log_event("sequence_start", f"run_name={args.run_name}")
        while True:
            if deploy_proc.poll() is not None:
                raise RuntimeError(f"deploy exited before sequence completed: {deploy_proc.returncode}")
            if sim_proc.poll() is not None:
                raise RuntimeError(f"simulator exited before sequence completed: {sim_proc.returncode}")

            now = time.monotonic()
            if not saw_init and now > deadline:
                raise TimeoutError("Timed out waiting for Init Done")
            if playback_deadline is not None and now > playback_deadline:
                raise TimeoutError("Timed out waiting for motion completion")

            ready, _, _ = select.select([master_fd], [], [], 0.05)
            if not ready:
                continue
            try:
                chunk = os.read(master_fd, 4096).decode(errors="replace")
            except BlockingIOError:
                continue
            if not chunk:
                continue
            sys.stdout.write(chunk)
            sys.stdout.flush()
            buffer += chunk
            buffer = buffer[-20000:]

            if not saw_init and "Init Done" in buffer:
                saw_init = True
                log_event("deploy_init_done")
                motion_next_count = args.motion_next_count
                if args.motion_name:
                    names = loaded_motion_names(buffer)
                    if args.motion_name not in names:
                        raise RuntimeError(
                            f"Motion {args.motion_name!r} was not loaded. Loaded motions: {names}"
                        )
                    motion_next_count = names.index(args.motion_name)
                    print(
                        f"[sequence] selecting motion {args.motion_name} "
                        f"at index {motion_next_count}"
                    )
                    log_event(
                        "motion_selected",
                        f"name={args.motion_name};index={motion_next_count};loaded={names}",
                    )
                for _ in range(motion_next_count):
                    send_key("N", "N")
                    time.sleep(0.2)
                send_key("]", "]")

            if saw_init and not saw_control and "transitioning to CONTROL state" in buffer:
                saw_control = True
                log_event("control_state_observed")
                release_file.parent.mkdir(parents=True, exist_ok=True)
                release_file.touch()
                print(f"[sequence] touched {release_file}")
                log_event("release_file_touched", str(release_file))
                wait_support_released(sim_root_log, timeout_s=30.0)
                print("[sequence] support released")
                log_event("support_release_confirmed")
                if args.post_release_playback_delay > 0.0:
                    time.sleep(args.post_release_playback_delay)
                    log_event(
                        "post_release_playback_delay_elapsed",
                        f"seconds={args.post_release_playback_delay}",
                    )
                send_key("T", "T")
                playback_deadline = time.monotonic() + args.playback_timeout

            if saw_control and not saw_playing and "Playing motion" in buffer:
                saw_playing = True
                log_event("motion_playing_observed")

            if saw_playing and "completed." in buffer:
                saw_complete = True
                print("[sequence] motion completed")
                log_event("motion_completed")
                break

        os.write(master_fd, b"\x03")
        time.sleep(1.0)
        terminate(deploy_proc, "deploy")
        terminate(sim_proc, "simulator")
        return 0 if saw_complete else 1
    except Exception as exc:
        print(f"[sequence] failed: {exc}", file=sys.stderr)
        log_event("sequence_failed", repr(exc))
        try:
            os.write(master_fd, b"\x03")
        except OSError:
            pass
        terminate(deploy_proc, "deploy")
        terminate(sim_proc, "simulator")
        return 1
    finally:
        os.close(master_fd)
        event_f.close()


if __name__ == "__main__":
    raise SystemExit(main())
