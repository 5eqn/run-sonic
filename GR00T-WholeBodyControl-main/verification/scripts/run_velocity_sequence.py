#!/usr/bin/env python3
"""Run a deterministic keyboard-planner velocity-tracking sequence."""

from __future__ import annotations

import argparse
import fcntl
import os
from pathlib import Path
import pty
import select
import subprocess
import sys
import threading
import time


def drain_stream(stream) -> None:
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
        print(f"[velocity] {name} did not terminate; sending SIGKILL", file=sys.stderr)
        proc.kill()
        proc.wait(timeout=timeout_s)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("run_name")
    parser.add_argument("--duration", type=float, default=180.0)
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--startup-timeout", type=float, default=160.0)
    parser.add_argument("--planner-timeout", type=float, default=40.0)
    parser.add_argument("--drive-seconds", type=float, default=30.0)
    parser.add_argument("--settle-seconds", type=float, default=5.0)
    parser.add_argument("--key-period", type=float, default=0.10)
    parser.add_argument("--mode-key", default="1")
    parser.add_argument("--move-key", default="W")
    args, sim_extra = parser.parse_known_args()

    repo_root = Path(__file__).resolve().parents[2]
    artifact_dir = repo_root / "verification" / "artifacts" / args.run_name
    release_file = artifact_dir / "release_support"
    sim_root_log = artifact_dir / "sim_root_qpos.csv"

    sim_cmd = [
        str(repo_root / "verification" / "scripts" / "run_unitree_mujoco_logged.sh"),
        args.run_name,
        "--duration",
        str(args.duration),
    ]
    if args.no_viewer:
        sim_cmd.append("--no-viewer")
    sim_cmd.extend(sim_extra)

    sim_proc = subprocess.Popen(
        sim_cmd,
        cwd=repo_root,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    threading.Thread(target=drain_stream, args=(sim_proc.stdout,), daemon=True).start()

    master_fd, slave_fd = pty.openpty()
    deploy_proc = subprocess.Popen(
        [str(repo_root / "verification" / "scripts" / "run_deploy_logged.sh"), args.run_name],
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
    saw_planner = False
    released = False
    driving = False
    drive_start: float | None = None
    last_key = 0.0
    deadline = time.monotonic() + args.startup_timeout
    planner_deadline: float | None = None

    def send_key(key: str, label: str) -> None:
        os.write(master_fd, key.encode())
        print(f"[velocity] sent {label}")

    try:
        while True:
            if deploy_proc.poll() is not None:
                raise RuntimeError(f"deploy exited early: {deploy_proc.returncode}")
            if sim_proc.poll() is not None:
                raise RuntimeError(f"simulator exited early: {sim_proc.returncode}")

            now = time.monotonic()
            if not saw_init and now > deadline:
                raise TimeoutError("Timed out waiting for Init Done")
            if planner_deadline is not None and not saw_planner and now > planner_deadline:
                raise TimeoutError("Timed out waiting for planner initialization")

            if driving:
                assert drive_start is not None
                if now - drive_start < args.drive_seconds:
                    if now - last_key >= args.key_period:
                        os.write(master_fd, args.move_key.encode())
                        last_key = now
                elif now - drive_start >= args.drive_seconds + args.settle_seconds:
                    print("[velocity] drive window completed")
                    break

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
            buffer = buffer[-24000:]

            if not saw_init and "Init Done" in buffer:
                saw_init = True
                send_key("]", "]")

            if saw_init and not saw_control and "transitioning to CONTROL state" in buffer:
                saw_control = True
                send_key("\n", "ENTER")
                planner_deadline = time.monotonic() + args.planner_timeout

            if saw_control and not saw_planner and "motion name is planner_motion" in buffer:
                saw_planner = True
                send_key(args.mode_key, args.mode_key)
                release_file.parent.mkdir(parents=True, exist_ok=True)
                release_file.touch()
                print(f"[velocity] touched {release_file}")
                wait_support_released(sim_root_log, timeout_s=30.0)
                print("[velocity] support released")
                driving = True
                drive_start = time.monotonic()
                last_key = 0.0

        os.write(master_fd, b"\x03")
        time.sleep(1.0)
        terminate(deploy_proc, "deploy")
        terminate(sim_proc, "simulator")
        return 0
    except Exception as exc:
        print(f"[velocity] failed: {exc}", file=sys.stderr)
        try:
            os.write(master_fd, b"\x03")
        except OSError:
            pass
        terminate(deploy_proc, "deploy")
        terminate(sim_proc, "simulator")
        return 1
    finally:
        os.close(master_fd)


if __name__ == "__main__":
    raise SystemExit(main())
