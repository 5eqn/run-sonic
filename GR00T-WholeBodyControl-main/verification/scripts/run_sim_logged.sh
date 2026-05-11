#!/usr/bin/env bash
set -euo pipefail

run_name="${1:?usage: $0 <run_name>}"
repo_root="$(cd "$(dirname "$0")/../.." && pwd)"
artifact_dir="$repo_root/verification/artifacts/$run_name"
mkdir -p "$artifact_dir"

cd "$repo_root"
export SONIC_SIM_QPOS_LOG="$artifact_dir/sim_root_qpos.csv"
.venv_sim/bin/python gear_sonic/scripts/run_sim_loop.py 2>&1 | tee "$artifact_dir/sim_console.log"
