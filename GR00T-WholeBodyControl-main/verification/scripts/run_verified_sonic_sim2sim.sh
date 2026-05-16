#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$repo_root"

process_pattern='run_unitree_mujoco_logged|run_sim_loop.py|g1_deploy_onnx_ref|release_unitree_support|unitree_mujoco|mujoco|ffmpeg|git clone.*GR00T-WholeBody'
if ps -eo pid,args | rg "$process_pattern" | rg -v 'rg ' >/tmp/sonic_sim2sim_processes.txt; then
  echo "Refusing to start because another SONIC/MuJoCo/deploy/download process is active:" >&2
  cat /tmp/sonic_sim2sim_processes.txt >&2
  exit 1
fi

motion_run="${1:-macarena_sequence_fastbridge_review}"
velocity_run="${2:-velocity_walk_fastbridge_review}"
init_reference="$repo_root/gear_sonic_deploy/reference/example/macarena_001__A545_M"

python_bin="$repo_root/.venv_sim/bin/python"
common_sim_args=(--publish-every 4 --log-every 20 --cmd-log-every 20)

"$python_bin" verification/scripts/run_motion_sequence.py "$motion_run" \
  --duration 240 \
  --no-viewer \
  --init-reference "$init_reference" \
  "${common_sim_args[@]}"

"$python_bin" verification/scripts/analyze_run.py "verification/artifacts/$motion_run"
"$python_bin" verification/scripts/collect_metrics.py "verification/artifacts/$motion_run" --mode motion
"$python_bin" verification/scripts/render_run_video.py "verification/artifacts/$motion_run" \
  --mode motion \
  --fps 30 \
  --max-seconds 20

"$python_bin" verification/scripts/run_velocity_sequence.py "$velocity_run" \
  --duration 180 \
  --no-viewer \
  --drive-seconds 20 \
  --settle-seconds 5 \
  --mode-key 2 \
  --move-key W \
  "${common_sim_args[@]}"

"$python_bin" verification/scripts/analyze_run.py "verification/artifacts/$velocity_run"
"$python_bin" verification/scripts/collect_metrics.py "verification/artifacts/$velocity_run" --mode velocity
"$python_bin" verification/scripts/render_run_video.py "verification/artifacts/$velocity_run" \
  --mode velocity \
  --fps 30 \
  --max-seconds 20

echo "Motion artifacts:   $repo_root/verification/artifacts/$motion_run"
echo "Velocity artifacts: $repo_root/verification/artifacts/$velocity_run"
