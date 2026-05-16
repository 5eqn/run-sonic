#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$repo_root"

process_pattern='run_unitree_mujoco_logged|run_sim_loop.py|g1_deploy_onnx_ref|release_unitree_support|unitree_mujoco|mujoco|ffmpeg|git clone.*GR00T-WholeBody'
if ps -eo pid,args | rg "$process_pattern" | rg -v 'rg ' >/tmp/sonic_unitree_scene_processes.txt; then
  echo "Refusing to start because another SONIC/MuJoCo/deploy/download process is active:" >&2
  cat /tmp/sonic_unitree_scene_processes.txt >&2
  exit 1
fi

motion_run="${1:-unitree_scene_motion_review}"
velocity_run="${2:-unitree_scene_velocity_review}"
workspace_root="$(cd "$repo_root/.." && pwd)"
unitree_scene="$workspace_root/unitree_mujoco/unitree_robots/g1/scene_29dof.xml"
init_reference="$repo_root/gear_sonic_deploy/reference/example/macarena_001__A545_M"

python_bin="$repo_root/.venv_sim/bin/python"
common_sim_args=(
  --scene "$unitree_scene"
  --publish-every 4
  --log-every 20
  --cmd-log-every 20
)

"$python_bin" verification/scripts/run_motion_sequence.py "$motion_run" \
  --duration 90 \
  --no-viewer \
  --init-reference "$init_reference" \
  "${common_sim_args[@]}"

"$python_bin" verification/scripts/analyze_run.py "verification/artifacts/$motion_run"
"$python_bin" verification/scripts/collect_metrics.py "verification/artifacts/$motion_run" --mode motion
"$python_bin" verification/scripts/render_run_video.py "verification/artifacts/$motion_run" \
  --mode motion \
  --scene "$unitree_scene" \
  --fps 30 \
  --max-seconds 12

"$python_bin" verification/scripts/run_velocity_sequence.py "$velocity_run" \
  --duration 120 \
  --no-viewer \
  --drive-seconds 12 \
  --settle-seconds 3 \
  --mode-key 2 \
  --move-key W \
  "${common_sim_args[@]}"

"$python_bin" verification/scripts/analyze_run.py "verification/artifacts/$velocity_run"
"$python_bin" verification/scripts/collect_metrics.py "verification/artifacts/$velocity_run" --mode velocity
"$python_bin" verification/scripts/render_run_video.py "verification/artifacts/$velocity_run" \
  --mode velocity \
  --scene "$unitree_scene" \
  --fps 30 \
  --max-seconds 12

echo "Unitree-scene motion artifacts:   $repo_root/verification/artifacts/$motion_run"
echo "Unitree-scene velocity artifacts: $repo_root/verification/artifacts/$velocity_run"
