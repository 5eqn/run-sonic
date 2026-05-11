#!/usr/bin/env bash
set -euo pipefail

run_name="${1:?usage: $0 <run_name> [extra python args...]}"
shift || true

repo_root="$(cd "$(dirname "$0")/../.." && pwd)"
workspace_root="$(cd "$repo_root/.." && pwd)"
artifact_dir="$repo_root/verification/artifacts/$run_name"
scene="$repo_root/gear_sonic/data/robot_model/model_data/g1/scene_43dof.xml"
release_file="$artifact_dir/release_support"
init_reference="${SONIC_INIT_REFERENCE:-}"

mkdir -p "$artifact_dir"
rm -f "$release_file"
cd "$repo_root"

cmd=(.venv_sim/bin/python verification/scripts/run_unitree_mujoco_logged.py
  --scene "$scene" \
  --log "$artifact_dir/sim_root_qpos.csv" \
  --domain 0 \
  --interface lo \
  --cmd-log "$artifact_dir/lowcmd.csv" \
  --release-file "$release_file" \
)

if [[ -n "$init_reference" ]]; then
  cmd+=(--init-reference "$init_reference")
fi

exec "${cmd[@]}" "$@" 2>&1 | tee "$artifact_dir/sim_console.log"
