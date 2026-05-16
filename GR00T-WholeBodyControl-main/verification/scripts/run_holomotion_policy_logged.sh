#!/usr/bin/env bash
set -eo pipefail

usage() {
  cat >&2 <<'EOF'
usage: run_holomotion_policy_logged.sh <run_name> [motion_name] [motion_npz] [extra policy args...]

Defaults:
  motion_name: squat_001__A359_neutral2s
  motion_npz:  /workspace/run-sonic/HoloMotion/deployment/unitree_g1_ros2_29dof/src/motion_data/<motion_name>_holomotion.npz

Environment:
  HOLOMOTION_DDS_DOMAIN     DDS domain, default 0
  HOLOMOTION_DDS_INTERFACE  DDS interface, default lo
EOF
}

if [[ $# -lt 1 ]]; then
  usage
  exit 2
fi

run_name="$1"
shift

repo_root="$(cd "$(dirname "$0")/../.." && pwd)"
workspace_root="$(cd "$repo_root/.." && pwd)"
motion_dir="$workspace_root/HoloMotion/deployment/unitree_g1_ros2_29dof/src/motion_data"
artifact_dir="$repo_root/verification/artifacts/$run_name"
mkdir -p "$artifact_dir"
rm -f "$artifact_dir/start_motion" "$artifact_dir/control_started"

motion_name="squat_001__A359_neutral2s"
if [[ $# -gt 0 && "$1" != --* ]]; then
  motion_name="$1"
  shift
fi

motion_npz="$motion_dir/${motion_name}_holomotion.npz"
if [[ $# -gt 0 && "$1" != --* ]]; then
  motion_npz="$1"
  shift
fi

exec "$workspace_root/.venv_motion/bin/python" \
  "$repo_root/verification/scripts/run_holomotion_policy_dds.py" \
  --motion-npz "$motion_npz" \
  --motion-name "$motion_name" \
  --artifact-dir "$artifact_dir" \
  --start-file "$artifact_dir/start_motion" \
  --control-file "$artifact_dir/control_started" \
  --domain "${HOLOMOTION_DDS_DOMAIN:-0}" \
  --interface "${HOLOMOTION_DDS_INTERFACE:-lo}" \
  --motion-dir "$motion_dir" \
  --use-cuda \
  --keyboard-start \
  "$@"
