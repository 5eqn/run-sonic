#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "usage: $0 <run_name> [--lower-count N] [--lower-sleep SEC] [--settle-sleep SEC] [--no-release]"
}

run_name="${1:-}"
if [[ -z "$run_name" || "$run_name" == "-h" || "$run_name" == "--help" ]]; then
  usage
  exit 1
fi
shift

lower_count=2
lower_sleep=2
settle_sleep=3
do_release=1

while [[ $# -gt 0 ]]; do
  case "$1" in
    --lower-count)
      lower_count="${2:?missing value for --lower-count}"
      shift 2
      ;;
    --lower-sleep)
      lower_sleep="${2:?missing value for --lower-sleep}"
      shift 2
      ;;
    --settle-sleep)
      settle_sleep="${2:?missing value for --settle-sleep}"
      shift 2
      ;;
    --no-release)
      do_release=0
      shift
      ;;
    *)
      usage
      exit 1
      ;;
  esac
done

repo_root="$(cd "$(dirname "$0")/../.." && pwd)"
run_dir="$repo_root/verification/artifacts/$run_name"
deploy_log="$run_dir/deploy_console.log"

if [[ -f "$deploy_log" ]]; then
  deadline=$((SECONDS + 90))
  until grep -q "Init Done" "$deploy_log"; do
    if (( SECONDS >= deadline )); then
      echo "Timed out waiting for Init Done in $deploy_log" >&2
      exit 1
    fi
    sleep 1
  done
else
  echo "No deploy_console.log found; sleeping 8s before lowering support." >&2
  sleep 8
fi

for _ in $(seq 1 "$lower_count"); do
  "$repo_root/verification/scripts/send_mujoco_key.py" 7
  sleep "$lower_sleep"
done

echo "Lowered elastic support with $lower_count keypresses; settling for ${settle_sleep}s."
sleep "$settle_sleep"

if (( do_release )); then
  "$repo_root/verification/scripts/send_mujoco_key.py" 9
  echo "Released elastic support."
fi
