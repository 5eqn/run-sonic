#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "usage: $0 <run_name> [--settle-sleep SEC] [--no-wait-control-start] [--holomotion-policy]"
}

run_name="${1:-}"
if [[ -z "$run_name" || "$run_name" == "-h" || "$run_name" == "--help" ]]; then
  usage
  exit 1
fi
shift

settle_sleep=2
wait_control_start=1
holomotion_policy=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --settle-sleep)
      settle_sleep="${2:?missing value for --settle-sleep}"
      shift 2
      ;;
    --no-wait-control-start)
      wait_control_start=0
      shift
      ;;
    --holomotion-policy)
      holomotion_policy=1
      wait_control_start=0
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
holomotion_event_log="$run_dir/holomotion_sequence_events.csv"
holomotion_control_file="$run_dir/control_started"
holomotion_policy_log="$run_dir/holomotion_policy_log.csv"
release_file="$run_dir/release_support"
sim_log="$run_dir/sim_console.log"
sim_root_log="$run_dir/sim_root_qpos.csv"

if [[ "$holomotion_policy" == "1" ]]; then
  deadline=$((SECONDS + 120))
  until [[ -f "$holomotion_control_file" ]] || \
        { [[ -f "$holomotion_event_log" ]] && grep -q "control_file_touched" "$holomotion_event_log"; }; do
    if (( SECONDS >= deadline )); then
      echo "Timed out waiting for HoloMotion CONTROL marker in $holomotion_control_file" >&2
      exit 1
    fi
    sleep 0.05
  done

  deadline=$((SECONDS + 120))
  until [[ -f "$holomotion_event_log" ]] && grep -q "policy_ready" "$holomotion_event_log"; do
    if (( SECONDS >= deadline )); then
      echo "Timed out waiting for policy_ready in $holomotion_event_log" >&2
      exit 1
    fi
    sleep 0.05
  done

  deadline=$((SECONDS + 120))
  until [[ -f "$holomotion_event_log" ]] && grep -q "prestart_hold_cmd_published" "$holomotion_event_log"; do
    if (( SECONDS >= deadline )); then
      echo "Timed out waiting for prestart hold commands in $holomotion_event_log" >&2
      exit 1
    fi
    sleep 0.05
  done

  deadline=$((SECONDS + 120))
  until [[ -f "$holomotion_policy_log" ]] && \
        awk -F, 'NR > 1 && $3 == -1 { count += 1 } END { exit !(count >= 20) }' "$holomotion_policy_log"; do
    if (( SECONDS >= deadline )); then
      echo "Timed out waiting for 20 HoloMotion idle hold command rows in $holomotion_policy_log" >&2
      exit 1
    fi
    sleep 0.05
  done
else
  deadline=$((SECONDS + 120))
  until [[ -f "$deploy_log" ]] && grep -q "Init Done" "$deploy_log"; do
    if (( SECONDS >= deadline )); then
      echo "Timed out waiting for Init Done in $deploy_log" >&2
      exit 1
    fi
    sleep 0.05
  done

  if [[ "$wait_control_start" == "1" ]]; then
    deadline=$((SECONDS + 120))
    until grep -q "transitioning to CONTROL state" "$deploy_log"; do
      if (( SECONDS >= deadline )); then
        echo "Timed out waiting for CONTROL state in $deploy_log" >&2
        exit 1
      fi
      sleep 0.05
    done
  fi
fi

sleep "$settle_sleep"
touch "$release_file"

deadline=$((SECONDS + 30))
until { [[ -f "$sim_log" ]] && grep -q "pre-control support released" "$sim_log"; } || \
      { [[ -f "$sim_root_log" ]] && tail -n 20 "$sim_root_log" | awk -F, 'NR > 1 && $18 == 0 { found=1 } END { exit !found }'; }; do
  if (( SECONDS >= deadline )); then
    echo "Touched $release_file, but timed out waiting for simulator release log" >&2
    exit 1
  fi
  sleep 0.05
done

echo "Released Unitree pre-control support via $release_file"
