#!/usr/bin/env bash
set -eo pipefail

run_name="${1:?usage: $0 <run_name>}"
repo_root="$(cd "$(dirname "$0")/../.." && pwd)"
artifact_dir="$repo_root/verification/artifacts/$run_name"
mkdir -p "$artifact_dir/csv"
zmq_out_port="${ZMQ_OUT_PORT:-$((15557 + ($$ % 20000)))}"

cd "$repo_root/gear_sonic_deploy"
set +e
source scripts/setup_env.sh
set -e
target/release/g1_deploy_onnx_ref \
  lo \
  policy/release/model_decoder.onnx \
  reference/example/ \
  --obs-config policy/release/observation_config.yaml \
  --encoder-file policy/release/model_encoder.onnx \
  --planner-file planner/target_vel/V2/planner_sonic.onnx \
  --input-type keyboard \
  --output-type zmq \
  --zmq-host localhost \
  --zmq-out-port "$zmq_out_port" \
  --disable-crc-check \
  --enable-csv-logs \
  --logs-dir "$artifact_dir/csv" \
  --target-motion-logfile "$artifact_dir/target_motion.csv" \
  --planner-motion-logfile "$artifact_dir/planner_motion.csv" \
  --policy-input-logfile "$artifact_dir/policy_input.csv" \
  2>&1 | tee "$artifact_dir/deploy_console.log"
