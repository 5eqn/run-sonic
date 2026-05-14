#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR=${ROOT_DIR:-/workspace/run-sonic}
PYTHON_BIN=${PYTHON_BIN:-"$ROOT_DIR/.venv_motion/bin/python"}
HOLOMOTION_DIR=${HOLOMOTION_DIR:-"$ROOT_DIR/HoloMotion"}
ONNX_PATH=${ONNX_PATH:-"$HOLOMOTION_DIR/deployment/unitree_g1_ros2_29dof/src/models/motion_tracking_model/exported/model.onnx"}
ROBOT_XML=${ROBOT_XML:-"$HOLOMOTION_DIR/assets/robots/unitree/G1/29dof/scene_29dof.xml"}

if [[ $# -lt 1 ]]; then
  echo "usage: $0 MOTION_NPZ [hydra overrides...]" >&2
  exit 2
fi

MOTION_NPZ=$1
shift

if [[ "$(basename "$MOTION_NPZ")" == dance_* && "$(basename "$MOTION_NPZ")" != *neutral2s* ]]; then
  cat >&2 <<'EOF'
Generated dance HoloMotion evals must use the standard 2s neutral transition.
Pass a *_neutral2s_holomotion.npz file, or set ALLOW_RAW_GENERATED_DANCE=1 only
for deliberate raw beginning-fall diagnostics.
EOF
  if [[ "${ALLOW_RAW_GENERATED_DANCE:-0}" != "1" ]]; then
    exit 2
  fi
fi

validate_args=("$MOTION_NPZ")
if [[ "${ALLOW_RAW_GENERATED_DANCE:-0}" == "1" ]]; then
  validate_args+=("--allow-raw-generated-dance")
fi
"$PYTHON_BIN" "$ROOT_DIR/GR00T-WholeBodyControl-main/verification/scripts/validate_holomotion_npz.py" "${validate_args[@]}" >/dev/null

CUDA_LIB_BASE="$ROOT_DIR/.venv_motion/lib/python3.10/site-packages/nvidia"
export PYTHONPATH="$HOLOMOTION_DIR${PYTHONPATH:+:$PYTHONPATH}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export HYDRA_FULL_ERROR="${HYDRA_FULL_ERROR:-1}"
export LD_LIBRARY_PATH="$CUDA_LIB_BASE/cublas/lib:$CUDA_LIB_BASE/cudnn/lib:$CUDA_LIB_BASE/cuda_runtime/lib:$CUDA_LIB_BASE/cufft/lib:$CUDA_LIB_BASE/curand/lib:$CUDA_LIB_BASE/cusolver/lib:$CUDA_LIB_BASE/cusparse/lib:$CUDA_LIB_BASE/nvtx/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

exec "$PYTHON_BIN" "$HOLOMOTION_DIR/holomotion/src/evaluation/eval_mujoco_sim2sim.py" \
  +base_dir="$ROOT_DIR/motion_pipeline_out/holomotion_eval_logs" \
  +experiment_name=sonic_neutral2s_holomotion \
  +train_hdf5_roots=[] \
  record_video=false \
  headless=true \
  camera_tracking=true \
  camera_distance=7.0 \
  +model_type=holomotion \
  use_gpu=true \
  +gpu_id=0 \
  dump_npzs=true \
  dump_onnx_io_npy=false \
  calc_per_clip_metrics=false \
  generate_report=false \
  policy_action_delay_step=0 \
  action_delay_type=step \
  +ckpt_onnx_path="$ONNX_PATH" \
  +motion_npz_path="$MOTION_NPZ" \
  robot_xml_path="$ROBOT_XML" \
  "$@"
