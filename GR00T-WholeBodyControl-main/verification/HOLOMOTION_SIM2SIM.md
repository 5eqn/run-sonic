# HoloMotion Sim2Sim Work Log

This file records the HoloMotion verification work requested in `TRACKER.md`.
The goal is to compare HoloMotion motion tracking with SONIC using comparable
reference clips and, where possible, the same decoupled simulator/release
standard used for SONIC.

## Current Environment Finding

CUDA is available in the container (`nvidia-smi` sees seven RTX 3090 GPUs).
The checked-out HoloMotion deploy workspace contains installed motion and
velocity models under:

- `HoloMotion/deployment/unitree_g1_ros2_29dof/src/models/motion_tracking_model/`
- `HoloMotion/deployment/unitree_g1_ros2_29dof/src/models/velocity_tracking_model/`

However, the current shell does not expose a system ROS2 install (`ros2` is not
on `PATH`, `/opt/ros/humble/setup.bash` is absent, and `/opt/rmo` is absent).
That blocks launching the stock HoloMotion ROS2 deployment node directly from
this container session. Until ROS2 is installed or exposed, use the standalone
HoloMotion MuJoCo evaluator only as fallback evidence and document that it is
not the same release-proof real-robot bridge standard.

Additional standalone evaluator setup completed on 2026-05-14:

- `.venv_motion` has CUDA Torch working and now includes `onnx`,
  `onnxruntime-gpu==1.18.1`, `ray`, and `loguru`.
- CUDA 11 provider libraries were installed into `.venv_motion` for ONNX
  Runtime. With the wrapper below, HoloMotion policy sessions report providers
  `['CUDAExecutionProvider', 'CPUExecutionProvider']`.
- `pip check`, `torch.cuda.is_available()`, and `nvidia-smi` were rechecked
  after the dependency changes.
- The HoloMotion G1 mesh symlink
  `HoloMotion/assets/robots/unitree/G1/meshes` now resolves to the existing
  Unitree meshes under `/workspace/run-sonic/unitree_mujoco/unitree_robots/g1/meshes`.

## GMR to HoloMotion NPZ Conversion

Script:

- `verification/scripts/gmr_to_holomotion_npz.py`

Validation:

- `verification/scripts/validate_holomotion_npz.py`

Approach:

- Read cached GMR pickles from `motion_pipeline_out/sonic_pipeline/04_gmr_robot`.
- Apply the same 2.0s neutral intro/outro helper used for SONIC dance
  preprocessing to every generated dance full-run or cut-clip comparison.
  Raw generated dance clips can fall at the beginning and should not be counted
  as comparable HoloMotion-vs-SONIC evidence.
- `gmr_to_holomotion_npz.py`, `validate_holomotion_npz.py`, and
  `run_holomotion_mujoco_eval.sh` enforce this neutral2s requirement for
  generated dance clips by default. Use the raw-generated-dance override only
  for a deliberate beginning-fall diagnostic.
- Do not use HoloMotion's default slicing/padding/cutting pipeline for these
  full-motion comparisons.
- Write HoloMotion `ref_*` NPZ arrays with 29 G1 DOFs and 30 HoloMotion body
  links, using MuJoCo FK from the GMR G1 model.
- Preserve float32 array types and normalized XYZW quaternions.

Generated and validated full-run dance clips:

- `motion_pipeline_out/holomotion_npz/dance_chicken_neutral2s_holomotion.npz`:
  696 frames, 30 Hz, 23.17s.
- `motion_pipeline_out/holomotion_npz/dance_heart111_neutral2s_holomotion.npz`:
  1182 frames, 30 Hz, 39.37s.
- `motion_pipeline_out/holomotion_npz/dance_maimai_neutral2s_holomotion.npz`:
  1813 frames, 30 Hz, 60.40s.
- `motion_pipeline_out/holomotion_npz/dance_phony_neutral2s_holomotion.npz`:
  1330 frames, 30 Hz, 44.30s.
- `motion_pipeline_out/holomotion_npz/dance_readyforit_neutral2s_holomotion.npz`:
  1148 frames, 30 Hz, 38.23s.

Validation manifest:

- `motion_pipeline_out/holomotion_npz/dance_full_validation_manifest.json`

Validation result:

- Every clip has finite float32 arrays with `ref_dof_pos`/`ref_dof_vel` shape
  `[T, 29]`.
- Every clip has HoloMotion body arrays with shape `[T, 30, *]`.
- Quaternion max norm error is below `4.8e-08` for all clips.

## Standalone MuJoCo Evaluator

Wrapper:

- `verification/scripts/run_holomotion_mujoco_eval.sh`

The wrapper runs HoloMotion's standalone MuJoCo evaluator with the generated NPZ
schema, the installed motion ONNX model, and the CUDA library path required by
ONNX Runtime:

```bash
./verification/scripts/run_holomotion_mujoco_eval.sh \
  /workspace/run-sonic/motion_pipeline_out/holomotion_npz/dance_heart111_neutral2s_holomotion.npz
```

Verified smoke result:

- Motion: `dance_heart111_neutral2s_holomotion`
- Providers: `['CUDAExecutionProvider', 'CPUExecutionProvider']`
- Output:
  `HoloMotion/deployment/unitree_g1_ros2_29dof/src/models/motion_tracking_model/exported/mujoco_output_model/dance_heart111_neutral2s_holomotion_robot.npz`
- Frames: 1182
- Direct joint RMSE from `robot_dof_pos` vs `ref_dof_pos`:
  `0.17865 rad`
- Shapes: `robot_dof_pos` `[1182, 29]`, `robot_global_translation`
  `[1182, 30, 3]`

This is only standalone HoloMotion MuJoCo evidence. It does not satisfy the
release-proof decoupled simulator standard from `TRACKER.md` because it
teleports the simulated robot to the reference frame and starts policy playback
inside one evaluator process, with no independent support release event to
prove.

## Next Work

- Keep `neutral2s` in the generated dance NPZ names and manifests unless a
  later task is explicitly testing the raw beginning-fall failure mode.
- Decide whether to install/expose ROS2 for the stock HoloMotion deploy route
  or implement a direct ONNX-policy harness against the existing decoupled
  MuJoCo G1 bridge.
- For any result counted against `TRACKER.md`, record release ordering or
  explicitly state when a fallback path does not meet the release-proof bridge
  standard.
