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

## Next Work

- Keep `neutral2s` in the generated dance NPZ names and manifests unless a
  later task is explicitly testing the raw beginning-fall failure mode.
- Decide whether to install/expose ROS2 for the stock HoloMotion deploy route
  or implement a direct ONNX-policy harness against the existing decoupled
  MuJoCo G1 bridge.
- For any result counted against `TRACKER.md`, record release ordering or
  explicitly state when a fallback path does not meet the release-proof bridge
  standard.
