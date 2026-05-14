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
- `gmr_to_holomotion_npz.py`, `validate_holomotion_npz.py`,
  `run_holomotion_mujoco_eval.sh`, `run_holomotion_sequence.py`, and
  `run_holomotion_policy_dds.py` enforce this neutral2s requirement for
  generated dance clips by default. The DDS path checks NPZ metadata, not only
  the display motion name. Use the raw-generated-dance override only for a
  deliberate beginning-fall diagnostic.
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

## Direct DDS Harness

Scripts:

- `verification/scripts/run_holomotion_policy_dds.py`
- `verification/scripts/run_holomotion_sequence.py`
- `verification/scripts/collect_holomotion_metrics.py`

These are verification-only glue scripts for the open HoloMotion bridge task.
They keep stock HoloMotion ROS2 deploy source untouched, run the exported
HoloMotion motion ONNX model from `.venv_motion`, borrow the existing Unitree
DDS Python packages from `.venv_sim` by `PYTHONPATH`, and publish hardware-order
`rt/lowcmd` commands to the same `run_unitree_mujoco_logged.sh` simulator bridge
used by SONIC.

The sequence wrapper mirrors the SONIC release-proof evidence pattern:

- wait for HoloMotion policy readiness after it observes `rt/lowstate`;
- publish first-frame hold `LowCmd` while the root support is still active;
- touch the simulator `release_support` file;
- confirm `support_active=0` from `sim_root_qpos.csv`;
- touch `start_motion`;
- wait for HoloMotion policy playback completion.

CUDA-specific setup is handled in `run_holomotion_sequence.py` by exporting the
same `.venv_motion` CUDA library path used by `run_holomotion_mujoco_eval.sh`.
The CUDA smoke artifact below confirms ONNX Runtime providers were
`['CUDAExecutionProvider', 'CPUExecutionProvider']`.

Smoke command:

```bash
python3 verification/scripts/run_holomotion_sequence.py \
  holomotion_heart111_c01_cuda_smoke \
  --motion-npz /workspace/run-sonic/motion_pipeline_out/dance_cut_clips/holomotion_npz/dance_heart111_c01_neutral2s_holomotion.npz \
  --motion-name dance_heart111_c01_neutral2s \
  --init-reference /workspace/run-sonic/GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_heart111_c01_neutral2s \
  --duration 20 --no-viewer \
  --startup-timeout 120 --playback-timeout 80 \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

Observed artifact:

- `verification/artifacts/holomotion_heart111_c01_cuda_smoke/`
- `holomotion_policy_meta.json`: providers
  `['CUDAExecutionProvider', 'CPUExecutionProvider']`; model inputs are `obs`,
  `past_key_values`, `step_idx`; neutral2s is required.
- `sequence_events.csv`: policy ready, release file touched, support confirmed
  inactive at sim time `0.805s`, then `start_motion` touched and motion
  completed.
- `holomotion_sequence_events.csv`: first-frame hold commands were published
  before `start_motion`.
- `analysis_summary.json` equivalent from `analyze_run.py`: `fall_warning_count`
  was `1854`, `time_reset_count` was `0`, and minimum root height was about
  `0.091m`.

This is not a passing HoloMotion comparison result. It proves a CUDA-capable
direct DDS route and release-order logging, but the robot falls immediately
after support release. Treat the remaining work as command/observation semantics
debugging, likely around the direct harness's action/observation frame
conventions or HoloMotion deploy state handling, before calculating HoloMotion
RMSE against SONIC.

### 50Hz Hold-Gated Cut-Clip Result

On 2026-05-14 the cut-clip HoloMotion NPZ conversion was fixed to resample
references to HoloMotion's 50Hz policy cadence. The six cut NPZs under
`motion_pipeline_out/dance_cut_clips/holomotion_npz/` now validate with
`453` frames, `motion_fps=50.0`, `source_motion_fps=30.0`, and
`resampled_to_target_fps=true`. The earlier `272` frame/30Hz cut NPZs are
obsolete for direct DDS comparison runs.

`run_holomotion_sequence.py` now also requires a pre-release hold/convergence
gate by default: it publishes HoloMotion frame-0 targets while root support is
active, logs target-vs-measured joint errors in `holomotion_policy_log.csv`,
and touches `release_support` only after the final hold samples pass the
configured mean/max error thresholds.

Verified command:

```bash
cd GR00T-WholeBodyControl-main
.venv_sim/bin/python verification/scripts/run_holomotion_sequence.py \
  holomotion_heart111_c01_50hz_holdgate \
  --motion-npz /workspace/run-sonic/motion_pipeline_out/dance_cut_clips/holomotion_npz/dance_heart111_c01_neutral2s_holomotion.npz \
  --motion-name dance_heart111_c01_neutral2s \
  --init-reference /workspace/run-sonic/GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_heart111_c01_neutral2s \
  --duration 35 --no-viewer \
  --startup-timeout 120 --playback-timeout 90 \
  --publish-every 4 --log-every 4 --cmd-log-every 4 \
  --pre-release-hold-seconds 2.0 \
  --pre-release-hold-samples 20 \
  --pre-release-mean-abs-threshold 0.08 \
  --pre-release-max-abs-threshold 0.35

.venv_motion/bin/python verification/scripts/collect_holomotion_metrics.py \
  verification/artifacts/holomotion_heart111_c01_50hz_holdgate
```

Evidence:

- Artifact directory:
  `verification/artifacts/holomotion_heart111_c01_50hz_holdgate/`
- `holomotion_policy_meta.json`: providers
  `['CUDAExecutionProvider', 'CPUExecutionProvider']`, `n_fut_frames=10`,
  `effective_context_len=32`, `policy_hz=50.0`.
- `sequence_events.csv`: `control_state_observed`, then
  `pre_release_hold_converged`, then `release_file_touched`, then
  `support_release_confirmed` with `support_active=0`, then `sent_key_T` and
  `motion_playing_observed`.
- Pre-release convergence gate: final 20 hold samples had mean/max
  target-vs-measured joint error about `0.0158/0.0467 rad`.
- `analysis_summary.json`: zero simulator fall warnings, zero time resets,
  minimum root height about `0.425m`.
- `metrics_summary.json`: `joint_rmse_mean_rad=0.1539`, lower body `0.1604`,
  upper body `0.1419`, lag-aligned `0.1537`.
- Comparable SONIC cut run:
  `verification/artifacts/dance_heart111_c01_neutral2s_releaseproof/` with
  `joint_rmse_mean_rad=0.1200`.

## Next Work

- Keep `neutral2s` in the generated dance NPZ names and manifests unless a
  later task is explicitly testing the raw beginning-fall failure mode.
- Continue running the remaining five cut clips through the 50Hz hold-gated
  direct DDS path and compare each against the SONIC release-proof table.
- For any result counted against `TRACKER.md`, record release ordering and
  HoloMotion metrics from `collect_holomotion_metrics.py`, or explicitly state
  when a fallback path does not meet the release-proof bridge standard.

### Shared Preprocessor Alignment

On 2026-05-14 `verification/scripts/motion_preprocess.py` became the shared
GMR-reference preprocessor for both SONIC and HoloMotion verification exports.
It mirrors the relevant HoloMotion preprocessing order for these cached GMR
motions: run source-rate MuJoCo FK, derive HoloMotion-style velocity fields,
then interpolate reference tensors to the 50Hz policy/playback rate. The only
intentional generated-dance deviation remains the standard 2s neutral
intro/outro; cutting is still done outside the converter by the cut builder.

The first replacement chicken cut using this path is
`dance_chicken_c03_neutral2s` from source start `12.0s`. Comparable
release-proof evidence:

- SONIC: `verification/artifacts/dance_chicken_c03_neutral2s_releaseproof/`,
  zero falls/resets, `joint_rmse_mean_rad=0.1648`.
- HoloMotion DDS:
  `verification/artifacts/holomotion_chicken_c03_50hz_holdgate/`, CUDA provider
  active, valid hold-gated release order, zero falls/resets,
  `joint_rmse_mean_rad=0.1572`.
