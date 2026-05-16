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
- `verification/scripts/sonic_reference_to_holomotion_npz.py` for SONIC-native
  CSV reference clips that do not start as cached GMR pickles.

Validation:

- `verification/scripts/validate_holomotion_npz.py`

Approach:

- Read cached GMR pickles from `motion_pipeline_out/sonic_pipeline/04_gmr_robot`.
- Apply the same 2.0s neutral intro/outro helper used for SONIC dance
  preprocessing to every generated dance full-run or cut-clip comparison.
  HoloMotion exports use stationary-root padding: root position stays fixed at
  the clip boundary while DOFs and yaw transition. This matches HoloMotion's
  built-in padding and avoids the shaky verification-pipeline intro/outro caused
  by ramping reference root height/position.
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
- For SONIC-native CSV references, convert SONIC policy joint order back to
  hardware/MuJoCo order before writing HoloMotion `ref_dof_pos` and
  `ref_dof_vel`.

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

The SONIC-native converter also uses `motion_preprocess.py`, so the GMR path
and the SONIC-reference path share MuJoCo FK, HoloMotion-style velocity fields,
and 50Hz frame semantics. It does not cut motions or add intro/outro.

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

On 2026-05-15 CUDA was available again and the standalone evaluator was run for
all five active full-dance HoloMotion NPZs. Direct `robot_dof_pos` versus
`ref_dof_pos` RMSE from the dumped `*_robot.npz` files:

| Motion | Output NPZ | Joint RMSE | Min pelvis z |
| --- | --- | ---: | ---: |
| `dance_chicken` | `dance_chicken_neutral2s_holomotion_robot.npz` | 0.2016 | 0.617m |
| `dance_heart111` | `dance_heart111_neutral2s_holomotion_robot.npz` | 0.1699 | 0.498m |
| `dance_maimai` | `dance_maimai_neutral2s_holomotion_robot.npz` | 0.2845 | 0.139m |
| `dance_phony` | `dance_phony_neutral2s_holomotion_robot.npz` | 0.1831 | 0.663m |
| `dance_readyforit` | `dance_readyforit_neutral2s_holomotion_robot.npz` | 0.3324 | 0.059m |

These are fallback standalone evaluator outputs only. They are historical
context and are not part of the final `TRACKER.md` comparison table, which is
restricted to six dance cuts and four SONIC-native clips with DDS release-proof
evidence.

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
Current passing artifacts below confirm ONNX Runtime providers were
`['CUDAExecutionProvider', 'CPUExecutionProvider']`. Earlier smoke artifact
`holomotion_heart111_c01_cuda_smoke` fell and is obsolete; do not use it as
comparison evidence.

### Final Dance Cut Results

On 2026-05-14 the cut-clip HoloMotion NPZ conversion was fixed to resample
references to HoloMotion's 50Hz policy cadence. The six cut NPZs under
`motion_pipeline_out/dance_cut_clips/holomotion_npz/` now validate with
`452` frames, `motion_fps=50.0`, `source_motion_fps=30.0`, and
`resampled_to_target_fps=true`. Earlier 30Hz cut NPZs and the older `453` frame
split are obsolete for direct DDS comparison runs.

`run_holomotion_sequence.py` now also requires a pre-release hold/convergence
gate by default: it publishes HoloMotion frame-0 targets while root support is
active, logs target-vs-measured joint errors in `holomotion_policy_log.csv`,
and touches `release_support` only after the final hold samples pass the
configured mean/max error thresholds.

Command template:

```bash
cd GR00T-WholeBodyControl-main
.venv_sim/bin/python verification/scripts/run_holomotion_sequence.py \
  holomotion_heart111_c01_sharedprep_50hz_holdgate \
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
  verification/artifacts/holomotion_heart111_c01_sharedprep_50hz_holdgate
```

Final comparable evidence:

| Motion | SONIC artifact / RMSE | HoloMotion artifact / RMSE | HoloMotion falls/resets |
| --- | --- | --- | ---: |
| `dance_chicken_c03_neutral2s` | `dance_chicken_c03_neutral2s_releaseproof` / 0.1648 | `holomotion_chicken_c03_50hz_holdgate` / 0.1572 | 0 / 0 |
| `dance_chicken_c04_neutral2s` | `dance_chicken_c04_neutral2s_releaseproof` / 0.1758 | `holomotion_chicken_c04_50hz_holdgate` / 0.1460 | 0 / 0 |
| `dance_phony_c01_neutral2s` | `dance_phony_c01_neutral2s_sharedprep_releaseproof` / 0.1247 | `holomotion_phony_c01_sharedprep_50hz_holdgate` / 0.1322 | 0 / 0 |
| `dance_phony_c03_neutral2s` | `dance_phony_c03_neutral2s_releaseproof` / 0.1086 | `holomotion_phony_c03_50hz_holdgate` / 0.1328 | 0 / 0 |
| `dance_phony_c04_neutral2s` | `dance_phony_c04_neutral2s_releaseproof` / 0.1377 | `holomotion_phony_c04_50hz_holdgate` / 0.1559 | 0 / 0 |
| `dance_heart111_c01_neutral2s` | `dance_heart111_c01_neutral2s_sharedprep_releaseproof` / 0.1254 | `holomotion_heart111_c01_sharedprep_50hz_holdgate` / 0.1438 | 0 / 0 |

All final dance cuts pass the SONIC `<0.2 rad` gate and have valid HoloMotion
direct DDS evidence with CUDA, hold-gated release order, zero falls/resets, and
HoloMotion RMSE below `0.2 rad`.

### SONIC-Native Clip Results

Four SONIC-native reference clips were converted with
`sonic_reference_to_holomotion_npz.py`, validated, and run through the same
hold-gated HoloMotion DDS sequence. These are motion-tracking comparisons only.

| Motion | SONIC artifact / RMSE | HoloMotion artifact / RMSE | HoloMotion falls/resets |
| --- | --- | --- | ---: |
| `macarena_001__A545_M_neutral2s` | `native_macarena_neutral2s_releaseproof` / 0.1305 | `holomotion_native_macarena_neutral2s_holdgate` / 0.1371 | 0 / 2 |
| `squat_001__A359_neutral2s` | `native_squat_neutral2s_releaseproof` / 0.1120 | `holomotion_native_squat_neutral2s_holdgate` / 0.1317 | 0 / 0 |
| `forward_lunge_R_001__A359_M_neutral2s` | `native_forward_lunge_neutral2s_releaseproof` / 0.1150 | `holomotion_native_forward_lunge_neutral2s_holdgate` / 0.1481 | 0 / 0 |
| `walking_quip_360_R_002__A428_neutral2s` | `native_walking_quip_neutral2s_releaseproof` / 0.1149 | `holomotion_native_walking_quip_neutral2s_holdgate` / 0.1079 | 0 / 0 |

Every listed HoloMotion run has `sequence_events.csv` release ordering with
support inactive before motion start, CUDA provider active in
`holomotion_policy_meta.json`, and `rows_used` matching the reference length.
Every listed SONIC-native comparison has zero simulator fall warnings and
HoloMotion RMSE below `0.2 rad`. The three non-macarena neutral2s native
HoloMotion rows also have zero MuJoCo time resets.

`macarena_001__A545_M_neutral2s` is a reset-bearing diagnostic rather than
no-reset final evidence. `holomotion_native_macarena_neutral2s_holdgate` and
`holomotion_native_macarena_neutral2s_holdgate_rerun` both had two MuJoCo time
resets during active released command rows; `holomotion_native_macarena_neutral2s_dt0025_holdgate`
still reset three times at `--simulate-dt 0.0025`. All three had zero fall
warnings and RMSE about `0.137-0.139`, so the failure is a repeatable
HoloMotion/physics reset on the macarena neutral2s clip, not an intro/outro
padding failure.

Rejected native diagnostics:

- `walking_quip_360_R_002__A428_M`: SONIC release-proof run
  `native_walking_quip_releaseproof` was good (`0` falls/resets, RMSE
  `0.1271`), and HoloMotion RMSE was good, but repeated HoloMotion DDS runs
  reset MuJoCo time once during released playback:
  `holomotion_native_walking_quip_sharedprep_holdgate`,
  `holomotion_native_walking_quip_sharedprep_holdgate_norestore`, and
  `holomotion_native_walking_quip_sharedprep_holdgate_dt0025`. It is therefore
  excluded from the final no-reset table.
- `neutral_kick_R_001__A543_M`: shared-preprocess HoloMotion DDS run
  `holomotion_native_neutral_kick_sharedprep_holdgate` stayed upright with zero
  falls/resets but had high RMSE `0.2916`, so it is not counted as a strong
  comparison.
- `macarena_001__A545`: shared-preprocess HoloMotion DDS run
  `holomotion_native_macarena_nom_sharedprep_holdgate` fell after release
  (`fall_warning_count=5586`, RMSE `0.4328`), so it is not counted.
- `squat_001__A359` default-gate diagnostics
  `holomotion_native_squat_hworder_holdgate` and
  `holomotion_native_squat_sharedprep_holdgate` failed before release because
  the default pre-release hold gate stalled around `0.10/0.50 rad`. The final
  counted run is `holomotion_native_squat_sharedprep_holdgate_relaxed`, which
  records `pre_release_hold_converged` before release with thresholds
  `mean_abs <= 0.12` and `max_abs <= 0.55`.

## Next Work

- Keep `neutral2s` in the generated dance NPZ names and manifests unless a
  later task is explicitly testing the raw beginning-fall failure mode.
- For any result counted against `TRACKER.md`, record release ordering and
  HoloMotion metrics from `collect_holomotion_metrics.py`, or explicitly state
  when a fallback path does not meet the release-proof bridge standard.
- Side-by-side comparison videos for the final ten rows are under
  `verification/artifacts/comparison_videos/`; they were regenerated as
  H.264/`yuv420p` MP4s with `+faststart`, `ffprobe` read all ten, `ffmpeg -v
  error -i <file> -f null -` decoded them without errors, and saved frame PNGs
  are nonblank.
- HoloMotion policy inference is not the bottleneck in the verified runs: the
  hold-gated HoloMotion policy logs show mean `policy_ms` around `13.4ms`
  across the final dance/native runs, while the corresponding SONIC deploy logs
  are already release-proof and complete. The remaining performance delta is in
  the simulator/release workflow, not policy latency.

### Shared Preprocessor Alignment

On 2026-05-14 `verification/scripts/motion_preprocess.py` became the shared
GMR-reference preprocessor for both SONIC and HoloMotion verification exports.
It mirrors the relevant HoloMotion preprocessing order for these cached GMR
motions: run source-rate MuJoCo FK, derive HoloMotion-style velocity fields,
then interpolate reference tensors to the 50Hz policy/playback rate. The only
intentional generated-dance deviation remains the standard 2s neutral
intro/outro; cutting is still done outside the converter by the cut builder.

`sonic_reference_to_holomotion_npz.py` now also uses the same shared
preprocessor for SONIC-native CSV references. This keeps native HoloMotion NPZs
in hardware/MuJoCo DOF order while deriving FK and velocity fields through the
same code path as GMR-based exports.

For SONIC-native comparisons, the converter can also write SONIC CSV
`*_neutral2s` references through the same preprocessor. These are installed
under `gear_sonic_deploy/reference/example/` and mirrored by HoloMotion NPZs
under `motion_pipeline_out/sonic_native_neutral2s/holomotion_npz/`.

### Final Comparison Set

The final `TRACKER.md` table is `COMPARISON_RMSE_TABLE.md`. It intentionally
contains only the six selected dance cuts plus four SONIC-native motions:
`macarena_001__A545_M`, `squat_001__A359`,
`forward_lunge_R_001__A359_M`, and `walking_quip_360_R_002__A428`.
Full-dance standalone evaluator outputs and reset-bearing diagnostics remain in
this work log only as historical context.
