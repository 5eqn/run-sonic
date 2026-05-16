# SONIC Sim2Sim Verification

This directory contains verification-only wrappers around the stock SONIC deploy
binary. The deploy/controller source is left untouched; the wrappers start the
Unitree MuJoCo substitute, drive the stock keyboard UI through a pseudo terminal,
and collect logs/videos/metrics under `verification/artifacts/`.

## Process Hygiene

Before every run, make sure there is no overlapping simulator, deploy binary,
renderer, or repository download:

```bash
ps -eo pid,args | rg 'run_unitree_mujoco_logged|run_sim_loop.py|g1_deploy_onnx_ref|release_unitree_support|unitree_mujoco|mujoco|ffmpeg|git clone.*GR00T-WholeBody' | rg -v 'rg '
```

`verification/scripts/run_verified_sonic_sim2sim.sh` performs this check and
refuses to start if a matching process is active.

## One-Command Reproduction

From `GR00T-WholeBodyControl-main/`:

```bash
verification/scripts/run_verified_sonic_sim2sim.sh
```

The script runs the validated SONIC bundled G1 scene:

1. macarena motion tracking with reference-pose initialization;
2. WALK velocity tracking with the keyboard planner;
3. diagnostics, joint tracking metrics, speed metrics, and 20-second MP4
   replays for both runs.

Default output directories:

- `verification/artifacts/macarena_sequence_fastbridge_review/`
- `verification/artifacts/velocity_walk_fastbridge_review/`

For a one-command rerun against the actual `unitree_mujoco` G1 29-DOF scene:

```bash
verification/scripts/run_unitree_scene_sonic_sim2sim.sh
```

Default output directories:

- `verification/artifacts/unitree_scene_motion_review/`
- `verification/artifacts/unitree_scene_velocity_review/`

## Individual Commands

Motion tracking:

```bash
.venv_sim/bin/python verification/scripts/run_motion_sequence.py \
  macarena_sequence_fastbridge \
  --duration 240 \
  --no-viewer \
  --motion-name macarena_001__A545_M \
  --init-reference "$PWD/gear_sonic_deploy/reference/example/macarena_001__A545_M" \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

`run_motion_sequence.py` also writes `sequence_events.csv` in each artifact
directory. Use it to prove ordering: the valid sequence is
`control_state_observed`, `release_file_touched`, `support_release_confirmed`
with `support_active=0`, `sent_key_T`, then `motion_playing_observed`.

Velocity tracking:

```bash
.venv_sim/bin/python verification/scripts/run_velocity_sequence.py \
  velocity_walk_fastbridge \
  --duration 180 \
  --no-viewer \
  --drive-seconds 20 \
  --settle-seconds 5 \
  --mode-key 2 \
  --move-key W \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

Metrics and videos:

```bash
.venv_sim/bin/python verification/scripts/analyze_run.py verification/artifacts/<run>
.venv_sim/bin/python verification/scripts/collect_metrics.py verification/artifacts/<run> --mode motion
.venv_sim/bin/python verification/scripts/collect_metrics.py verification/artifacts/<run> --mode velocity
.venv_sim/bin/python verification/scripts/render_run_video.py verification/artifacts/<run> --mode motion --fps 30 --max-seconds 20
.venv_sim/bin/python verification/scripts/render_run_video.py verification/artifacts/<run> --mode velocity --fps 30 --max-seconds 20
```

## Final Confirmed Runs

For the final HoloMotion-vs-SONIC motion-tracking comparison requested in
`TRACKER.md`, use `COMPARISON_RMSE_TABLE.md`. That table is intentionally
limited to the six selected 2s+5s+2s dance cuts and four SONIC-native motions.
The SONIC-native comparison rerun set also uses explicit 2s stationary-root
neutral intro/outro clips for both SONIC and HoloMotion:

- dance cuts: `dance_chicken_c03_neutral2s`,
  `dance_chicken_c04_neutral2s`, `dance_phony_c01_neutral2s`,
  `dance_phony_c03_neutral2s`, `dance_phony_c04_neutral2s`,
  `dance_heart111_c01_neutral2s`;
- SONIC-native: `macarena_001__A545_M_neutral2s`,
  `squat_001__A359_neutral2s`,
  `forward_lunge_R_001__A359_M_neutral2s`,
  `walking_quip_360_R_002__A428_neutral2s`.

All ten current rows use the shared Unitree MuJoCo bridge, release support
before motion playback, have zero simulator fall warnings, zero playback-window
resets, SONIC and HoloMotion RMSE below `0.2 rad`, and
`timing_alignment.phase_wall_sim_aligned_50ms=true`. The final comparison MP4s
under `verification/artifacts/comparison_videos/` are H.264/`yuv420p` files
with `+faststart`; `ffprobe` reads them and `ffmpeg -v error -i <file> -f
null -` decodes them without errors. Their timing sidecars also show
sim-minus-phase error below `50 ms` for both panels.

The final long HoloMotion macarena run is
`holomotion_timesync_20260516_macarena_trt_hold5`. It uses ONNX Runtime
TensorRT plus CUDA fallback; the prior CUDA-only macarena timing probe ran at
about `46.3 Hz` during the active window and failed the strict clock gate.

Final scripts for the comparison path:

- SONIC sequence: `verification/scripts/run_motion_sequence.py`
- HoloMotion sequence: `verification/scripts/run_holomotion_sequence.py`
- HoloMotion DDS policy: `verification/scripts/run_holomotion_policy_dds.py`
- Shared simulator bridge: `verification/scripts/run_unitree_mujoco_logged.sh`
- Metrics: `verification/scripts/analyze_run.py`,
  `verification/scripts/collect_metrics.py`,
  `verification/scripts/collect_holomotion_metrics.py`
- Videos: `verification/scripts/render_comparison_video.py`
- Strict verifier: `verification/scripts/verify_comparison_evidence.py`

Local-scene rerun for the final same-ten comparison:

```bash
.venv_sim/bin/python verification/scripts/run_local_scene_comparison.py --resume --run-retries 4
```

This uses the same ten comparison motions and the same SONIC/HoloMotion
control -> support release -> act runners, but overrides the simulator and
renderer scene to
`/workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml`.
It writes local-scene side-by-side MP4s under
`verification/artifacts/comparison_videos_local_scene/` and validates them with
`verification/scripts/verify_local_scene_comparison.py`. The SONIC side uses
`--publish-every 3` for this scene, and selected motions wait `0.5s` after
confirmed support release before `T`; release proof still requires
`support_active=0` before playback. The runner removes a failed run directory
before retrying so stale CSV rows cannot contaminate timing metrics.

Automation-only path details and the init-reference split are documented in
`verification/COMPARISON_AUTOMATED_RUNBOOK.md`.

Run `verification/scripts/audit_joint_order.py` with `.venv_motion` before
counting new SONIC/HoloMotion comparison evidence. The comparison renderer uses
the simulator bridge `lowcmd.csv` and `sim_root_qpos.csv` for both stacks so
joints and root pose are sampled from the same MuJoCo sim-time rows. It then
maps those physical samples onto motion phase time: SONIC from
`csv/motion_playing.csv` and HoloMotion from `holomotion_policy_log.csv`
`policy_frame`. This fixes the old side-by-side replay bug where raw sim-time
windows made HoloMotion appear about `0.5-1s` late even though the policy-frame
joint logs were phase-aligned.

Use these already-generated artifacts as the current high-quality verification
baseline:

- Motion: `verification/artifacts/macarena_sequence_fastbridge/`
- Velocity: `verification/artifacts/velocity_walk_fastbridge/`

Motion tracking results:

- `fall_warning_count: 0`
- `time_reset_count: 0`
- support released active window: about `23.36 s`
- `joint_rmse_mean_rad: 0.1356`
- `lower_body_rmse_mean_rad: 0.0835`
- `upper_body_rmse_mean_rad: 0.1591`
- `lag_aligned_joint_rmse_mean_rad: 0.1307` at `0.04 s`
- deploy policy mean: about `120.6 us`
- obs-to-motor mean: about `1291.7 us`

Fresh release-order confirmation on 2026-05-13:

- Run: `verification/artifacts/macarena_sequence_releaseproof/`
- Selected by name: `macarena_001__A545_M`
- `sequence_events.csv` confirms CONTROL was observed before support release,
  and `T` was sent only after `support_active=0`.
- `fall_warning_count: 0`
- `time_reset_count: 0`
- `joint_rmse_mean_rad: 0.1368`
- `lag_aligned_joint_rmse_mean_rad: 0.1313` at `0.04 s`

Dance-motion failure baseline on 2026-05-13:

- Run: `verification/artifacts/dance_chicken_baseline_releaseproof/`
- Selected by name: `dance_chicken`
- `sequence_events.csv` confirms CONTROL was observed before support release,
  and `T` was sent only after `support_active=0`.
- `fall_warning_count: 1189`
- `time_reset_count: 0`
- `joint_rmse_mean_rad: 0.9271`
- `lag_aligned_joint_rmse_mean_rad: 0.9271`
- `planned_root_speed_mean_mps: 0.5893`, max `2.5353`

Generated-motion follow-up on 2026-05-13:

- `dance_chicken_50hz` fixes the overlay pipeline's velocity convention by
  resampling GMR output to SONIC's 50 Hz playback and recomputing joint/body
  velocities at 50 Hz. Its velocity CSVs match 50 Hz finite differences
  (`~1e-5` RMSE), but the sim still failed:
  `verification/artifacts/dance_chicken_50hz_releaseproof/` had 1737 fall
  warnings, one time reset, and `joint_rmse_mean_rad: 0.8079`.
- `dance_chicken` path scale is not exceptional versus stock motions:
  `walking_quip_360_R_002__A428_M` has about `4.98 m` XY range and
  `dance_readyforit` about `4.53 m`, versus about `1.67 m` for
  `dance_chicken_50hz`.
- CUDA GVHMR with static camera off failed before GMR in visual odometry:
  the two-view solver returned no camera transform
  (`AttributeError: 'NoneType' object has no attribute 'matrix'`).
- CUDA GVHMR with static camera on completed and installed
  `dance_chicken_static_cuda` in about 80 seconds for the GVHMR preprocessing
  and model stage. It is close to the prior 50 Hz static-camera motion and also
  failed sim2sim:
  `verification/artifacts/dance_chicken_static_cuda_releaseproof/` had 2285
  fall warnings, no time reset, and `joint_rmse_mean_rad: 0.8687`.
- Both failed dance runs have `sequence_events.csv` proof that CONTROL was
  observed before support release, support release was confirmed with
  `support_active=0`, and `T` was sent only after release.

Joint-order remap follow-up on 2026-05-13:

- The real converter bug was joint ordering: GMR `dof_pos` is in MuJoCo/GMR
  actuator order, while SONIC motion CSVs must be in the deploy policy joint
  order. `verification/scripts/sonic_motion_pipeline.py` now remaps joints
  before writing `joint_pos.csv` and `joint_vel.csv`.
- Legacy `verification/scripts/sanitize_reference_motion.py` was removed so
  later agents do not confuse dead-end sanitizing experiments with the actual
  fix.
- `dance_chicken_sonicorder_releaseproof` validated the remap itself:
  zero falls/resets and `joint_rmse_mean_rad: 0.3234`.
- Reusing the existing `motion_pipeline_out/sonic_pipeline/04_gmr_robot/*.pkl`
  files to build `*_sonicorder` motions split the remaining dances into two
  groups:
  `dance_heart111_sonicorder_releaseproof` had zero fall warnings,
  `time_reset_count: 3`, and `joint_rmse_mean_rad: 0.1679`;
  `dance_maimai_sonicorder_releaseproof` had zero falls/resets and
  `joint_rmse_mean_rad: 0.1122`;
  `dance_phony_sonicorder_releaseproof` still failed with
  `fall_warning_count: 2264` and `joint_rmse_mean_rad: 0.4785`;
  `dance_readyforit_sonicorder_releaseproof` still failed with
  `fall_warning_count: 4152` and `joint_rmse_mean_rad: 0.7556`.
- This means `dance_phony` and `dance_readyforit` still need motion-quality or
  convention debugging beyond the fixed SONIC joint remap.

Velocity tracking results:

- `fall_warning_count: 0`
- `time_reset_count: 0`
- support released active window: about `20.20 s`
- root displacement: about `23.06 m`
- `joint_rmse_mean_rad: 0.1140`
- `lower_body_rmse_mean_rad: 0.1370`
- `upper_body_rmse_mean_rad: 0.0930`
- `lag_aligned_joint_rmse_mean_rad: 0.0937` at `0.08 s`
- actual root speed mean: about `1.1506 m/s`
- planner root speed mean over the aligned curve: about `0.8774 m/s`
- actual-vs-planner speed error mean: about `0.3125 m/s`
- deploy policy mean: about `119.8 us`
- planner total mean: about `3760 us`

Key evidence files:

- `macarena_sequence_fastbridge/metrics_summary.json`
- `macarena_sequence_fastbridge/joint_rmse_curve.csv`
- `macarena_sequence_fastbridge/tracking_error_curve.svg`
- `macarena_sequence_fastbridge/motion_tracking.mp4`
- `macarena_sequence_fastbridge/motion_tracking_frame.png`
- `velocity_walk_fastbridge/metrics_summary.json`
- `velocity_walk_fastbridge/joint_rmse_curve.csv`
- `velocity_walk_fastbridge/tracking_error_curve.svg`
- `velocity_walk_fastbridge/actual_root_speed_curve.csv`
- `velocity_walk_fastbridge/velocity_tracking_error_curve.csv`
- `velocity_walk_fastbridge/velocity_tracking.mp4`
- `velocity_walk_fastbridge/velocity_tracking_frame.png`

## Unitree MuJoCo G1 Scene Probes

The same stock deploy binary and DDS bridge were also run against the actual
`unitree_mujoco` G1 29-DOF scene:

```bash
.venv_sim/bin/python verification/scripts/run_motion_sequence.py \
  unitree_scene_motion_probe \
  --duration 90 \
  --no-viewer \
  --init-reference "$PWD/gear_sonic_deploy/reference/example/macarena_001__A545_M" \
  --scene /workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml \
  --publish-every 4 --log-every 4 --cmd-log-every 4

.venv_sim/bin/python verification/scripts/run_velocity_sequence.py \
  unitree_scene_velocity_probe \
  --duration 120 \
  --no-viewer \
  --drive-seconds 12 \
  --settle-seconds 3 \
  --mode-key 2 \
  --move-key W \
  --scene /workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

Unitree-scene motion probe:

- `fall_warning_count: 0`
- `time_reset_count: 0`
- `joint_rmse_mean_rad: 0.1339`
- `lag_aligned_joint_rmse_mean_rad: 0.1289` at `0.04 s`
- deploy policy mean: about `120.8 us`

Unitree-scene velocity probe:

- `fall_warning_count: 0`
- `time_reset_count: 0`
- root displacement: about `14.34 m`
- `joint_rmse_mean_rad: 0.1150`
- `lag_aligned_joint_rmse_mean_rad: 0.0899` at `0.08 s`
- actual root speed mean: about `1.1210 m/s`
- planner root speed mean over the aligned curve: about `0.8632 m/s`
- deploy policy mean: about `120.9 us`
- planner total mean: about `3736 us`

Unitree-scene evidence files:

- `unitree_scene_motion_probe/metrics_summary.json`
- `unitree_scene_motion_probe/run_diagnostics.json`
- `unitree_scene_motion_probe/tracking_error_curve.svg`
- `unitree_scene_motion_probe/motion_tracking.mp4`
- `unitree_scene_motion_probe/motion_tracking_frame.png`
- `unitree_scene_velocity_probe/metrics_summary.json`
- `unitree_scene_velocity_probe/run_diagnostics.json`
- `unitree_scene_velocity_probe/tracking_error_curve.svg`
- `unitree_scene_velocity_probe/velocity_tracking_error_curve.csv`
- `unitree_scene_velocity_probe/velocity_tracking.mp4`
- `unitree_scene_velocity_probe/velocity_tracking_frame.png`

## Debugging Conclusions

The earlier frozen/pinned/falling runs were workflow and bridge issues, not a
bad pretrained model or slow neural inference.

- Freezing every joint during support was invalid. Root-only pre-control support
  lets stiff joint commands take effect before release.
- Releasing before deploy reaches CONTROL, or before the velocity planner is
  initialized, causes falls.
- Treating the first `lowcmd.csv` row as active control was wrong because deploy
  emits stiff standing commands before the `]` transition.
- `--simulate-dt 0.01` is not a valid fix; it degraded tracking and caused
  falls.
- Publishing/logging every physics step made the bridge slow. Keeping physics at
  200 Hz but publishing/logging every four steps gives 50 Hz DDS/log cadence and
  stable runs.
- Inference is fast enough: policy calls are about `0.12 ms`, obs-to-motor is
  about `1.2-1.3 ms`, and the velocity planner is about `3.8 ms`.
