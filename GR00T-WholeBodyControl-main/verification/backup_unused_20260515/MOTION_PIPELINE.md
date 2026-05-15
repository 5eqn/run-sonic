# GVHMR/GMR Motion Pipeline Evidence

This note records the verified video-to-SONIC motion pipeline run completed on
2026-05-13.

## Entrypoint

Run the overlay pipeline from `/workspace/run-sonic`:

```bash
MUJOCO_GL=egl .venv_motion/bin/python \
  GR00T-WholeBodyControl-main/verification/scripts/sonic_motion_pipeline.py \
  --install --render --cpu-gvhmr --static-cam
```

The runner uses reference GVHMR predictions from
`motion_pipeline_reference/test_run/01_gvhmr_raw/` when available, otherwise it
uses cached local predictions under `motion_pipeline_out/sonic_pipeline/`.

To rebuild only the SONIC CSV references from already-generated GMR pickles,
reuse the existing robot retargeting output directly:

```bash
MUJOCO_GL=egl .venv_motion/bin/python \
  GR00T-WholeBodyControl-main/verification/scripts/sonic_motion_pipeline.py \
  --only dance_chicken dance_heart111 dance_maimai dance_phony dance_readyforit \
  --reuse-gmr-dir /workspace/run-sonic/motion_pipeline_out/sonic_pipeline/04_gmr_robot \
  --output-dir /workspace/run-sonic/motion_pipeline_out/sonic_pipeline_jointorder_reuse \
  --install --motion-name-suffix _sonicorder
```

## Verified Outputs

Source videos in `videos/`:

- `dance_chicken.mp4`
- `dance_heart111.mp4`
- `dance_maimai.mp4`
- `dance_phony.mp4`
- `dance_readyforit.mp4`

Generated manifest:

- `motion_pipeline_out/sonic_pipeline/manifest.json`

Installed SONIC selectable motions:

- `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_chicken`
- `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_heart111`
- `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_maimai`
- `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_phony`
- `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_readyforit`

Each installed directory contains:

- `joint_pos.csv`
- `joint_vel.csv`
- `body_pos.csv`
- `body_quat.csv`
- `body_lin_vel.csv`
- `body_ang_vel.csv`
- `metadata.txt`
- `info.txt`

Rendered G1 retargeting videos:

- `motion_pipeline_out/sonic_pipeline/renders/dance_chicken_g1.mp4`
- `motion_pipeline_out/sonic_pipeline/renders/dance_heart111_g1.mp4`
- `motion_pipeline_out/sonic_pipeline/renders/dance_maimai_g1.mp4`
- `motion_pipeline_out/sonic_pipeline/renders/dance_phony_g1.mp4`
- `motion_pipeline_out/sonic_pipeline/renders/dance_readyforit_g1.mp4`

Frame PNGs inspected with `view_image`:

- `.screenshots/motion_renders/dance_chicken_g1.png`
- `.screenshots/motion_renders/dance_heart111_g1.png`
- `.screenshots/motion_renders/dance_maimai_g1.png`
- `.screenshots/motion_renders/dance_phony_g1.png`
- `.screenshots/motion_renders/dance_readyforit_g1.png`

## Shape Checks

The installed CSV shape verifier passed:

- `dance_chicken`: 544 frames, joint columns 29, body position columns 42, body quaternion columns 56
- `dance_heart111`: 1030 frames, joint columns 29, body position columns 42, body quaternion columns 56
- `dance_maimai`: 1661 frames, joint columns 29, body position columns 42, body quaternion columns 56
- `dance_phony`: 1178 frames, joint columns 29, body position columns 42, body quaternion columns 56
- `dance_readyforit`: 996 frames, joint columns 29, body position columns 42, body quaternion columns 56

`ffprobe` confirmed each MP4 is 960x720 at 30 FPS with matching frame counts.

## `dance_chicken` Reference Consistency

`motion_pipeline_out/sonic_pipeline/manifest.json` includes
`gmr_reference_comparison` against
`motion_pipeline_reference/test_run/04_gmr_robot/dance_chicken_smpl.pkl`.

Key metrics:

- `dof_pos` shape: reference `[544, 29]`, candidate `[544, 29]`
- `dof_pos` max abs error: `0.04622935366765457`
- `dof_pos` mean abs error: `4.2509295129477405e-05`
- `dof_pos` RMSE: `0.000824227337455066`
- FPS: reference `30.0`, candidate `30.0`

The raw root pose differs by a global convention flip/offset. After first-frame
root alignment, root position RMSE is `0.009510708060253129` and root rotation
angle RMSE is `0.02718215276706778` radians.

## Motion Tracking Baseline

The first 2026-05-13 sim2sim baseline for `dance_chicken` was intentionally run
before applying motion-pipeline fixes:

```bash
.venv_sim/bin/python verification/scripts/run_motion_sequence.py \
  dance_chicken_baseline_releaseproof \
  --duration 140 \
  --no-viewer \
  --motion-name dance_chicken \
  --init-reference "$PWD/gear_sonic_deploy/reference/example/dance_chicken" \
  --startup-timeout 180 \
  --playback-timeout 120 \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

Evidence:

- `verification/artifacts/dance_chicken_baseline_releaseproof/sequence_events.csv`
  proves ordering: deploy reached CONTROL, support was released and confirmed
  with `support_active=0`, then `T` was sent and playback began.
- `fall_warning_count: 1189`
- `time_reset_count: 0`
- `joint_rmse_mean_rad: 0.9271`
- `lower_body_rmse_mean_rad: 0.8296`
- `upper_body_rmse_mean_rad: 0.9825`
- `planned_root_speed_mean_mps: 0.5893`, max `2.5353`

The same release-order proof was rerun for the known-good macarena control path:
`verification/artifacts/macarena_sequence_releaseproof/` completed
`macarena_001__A545_M` with zero falls/resets and `joint_rmse_mean_rad=0.1368`
(`lag_aligned_joint_rmse_mean_rad=0.1313` at `0.04 s`). This confirms the
verification workflow is still valid while `dance_chicken` remains chaotic.

## Joint-Order Remap Fix

The actual motion-pipeline bug was not root drift or the deleted sanitizing
experiments. GMR writes `dof_pos` in its MuJoCo actuator order, while SONIC's
reference CSVs must store joints in the deploy policy order. The first frame
looked plausible because the root/body kinematics were still computed from the
MuJoCo-order GMR pose, but SONIC tracked the wrong joint columns during
playback. `verification/scripts/sonic_motion_pipeline.py` now remaps
`dof_pos` into SONIC order before writing `joint_pos.csv` and recomputing
`joint_vel.csv`.

Legacy motion sanitizing logic was removed after the remap fix to avoid sending
future debugging down the wrong path.

Accepted `dance_chicken` remap proof:

- Run: `verification/artifacts/dance_chicken_sonicorder_releaseproof/`
- Installed motion: `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_chicken_sonicorder`
- `fall_warning_count: 0`
- `time_reset_count: 0`
- `joint_rmse_mean_rad: 0.3234`
- `lag_aligned_joint_rmse_mean_rad: 0.3168`

The same remap-only conversion was then applied by reusing the existing
`motion_pipeline_out/sonic_pipeline/04_gmr_robot/*.pkl` files and installing
`*_sonicorder` motions:

- `dance_heart111_sonicorder_releaseproof`: zero fall warnings, `time_reset_count: 3`,
  `joint_rmse_mean_rad: 0.1679`, `lag_aligned_joint_rmse_mean_rad: 0.1635`
- `dance_maimai_sonicorder_releaseproof`: zero fall warnings, zero resets,
  `joint_rmse_mean_rad: 0.1122`, `lag_aligned_joint_rmse_mean_rad: 0.1089`
- `dance_phony_sonicorder_releaseproof`: `fall_warning_count: 2264`,
  `joint_rmse_mean_rad: 0.4785`
- `dance_readyforit_sonicorder_releaseproof`: `fall_warning_count: 4152`,
  `joint_rmse_mean_rad: 0.7556`

This splits the generated motions into two groups:

- `dance_chicken`, `dance_heart111`, and `dance_maimai` are substantially fixed by
  the joint-order remap alone.
- `dance_phony` and `dance_readyforit` still fail after the remap, so their
  remaining issue is inside the generated motion content itself rather than the
  SONIC CSV joint convention.

## 50 Hz Field Fix and CUDA GVHMR Checks

The stock SONIC converter expects already-computed pickle fields
`joint_vel`, `body_lin_vel_w`, and `body_ang_vel_w`. GMR output only contains
`fps`, `root_pos`, `root_rot`, and `dof_pos`, so the overlay pipeline computes
the missing fields outside stock deploy/controller code.

Stock reference CSVs match SONIC's 50 Hz playback convention more closely than
30 FPS finite differences. The pipeline now resamples GMR root pose and joint
positions to 50 Hz, then recomputes joint/body velocities at 50 Hz.

Verification-only output:

- `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_chicken_50hz`
- `joint_vel_rmse_vs_fd50: ~1.0e-5`
- `body_lin_vel_rmse_vs_fd50: ~1.0e-5`

Sim result:

- Run: `verification/artifacts/dance_chicken_50hz_releaseproof/`
- Release proof: CONTROL observed, support release confirmed with
  `support_active=0`, then `T` sent and playback observed.
- `fall_warning_count: 1737`
- `time_reset_count: 1`
- `joint_rmse_mean_rad: 0.8079`
- `planned_root_speed_mean_mps: 0.3477`, max `1.5149`

This confirms that fixing velocity and other computed fields is necessary but
not sufficient. The remaining failure is in the generated GVHMR/GMR motion
quality/convention, not in stock SONIC source.

`dance_chicken` scale was compared against stock motions before the joint-order
fix. It is not unusually large: `walking_quip_360_R_002__A428_M` has
about `4.98 m` XY range versus `1.67 m` for `dance_chicken_50hz`, and
`dance_readyforit` has about `4.53 m` XY range. The generated clip's joint
sharpness is high, but its global path scale is not the root explanation.

A CUDA/static-camera-off GVHMR attempt was run with:

```bash
CUDA_VISIBLE_DEVICES=0 MUJOCO_GL=egl .venv_motion/bin/python \
  GR00T-WholeBodyControl-main/verification/scripts/sonic_motion_pipeline.py \
  --only dance_chicken \
  --output-dir /workspace/run-sonic/motion_pipeline_out/sonic_pipeline_dynamic_cuda \
  --reference-dir /workspace/run-sonic/motion_pipeline_out/does_not_exist \
  --install --motion-name-suffix _dynamic_cuda
```

It failed before GMR in GVHMR visual odometry:
`AttributeError: 'NoneType' object has no attribute 'matrix'` from
`solver_two_view.py`, where the two-view solver returned no camera transform.

The CUDA/static-camera-on workflow succeeds and is much faster than the CPU
fallback:

```bash
CUDA_VISIBLE_DEVICES=0 MUJOCO_GL=egl .venv_motion/bin/python \
  GR00T-WholeBodyControl-main/verification/scripts/sonic_motion_pipeline.py \
  --only dance_chicken \
  --output-dir /workspace/run-sonic/motion_pipeline_out/sonic_pipeline_static_cuda \
  --reference-dir /workspace/run-sonic/motion_pipeline_out/does_not_exist \
  --install --motion-name-suffix _static_cuda --static-cam
```

It installed `dance_chicken_static_cuda`; GVHMR preprocessing/model output
completed in about 80 seconds on an RTX 3090. The resulting motion is close to
the prior 50 Hz static-camera clip (`joint_pos` RMSE about `0.0163 rad`) and
still fails sim2sim:

- Run: `verification/artifacts/dance_chicken_static_cuda_releaseproof/`
- Release proof: CONTROL observed, support release confirmed with
  `support_active=0`, then `T` sent and playback observed.
- `fall_warning_count: 2285`
- `time_reset_count: 0`
- `joint_rmse_mean_rad: 0.8687`
- `planned_root_speed_mean_mps: 0.3505`, max `1.5708`

## Runtime Note

`nvidia-smi` is healthy again in the current container, but CUDA/static-camera
reruns were not needed for the accepted joint-order follow-up: reusing the
existing `motion_pipeline_out/sonic_pipeline/04_gmr_robot` GMR pickles and
reconstructing SONIC references produced the same converter-side result more
directly.
