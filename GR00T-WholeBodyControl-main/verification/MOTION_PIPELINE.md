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

## Runtime Note

During this run, `nvidia-smi` failed with `Failed to initialize NVML: Unknown
Error`, and root could not open `/dev/nvidiactl` or `/dev/nvidia0` with
`O_RDWR` due container device policy returning `EPERM`. GVHMR for
`dance_heart111` and `dance_maimai` was therefore run through the CPU fallback.
