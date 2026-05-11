# Completion Audit

Objective: install and verify SONIC low-level deploy for G1 sim2sim, using the
actual deploy pathway over Unitree DDS with MuJoCo standing in for the robot;
show motion tracking, velocity tracking, screenshots/videos, tracking-error
curves, and reproducible reviewer instructions/scripts.

## Checklist

| Requirement | Evidence |
| --- | --- |
| GR00T-WholeBodyControl installed and deploy built | `gear_sonic_deploy/target/release/g1_deploy_onnx_ref` is executable. |
| Actual deploy pathway used | `verification/scripts/run_deploy_logged.sh` launches `target/release/g1_deploy_onnx_ref` with policy, encoder, planner ONNX files and CSV logging. |
| DDS communication used | `verification/scripts/run_unitree_mujoco_logged.py` uses `ChannelFactoryInitialize`, publishes `rt/lowstate`, `rt/sportmodestate`, `rt/secondary_imu`, and subscribes to `rt/lowcmd`. |
| Real G1 substituted by Unitree/MuJoCo | Final probes `unitree_scene_motion_probe` and `unitree_scene_velocity_probe` run the bridge with `/workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml`. |
| Motion tracking works | `unitree_scene_motion_probe/run_diagnostics.json`: `fall_warning_count=0`, `time_reset_count=0`; `metrics_summary.json`: `joint_rmse_mean_rad=0.1339`, lag-aligned `0.1289`. |
| Velocity tracking works | `unitree_scene_velocity_probe/run_diagnostics.json`: `fall_warning_count=0`, `time_reset_count=0`, root displacement about `14.34m`; `metrics_summary.json`: `joint_rmse_mean_rad=0.1150`, lag-aligned `0.0899`. |
| Higher-quality full-length baseline exists | `macarena_sequence_fastbridge` and `velocity_walk_fastbridge` use the SONIC bundled G1 43-DOF scene; both have zero falls/resets and lower/full-length final metrics documented in `README.md`. |
| Tracking-error curves exist | `*/joint_rmse_curve.csv` and `*/tracking_error_curve.svg` exist for motion and velocity runs; velocity runs also include `velocity_tracking_error_curve.csv/svg`. |
| Videos and screenshot/frame evidence exist | `motion_tracking.mp4`, `motion_tracking_frame.png`, `velocity_tracking.mp4`, and `velocity_tracking_frame.png` exist for final baseline and Unitree-scene probe runs. MP4s were checked with `ffprobe`; frame PNGs were inspected visually. |
| Inference-speed investigation done | `run_diagnostics.json` timing summaries show policy around `0.12ms`, obs-to-motor around `1.2-1.3ms`, planner around `3.7-3.8ms`; README documents that earlier failures were bridge/workflow/cadence issues, not neural inference throughput. |
| Fall root cause investigated | README and AGENTS notes document invalid all-joint pinning, premature release before CONTROL/planner init, stale `lowcmd.csv` release detection, and too-heavy per-step publish/log cadence. Final runs have zero fall warnings. |
| Reviewer reproduction provided | `verification/scripts/run_verified_sonic_sim2sim.sh` is executable and runs both final baseline sequences, diagnostics, metrics, and video rendering. `verification/scripts/run_unitree_scene_sonic_sim2sim.sh` does the same against the actual `unitree_mujoco` G1 29-DOF scene. README includes individual commands and process hygiene. |
| No overlapping simulator left running | Final process checks found no matching `run_unitree_mujoco_logged`, `g1_deploy_onnx_ref`, MuJoCo, ffmpeg, renderer, or GR00T clone processes. |

## Final Artifact Sets

High-quality baseline:

- `verification/artifacts/macarena_sequence_fastbridge/`
- `verification/artifacts/velocity_walk_fastbridge/`

Actual `unitree_mujoco` G1 scene probes:

- `verification/artifacts/unitree_scene_motion_probe/`
- `verification/artifacts/unitree_scene_velocity_probe/`

See `verification/README.md` for exact commands and headline metrics.
