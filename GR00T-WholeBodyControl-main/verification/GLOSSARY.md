# SONIC Verification Glossary

This file is a compact map of what was done for the SONIC low-level sim2sim
goal. Start with `AUDIT.md` for pass/fail evidence and `README.md` for exact
rerun commands.

## Core Terms

- **SONIC / GR00T-WholeBodyControl**: NVIDIA's whole-body G1 control stack in
  this checkout. The verified low-level deploy code lives under
  `gear_sonic_deploy/`.
- **Stock deploy binary**: `gear_sonic_deploy/target/release/g1_deploy_onnx_ref`.
  The verification runs use this executable directly with the released policy,
  encoder, and velocity-planner ONNX files.
- **Verification wrapper**: Code under `verification/` that starts MuJoCo,
  talks DDS, drives deploy keyboard input, logs CSVs, computes metrics, and
  renders videos. These wrappers are intentionally separate from stock deploy
  and controller source.
- **DDS bridge**: `verification/scripts/run_unitree_mujoco_logged.py`. It uses
  `unitree_sdk2py` channels, publishes `rt/lowstate`, `rt/sportmodestate`,
  `rt/secondary_imu`, and subscribes to `rt/lowcmd`.
- **Unitree scene probe**: A run that uses the actual local
  `/workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml`
  MJCF scene through the same DDS/deploy path.
- **Fastbridge cadence**: `--publish-every 4 --log-every 4 --cmd-log-every 4`.
  MuJoCo physics remains at 200 Hz, while DDS publishing and logging are 50 Hz.
  This avoids the per-step logging/publishing slowdown seen earlier.

## Main Scripts

- `verification/scripts/run_deploy_logged.sh`: launches the stock deploy binary
  with policy, encoder, planner, ZMQ output, and CSV logging.
- `verification/scripts/run_unitree_mujoco_logged.sh`: wrapper that starts the
  Python MuJoCo DDS bridge and writes simulator logs.
- `verification/scripts/run_motion_sequence.py`: drives motion tracking through
  deploy's TTY. It waits for `Init Done`, selects macarena, enters CONTROL,
  releases root support, then starts playback.
- `verification/scripts/run_velocity_sequence.py`: drives velocity tracking. It
  waits for CONTROL and planner initialization, releases root support, selects
  WALK mode, and repeatedly sends the movement key.
- `verification/scripts/analyze_run.py`: summarizes deploy timing, root height,
  resets, fall warnings, and displacement from logs.
- `verification/scripts/collect_metrics.py`: computes joint RMSE curves and
  summary metrics. Velocity speed is compared against the planner root-speed
  curve, not a stale fixed target.
- `verification/scripts/render_run_video.py`: renders MP4 and frame PNG evidence
  from CSV logs. It can render either the default SONIC 43-DOF scene or a scene
  supplied with `--scene`.
- `verification/scripts/run_verified_sonic_sim2sim.sh`: one-command reproduction
  for the high-quality SONIC-scene baseline.
- `verification/scripts/run_unitree_scene_sonic_sim2sim.sh`: one-command
  reproduction against the actual `unitree_mujoco` G1 29-DOF scene.

## Final Artifact Sets

- `verification/artifacts/macarena_sequence_fastbridge/`: high-quality motion
  baseline on the SONIC bundled G1 43-DOF scene.
- `verification/artifacts/velocity_walk_fastbridge/`: high-quality velocity
  baseline on the SONIC bundled G1 43-DOF scene.
- `verification/artifacts/unitree_scene_motion_probe/`: motion probe on the
  actual `unitree_mujoco` G1 29-DOF scene.
- `verification/artifacts/unitree_scene_velocity_probe/`: velocity probe on the
  actual `unitree_mujoco` G1 29-DOF scene.

Important files inside each artifact directory:

- `deploy_console.log`: stock deploy stdout/stderr.
- `sim_console.log`: MuJoCo DDS bridge stdout/stderr.
- `sim_root_qpos.csv`: root pose, velocity, support state, command state, and
  timing from the simulator.
- `lowcmd.csv`: received low-level motor commands.
- `target_motion.csv`: deploy target/reference motion stream.
- `planner_motion.csv`: velocity planner stream, populated for velocity runs.
- `metrics_summary.json`: headline RMSE, lag, speed, and per-joint metrics.
- `run_diagnostics.json`: fall/reset counts and deploy timing summary.
- `joint_rmse_curve.csv` and `tracking_error_curve.svg`: tracking-error curve.
- `motion_tracking.mp4` or `velocity_tracking.mp4`: rendered video evidence.
- `motion_tracking_frame.png` or `velocity_tracking_frame.png`: inspected frame
  evidence.

## What Was Fixed Or Learned

- The deploy pathway itself was fast enough. Policy inference was about
  `0.12 ms`, obs-to-motor about `1.2-1.3 ms`, and planner inference about
  `3.7-3.8 ms`.
- Earlier frozen-in-air motion came from invalid support behavior. Pinning all
  joints prevented stiff commands from moving the measured robot state before
  release. Root-only support is the valid verification behavior.
- Earlier falls came from workflow timing problems: releasing before CONTROL,
  releasing before planner initialization, or treating the first `lowcmd.csv`
  row as active control.
- Running at `--simulate-dt 0.01` was not a valid speed workaround; it worsened
  tracking and caused falls.
- Publishing/logging every physics step made the controlled bridge too slow.
  The fastbridge cadence fixed this without changing stock deploy/controller
  source.
- Final confirmed runs have zero simulator fall warnings and zero MuJoCo resets.

## Headline Results

- `macarena_sequence_fastbridge`: full macarena playback, zero falls/resets,
  `joint_rmse_mean_rad=0.1356`, lag-aligned `0.1307`.
- `velocity_walk_fastbridge`: WALK velocity tracking, zero falls/resets, about
  `23.06 m` displacement, `joint_rmse_mean_rad=0.1140`, lag-aligned `0.0937`.
- `unitree_scene_motion_probe`: actual Unitree G1 29-DOF scene, zero
  falls/resets, `joint_rmse_mean_rad=0.1339`, lag-aligned `0.1289`.
- `unitree_scene_velocity_probe`: actual Unitree G1 29-DOF scene, zero
  falls/resets, about `14.34 m` displacement, `joint_rmse_mean_rad=0.1150`,
  lag-aligned `0.0899`.
