# SONIC Manual Test Guide

This guide shows how to run the verified SONIC low-level deploy path by hand
with a visible MuJoCo viewer over VNC/X11.

Use the stock deploy binary plus the verification bridge. Do not run overlapping
deploy or MuJoCo processes.

## 1. Preflight

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
export DISPLAY=:1145

ps -eo pid,args | rg 'run_unitree_mujoco_logged|g1_deploy_onnx_ref|unitree_mujoco|mujoco|ffmpeg|git clone.*GR00T-WholeBody' | rg -v 'rg '
```

If that prints anything, stop those processes first.

## 2. Motion Tracking

Open three terminals.

### Terminal 1

Start the MuJoCo bridge and viewer:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
export DISPLAY=:1145
export SONIC_INIT_REFERENCE="$PWD/gear_sonic_deploy/reference/example/macarena_001__A545_M"

verification/scripts/run_unitree_mujoco_logged.sh manual_motion_vnc \
  --duration 3000 \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

For the actual local `unitree_mujoco` G1 scene, add:

```bash
  --scene /workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml
```

### Terminal 2

Start deploy:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/run_deploy_logged.sh manual_motion_vnc
```

### Manual keys

1. Wait for `Init Done`.
2. Press `N` once to select `macarena_001__A545_M`.
3. Press `]` to enter CONTROL.
4. Wait for `transitioning to CONTROL state`.
5. Release support:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/release_unitree_support.sh manual_motion_vnc --settle-sleep 1
```

6. Back in Terminal 2, press `T` to start the motion.

Useful motion keys:

- `N` / `P`: next / previous motion
- `R`: restart the current motion
- `T`: play motion
- `]`: start CONTROL
- `Q` / `E`: heading adjust
- `O`: stop

## 3. Velocity Tracking

### Terminal 1

Start the MuJoCo bridge and viewer:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
export DISPLAY=:1145

verification/scripts/run_unitree_mujoco_logged.sh manual_velocity_vnc \
  --duration 300 \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

For the actual local `unitree_mujoco` G1 scene, add:

```bash
  --scene /workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml
```

### Terminal 2

Start deploy:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/run_deploy_logged.sh manual_velocity_vnc
```

### Manual keys

1. Wait for `Init Done`.
2. Press `]` to enter CONTROL.
3. Press `Enter` to enable planner mode.
4. Wait for `Planner initialized successfully` and `motion name is planner_motion`.
5. Press `2` to select WALK mode.
6. Release support:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/release_unitree_support.sh manual_velocity_vnc --settle-sleep 1
```

7. Drive with keyboard:

- `W`: forward
- `S`: backward
- `A` / `D`: slight turn + forward
- `,` / `.`: strafe left / right
- `Q` / `E`: heading right / left
- `R` or backtick: emergency stop / reset momentum
- `9` / `0`: decrease / increase speed where supported
- `N` / `P`: change motion set

## 4. After a Run

```bash
verification/scripts/analyze_run.py verification/artifacts/manual_motion_vnc
verification/scripts/collect_metrics.py verification/artifacts/manual_motion_vnc --mode motion

verification/scripts/analyze_run.py verification/artifacts/manual_velocity_vnc
verification/scripts/collect_metrics.py verification/artifacts/manual_velocity_vnc --mode velocity
```

## 5. Notes

- The verified bridge uses root-only support by default, not the old all-joint
  frozen pose.
- For the verified path, use `release_unitree_support.sh`; do not use the old
  elastic-band lowering/release workflow unless you are intentionally testing
  that older mode.
- The SONIC baseline uses the bundled G1 43-DOF scene; the actual local
  `unitree_mujoco` G1 29-DOF scene is also supported for manual probes.
