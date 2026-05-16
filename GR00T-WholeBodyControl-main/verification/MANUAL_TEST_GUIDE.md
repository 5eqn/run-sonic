# SONIC / HoloMotion Manual Test Guide

This guide shows how to run the verified SONIC and HoloMotion low-level deploy
paths by hand with a visible MuJoCo viewer over VNC/X11.

Use the shared verification bridge plus the appropriate policy runner. Do not
run overlapping deploy or MuJoCo processes.

The final reviewer-facing comparison set is exactly the six dance cuts and four
SONIC-native clips listed in `COMPARISON_RMSE_TABLE.md`. Historical full-dance
and failed diagnostic clips remain only as backup/context; do not use them for
the final table.

## 1. Preflight

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
export DISPLAY=:1145

ps -eo pid,args | rg 'run_unitree_mujoco_logged|g1_deploy_onnx_ref|unitree_mujoco|mujoco|ffmpeg|git clone.*GR00T-WholeBody' | rg -v 'rg '
```

If that prints anything, stop those processes first.

## 2. Motion Tracking

The same simulator/release path is used for both stacks:

- start the verification MuJoCo bridge;
- start the stack-specific policy runner;
- for SONIC, wait for `Init Done` and CONTROL;
- for HoloMotion, press `]` to enter its manual CONTROL/hold phase;
- release support;
- start motion playback.

For SONIC, the policy runner is `run_deploy_logged.sh`.
For HoloMotion manual VNC tests, the policy runner is
`run_holomotion_policy_logged.sh`. It attaches to the already-running
`manual_motion_vnc` MuJoCo bridge; do not use `run_holomotion_sequence.py` for
this manual flow because that wrapper starts its own simulator.

Open three terminals.

### Terminal 1

Start the MuJoCo bridge and viewer:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
export DISPLAY=:1145
export SONIC_INIT_REFERENCE="$PWD/gear_sonic_deploy/reference/example/squat_001__A359_neutral2s"
rm -f verification/artifacts/manual_motion_vnc/start_motion \
  verification/artifacts/manual_motion_vnc/control_started

verification/scripts/run_unitree_mujoco_logged.sh manual_motion_vnc \
  --duration 3000 \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

`SONIC_INIT_REFERENCE` seeds the root-supported simulator with the first pose of
the selected reference before support is released. This matters for both SONIC
and HoloMotion manual tracking: the held robot can settle under the same initial
joint targets the policy will command instead of starting from a generic stand
pose and taking a large step-change at release.

For the actual local `unitree_mujoco` G1 scene, add:

```bash
  --scene /workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml
```

### Terminal 2

Start SONIC deploy:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/run_deploy_logged.sh manual_motion_vnc
```

For HoloMotion, attach the DDS policy runner to the same `manual_motion_vnc`
artifact directory and bridge instead. This launch only starts the HoloMotion
policy process; it does not start a second simulator:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/run_holomotion_policy_logged.sh manual_motion_vnc
```

### SONIC manual keys

1. Wait for `Init Done`.
2. Press `N` until the deploy console selects the matching `*_neutral2s`
   motion, for example `squat_001__A359_neutral2s`.
3. Press `]` to enter CONTROL.
4. Wait for `transitioning to CONTROL state`.
5. Release support:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/release_unitree_support.sh manual_motion_vnc --settle-sleep 1
```

6. Back in Terminal 2, press `T` to start the motion.

### HoloMotion manual start

For HoloMotion DDS, the default motion is selected by the launch command, and
`N`/`P` can select another active HoloMotion NPZ before or after CONTROL. If
you change motion, restart Terminal 1 with a matching `SONIC_INIT_REFERENCE`
when you need strict first-frame/root initialization. The manual control keys
match the SONIC release order:

1. Optionally press `N`/`P` to select the motion, then press `]` to arm the
   HoloMotion CONTROL/hold phase.
2. Wait until `verification/artifacts/manual_motion_vnc/holomotion_sequence_events.csv`
   contains `control_file_touched`, `policy_ready`, and
   `prestart_hold_cmd_published`.
3. Release the same simulator support:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/release_unitree_support.sh manual_motion_vnc \
  --holomotion-policy \
  --settle-sleep 1
```

4. Back in Terminal 2, press `T` to start the motion.

After a motion completes, HoloMotion stays in CONTROL/hold mode at frame 0
instead of exiting. Press `N`/`P` to select another motion or `T` to replay.

For the full comparison table and artifact names, see
`verification/COMPARISON_RMSE_TABLE.md`.

The automation-only comparison path, including the `SONIC_INIT_REFERENCE`
split and the MP4 rendering pipeline, is documented separately in
`verification/COMPARISON_AUTOMATED_RUNBOOK.md`.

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

Start SONIC deploy:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/run_deploy_logged.sh manual_velocity_vnc
```

For HoloMotion, use the velocity policy runner only if the velocity model is
the intended test target. The same bridge/release workflow applies, but the
policy process differs.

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

For HoloMotion DDS artifacts, use:

```bash
.venv_sim/bin/python \
  verification/scripts/analyze_run.py verification/artifacts/manual_motion_vnc

/workspace/run-sonic/.venv_motion/bin/python \
  verification/scripts/collect_holomotion_metrics.py verification/artifacts/manual_motion_vnc
```

## 5. Notes

- The verified bridge uses root-only support by default, not the old all-joint
  frozen pose.
- For the verified path, use `release_unitree_support.sh`; do not use the old
  elastic-band lowering/release workflow unless you are intentionally testing
  that older mode.
- The SONIC baseline uses the bundled G1 43-DOF scene; the actual local
  `unitree_mujoco` G1 29-DOF scene is also supported for manual probes.
- HoloMotion manual VNC tests use the same simulator bridge and release
  semantics by attaching `run_holomotion_policy_logged.sh` to the existing
  `manual_motion_vnc` run. `run_holomotion_sequence.py` is only for automated
  no-viewer evidence runs where the wrapper owns simulator startup.
- Generated dance conversion for both SONIC and HoloMotion goes through
  `verification/scripts/motion_preprocess.py`; keep clip selection outside the
  converters and keep only the standard 2s neutral intro/outro inside the
  complete-motion conversion path.
