# Comparison Automated Runbook

This file describes the exact automated path used for the final SONIC vs
HoloMotion comparison table, RMSE collection, and side-by-side video rendering.
It is separate from the manual VNC guide so later agents can see the
automation-only path without mixing it with keyboard-driven inspection.

## SONIC automated path

1. Start the shared simulator bridge with `run_unitree_mujoco_logged.sh`.
2. Set `SONIC_INIT_REFERENCE` only on the simulator bridge, not on deploy.
3. Run `run_motion_sequence.py` to drive the stock deploy TTY through
   `Init Done -> CONTROL -> release -> T`.
4. Collect metrics with `analyze_run.py` and `collect_metrics.py`.
5. Render the replay video with `render_run_video.py`.

Example:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
verification/scripts/run_motion_sequence.py \
  native_squat_neutral2s_releaseproof \
  --duration 240 \
  --no-viewer \
  --motion-name squat_001__A359_neutral2s \
  --init-reference "$PWD/gear_sonic_deploy/reference/example/squat_001__A359_neutral2s" \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

`SONIC_INIT_REFERENCE` is a simulator-bridge seed for the held support pose.
It is not a deploy-policy input.

## HoloMotion automated path

1. Start the same shared simulator bridge with `run_unitree_mujoco_logged.sh`.
2. Set `SONIC_INIT_REFERENCE` only on the simulator bridge.
3. Run `run_holomotion_sequence.py` to start the direct DDS policy runner,
   wait for `policy_ready`, hold the first target, release support, and then
   touch `start_motion`.
4. Collect metrics with `analyze_run.py` and
   `collect_holomotion_metrics.py`.
5. Render the comparison MP4 with `render_comparison_video.py`.

Example:

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
.venv_sim/bin/python verification/scripts/run_holomotion_sequence.py \
  holomotion_native_squat_neutral2s_holdgate \
  --motion-npz /workspace/run-sonic/motion_pipeline_out/sonic_native_neutral2s/holomotion_npz/squat_001__A359_neutral2s_holomotion.npz \
  --motion-name squat_001__A359_neutral2s \
  --init-reference /workspace/run-sonic/GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/squat_001__A359_neutral2s \
  --duration 45 --no-viewer \
  --startup-timeout 120 --playback-timeout 120 \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

Again, `SONIC_INIT_REFERENCE` only seeds the simulator bridge. The HoloMotion
policy runner does not consume it directly.

For SONIC-native reruns, use the `*_neutral2s` reference folders and matching
`motion_pipeline_out/sonic_native_neutral2s/holomotion_npz/*_neutral2s_holomotion.npz`
files. Those clips use stationary-root 2s intro/outro padding to match
HoloMotion's built-in boundary padding semantics.

Known caveat: the padded HoloMotion macarena run
`holomotion_native_macarena_neutral2s_holdgate` has valid release order, zero
fall warnings, and low RMSE, but repeats MuJoCo time resets. Do not use it as
no-reset final evidence until that reset cause is fixed.

## Manual path

- SONIC manual testing still uses `run_deploy_logged.sh` against the same
  `manual_motion_vnc` bridge.
- HoloMotion manual testing attaches `run_holomotion_policy_dds.py` to the
  already-running `manual_motion_vnc` bridge.
- `run_holomotion_sequence.py` is for automated no-viewer evidence runs only;
  it owns simulator startup.

## Video interpretation

The comparison MP4s are post-run log replays, not live camera captures. They
show the recorded root/joint trajectory reconstructed into MuJoCo. For
both stacks, the renderer uses the simulator bridge `lowcmd.csv` measured
joint columns and interpolates `sim_root_qpos.csv` root poses at those same
sim-time rows. That keeps root and joints physically coherent; the older
HoloMotion policy-log replay path could visually desync joints and root pose,
making otherwise stable runs look like the feet were striking below the floor.

The side-by-side playback clock is motion phase, not raw MuJoCo sim time.
SONIC phase duration comes from `csv/motion_playing.csv`; HoloMotion phase
duration comes from `holomotion_policy_log.csv` `policy_frame` at the policy
rate. This matters because the logged simulator windows do not always progress
at policy playback speed. For example, the corrected `squat_001__A359` video
uses a SONIC sim window of `6.34s` for an `8.459968s` deploy playback and a
HoloMotion sim window of `8.60s` for an `8.46s` policy playback. Rendering raw
sim seconds made HoloMotion look about `0.5-1s` late relative to SONIC. Each
regenerated MP4 now has a matching `*_side_by_side_timing.json` sidecar with
the sim duration, phase duration, and scale used for each panel.

## Joint-order audit

Before counting new comparison evidence, run:

```bash
cd /workspace/run-sonic
/workspace/run-sonic/.venv_motion/bin/python \
  GR00T-WholeBodyControl-main/verification/scripts/audit_joint_order.py
```

This verifies:

- bridge, renderer, HoloMotion NPZs, and HoloMotion config use hardware/MJCF
  order;
- SONIC CSV export uses SONIC policy order through
  `SONIC_JOINT_FROM_MUJOCO`;
- HoloMotion ONNX order is different from hardware order and is remapped by
  joint name at observation/action boundaries;
- representative generated-dance and SONIC-native HoloMotion NPZs have 29 DOFs.
