# Dance Motion RMSE Attempts

This file records overlay-only experiments for lowering generated dance motion
tracking RMSE without changing stock SONIC deploy/controller source.

## Current Baseline

The joint-order remap fixed `dance_heart111_sonicorder` and
`dance_maimai_sonicorder` below 0.2 RMSE with zero fall warnings. The remaining
problem clips are `dance_phony_sonicorder` and
`dance_readyforit_sonicorder`.

Baseline failing runs:

- `dance_phony_sonicorder_releaseproof`: `fall_warning_count=2264`,
  `joint_rmse_mean_rad=0.4785`.
- `dance_readyforit_sonicorder_releaseproof`: `fall_warning_count=4152`,
  `joint_rmse_mean_rad=0.7556`.

## Attempt 1: Neutral 2s Entry/Exit Ramp

Script: `verification/scripts/make_motion_variant.py`

Approach:

- Read cached GMR pickles from `motion_pipeline_out/sonic_pipeline/04_gmr_robot`.
- Prepend a neutral G1 standing pose and a 2.0s smooth transition into the
  first generated pose.
- Append a 2.0s smooth transition from the final generated pose back to neutral.
- Keep stock SONIC deploy/controller source unchanged.
- Install separate selectable motions so the original `*_sonicorder` motions
  remain untouched.

Generated review videos:

- `motion_pipeline_out/attempt_neutral2s/renders/dance_phony_neutral2s_g1.mp4`
- `motion_pipeline_out/attempt_neutral2s/renders/dance_readyforit_neutral2s_g1.mp4`

Sim result:

- Run: `verification/artifacts/dance_phony_neutral2s_releaseproof/`
- Release proof: `sequence_events.csv` shows CONTROL observed, support released
  and confirmed inactive, then `T` sent and playback observed.
- `fall_warning_count=1664`
- `time_reset_count=0`
- `joint_rmse_mean_rad=0.4740`
- `lag_aligned_joint_rmse_mean_rad=0.4682`

Conclusion:

The neutral lead-in reduced fall warnings relative to the baseline, but it did
not solve `dance_phony` and remains far above the `<0.2` RMSE / zero-fall gate.

## Diagnostic: Slowing and Targeted Shoulder Scaling

Script: `verification/scripts/make_motion_variant.py`

These experiments are useful diagnostics but should not be treated as the main
solution because slowing playback and scaling target amplitudes make the task
easier than the source motion.

Results:

- `dance_phony_neutral2s_slow06_releaseproof`: zero fall warnings,
  `time_reset_count=1`, `joint_rmse_mean_rad=0.2283`.
- `dance_phony_neutral2s_slow05_releaseproof`: zero fall warnings/resets,
  `joint_rmse_mean_rad=0.2210`.
- `dance_phony_slow06_lshoulder60_releaseproof`: zero fall warnings/resets,
  `joint_rmse_mean_rad=0.2027`, lag-aligned `0.1978`.
- `dance_phony_slow06_lshoulder50_releaseproof`: zero fall warnings/resets,
  `joint_rmse_mean_rad=0.1936`, lag-aligned `0.1887`.

Generated review videos:

- `motion_pipeline_out/attempt_neutral2s_slow06/renders/dance_phony_neutral2s_slow06_g1.mp4`
- `motion_pipeline_out/attempt_neutral2s_slow05/renders/dance_phony_neutral2s_slow05_g1.mp4`
- `motion_pipeline_out/attempt_slow06_lshoulder60/renders/dance_phony_slow06_lshoulder60_g1.mp4`
- `motion_pipeline_out/attempt_slow06_lshoulder50/renders/dance_phony_slow06_lshoulder50_g1.mp4`

Conclusion:

The policy can track a slowed and softened `dance_phony` with zero falls, and
the remaining baseline failure is concentrated in extreme generated shoulder
targets. The next non-cheating direction is smoothing or motion-quality repair
that preserves already-good clips.

## Attempt 2: RMSE-Tuned Motion Smoothing

Scripts:

- `verification/scripts/smooth_gmr_motion.py`
- `verification/scripts/tune_smoothing_limits.py`

Approach:

- Smooth cached GMR pickles before SONIC conversion, leaving stock deploy and
  controller source unchanged.
- Use the required 2.0s neutral entry/exit ramp for every simulated generated
  dance test motion; raw generated clips can fall at the beginning and are not
  comparable evidence.
- Tune smoothing limits against source-vs-smoothed `dof_pos` RMSE on the
  already-good `dance_heart111` and `dance_maimai` clips.
- Do not use playback slowing or amplitude scaling for these smoothing tests.
- Keep root position unchanged; smooth only joint targets.

Preservation proof:

- Dense sweep manifest:
  `motion_pipeline_out/attempt_smoothing_tuning/heart111_maimai_rmse_dense_sweep.json`
- Boundary sweep manifest:
  `motion_pipeline_out/attempt_smoothing_tuning/heart111_maimai_rmse_boundary_sweep.json`
- First RMSE-passing step limit from the boundary sweep: `0.15 rad/frame`.
  `dance_heart111` source-vs-smoothed RMSE was `0.0474 rad`; `dance_maimai`
  was `0.00583 rad`.
- First RMSE-passing acceleration limit from the boundary sweep:
  `0.125 rad/frame^2`. `dance_heart111` source-vs-smoothed RMSE was
  `0.0423 rad`; `dance_maimai` was `0.00391 rad`.
- A combined `step=0.15` plus `accel=0.14` variant was rejected before sim
  because it changed `dance_heart111` by `0.0521 rad` RMSE, above the
  `0.05 rad` preservation gate.
- A per-joint acceleration profile was also tuned from `dance_heart111` and
  `dance_maimai` per-joint RMSE:
  `motion_pipeline_out/attempt_smoothing_tuning/heart111_maimai_perjoint_accel_profile.json`.
  The profile changed `dance_heart111` by `0.0313 rad` RMSE and
  `dance_maimai` by `0.00866 rad` RMSE.

Generated review videos:

- `motion_pipeline_out/attempt_smooth_w5/renders/dance_phony_smooth_w5_neutral2s_g1.mp4`
- `motion_pipeline_out/attempt_steplimit035/renders/dance_phony_steplimit035_neutral2s_g1.mp4`
- `motion_pipeline_out/attempt_step015/renders/dance_phony_step015_neutral2s_g1.mp4`
- `motion_pipeline_out/attempt_acc0125/renders/dance_phony_acc0125_neutral2s_g1.mp4`
- `motion_pipeline_out/attempt_perjointaccel/renders/dance_phony_perjointaccel_neutral2s_g1.mp4`

Sim results:

- `dance_phony_smooth_w5_neutral2s_releaseproof`: 2.0s neutral ramp, zero
  slowing/scaling, `fall_warning_count=2625`, `time_reset_count=0`,
  `joint_rmse_mean_rad=0.4773`.
- `dance_phony_steplimit035_neutral2s_releaseproof`: 2.0s neutral ramp, zero
  slowing/scaling, `fall_warning_count=2044`, `time_reset_count=0`,
  `joint_rmse_mean_rad=0.4527`. This was later judged too loose because it was
  not tuned from the `heart111`/`maimai` RMSE boundary.
- `dance_phony_step015_neutral2s_releaseproof`: 2.0s neutral ramp, zero
  slowing/scaling, `fall_warning_count=2059`, `time_reset_count=1`,
  `joint_rmse_mean_rad=0.4826`.
- `dance_phony_acc0125_neutral2s_releaseproof`: 2.0s neutral ramp, zero
  slowing/scaling, `fall_warning_count=1107`, `time_reset_count=0`,
  `joint_rmse_mean_rad=0.3748`, lag-aligned `0.3662`.
- `dance_phony_perjointaccel_neutral2s_releaseproof`: 2.0s neutral ramp, zero
  slowing/scaling, `fall_warning_count=2418`, `time_reset_count=0`,
  `joint_rmse_mean_rad=0.4689`, lag-aligned `0.4634`.

Conclusion:

RMSE-tuned acceleration limiting is directionally better than the baseline and
step limiting, but it still fails the zero-fall / `<0.2` RMSE gate. The
per-joint profile was more aggressive but worse in sim. Smoothing is therefore
useful evidence but not yet the final fix for `dance_phony`; continue with
motion-quality repair or generated-pose/root convention debugging.

## Attempt 3: Foot-Grounding and Foot-Lock Root Repair

Script: `verification/scripts/ground_gmr_motion.py`

Approach:

- Read cached GMR pickles and modify only the generated root trajectory before
  SONIC conversion.
- Always add the same 2.0s neutral entry/exit ramp used by the current default
  dance preprocessing.
- Keep stock SONIC deploy/controller source unchanged.
- Try contact-aware vertical root grounding, all-frame vertical grounding, and
  a bounded horizontal foot-lock pass based on low/slow foot contact segments.
- Do not slow playback or scale joint amplitudes.

Generated review videos:

- `motion_pipeline_out/attempt_groundall/renders/dance_phony_groundall_neutral2s_g1.mp4`
- `motion_pipeline_out/attempt_contactground/renders/dance_phony_contactground_neutral2s_g1.mp4`
- `motion_pipeline_out/attempt_footlock/renders/dance_phony_footlock_neutral2s_g1.mp4`

Sim results:

- `dance_phony_groundall_neutral2s_releaseproof`: release proof present,
  `fall_warning_count=2428`, `time_reset_count=0`,
  `joint_rmse_mean_rad=0.4951`, lag-aligned `0.4893`.
- `dance_phony_contactground_neutral2s_releaseproof`: release proof present,
  `fall_warning_count=2415`, `time_reset_count=0`,
  `joint_rmse_mean_rad=0.4635`, lag-aligned `0.4580`.
- `dance_phony_footlock_neutral2s_releaseproof`: release proof present,
  `fall_warning_count=2597`, `time_reset_count=0`,
  `joint_rmse_mean_rad=0.4874`, lag-aligned `0.4814`.

Conclusion:

Simple root grounding and kinematic foot locking did not solve `dance_phony`.
Contact-aware grounding slightly improved RMSE relative to the raw neutral
variant, but all tested root repairs still fell late and remained far above the
zero-fall / `<0.2` RMSE gate. Treat this script as exploratory tooling only.

## Paused State and Current Default

As of 2026-05-14 this `dance_phony` preprocessing thread is paused. It has
exploration room, but the verified non-cheating attempts have not produced a
clear final-quality result.

The clean default for generated dance motion tracking is:

- Start from the raw cached GMR output in
  `motion_pipeline_out/sonic_pipeline/04_gmr_robot`.
- Convert with the corrected SONIC joint order.
- Add only the standard 2.0s neutral intro/outro transition before sim testing.
- Apply that transition to every generated dance full-motion or cut-clip test,
  including HoloMotion conversions and any reopened smoothing variants.
- Use release-proof motion tracking runs with CONTROL observed, support
  released and confirmed inactive, then `T` sent.

Do not use the smoothing, slowing/scaling, grounding, or foot-lock variants as
preferred reviewer motions unless a later task explicitly reopens that
experiment. They are diagnostic artifacts and may be obsolete for future
comparisons.
