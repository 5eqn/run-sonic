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
