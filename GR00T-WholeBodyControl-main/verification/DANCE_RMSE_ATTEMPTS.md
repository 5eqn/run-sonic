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
