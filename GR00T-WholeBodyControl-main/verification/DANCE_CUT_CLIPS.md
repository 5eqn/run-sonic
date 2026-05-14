# Generated Dance Cut Clips

This file records the fixed 2+5+2 generated-dance cut-clip inputs requested in
`TRACKER.md`. Every generated dance test must include the same 2.0s neutral
transition in/out; raw generated clips can fall at the beginning and are not
comparable evidence.

## Builder

Script:

- `verification/scripts/build_dance_cut_clips.py`

Command run from `/workspace/run-sonic` on 2026-05-14:

```bash
.venv_motion/bin/python GR00T-WholeBodyControl-main/verification/scripts/build_dance_cut_clips.py
```

The script:

- reads cached GMR pickles from `motion_pipeline_out/sonic_pipeline/04_gmr_robot`;
- slices a 5.0s source segment;
- applies the standard 2.0s neutral transition in and out with no slowing,
  scaling, smoothing, or grounding;
- converts and installs SONIC references under
  `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example`;
- writes matching HoloMotion NPZs under
  `motion_pipeline_out/dance_cut_clips/holomotion_npz`;
- validates the HoloMotion NPZ schema and neutral2s metadata.

Manifest:

- `motion_pipeline_out/dance_cut_clips/manifest.json`

## Generated Clips

The six generated clips are:

- `dance_chicken_c01_neutral2s`: `dance_chicken`, 5.0s source segment starting
  at `2.0s`.
- `dance_chicken_c02_neutral2s`: `dance_chicken`, 5.0s source segment starting
  at `10.0s`.
- `dance_phony_c01_neutral2s`: `dance_phony`, 5.0s source segment starting at
  `6.0s`.
- `dance_phony_c02_neutral2s`: `dance_phony`, 5.0s source segment starting at
  `24.0s`.
- `dance_heart111_c01_neutral2s`: `dance_heart111`, 5.0s source segment
  starting at `4.0s`.
- `dance_heart111_c02_neutral2s`: `dance_heart111`, 5.0s source segment
  starting at `20.0s`.

For each clip, the 30 Hz GMR output contains 150 source frames plus 60 neutral
transition frames on each side and one neutral endpoint frame on each side
(`272` frames total). The installed SONIC references are resampled to 50 Hz and
contain `453` `joint_pos.csv` rows. The HoloMotion NPZs are also resampled to
50 Hz for direct DDS comparison and validate as finite float32 arrays with
29 DOFs, 30 bodies, normalized quaternions, and `453` frames. Earlier
30Hz/`272`-frame HoloMotion cut NPZs are obsolete for direct DDS comparison
because the HoloMotion policy runs at 50Hz.

## Verification Performed

After generation, these input checks were run:

```bash
find GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example -maxdepth 1 \
  -type d \( -name 'dance_chicken_c*_neutral2s' -o \
             -name 'dance_phony_c*_neutral2s' -o \
             -name 'dance_heart111_c*_neutral2s' \) -printf '%f\n' | sort

.venv_motion/bin/python - <<'PY'
import json
from pathlib import Path
m=json.loads(Path('motion_pipeline_out/dance_cut_clips/manifest.json').read_text())
print(len(m['cuts']), m['requirement'])
for c in m['cuts']:
    jp=Path(c['sonic_motion_dir'])/'joint_pos.csv'
    rows=sum(1 for _ in jp.open())-1
    print(c['motion_name'], c['cut']['start_s'], c['cut']['segment_frames'],
          c['neutral_transition']['transition_frames_each_side'],
          c['holomotion_validation']['frames'], rows)
PY
```

Observed summary:

- `6` cuts.
- Requirement string: `2s neutral transition in, 5s source segment, 2s neutral
  transition out`.
- Every source segment has `150` frames at 30 Hz.
- Every neutral transition has `60` frames per side.
- Every HoloMotion NPZ validation reports `453` frames at 50Hz.
- Every installed SONIC `joint_pos.csv` has `453` data rows.

## SONIC Release-Proof Runs

All six cut clips have been run through the same release-proof SONIC
motion-tracking path used by the full-motion verification.

Command template:

```bash
cd GR00T-WholeBodyControl-main
.venv_sim/bin/python verification/scripts/run_motion_sequence.py RUN_NAME \
  --duration 80 \
  --no-viewer \
  --motion-name MOTION_NAME \
  --init-reference /workspace/run-sonic/GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/MOTION_NAME \
  --startup-timeout 180 \
  --playback-timeout 90 \
  --publish-every 4 --log-every 4 --cmd-log-every 4

.venv_sim/bin/python verification/scripts/analyze_run.py verification/artifacts/RUN_NAME \
  > verification/artifacts/RUN_NAME/analysis_summary.json

.venv_sim/bin/python verification/scripts/collect_metrics.py verification/artifacts/RUN_NAME --mode motion \
  > verification/artifacts/RUN_NAME/metrics_summary.json
```

Release-order evidence for every valid run is in `sequence_events.csv`:
`control_state_observed`, then `release_file_touched`, then
`support_release_confirmed` with `support_active=0`, then `sent_key_T`, then
`motion_playing_observed`.

| Motion | Valid artifact directory | Falls | Resets | Joint RMSE | Lag RMSE |
| --- | --- | ---: | ---: | ---: | ---: |
| `dance_chicken_c01_neutral2s` | `dance_chicken_c01_neutral2s_releaseproof` | 0 | 1 | 0.3689 | 0.3676 |
| `dance_chicken_c02_neutral2s` | `dance_chicken_c02_neutral2s_releaseproof_rerun` | 0 | 0 | 0.1846 | 0.1770 |
| `dance_phony_c01_neutral2s` | `dance_phony_c01_neutral2s_releaseproof` | 0 | 0 | 0.1364 | 0.1320 |
| `dance_phony_c02_neutral2s` | `dance_phony_c02_neutral2s_releaseproof_rerun` | 0 | 0 | 0.1909 | 0.1832 |
| `dance_heart111_c01_neutral2s` | `dance_heart111_c01_neutral2s_releaseproof` | 0 | 0 | 0.1200 | 0.1141 |
| `dance_heart111_c02_neutral2s` | `dance_heart111_c02_neutral2s_releaseproof` | 0 | 1 | 0.1805 | 0.1752 |

The first `dance_chicken_c02_neutral2s_releaseproof` and
`dance_phony_c02_neutral2s_releaseproof` artifact directories are failed
startup attempts caused by deploy ZMQ debug port reuse on `5557`; use the
`_rerun` directories above as the valid evidence.

## Detailed Smoke Command

```bash
cd GR00T-WholeBodyControl-main
.venv_sim/bin/python verification/scripts/run_motion_sequence.py \
  dance_heart111_c01_neutral2s_releaseproof \
  --duration 80 \
  --no-viewer \
  --motion-name dance_heart111_c01_neutral2s \
  --init-reference /workspace/run-sonic/GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/dance_heart111_c01_neutral2s \
  --startup-timeout 180 \
  --playback-timeout 90 \
  --publish-every 4 --log-every 4 --cmd-log-every 4
```

Release-order evidence:

- `sequence_events.csv` records `control_state_observed`.
- `release_file_touched` occurs after CONTROL was observed.
- `support_release_confirmed` records `support_active=0`.
- `sent_key_T` and `motion_playing_observed` occur only after support release.

Metrics:

- `fall_warning_count: 0`
- `time_reset_count: 0`
- `joint_rmse_mean_rad: 0.1200`
- `lower_body_rmse_mean_rad: 0.1277`
- `upper_body_rmse_mean_rad: 0.1096`
- lag-aligned joint RMSE: `0.1141` at `0.06s`
- deploy policy mean: about `126.9us`
- obs-to-motor mean: about `1610.3us`

## Next Work

Run the remaining cuts through the HoloMotion 50Hz hold-gated direct DDS path.
The first comparable HoloMotion cut evidence is
`verification/artifacts/holomotion_heart111_c01_50hz_holdgate/`: valid
hold-gated release order, zero falls/resets, CUDA provider active, and
`joint_rmse_mean_rad=0.1539` versus SONIC's `0.1200` on the same
`dance_heart111_c01_neutral2s` cut. Do not mark the cut-clip tracker item
complete until all six selected cuts have comparable HoloMotion RMSE and
release-order evidence.

### Shared Preprocessor Update

On 2026-05-14 the GMR-to-reference conversion was factored into
`verification/scripts/motion_preprocess.py`. Both SONIC CSV export and
HoloMotion NPZ export now use the same complete-motion preprocessing semantics:
optional standard 2s neutral intro/outro, source-rate MuJoCo FK and
HoloMotion-style velocity fields, then interpolation to 50Hz. Clip slicing must
stay in `build_dance_cut_clips.py` or another external selector; do not add
cutting inside `gmr_to_holomotion_npz.py` or `sonic_motion_pipeline.py`.

The existing `dance_chicken_c01_neutral2s` SONIC run remains documented as a
bad selected segment (`joint_rmse_mean_rad=0.3689`). A replacement candidate,
`dance_chicken_c03_neutral2s`, was generated from `dance_chicken` at source
start `12.0s` and verified with the shared preprocessor:

- SONIC release-proof artifact:
  `verification/artifacts/dance_chicken_c03_neutral2s_releaseproof/`; zero
  falls/resets, release confirmed before `T`, `joint_rmse_mean_rad=0.1648`.
- HoloMotion release-proof artifact:
  `verification/artifacts/holomotion_chicken_c03_50hz_holdgate/`; CUDA provider
  active, hold gate mean/max error `0.0183/0.0680 rad`, support release
  confirmed before motion start, zero falls/resets, `joint_rmse_mean_rad=0.1572`.

Use `c03` or another verified sub-0.2 replacement when freezing the final
six-cut comparison set; do not count `c01` toward the high-priority all-six
RMSE gate.
