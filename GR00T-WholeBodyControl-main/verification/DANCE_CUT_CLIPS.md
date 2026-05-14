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

The final six generated clips are:

- `dance_chicken_c03_neutral2s`: `dance_chicken`, 5.0s source segment starting
  at `12.0s`.
- `dance_chicken_c04_neutral2s`: `dance_chicken`, 5.0s source segment starting
  at `13.0s`.
- `dance_phony_c01_neutral2s`: `dance_phony`, 5.0s source segment starting at
  `6.0s`.
- `dance_phony_c03_neutral2s`: `dance_phony`, 5.0s source segment starting at
  `0.0s`.
- `dance_phony_c04_neutral2s`: `dance_phony`, 5.0s source segment starting at
  `12.0s`.
- `dance_heart111_c01_neutral2s`: `dance_heart111`, 5.0s source segment
  starting at `4.0s`.

For each clip, the 30 Hz GMR output contains 150 source frames plus the 2s
neutral transition on each side. Shared HoloMotion-style preprocessing then
resamples the installed SONIC references and HoloMotion NPZs to 50 Hz. The
final comparable runs use `452` rows/frames; earlier 30Hz cut NPZs and the
older `453` frame split are obsolete for direct DDS comparison.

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
- Every HoloMotion NPZ validation reports `452` frames at 50Hz.
- Every installed SONIC `joint_pos.csv` has `452` data rows.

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
| `dance_chicken_c03_neutral2s` | `dance_chicken_c03_neutral2s_releaseproof` | 0 | 0 | 0.1648 | 0.1595 |
| `dance_chicken_c04_neutral2s` | `dance_chicken_c04_neutral2s_releaseproof` | 0 | 0 | 0.1758 | 0.1725 |
| `dance_phony_c01_neutral2s` | `dance_phony_c01_neutral2s_sharedprep_releaseproof` | 0 | 0 | 0.1247 | 0.1205 |
| `dance_phony_c03_neutral2s` | `dance_phony_c03_neutral2s_releaseproof` | 0 | 0 | 0.1086 | 0.1026 |
| `dance_phony_c04_neutral2s` | `dance_phony_c04_neutral2s_releaseproof` | 0 | 0 | 0.1377 | 0.1312 |
| `dance_heart111_c01_neutral2s` | `dance_heart111_c01_neutral2s_sharedprep_releaseproof` | 0 | 0 | 0.1254 | 0.1196 |

All final selected cut clips are below the `0.2 rad` SONIC RMSE gate. The old
`dance_chicken_c01_neutral2s` artifact remains a documented rejected segment
with RMSE `0.3689` and must not be counted as part of the final six.

## Detailed Smoke Command

```bash
cd GR00T-WholeBodyControl-main
.venv_sim/bin/python verification/scripts/run_motion_sequence.py \
  dance_heart111_c01_neutral2s_sharedprep_releaseproof \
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
- `joint_rmse_mean_rad: 0.1254`
- lag-aligned joint RMSE: `0.1196`
- deploy policy mean: about `126.9us`
- obs-to-motor mean: about `1610.3us`

## HoloMotion Release-Proof Runs

The same final six clips were run through the 50Hz hold-gated direct DDS
HoloMotion path with CUDA. Each valid run shows `control_state_observed`,
`pre_release_hold_converged`, `release_file_touched`,
`support_release_confirmed` with `support_active=0`, then `sent_key_T` and
`motion_playing_observed`.

| Motion | HoloMotion artifact directory | Falls | Resets | Joint RMSE |
| --- | --- | ---: | ---: | ---: |
| `dance_chicken_c03_neutral2s` | `holomotion_chicken_c03_50hz_holdgate` | 0 | 0 | 0.1572 |
| `dance_chicken_c04_neutral2s` | `holomotion_chicken_c04_50hz_holdgate` | 0 | 0 | 0.1460 |
| `dance_phony_c01_neutral2s` | `holomotion_phony_c01_sharedprep_50hz_holdgate` | 0 | 0 | 0.1322 |
| `dance_phony_c03_neutral2s` | `holomotion_phony_c03_50hz_holdgate` | 0 | 0 | 0.1328 |
| `dance_phony_c04_neutral2s` | `holomotion_phony_c04_50hz_holdgate` | 0 | 0 | 0.1559 |
| `dance_heart111_c01_neutral2s` | `holomotion_heart111_c01_sharedprep_50hz_holdgate` | 0 | 0 | 0.1438 |

These runs satisfy the HoloMotion comparison gate for the six final dance cuts:
release-proof ordering is recorded, CUDA provider is active, no clip falls or
resets, and all HoloMotion RMSE values are also below `0.2 rad`.

### Shared Preprocessor Update

On 2026-05-14 the GMR-to-reference conversion was factored into
`verification/scripts/motion_preprocess.py`. Both SONIC CSV export and
HoloMotion NPZ export now use the same complete-motion preprocessing semantics:
optional standard 2s neutral intro/outro, source-rate MuJoCo FK and
HoloMotion-style velocity fields, then interpolation to 50Hz. Clip slicing must
stay in `build_dance_cut_clips.py` or another external selector; do not add
cutting inside `gmr_to_holomotion_npz.py` or `sonic_motion_pipeline.py`.

`dance_chicken_c03_neutral2s` and `dance_chicken_c04_neutral2s` replace the
old chicken `c01/c02` selection in the final evidence set. Keep cut selection
outside the converters; do not add cutting to `gmr_to_holomotion_npz.py` or
`sonic_motion_pipeline.py`.
