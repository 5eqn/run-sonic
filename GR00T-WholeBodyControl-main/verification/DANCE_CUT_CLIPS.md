# Generated Dance Cut Clips

This file records the fixed 2+5+2 generated-dance cut-clip inputs requested in
`TRACKER.md`. These are input artifacts for later SONIC-vs-HoloMotion sim
comparisons; they are not by themselves sim2sim pass/fail evidence.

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
contain `453` `joint_pos.csv` rows. The HoloMotion NPZs validate as finite
float32 arrays with 29 DOFs, 30 bodies, normalized quaternions, and `272`
frames.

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
- Every HoloMotion NPZ validation reports `272` frames.
- Every installed SONIC `joint_pos.csv` has `453` data rows.

## SONIC Release-Proof Smoke Run

One cut clip has been run through the same release-proof SONIC motion-tracking
path used by the full-motion verification.

Run:

- `verification/artifacts/dance_heart111_c01_neutral2s_releaseproof/`

Command:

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

Run release-proof SONIC motion tracking for the remaining selected cut clips,
then run the same cuts through HoloMotion once a release-proof HoloMotion bridge
or ROS2 deployment route is available. Do not mark the cut-clip tracker item
complete until the SONIC-vs-HoloMotion comparison has actual RMSE and
release-order evidence.
