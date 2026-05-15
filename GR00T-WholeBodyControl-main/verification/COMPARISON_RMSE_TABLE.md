# SONIC / HoloMotion RMSE Comparison Table

This is the final tracker comparison set: six 2s+5s+2s dance cuts and four
SONIC-native clips. The SONIC-native rows now use explicit 2s neutral
intro/outro `*_neutral2s` references on both SONIC and HoloMotion. Every listed
row uses the same decoupled Unitree MuJoCo
bridge, the same control -> support release -> act ordering, motion RMSE
metrics, and a side-by-side MP4 under
`verification/artifacts/comparison_videos/`.

The HoloMotion rows are direct DDS policy runs, not standalone evaluator
fallbacks. Each HoloMotion artifact has `sequence_events.csv` with
`pre_release_hold_converged`, `release_file_touched`,
`support_release_confirmed` with `support_active=0`, `sent_key_T`, and
`motion_playing_observed` in that order. Each SONIC artifact has the analogous
CONTROL/release/`T` ordering.

| Group | Motion | SONIC Artifact | SONIC RMSE | SONIC Falls/Resets | HoloMotion Artifact | HoloMotion RMSE | HoloMotion Falls/Resets | Comparison MP4 |
| --- | --- | --- | ---: | ---: | --- | ---: | ---: | --- |
| `cut` | `dance_chicken_c03_neutral2s` | `dance_chicken_c03_neutral2s_releaseproof` | 0.1648 | 0/0 | `holomotion_chicken_c03_50hz_holdgate` | 0.1572 | 0/0 | `comparison_videos/dance_chicken_c03_neutral2s_side_by_side.mp4` |
| `cut` | `dance_chicken_c04_neutral2s` | `dance_chicken_c04_neutral2s_releaseproof` | 0.1758 | 0/0 | `holomotion_chicken_c04_50hz_holdgate` | 0.1460 | 0/0 | `comparison_videos/dance_chicken_c04_neutral2s_side_by_side.mp4` |
| `cut` | `dance_phony_c01_neutral2s` | `dance_phony_c01_neutral2s_sharedprep_releaseproof` | 0.1247 | 0/0 | `holomotion_phony_c01_sharedprep_50hz_holdgate` | 0.1322 | 0/0 | `comparison_videos/dance_phony_c01_neutral2s_side_by_side.mp4` |
| `cut` | `dance_phony_c03_neutral2s` | `dance_phony_c03_neutral2s_releaseproof` | 0.1086 | 0/0 | `holomotion_phony_c03_50hz_holdgate` | 0.1328 | 0/0 | `comparison_videos/dance_phony_c03_neutral2s_side_by_side.mp4` |
| `cut` | `dance_phony_c04_neutral2s` | `dance_phony_c04_neutral2s_releaseproof` | 0.1377 | 0/0 | `holomotion_phony_c04_50hz_holdgate` | 0.1559 | 0/0 | `comparison_videos/dance_phony_c04_neutral2s_side_by_side.mp4` |
| `cut` | `dance_heart111_c01_neutral2s` | `dance_heart111_c01_neutral2s_sharedprep_releaseproof` | 0.1254 | 0/0 | `holomotion_heart111_c01_sharedprep_50hz_holdgate` | 0.1438 | 0/0 | `comparison_videos/dance_heart111_c01_neutral2s_side_by_side.mp4` |
| `sonic_native` | `macarena_001__A545_M_neutral2s` | `native_macarena_neutral2s_releaseproof` | 0.1305 | 0/0 | `holomotion_native_macarena_neutral2s_holdgate` | 0.1371 | 0/2 | `comparison_videos/macarena_001__A545_M_neutral2s_side_by_side.mp4` |
| `sonic_native` | `squat_001__A359_neutral2s` | `native_squat_neutral2s_releaseproof` | 0.1120 | 0/0 | `holomotion_native_squat_neutral2s_holdgate` | 0.1317 | 0/0 | `comparison_videos/squat_001__A359_neutral2s_side_by_side.mp4` |
| `sonic_native` | `forward_lunge_R_001__A359_M_neutral2s` | `native_forward_lunge_neutral2s_releaseproof` | 0.1150 | 0/0 | `holomotion_native_forward_lunge_neutral2s_holdgate` | 0.1481 | 0/0 | `comparison_videos/forward_lunge_R_001__A359_M_neutral2s_side_by_side.mp4` |
| `sonic_native` | `walking_quip_360_R_002__A428_neutral2s` | `native_walking_quip_neutral2s_releaseproof` | 0.1149 | 0/0 | `holomotion_native_walking_quip_neutral2s_holdgate` | 0.1079 | 0/0 | `comparison_videos/walking_quip_360_R_002__A428_neutral2s_side_by_side.mp4` |

Notes:

- All ten rows have SONIC RMSE below `0.2 rad`, HoloMotion RMSE below
  `0.2 rad`, and zero simulator fall warnings.
- The three non-macarena SONIC-native neutral2s HoloMotion rows also have zero
  MuJoCo time resets. `macarena_001__A545_M_neutral2s` is retained as a
  reset-bearing diagnostic row: the HoloMotion run has valid release order,
  zero fall warnings, and low RMSE, but `time_reset_count=2`. A same-command
  rerun and a `--simulate-dt 0.0025` diagnostic reproduced time resets, so this
  row is not no-reset final evidence.
- `walking_quip_360_R_002__A428_M` is rejected for the final table even though
  RMSE was good: repeated HoloMotion DDS reruns reset MuJoCo time once during
  playback (`holomotion_native_walking_quip_sharedprep_holdgate`,
  `holomotion_native_walking_quip_sharedprep_holdgate_norestore`, and
  `holomotion_native_walking_quip_sharedprep_holdgate_dt0025`).
- Pre-neutral2s native rows remain historical context. The current rerun set
  uses stationary-root 2s neutral intro/outro for both SONIC CSV references and
  HoloMotion NPZs.

Video integrity check:

- All ten current side-by-side MP4s were regenerated with H.264 video,
  `yuv420p` pixel format, `+faststart`, `1280x480`, and `30 fps`.
- Both panels are rendered from simulator bridge `lowcmd.csv` measured joints
  and `sim_root_qpos.csv` root poses sampled at the same sim-time rows. They
  are then replayed on motion phase time: SONIC uses `csv/motion_playing.csv`
  playback duration, HoloMotion uses `holomotion_policy_log.csv` `policy_frame`
  duration. The old raw-sim-time replay made HoloMotion appear about `0.5-1s`
  late because SONIC and HoloMotion simulator windows ran at different
  sim-time-to-policy-time ratios.
- Each MP4 has a matching `*_side_by_side_timing.json` sidecar recording the
  timing source, sim duration, phase duration, and scale used for each panel.
- `ffprobe` successfully read all ten MP4s and `ffmpeg -v error -i
  <file> -f null -` decoded them without errors.
- The ten saved `*_side_by_side_frame.png` images have nonblank pixel variance.
- `dance_phony_c03_neutral2s_side_by_side_frame.png`,
  `forward_lunge_R_001__A359_M_neutral2s_side_by_side_frame.png`, and
  `squat_001__A359_neutral2s_side_by_side_frame.png` were manually inspected and show
  both robots visible in frame with feet on the floor.

Joint-order check:

- `/workspace/run-sonic/.venv_motion/bin/python
  GR00T-WholeBodyControl-main/verification/scripts/audit_joint_order.py`
  passes. It verifies hardware/MJCF order, SONIC policy order, HoloMotion ONNX
  order, by-name remaps, renderer order, and representative NPZ DOF width.

Final active comparison references:

- Dance cuts: `dance_chicken_c03_neutral2s`,
  `dance_chicken_c04_neutral2s`, `dance_phony_c01_neutral2s`,
  `dance_phony_c03_neutral2s`, `dance_phony_c04_neutral2s`,
  `dance_heart111_c01_neutral2s`
- SONIC-native: `macarena_001__A545_M_neutral2s`,
  `squat_001__A359_neutral2s`,
  `forward_lunge_R_001__A359_M_neutral2s`,
  `walking_quip_360_R_002__A428_neutral2s`
