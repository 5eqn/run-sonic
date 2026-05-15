# SONIC / HoloMotion RMSE Comparison Table

This is the final tracker comparison set: six 2s+5s+2s dance cuts and four
SONIC-native clips. Every listed row uses the same decoupled Unitree MuJoCo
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
| `sonic_native` | `macarena_001__A545_M` | `macarena_sequence_releaseproof` | 0.1368 | 0/0 | `holomotion_native_macarena_sharedprep_holdgate` | 0.1360 | 0/0 | `comparison_videos/macarena_001__A545_M_side_by_side.mp4` |
| `sonic_native` | `squat_001__A359` | `native_squat_releaseproof` | 0.1340 | 0/0 | `holomotion_native_squat_sharedprep_holdgate_relaxed` | 0.1359 | 0/0 | `comparison_videos/squat_001__A359_side_by_side.mp4` |
| `sonic_native` | `forward_lunge_R_001__A359_M` | `native_forward_lunge_releaseproof` | 0.1424 | 0/0 | `holomotion_native_forward_lunge_sharedprep_holdgate_loose_long` | 0.1556 | 0/0 | `comparison_videos/forward_lunge_R_001__A359_M_side_by_side.mp4` |
| `sonic_native` | `walking_quip_360_R_002__A428` | `native_walking_quip_nom_releaseproof` | 0.1243 | 0/0 | `holomotion_native_walking_quip_nom_sharedprep_holdgate` | 0.1112 | 0/0 | `comparison_videos/walking_quip_360_R_002__A428_side_by_side.mp4` |

Notes:

- All ten final comparison rows have SONIC RMSE below `0.2 rad`, HoloMotion RMSE
  below `0.2 rad`, zero simulator fall warnings, and zero MuJoCo time resets.
- `squat_001__A359` uses a relaxed HoloMotion pre-release hold gate
  (`mean_abs <= 0.12`, `max_abs <= 0.55`) because the default gate stalled at
  about `0.10/0.50 rad` while still holding the first target under support.
  The relaxed run released only after convergence evidence was logged.
- `walking_quip_360_R_002__A428_M` is rejected for the final table even though
  RMSE was good: repeated HoloMotion DDS reruns reset MuJoCo time once during
  playback (`holomotion_native_walking_quip_sharedprep_holdgate`,
  `holomotion_native_walking_quip_sharedprep_holdgate_norestore`, and
  `holomotion_native_walking_quip_sharedprep_holdgate_dt0025`).

Video integrity check:

- All ten final side-by-side MP4s were regenerated with H.264 video,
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
- `ffprobe` successfully read all ten final MP4s and `ffmpeg -v error -i
  <file> -f null -` decoded them without errors.
- The ten saved `*_side_by_side_frame.png` images have nonblank pixel variance.
- `dance_phony_c03_neutral2s_side_by_side_frame.png`,
  `forward_lunge_R_001__A359_M_side_by_side_frame.png`, and
  `squat_001__A359_side_by_side_frame.png` were manually inspected and show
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
- SONIC-native: `macarena_001__A545_M`, `squat_001__A359`,
  `forward_lunge_R_001__A359_M`, `walking_quip_360_R_002__A428`
