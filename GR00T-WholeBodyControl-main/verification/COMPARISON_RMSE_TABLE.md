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

| Group | Motion | SONIC Artifact | SONIC RMSE | SONIC Falls/Playback Resets | HoloMotion Artifact | HoloMotion RMSE | HoloMotion Falls/Playback Resets | Comparison MP4 |
| --- | --- | --- | ---: | ---: | --- | ---: | ---: | --- |
| `cut` | `dance_chicken_c03_neutral2s` | `timesync_20260516_sonic_dance_chicken_c03_neutral2s` | 0.1534 | 0/0 | `holomotion_timesync_20260516_chicken_c03` | 0.1445 | 0/0 | `comparison_videos/dance_chicken_c03_neutral2s_side_by_side.mp4` |
| `cut` | `dance_chicken_c04_neutral2s` | `timesync_20260516_sonic_dance_chicken_c04_neutral2s` | 0.1731 | 0/0 | `holomotion_timesync_20260516_chicken_c04` | 0.1373 | 0/0 | `comparison_videos/dance_chicken_c04_neutral2s_side_by_side.mp4` |
| `cut` | `dance_phony_c01_neutral2s` | `timesync_20260516_sonic_dance_phony_c01_neutral2s` | 0.1295 | 0/0 | `holomotion_timesync_20260516_phony_c01` | 0.1321 | 0/0 | `comparison_videos/dance_phony_c01_neutral2s_side_by_side.mp4` |
| `cut` | `dance_phony_c03_neutral2s` | `timesync_20260516_sonic_dance_phony_c03_isolated_rerun` | 0.1027 | 0/0 | `holomotion_timesync_20260516_phony_c03` | 0.1297 | 0/0 | `comparison_videos/dance_phony_c03_neutral2s_side_by_side.mp4` |
| `cut` | `dance_phony_c04_neutral2s` | `timesync_20260516_sonic_dance_phony_c04_neutral2s` | 0.1252 | 0/0 | `holomotion_timesync_20260516_phony_c04` | 0.1510 | 0/0 | `comparison_videos/dance_phony_c04_neutral2s_side_by_side.mp4` |
| `cut` | `dance_heart111_c01_neutral2s` | `timesync_20260516_sonic_dance_heart111_c01_isolated_rerun` | 0.1110 | 0/0 | `holomotion_timesync_20260516_heart111_c01_hold5` | 0.1528 | 0/0 | `comparison_videos/dance_heart111_c01_neutral2s_side_by_side.mp4` |
| `sonic_native` | `macarena_001__A545_M_neutral2s` | `timesync_20260516_sonic_macarena_001__A545_M_neutral2s` | 0.1226 | 0/0 | `holomotion_timesync_20260516_macarena_trt_hold5` | 0.1368 | 0/0 | `comparison_videos/macarena_001__A545_M_neutral2s_side_by_side.mp4` |
| `sonic_native` | `squat_001__A359_neutral2s` | `timesync_20260516_sonic_squat_isolated_confirm` | 0.1077 | 0/0 | `holomotion_squat_timesync_phaseclock_probe` | 0.1294 | 0/0 | `comparison_videos/squat_001__A359_neutral2s_side_by_side.mp4` |
| `sonic_native` | `forward_lunge_R_001__A359_M_neutral2s` | `timesync_20260516_sonic_forward_lunge_R_001__A359_M_neutral2s` | 0.1070 | 0/0 | `holomotion_timesync_20260516_forward_lunge` | 0.1401 | 0/0 | `comparison_videos/forward_lunge_R_001__A359_M_neutral2s_side_by_side.mp4` |
| `sonic_native` | `walking_quip_360_R_002__A428_neutral2s` | `timesync_20260516_sonic_walking_quip_isolated_rerun` | 0.1004 | 0/0 | `holomotion_timesync_20260516_walking_quip` | 0.1086 | 0/0 | `comparison_videos/walking_quip_360_R_002__A428_neutral2s_side_by_side.mp4` |

Notes:

- All ten rows have SONIC RMSE below `0.2 rad`, HoloMotion RMSE below
  `0.2 rad`, zero simulator fall warnings, zero playback-window resets, and
  `timing_alignment.phase_wall_sim_aligned_50ms=true`.
- The long HoloMotion macarena row now uses TensorRT
  (`holomotion_timesync_20260516_macarena_trt_hold5`), because the CUDA-only
  timing probe ran the active policy loop at about `46.3 Hz` and failed the
  strict clock gate. TensorRT reduced the active loop to about `50.03 Hz`, with
  `phase=31.52s`, wall/sim about `31.50s`, zero falls/resets, and RMSE `0.1368`.
- `timesync_20260516_sonic_dance_chicken_c03_neutral2s` has one MuJoCo time
  reset after playback; `verify_comparison_evidence.py` checks reset count
  inside the motion window and reports `resets_motion_window=0`.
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
  and `sim_root_qpos.csv` root poses sampled at the same MuJoCo sim rows. The
  replay window is the same wall-stamped motion window used by
  `sim_time_metrics.py`; every `*_side_by_side_timing.json` sidecar now shows
  sim-minus-phase error below `50 ms` for both panels.
- Each MP4 has a matching `*_side_by_side_timing.json` sidecar recording the
  timing source, sim duration, phase duration, and scale used for each panel.
- `ffprobe` successfully read all ten MP4s and `ffmpeg -v error -i
  <file> -f null -` decoded them without errors.
- The ten saved `*_side_by_side_frame.png` images have nonblank pixel variance.
- `macarena_001__A545_M_neutral2s_side_by_side_frame.png` was manually
  inspected and shows both robots visible in frame with feet on the floor.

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
