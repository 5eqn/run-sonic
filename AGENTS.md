# Agent Notes

## UI Screenshots

Use `scripts/screenshot-desktop` whenever you need to verify whether a GUI app
or desktop UI is actually visible and rendering correctly.

```bash
./scripts/screenshot-desktop
```

The script prints the absolute path to a PNG, normally under `.screenshots/`.
Pass that printed path to the `view_image` tool and inspect the pixels directly.
Do this in addition to checking processes or window metadata, because a process
can be alive while the UI is blank, hidden, or not drawing.

Example workflow:

1. Start or interact with the UI app.
2. Run `./scripts/screenshot-desktop`.
3. Open the printed PNG path with `view_image`.
4. Judge whether the expected window/content is visibly present and correctly rendered.

## SONIC Sim2Sim Notes

- For future SONIC/HoloMotion verification work, start with
  `GR00T-WholeBodyControl-main/verification/TIMING_AND_CLOCKS.md`,
  `GR00T-WholeBodyControl-main/verification/README.md`, and
  `GR00T-WholeBodyControl-main/verification/COMPARISON_RMSE_TABLE.md`.
  Older broad audit/glossary notes were moved to
  `GR00T-WholeBodyControl-main/verification/backup_docs_20260516/`.
- `GR00T-WholeBodyControl-main/verification/MANUAL_TEST_GUIDE.md` is the
  entrypoint for manual VNC/X11 testing of motion tracking and velocity
  tracking with interactive deploy keyboard control.
- Future agents should keep durable project experience in this `AGENTS.md`:
  record non-obvious setup constraints, failed approaches, verified commands,
  root causes, artifact locations, and reviewer-facing entrypoints. Keep notes
  concise and factual so later work can continue without rediscovering them.
- Do not run overlapping MuJoCo simulations or deploy binaries. Before each pass,
  check `pgrep -af 'run_sim_loop.py|g1_deploy_onnx_ref|ffmpeg|git clone.*GR00T-WholeBody'`.
- The Unitree MuJoCo elastic band starts enabled and strongly biases the pelvis
  toward z=1m. Leaving it enabled makes motion tracking look suspended and
  worsens RMSE; lowering it with `7` can improve visual contact height but still
  applies external force and is not a valid high-quality tracking solution.
- A plain `9` release from the default suspended pose can make the robot
  collapse even when deploy is sending stiff standing commands. Starting policy
  on a sane reference before release is necessary, but the corrected macarena
  release run still had actual fall warnings and high RMSE, so this is not
  complete.
- Do not start motion tracking from the default first motion. After `Init Done`,
  select `macarena_001__A545_M` with `N` before pressing `]`/`T`; otherwise
  deploy starts from `tired_one_leg_jumping_R_001__A359`, which produces a bad
  tracking/release setup.
- TensorRT policy serving was checked against ONNX Runtime on
  `motion_macarena_release`: logged deployed actions match ONNX decoder outputs
  with the expected one-tick logger delay and max absolute error around
  `4.6e-05`. Current bad performance is not explained by policy inference speed
  or TensorRT numerical mismatch.
- Typical deploy timing on the bad macarena runs is fast enough: policy
  inference is roughly 0.1ms, obs-to-motor is roughly 1.3ms, and LowState/IMU age
  is usually below 20ms with occasional 35-50ms spikes. Continue looking at
  workflow/config/grounding before blaming throughput.
- `verification/scripts/analyze_run.py` reports both actual
  `fall_warning_count` from simulator logs and MuJoCo `time_reset_count`. A time
  reset without `Warning: Robot has fallen` is not by itself a fall.
- Verify the viewer pixels with `./scripts/screenshot-desktop` plus
  `view_image`; process liveness alone is not enough.
- Treat high motion RMSE or velocity falls as workflow/debugging failures until
  ruled out. In particular, check joint-order conventions before trusting an
  error curve, and verify that deploy has reached `Init Done` before releasing
  support or starting policy control.
- Releasing the Unitree verification bridge immediately after `Init Done` is
  still too early: deploy is in `WAIT_FOR_CONTROL` until the start key `]` is
  accepted. Release support only after active control has started and timing
  logs are appearing.
- The verification bridge must publish G1 `LowState.motor_state` in the stock
  Unitree/MuJoCo hardware order. A remapped LowState made deploy's `q.csv`
  report a permuted pose even while the simulator was frozen at the default
  standing pose, which is a controller-path failure and causes invalid release
  behavior.
- The stock G1 MJCF pelvis body default is z=0.793, but with SONIC's default
  joint pose that leaves the lowest robot geom about 4.1 cm above the floor
  (`ncon=0`). Use the verification bridge's `--support-height` ground-contact
  default rather than releasing from a suspended pose.
- Prefer the SONIC repo's G1 scene
  `gear_sonic/data/robots/g1/scene_29dof.xml` for sim2sim verification. The
  separate `unitree_mujoco` scene loads, but it is not the asset bundled with
  the SONIC policy/deploy code.
- In the bad `sonic_scene_macarena_probe` run, the simulator was held at
  deploy `default_angles` while the selected macarena target's first
  hardware-order pose differed by about 0.19 rad mean and 0.71 rad max. That
  is a release-state mismatch before the policy has a chance to stabilize.
- The verification MuJoCo wrapper can now seed the held pose from a reference
  clip with `--init-reference <motion_dir>` or `SONIC_INIT_REFERENCE=<motion_dir>`
  on `run_unitree_mujoco_logged.sh`; it also writes `lowcmd.csv` so command
  targets, gains, torques, measured joints, and simulated controls can be
  checked without changing stock deploy source.
- `release_unitree_support.sh` now waits for deploy's CONTROL-state log by
  default before touching the release file. Use `--no-wait-control-start` only
  for a deliberate pre-control release experiment.
- `macarena_refinit_run2` and `macarena_refinit_fastrelease` showed that
  reference initialization fixes the initial measured-vs-target joint mismatch,
  but the robot still falls after support release. The first LowCmd targets
  match the held macarena pose closely, so continue debugging the simulator
  observation/bridge semantics rather than blaming model inference speed.
- The verification bridge now publishes primary base IMU state from free-joint
  `qpos[3:7]`, `qvel[3:6]`, and `qacc[0:3]`, and torso IMU orientation/angular
  velocity from `torso_link`, to match SONIC's stock MuJoCo bridge
  `use_sensor=False` path.
- The 43-DOF verification bridge maps the 29 body joints/actuators by name in
  stock hardware/MJCF order and leaves Dex3 hand actuators at zero unless hand
  topics are explicitly wired.
- Failed `macarena_stock43_fastrelease`/`macarena_stock43_release_on_control2`
  runs showed that freezing the entire robot during support is invalid: deploy
  INIT/CONTROL LowCmd targets move while measured joints stay frozen, producing
  about 0.18-0.23 rad mean command-vs-measured mismatch at release and immediate
  collapse. The verification bridge support now pins only the floating root by
  default so joints can follow stiff commands before release; use
  `--pin-support-joints` only to reproduce the old frozen-body behavior.
- `macarena_rootpin_release` with root-only support had zero simulator fall
  warnings after release and completed macarena playback. Motion RMSE improved
  to `joint_rmse_mean_rad=0.2186`, `lower_body_rmse_mean_rad=0.1554`,
  `upper_body_rmse_mean_rad=0.2475`, still not final quality. Remaining work:
  investigate upper-body error/lag and run velocity tracking with the same
  root-only support path.
- A no-viewer standalone simulator can run faster than realtime
  (`wall_step_s` about 3.3ms for a 5ms step without deploy), but controlled
  contact phases still often run below realtime. Deploy inference remains fast,
  so bad performance is more likely bridge/physics/workflow cadence than neural
  network serving speed.
- `--simulate-dt 0.01` is not a valid workaround for slow wall-clock execution:
  `macarena_dt010_long` fell and produced very high RMSE.
- Do not wait a long time after releasing root support before pressing `T`.
  `macarena_release_wait_before_play` drifted/collapsed and produced very high
  RMSE. Release should happen after CONTROL starts, then playback should begin
  promptly.
- `release_unitree_support.sh` waits for support release via either the
  simulator console marker or `sim_root_qpos.csv` field 18 (`support_active`)
  becoming zero, because the console line can be delayed by tee buffering.
- `macarena_fast_noviewer_confirm` confirmed zero fall warnings and improved
  partial-playback RMSE (`joint_rmse_mean_rad=0.1894`, lag-aligned `0.1655`),
  but it was not a valid full confirmation: the helper waited on buffered
  deploy console output, released support around sim_t=79s, and the simulator
  hit its wall-clock duration before playback completed.
- To avoid buffered deploy-console stalls, `release_unitree_support.sh` now
  must not treat the first `lowcmd.csv` data row as active CONTROL evidence:
  deploy emits stiff LowCmd rows before the `]` transition, and releasing on
  those rows makes the robot fall. Use explicit CONTROL-state text from the
  deploy TTY, or call release only after manually sending `]`.
- `verification/scripts/run_motion_sequence.py` drives the stock deploy binary
  through a pseudo terminal: wait `Init Done`, send `N`, send `]`, wait for the
  CONTROL transition text, touch the release file, wait for support inactive,
  then send `T`. Prefer this for reproducible motion tracking runs.
- `macarena_sequence_noviewer` completed the full macarena playback with zero
  fall warnings and no reset; deploy timing stayed fast (`policy_us` mean about
  121us, `obs_to_motor_us` mean about 1287us). Full-motion RMSE was
  `joint_rmse_mean_rad=0.2012`, lower `0.1489`, upper `0.2245`, lag-aligned
  `0.1775` with best lag `0.12s`. This is valid but still not final-quality
  tracking.
- `verification/scripts/run_velocity_sequence.py` keeps support active through
  CONTROL and planner initialization, then releases and sends repeated movement
  keys. `velocity_sequence_noviewer` (`SLOW_WALK`) had zero fall warnings and
  good joint RMSE (`0.0966`) but only moved about 9 cm in MuJoCo, so it is more
  a stable planner smoke test than a good velocity video.
- `velocity_walk_noviewer` (`WALK`) had zero fall warnings, no reset, and moved
  about 16.7 m over the run. Deploy timing remained fast (`policy_us` mean about
  121us, planner total about 3.7ms). This fixes the prior velocity falling issue
  without stock source changes, although the speed is aggressive and metrics
  should be interpreted against planner root motion, not the stale fixed
  `0.2 m/s` target used by the current metric helper.
- No-viewer controlled sim wall-step means were close to realtime:
  `macarena_sequence_noviewer` about 5.83ms per 5ms step and
  `velocity_walk_noviewer` about 5.43ms per 5ms step. Combined with the deploy
  timing above, inference speed is not the root cause of the earlier bad/falling
  behavior.
- `wall_step_s` in `sim_root_qpos.csv` is compute time before the wrapper sleep,
  not total sim-vs-wall time. In active controlled runs, DDS publish/logging on
  every 5ms physics step made the bridge run well below realtime even though
  policy inference was fast.
- Prefer the fastbridge cadence for final verification:
  `--publish-every 4 --log-every 4 --cmd-log-every 4`. This keeps MuJoCo
  physics at 200Hz while publishing/logging at 50Hz and avoids starving the
  deploy/simulator bridge.
- Final motion baseline `macarena_sequence_fastbridge`: full macarena playback,
  zero simulator fall warnings, zero MuJoCo resets, active released window about
  23.36s, `joint_rmse_mean_rad=0.1356`, lower `0.0835`, upper `0.1591`,
  lag-aligned `0.1307` at 0.04s. Deploy timing stayed fast: policy mean about
  120.6us and obs-to-motor mean about 1291.7us.
- Final velocity baseline `velocity_walk_fastbridge`: WALK planner run, zero
  simulator fall warnings, zero MuJoCo resets, active released window about
  20.20s, root displacement about 23.06m, `joint_rmse_mean_rad=0.1140`, lower
  `0.1370`, upper `0.0930`, lag-aligned `0.0937` at 0.08s. Deploy timing stayed
  fast: policy mean about 119.8us and planner total mean about 3760us.
- `verification/scripts/collect_metrics.py` now reports velocity speed against
  the planner root-speed curve rather than a stale fixed 0.2m/s target. For the
  final WALK run, actual root speed mean is about 1.1506m/s, aligned planner
  root speed mean about 0.8774m/s, and absolute speed-error mean about
  0.3125m/s.
- Current evidence files to reference are under
  `verification/artifacts/macarena_sequence_fastbridge/` and
  `verification/artifacts/velocity_walk_fastbridge/`: `metrics_summary.json`,
  `joint_rmse_curve.csv`, `tracking_error_curve.svg`, rendered MP4s, and frame
  PNGs.
- `verification/scripts/run_verified_sonic_sim2sim.sh` is the reviewer entry
  point. It refuses to start if another MuJoCo/deploy/render/download process is
  active, then runs motion, velocity, diagnostics, metrics, and offline video
  rendering without modifying stock deploy/controller source.
- Actual `unitree_mujoco` G1 29-DOF scene probes also pass through the same
  stock deploy binary and DDS bridge when run with
  `--scene /workspace/run-sonic/unitree_mujoco/unitree_robots/g1/scene_29dof.xml`.
  `unitree_scene_motion_probe` completed macarena with zero falls/resets and
  `joint_rmse_mean_rad=0.1339`; `unitree_scene_velocity_probe` completed WALK
  with zero falls/resets, about 14.34m displacement, and
  `joint_rmse_mean_rad=0.1150`. Both have rendered MP4/frame evidence under
  their artifact directories.
- The GVHMR/GMR overlay pipeline entrypoint is
  `GR00T-WholeBodyControl-main/verification/scripts/sonic_motion_pipeline.py`.
  The 2026-05-13 run produced and installed SONIC-compatible motions for all
  `videos/*.mp4` inputs: `dance_chicken`, `dance_heart111`, `dance_maimai`,
  `dance_phony`, and `dance_readyforit`. Reviewer-facing evidence and commands
  are in `GR00T-WholeBodyControl-main/verification/MOTION_PIPELINE.md`.
- `dance_chicken` GMR consistency against `motion_pipeline_reference` is strong
  for robot DOFs (`dof_pos` RMSE about `8.24e-4` rad). Raw root pose differs by
  a global convention flip/offset; first-frame root alignment reduces root
  position RMSE to about `9.51e-3` m and root rotation RMSE to about `0.0272`
  rad.
- `verification/scripts/run_motion_sequence.py` now supports `--motion-name`
  and writes `sequence_events.csv`. Use that file to prove the required order:
  CONTROL observed, release file touched, `support_active=0` confirmed from
  `sim_root_qpos.csv`, then `T` sent and playback observed.
- Fresh `macarena_sequence_releaseproof` verified the known-good path still
  works with named selection and release proof: zero falls/resets,
  `joint_rmse_mean_rad=0.1368`, lag-aligned `0.1313`.
- Baseline `dance_chicken_baseline_releaseproof` used the same release proof and
  still failed badly after release: 1189 fall warnings, no time reset,
  `joint_rmse_mean_rad=0.9271`. This is the current chaotic baseline to beat.
- `dance_chicken_50hz` fixed the overlay velocity/field convention by
  resampling GMR output to SONIC's 50Hz playback and recomputing joint/body
  velocities at 50Hz (`joint_vel` and `body_lin_vel` RMSE vs 50Hz finite
  difference about `1e-5`), but it still failed sim2sim:
  `dance_chicken_50hz_releaseproof` had 1737 fall warnings, one time reset, and
  `joint_rmse_mean_rad=0.8079`. This documents that velocity/field computation
  alone is not sufficient.
- Do not assume `dance_chicken` fails because its path scale is too large:
  `walking_quip_360_R_002__A428_M` has about `4.98m` XY range and
  `dance_readyforit` about `4.53m`, versus about `1.67m` for
  `dance_chicken_50hz`. The failure is more likely inside the generated
  GVHMR/GMR pose/root convention or motion quality.
- CUDA GVHMR is available again on 2026-05-13. Static-camera-on CUDA generation
  for `dance_chicken_static_cuda` completed quickly and installed a separate
  selectable clip, but sim still failed:
  `dance_chicken_static_cuda_releaseproof` had 2285 fall warnings and
  `joint_rmse_mean_rad=0.8687`. Static-camera-off CUDA generation failed before
  GMR in GVHMR visual odometry because the two-view solver returned no camera
  transform (`NoneType.matrix` in `solver_two_view.py`).
- `sonic_motion_pipeline.py` resolves `--output-dir`/`--reference-dir` to
  absolute paths and supports `--motion-name-suffix`; use this to install
  generated variants as separate selectable clips without overwriting previous
  evidence.
- The real motion-pipeline fix was a joint-order remap in
  `verification/scripts/sonic_motion_pipeline.py`: GMR `dof_pos` is in
  MuJoCo/GMR actuator order, but SONIC reference `joint_pos.csv` must be in the
  deploy policy order. The old sanitize helper was removed; do not resurrect
  root/joint sanitization as a primary path.
- `dance_chicken_sonicorder_releaseproof` confirmed the remap-only fix is real:
  zero falls/resets and `joint_rmse_mean_rad=0.3234`, accepted as sufficient by
  the user even though it is above the original aspirational target.
- Reusing existing `motion_pipeline_out/sonic_pipeline/04_gmr_robot/*.pkl`
  through `sonic_motion_pipeline.py --reuse-gmr-dir ... --motion-name-suffix
  _sonicorder` produced the current per-motion split without rerunning GVHMR:
  `dance_heart111_sonicorder_releaseproof` had zero fall warnings,
  `time_reset_count=3`, `joint_rmse_mean_rad=0.1679`; 
  `dance_maimai_sonicorder_releaseproof` had zero falls/resets,
  `joint_rmse_mean_rad=0.1122`;
  `dance_phony_sonicorder_releaseproof` still failed with
  `fall_warning_count=2264`, `joint_rmse_mean_rad=0.4785`;
  `dance_readyforit_sonicorder_releaseproof` still failed with
  `fall_warning_count=4152`, `joint_rmse_mean_rad=0.7556`.
- Current next-focus motions are therefore `dance_phony` and
  `dance_readyforit`; their remaining failure is not explained by the SONIC/GMR
  joint-order mismatch.
- If `nvidia-smi` reports `Failed to initialize NVML: Unknown Error`, check
  device access directly. In the 2026-05-13 container, both user and root got
  `EPERM` opening `/dev/nvidiactl` and `/dev/nvidia0` with `O_RDWR`, so the
  issue was container device policy rather than Python/CUDA packages. The
  pipeline can still run via `--cpu-gvhmr`, but the long GVHMR videos take much
  longer.
- 2026-05-14 CUDA check passed at goal start: `nvidia-smi` saw seven RTX 3090
  GPUs. Neutral 2s GMR postprocess variants are generated by
  `verification/scripts/make_motion_variant.py` without stock SONIC source
  changes. `dance_phony_neutral2s_releaseproof` proved release ordering but
  still failed (`fall_warning_count=1664`, `joint_rmse_mean_rad=0.4740`), so
  neutral entry/exit alone is not sufficient.
- Slowing/scaling diagnostics are not the preferred final fix because they make
  the task easier: `dance_phony_slow06_lshoulder50_releaseproof` reached zero
  falls/resets and `joint_rmse_mean_rad=0.1936`, but it used 0.6x playback and
  scaled two left shoulder channels to 0.5 amplitude. Treat this as evidence
  that failures are concentrated in extreme generated shoulder targets, not as
  a clean motion-quality solution.
- All generated dance sim tests must include the standard 2s neutral
  intro/outro transition before playback. This applies to full motions,
  smoothing variants, HoloMotion NPZs, and 2+5+2 cut clips. Running raw
  generated clips without the neutral transition can fall at the beginning and
  is not comparable evidence.
- The generated-dance neutral2s gate is now enforced in
  `verification/scripts/run_motion_sequence.py`,
  `verification/scripts/make_motion_variant.py`,
  `verification/scripts/smooth_gmr_motion.py`,
  `verification/scripts/gmr_to_holomotion_npz.py`,
  `verification/scripts/validate_holomotion_npz.py`, and
  `verification/scripts/run_holomotion_mujoco_eval.sh`. The HoloMotion DDS
  sequence and policy runners also verify generated-dance neutral2s NPZ
  metadata, so a neutral-looking `--motion-name` cannot hide raw input. Use
  `--allow-raw-generated-dance` or `ALLOW_RAW_GENERATED_DANCE=1` only for an
  explicit raw beginning-fall diagnostic, never for comparable evidence.
- Motion smoothing tooling now lives in
  `verification/scripts/smooth_gmr_motion.py`; threshold selection for smoothing
  should use `verification/scripts/tune_smoothing_limits.py` against
  `dance_heart111` and `dance_maimai` source-vs-smoothed `dof_pos` RMSE, not
  max per-sample difference. The 2026-05-14 boundary sweep chose
  `step=0.15 rad/frame` and `accel=0.125 rad/frame^2` as the first values under
  the `0.05 rad` RMSE preservation gate.
- Smoothing improved but did not solve `dance_phony`: `dance_phony_step015_neutral2s_releaseproof`
  failed with `fall_warning_count=2059`, `time_reset_count=1`,
  `joint_rmse_mean_rad=0.4826`; `dance_phony_acc0125_neutral2s_releaseproof`
  completed playback with fewer late falls but still failed
  (`fall_warning_count=1107`, `joint_rmse_mean_rad=0.3748`, lag-aligned
  `0.3662`). Continue with motion-quality/root-convention fixes rather than
  more simple joint smoothing alone.
- A per-joint acceleration profile tuned from `heart111`/`maimai` RMSE also
  failed: it preserved the good clips (`heart111` `0.0313` RMSE, `maimai`
  `0.00866` RMSE) but `dance_phony_perjointaccel_neutral2s_releaseproof` had
  `fall_warning_count=2418` and `joint_rmse_mean_rad=0.4689`. More aggressive
  per-joint smoothing can make tracking worse.
- The `dance_phony` preprocessing/RMSE thread is paused as of 2026-05-14. The
  clean default for future generated dance motion tracking is raw cached GMR
  plus corrected SONIC joint order plus the standard 2s neutral intro/outro,
  then release-proof sim. Treat slowing/scaling, smoothing, grounding, and
  foot-lock generated variants as diagnostic/obsolete unless a later task
  explicitly reopens them.
- `verification/scripts/ground_gmr_motion.py` is exploratory overlay tooling for
  root-z foot grounding and optional bounded XY foot locking. Verified phony
  runs did not solve the failure:
  `dance_phony_groundall_neutral2s_releaseproof` had 2428 fall warnings and
  `joint_rmse_mean_rad=0.4951`;
  `dance_phony_contactground_neutral2s_releaseproof` had 2415 fall warnings and
  `joint_rmse_mean_rad=0.4635`;
  `dance_phony_footlock_neutral2s_releaseproof` had 2597 fall warnings and
  `joint_rmse_mean_rad=0.4874`.
- Archived HoloMotion verification notes live in
  `GR00T-WholeBodyControl-main/verification/backup_docs_20260516/HOLOMOTION_SIM2SIM.md`.
  In the
  2026-05-14 shell, CUDA is healthy but ROS2 is not exposed (`ros2` missing,
  `/opt/ros/humble/setup.bash` absent), so stock HoloMotion ROS2 deploy cannot
  be launched without installing/exposing ROS2. The HoloMotion models are
  present under `HoloMotion/deployment/unitree_g1_ros2_29dof/src/models/`.
- Use `verification/scripts/gmr_to_holomotion_npz.py` for comparable cached-GMR
  to HoloMotion NPZ conversion. It bypasses HoloMotion's own padding/slicing
  pipeline and can apply the same 2s neutral intro/outro used for SONIC. Validate
  outputs with `verification/scripts/validate_holomotion_npz.py`; the first
  `dance_heart111_neutral2s_holomotion.npz` validation passed with 29 DOFs,
  30 bodies, and max quaternion norm error `4.76e-08`.
- For HoloMotion standalone MuJoCo evaluation, use
  `verification/scripts/run_holomotion_mujoco_eval.sh <motion.npz>`. It sets
  `PYTHONPATH`, `MUJOCO_GL=egl`, and `LD_LIBRARY_PATH` for `.venv_motion` CUDA
  libraries so ONNX Runtime uses `CUDAExecutionProvider`.
- The HoloMotion G1 `meshes` symlink was repointed to
  `/workspace/run-sonic/unitree_mujoco/unitree_robots/g1/meshes`; the checkout's
  original `thirdparties/HoloMotion_assets` symlink target is absent.
- `.venv_motion` HoloMotion evaluator dependencies added on 2026-05-14:
  `onnx`, `onnxruntime-gpu==1.18.1`, `ray`, `loguru`, plus CUDA 11 provider
  libraries (`nvidia-cublas/cu11`, `cudnn/cu11`, `cuda-runtime/cu11`,
  `cufft/cu11`, `curand/cu11`, `cusolver/cu11`, `cusparse/cu11`, `nvtx/cu11`).
  `pip check`, `torch.cuda.is_available()`, and `nvidia-smi` passed afterward.
- Standalone HoloMotion CUDA smoke run:
  `dance_heart111_neutral2s_holomotion` completed with ONNX Runtime providers
  `['CUDAExecutionProvider', 'CPUExecutionProvider']`; output NPZ:
  `HoloMotion/deployment/unitree_g1_ros2_29dof/src/models/motion_tracking_model/exported/mujoco_output_model/dance_heart111_neutral2s_holomotion_robot.npz`.
  Direct joint RMSE from `robot_dof_pos` vs `ref_dof_pos` was `0.17865 rad`
  over 1182 frames. This is fallback evidence, not release-proof bridge
  evidence, because no independent support-release ordering is involved.
- Direct HoloMotion DDS harness scripts now exist:
  `verification/scripts/run_holomotion_policy_dds.py` and
  `verification/scripts/run_holomotion_sequence.py`. They run the exported
  HoloMotion motion ONNX from `.venv_motion`, borrow Unitree DDS Python packages
  from `.venv_sim`, publish hardware-order `rt/lowcmd` to the same
  `run_unitree_mujoco_logged.sh` bridge used by SONIC, and log release-order
  events. Old smoke `holomotion_heart111_c01_cuda_smoke` fell and is obsolete;
  count only hold-gated release-proof runs with metrics from
  `collect_holomotion_metrics.py`.
- `verification/scripts/build_dance_cut_clips.py` generated the final six
  required 2+5+2 cut-clip inputs without slowing/scaling/smoothing:
  `dance_chicken_c03_neutral2s`, `dance_chicken_c04_neutral2s`,
  `dance_phony_c01_neutral2s`, `dance_phony_c03_neutral2s`,
  `dance_phony_c04_neutral2s`, and `dance_heart111_c01_neutral2s`.
  SONIC references are installed under
  `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example`, matching
  HoloMotion NPZs are under `motion_pipeline_out/dance_cut_clips/holomotion_npz`,
  and the manifest is `motion_pipeline_out/dance_cut_clips/manifest.json`.
  Archived documentation is in
  `GR00T-WholeBodyControl-main/verification/backup_docs_20260516/DANCE_CUT_CLIPS.md`.
- SONIC release-proof cut-clip evidence now exists for all six final cuts.
  Every valid run has `control_state_observed`, `release_file_touched`,
  `support_release_confirmed` with `support_active=0`, then `sent_key_T` and
  `motion_playing_observed` in `sequence_events.csv`. Results:
  chicken c03 `0.1648`, chicken c04 `0.1758`, phony c01 `0.1247`, phony c03
  `0.1086`, phony c04 `0.1377`, and heart111 c01 `0.1254`; all have zero
  falls/resets. Old `dance_chicken_c01_neutral2s` is rejected for RMSE
  `0.3689` and must not be counted.
- HoloMotion direct DDS cut clips must use the regenerated 50Hz NPZs
  (`452` frames, `resampled_to_target_fps=true`); the old 30Hz/272-frame
  HoloMotion cut NPZs made policy playback too fast and are obsolete.
- `verification/scripts/run_holomotion_sequence.py` now has a pre-release
  hold/convergence gate. Count a HoloMotion DDS run only if
  `sequence_events.csv` shows `pre_release_hold_converged`,
  `release_file_touched`, `support_release_confirmed` with `support_active=0`,
  then `sent_key_T`/`motion_playing_observed`.
- Use `verification/scripts/collect_holomotion_metrics.py` for direct
  HoloMotion DDS artifacts; SONIC's `collect_metrics.py` expects stock deploy
  CSVs and does not apply to HoloMotion DDS policy logs.
- Final HoloMotion cut comparisons all use CUDA, valid hold-gated release
  order, zero falls/resets, and RMSE below 0.2: chicken c03 `0.1572`, chicken
  c04 `0.1460`, phony c01 `0.1322`, phony c03 `0.1328`, phony c04 `0.1559`,
  heart111 c01 `0.1438`.
- GMR reference preprocessing for comparison now lives in
  `GR00T-WholeBodyControl-main/verification/scripts/motion_preprocess.py`.
  Both SONIC CSV export and HoloMotion NPZ export should use it so FK,
  velocity-field derivation, and 50Hz interpolation stay aligned with
  HoloMotion semantics. Keep cut selection outside the converters; only the
  standard 2s neutral intro/outro is applied inside the complete-motion
  conversion path for generated dance tests.
- `verification/scripts/sonic_reference_to_holomotion_npz.py` converts
  SONIC-native CSV references to HoloMotion NPZs through the same shared
  preprocessor. It remaps SONIC policy joint order back to hardware/MuJoCo
  order for HoloMotion `ref_dof_pos/ref_dof_vel` and does not cut motions.
- Current SONIC-native neutral2s comparison evidence:
  `macarena_001__A545_M_neutral2s`, `squat_001__A359_neutral2s`,
  `forward_lunge_R_001__A359_M_neutral2s`, and
  `walking_quip_360_R_002__A428_neutral2s` all have SONIC RMSE below 0.2
  (`0.1305`, `0.1120`, `0.1150`, `0.1149`) and HoloMotion RMSE below 0.2
  (`0.1371`, `0.1317`, `0.1481`, `0.1079`) with zero simulator fall warnings.
  The three non-macarena HoloMotion runs have zero MuJoCo resets; macarena
  neutral2s repeatedly has time resets and must be treated as reset-bearing
  diagnostic evidence, not no-reset final evidence.
- Do not count `walking_quip_360_R_002__A428_M` in the final HoloMotion native
  table even though its RMSE is good: repeated HoloMotion DDS runs
  (`holomotion_native_walking_quip_sharedprep_holdgate`,
  `_norestore`, `_dt0025`) reset MuJoCo time once during playback. `squat`
  replaces it using relaxed pre-release hold thresholds
  (`mean_abs <= 0.12`, `max_abs <= 0.55`) and release-proof evidence.
- CUDA/NVML was broken again at the start of the post-comparison tracker pass
  on 2026-05-14: `nvidia-smi` and `sudo -n nvidia-smi` both returned
  `Failed to initialize NVML: Unknown Error`, PyTorch in `.venv_motion`
  reported `torch.cuda.is_available() == False` and `device_count == 0`, while
  `/dev/nvidia*` nodes and `/proc/driver/nvidia/version` were present
  (`535.288.01`). Treat new CUDA-dependent HoloMotion/video/inference work as
  blocked until the container/host NVIDIA runtime is restored.
- On 2026-05-15 the active launch reference sets were pruned to exactly 15
  motions: 5 full dances, 6 final-selected dance cuts, and 4 SONIC-native
  motions. SONIC active references live in
  `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/example/`; HoloMotion
  active launch NPZs live in
  `HoloMotion/deployment/unitree_g1_ros2_29dof/src/motion_data/`. Unused SONIC
  references are in
  `GR00T-WholeBodyControl-main/gear_sonic_deploy/reference/backup_unused_20260515/example/`;
  unused/generated HoloMotion NPZs and old deployment `motion_data` clips are in
  `motion_pipeline_out/backup_unused_20260515/`. Do not move obsolete clips back
  into active launch directories unless a later task explicitly reopens them.
- `GR00T-WholeBodyControl-main/verification/COMPARISON_RMSE_TABLE.md` is the
  final 10-motion SONIC/HoloMotion RMSE table: 6 cuts plus 4 SONIC-native
  motions only. Full-dance standalone evaluator outputs are historical context
  in `backup_docs_20260516/HOLOMOTION_SIM2SIM.md`, not final tracker evidence.
- For manual HoloMotion VNC testing, start the shared simulator first with
  `verification/scripts/run_unitree_mujoco_logged.sh manual_motion_vnc
  --duration 3000 --publish-every 4 --log-every 4 --cmd-log-every 4`, then
  attach `verification/scripts/run_holomotion_policy_logged.sh manual_motion_vnc`.
  Do not use `run_holomotion_sequence.py` for the manual guide path, because
  that wrapper owns simulator startup. HoloMotion manual keys now mirror SONIC:
  `N/P` select, `]` enters CONTROL/hold without Enter, and `T` starts playback.
  Stock HoloMotion/SONIC idle CONTROL is continuous command streaming, not a
  one-shot arm. The direct DDS runner therefore publishes the stock HoloMotion
  YAML `MOVE_TO_DEFAULT` pose/gains every idle frame, and
  `release_unitree_support.sh --holomotion-policy` waits for 20 idle hold rows
  before release. `holomotion_squat_control_release_hold5_stockidle2` verified
  CONTROL then release with no `T`: 48.38s released, zero falls/resets, root z
  0.7498-0.7534m. Automated regression `holomotion_squat_stockidle_regression`
  passed with zero falls/resets and HoloMotion RMSE 0.1334.
- `render_comparison_video.py` now writes final side-by-side comparison videos
  through `ffmpeg` as H.264/`yuv420p` MP4s with `+faststart`. Verify playability
  with both `ffprobe` and `ffmpeg -v error -i <file> -f null -`; the old OpenCV
  `mp4v` outputs could be readable by `ffprobe` but fail in normal players.
- The HoloMotion side-by-side video delay was a renderer timing bug, not a new
  joint-order bug. `render_comparison_video.py` must sample measured joints from
  `lowcmd.csv` and root from `sim_root_qpos.csv` at the same MuJoCo sim rows for
  each stack, then replay those samples on motion phase time. SONIC phase comes
  from `csv/motion_playing.csv`; HoloMotion phase comes from
  `holomotion_policy_log.csv` `policy_frame`. Each final MP4 has a
  `*_side_by_side_timing.json` sidecar documenting sim duration, phase duration,
  and scale. Rendering raw sim seconds made HoloMotion appear about `0.5-1s`
  late because SONIC and HoloMotion sim windows had different sim-time-to-policy
  ratios.
- The HoloMotion intro/outro shakiness root cause was verification padding that
  ramped root position/height. HoloMotion's built-in padding keeps root
  position stationary at the clip boundary while transitioning DOFs/yaw. Use
  stationary-root neutral padding for HoloMotion NPZs and SONIC-native
  neutral2s comparison refs.
- SONIC-native neutral2s refs live under
  `motion_pipeline_out/sonic_native_neutral2s/sonic_reference/` and are
  installed as selectable `*_neutral2s` folders under
  `gear_sonic_deploy/reference/example/`; matching HoloMotion NPZs are under
  `motion_pipeline_out/sonic_native_neutral2s/holomotion_npz/`.
- Padded SONIC-native reruns passed for all four SONIC refs with zero
  falls/resets. HoloMotion padded native reruns passed with zero falls/resets
  for squat, forward lunge, and walking quip. HoloMotion
  `macarena_001__A545_M_neutral2s` repeatedly had MuJoCo time resets despite
  zero fall warnings and RMSE about 0.137, including a `--simulate-dt 0.0025`
  diagnostic; do not count it as no-reset final evidence until fixed.
- Strict timing semantics for comparison evidence: phase time is the clip/policy
  clock (`(frames - 1) / fps`), wall time is real elapsed host time, and sim
  time is MuJoCo `data.time`. For valid motion comparison, a 12.50s clip must
  consume about 12.50s wall and 12.50s MuJoCo sim time; otherwise frame-index
  RMSE can hide playback-rate bugs. `verification/scripts/sim_time_metrics.py`
  is the shared metric helper; it samples measured joints from `lowcmd.csv` on
  MuJoCo sim time at 10Hz and keeps old frame-index values under `legacy_*`.
  Require `timing_alignment.phase_wall_sim_aligned_50ms=true` before treating a
  run as strict comparison evidence.
- Timing proof artifacts from 2026-05-16: old
  `native_squat_neutral2s_releaseproof` is intentionally invalid under the new
  check (`phase=12.50s`, wall about `12.504s`, sim about `9.54s`, sim-time RMSE
  about `0.507` vs legacy `0.112`). Corrected SONIC proof
  `native_squat_timesync_log10_probe` passes (`phase=12.50s`, wall/sim about
  `12.513s`, sim-time RMSE about `0.108`). Corrected HoloMotion proof
  `holomotion_squat_timesync_phaseclock_probe` passes when using the policy
  frame clock (`phase=12.50s`, wall/sim about `12.493s`, sim-time RMSE about
  `0.129`, CUDA provider active).
- HoloMotion timing root cause: the DDS policy runner was advancing frames only
  when the LowState counter changed, so DDS receive jitter stretched a 12.50s
  clip to about `13.045s` even with CUDA inference around 13ms. The runner now
  advances on its own cumulative 50Hz phase clock using the latest available
  LowState; this keeps policy phase, wall, and MuJoCo sim time aligned.
- For long HoloMotion clips, CUDA ONNX Runtime can still miss the 50Hz phase
  clock during expensive motion segments. The invalid macarena hold5 probe ran
  about `46.3Hz`, had 13557 fall warnings, resets, and failed timing. The valid
  final macarena proof is `holomotion_timesync_20260516_macarena_trt_hold5`
  with `--use-tensorrt`: active loop about `50.03Hz`, providers
  `TensorrtExecutionProvider`, `CUDAExecutionProvider`, `CPUExecutionProvider`,
  zero falls/resets, sim-time RMSE `0.1368`, and phase/wall/sim aligned within
  50ms.
- MuJoCo bridge timing fix: `run_unitree_mujoco_logged.py` uses cumulative
  wall/sim synchronization by default and resets the sync anchor when root
  support is released. Use `--publish-every 4 --log-every 20 --cmd-log-every 20`
  for strict timing comparison runs: physics remains 200Hz, DDS publish is
  50Hz, and logging is 10Hz to avoid starving the bridge.
- `render_comparison_video.py` now uses the same wall-stamped motion window as
  `sim_time_metrics.py`, samples measured joints from `lowcmd.csv`, and samples
  root from `sim_root_qpos.csv` at those MuJoCo sim rows. Current final
  comparison video sidecars all have sim-minus-phase error below 50ms; do not
  use old sidecars with `sim_to_phase_scale` around `1.2` or `0.8` as final
  evidence.
- SONIC deploy no-viewer automation still creates a ZMQ debug output socket.
  `run_deploy_logged.sh` now assigns a per-process `--zmq-out-port` by default
  (`ZMQ_OUT_PORT` can override it), because repeated sequential runs could fail
  with `Address already in use` on the old fixed port `5557`.
- The final same-ten local-scene comparison on
  `unitree_mujoco/unitree_robots/g1/scene_29dof.xml` passed
  `verification/scripts/verify_local_scene_comparison.py` on 2026-05-16.
  Evidence videos are in
  `GR00T-WholeBodyControl-main/verification/artifacts/comparison_videos_local_scene/`.
  Use `verification/scripts/run_local_scene_comparison.py --resume --run-retries 4`;
  it cleans failed run directories before retrying, uses SONIC
  `--publish-every 3`, and applies a 0.5s post-release settle for the sensitive
  SONIC rows only after `support_active=0` is confirmed.
