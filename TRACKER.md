(Old tracker is in git history. Make this file simple)

- [ ] Run the same 10 video comparison for unitree_mujoco G1 scene (different from SONIC), store in another video comparison folder (comparison_videos_local_scene)
  - [x] Added resumable local-scene 10-motion runner `GR00T-WholeBodyControl-main/verification/scripts/run_local_scene_comparison.py` using `unitree_mujoco/unitree_robots/g1/scene_29dof.xml`.
  - [x] Added local-scene verifier `GR00T-WholeBodyControl-main/verification/scripts/verify_local_scene_comparison.py` covering release ordering, sim-time RMSE, falls/resets, H.264/yuv420p decode, timing sidecars, and nonblank frame PNGs.
  - [ ] Run all 10 SONIC and 10 HoloMotion local-scene evidence runs.
  - [ ] Render all 10 MP4s under `GR00T-WholeBodyControl-main/verification/artifacts/comparison_videos_local_scene/`.
  - [ ] Pass `verify_local_scene_comparison.py` on the generated artifacts.
