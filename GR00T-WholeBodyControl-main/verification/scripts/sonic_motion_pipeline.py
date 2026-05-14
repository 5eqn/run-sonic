#!/usr/bin/env python3
"""Run GVHMR -> GMR -> SONIC reference-motion conversion.

This script is intentionally an overlay helper: it uses local upstream checkouts
(`external_GVHMR`, `external_GMR`) and writes generated artifacts outside git.
The final SONIC-compatible CSV folders are copied into
`gear_sonic_deploy/reference/example` so the stock deploy binary auto-discovers
them as selectable reference motions.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import pickle
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

import imageio.v2 as imageio
import mujoco
import numpy as np
import smplx
import torch
from scipy.spatial.transform import Rotation as R, Slerp


REPO_ROOT = Path(__file__).resolve().parents[3]
SONIC_ROOT = REPO_ROOT / "GR00T-WholeBodyControl-main"
GVHMR_ROOT = REPO_ROOT / "external_GVHMR"
GMR_ROOT = REPO_ROOT / "external_GMR"
DEFAULT_OUT = REPO_ROOT / "motion_pipeline_out" / "sonic_pipeline"
SONIC_REFERENCE_DIR = SONIC_ROOT / "gear_sonic_deploy" / "reference" / "example"
SONIC_G1_XML = SONIC_ROOT / "gear_sonic_deploy" / "g1" / "g1_29dof.xml"
GMR_G1_XML = GMR_ROOT / "assets" / "unitree_g1" / "g1_mocap_29dof.xml"
GMR_SMPLX_BODY_MODELS = GMR_ROOT / "assets" / "body_models"
SONIC_PLAYBACK_HZ = 50.0

BODY_INDEXES = np.array([0, 4, 10, 18, 5, 11, 19, 9, 16, 22, 28, 17, 23, 29], dtype=np.int64)
SONIC_JOINT_FROM_MUJOCO = np.array(
    [0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10, 16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28],
    dtype=np.int64,
)


def _sonic_body_names() -> list[str]:
    text = SONIC_G1_XML.read_text()
    names = re.findall(r'<body[^>]*name="([^"]+)"', text)
    return [names[i] for i in BODY_INDEXES]


def _run(cmd: list[str], cwd: Path | None = None, env: dict[str, str] | None = None) -> None:
    print("+", " ".join(cmd), flush=True)
    subprocess.run(cmd, cwd=cwd, env=env, check=True)


def _write_csv(path: Path, array: np.ndarray, headers: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    arr = np.asarray(array)
    if arr.ndim > 2:
        arr = arr.reshape(arr.shape[0], -1)
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(headers)
        writer.writerows([[f"{float(v):.6f}" for v in row] for row in arr])


def _finite_diff(values: np.ndarray, fps: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if len(values) <= 1:
        return np.zeros_like(values)
    return np.gradient(values, 1.0 / fps, axis=0, edge_order=1)


def _resample_linear(values: np.ndarray, source_fps: float, target_fps: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if len(values) <= 1 or abs(source_fps - target_fps) < 1e-9:
        return values.copy()
    duration_s = (len(values) - 1) / source_fps
    new_frames = int(round(duration_s * target_fps)) + 1
    old_t = np.arange(len(values), dtype=np.float64) / source_fps
    new_t = np.arange(new_frames, dtype=np.float64) / target_fps
    new_t[-1] = old_t[-1]
    out = np.empty((new_frames, values.shape[1]), dtype=np.float64)
    for col in range(values.shape[1]):
        out[:, col] = np.interp(new_t, old_t, values[:, col])
    return out


def _resample_quat_xyzw(quat_xyzw: np.ndarray, source_fps: float, target_fps: float) -> np.ndarray:
    quat_xyzw = np.asarray(quat_xyzw, dtype=np.float64)
    if len(quat_xyzw) <= 1 or abs(source_fps - target_fps) < 1e-9:
        return quat_xyzw.copy()
    duration_s = (len(quat_xyzw) - 1) / source_fps
    new_frames = int(round(duration_s * target_fps)) + 1
    old_t = np.arange(len(quat_xyzw), dtype=np.float64) / source_fps
    new_t = np.arange(new_frames, dtype=np.float64) / target_fps
    new_t[-1] = old_t[-1]
    q = quat_xyzw.copy()
    for i in range(1, len(q)):
        if float(np.dot(q[i - 1], q[i])) < 0.0:
            q[i] *= -1.0
    return Slerp(old_t, R.from_quat(q))(new_t).as_quat()


def _quat_wxyz_to_xyzw(q: np.ndarray) -> np.ndarray:
    return np.asarray(q)[..., [1, 2, 3, 0]]


def _quat_xyzw_to_wxyz(q: np.ndarray) -> np.ndarray:
    return np.asarray(q)[..., [3, 0, 1, 2]]


def _angular_velocity_wxyz(quat_wxyz: np.ndarray, fps: float) -> np.ndarray:
    quat_xyzw = _quat_wxyz_to_xyzw(quat_wxyz)
    # Keep neighboring quaternions on the same hemisphere before differencing.
    quat_xyzw = quat_xyzw.copy()
    for i in range(1, len(quat_xyzw)):
        dots = np.sum(quat_xyzw[i - 1] * quat_xyzw[i], axis=-1)
        quat_xyzw[i, dots < 0.0] *= -1.0

    rots = R.from_quat(quat_xyzw.reshape(-1, 4)).as_matrix().reshape(*quat_xyzw.shape[:-1], 3, 3)
    ang = np.zeros((*quat_xyzw.shape[:-1], 3), dtype=np.float64)
    dt = 1.0 / fps
    for i in range(len(quat_xyzw)):
        if len(quat_xyzw) == 1:
            continue
        i0 = max(0, i - 1)
        i1 = min(len(quat_xyzw) - 1, i + 1)
        delta = R.from_matrix(rots[i1] @ np.swapaxes(rots[i0], -1, -2))
        ang[i] = delta.as_rotvec() / ((i1 - i0) * dt)
    return ang


def ensure_gvhmr_layout() -> None:
    ckpt_root = GVHMR_ROOT / "inputs" / "checkpoints"
    ckpt_root.mkdir(parents=True, exist_ok=True)
    for name in ["gvhmr", "hmr2", "vitpose", "yolo", "dpvo"]:
        target = REPO_ROOT / "checkpoints" / name
        link = ckpt_root / name
        if not link.exists():
            link.symlink_to(target)
    if not (GMR_SMPLX_BODY_MODELS / "smplx").exists():
        raise FileNotFoundError(f"Missing SMPL-X models at {GMR_SMPLX_BODY_MODELS / 'smplx'}")


def run_gvhmr(video: Path, output_root: Path, static_cam: bool, cpu: bool) -> Path:
    ensure_gvhmr_layout()
    script = REPO_ROOT / "GR00T-WholeBodyControl-main" / "verification" / "scripts" / "run_gvhmr_no_render.py"
    cmd = [
        sys.executable,
        str(script),
        "--video",
        str(video),
        "--output-root",
        str(output_root),
    ]
    if static_cam:
        cmd.append("--static-cam")
    if cpu:
        cmd.append("--cpu")
    env = dict(os.environ)
    env["PYTHONPATH"] = f"{GVHMR_ROOT}:{env.get('PYTHONPATH', '')}"
    _run(cmd, cwd=GVHMR_ROOT, env=env)
    pred = output_root / video.stem / "hmr4d_results.pt"
    if not pred.exists():
        raise FileNotFoundError(pred)
    return pred


def retarget_gvhmr_to_gmr(gvhmr_pred: Path, out_pkl: Path) -> Path:
    sys.path.insert(0, str(GMR_ROOT))
    from general_motion_retargeting import GeneralMotionRetargeting as GMR
    from general_motion_retargeting.utils.smpl import get_gvhmr_data_offline_fast

    pred = torch.load(gvhmr_pred, map_location="cpu")
    smpl_params = pred["smpl_params_global"]
    num_frames = int(smpl_params["body_pose"].shape[0])
    betas = smpl_params["betas"][0].detach().cpu().numpy().astype(np.float32)

    smplx_data = {
        "pose_body": smpl_params["body_pose"].detach().cpu().numpy(),
        "betas": betas,
        "root_orient": smpl_params["global_orient"].detach().cpu().numpy(),
        "trans": smpl_params["transl"].detach().cpu().numpy(),
        "mocap_frame_rate": torch.tensor(30),
    }
    body_model = smplx.create(
        GMR_SMPLX_BODY_MODELS,
        "smplx",
        gender="neutral",
        use_pca=False,
        batch_size=num_frames,
        num_betas=10,
    )
    zeros = lambda n: torch.zeros(num_frames, n).float()
    smplx_output = body_model(
        betas=torch.tensor(betas).float().view(1, -1).repeat(num_frames, 1),
        global_orient=smpl_params["global_orient"].float(),
        body_pose=smpl_params["body_pose"].float(),
        transl=smpl_params["transl"].float(),
        left_hand_pose=zeros(45),
        right_hand_pose=zeros(45),
        jaw_pose=zeros(3),
        leye_pose=zeros(3),
        reye_pose=zeros(3),
        expression=zeros(10),
        return_full_pose=True,
    )
    frames, fps = get_gvhmr_data_offline_fast(smplx_data, body_model, smplx_output, tgt_fps=30)
    retarget = GMR(actual_human_height=1.66 + 0.1 * float(betas[0]), src_human="smplx", tgt_robot="unitree_g1")
    qpos = np.asarray([retarget.retarget(frame) for frame in frames], dtype=np.float32)
    motion = {
        "fps": float(fps),
        "root_pos": qpos[:, :3],
        "root_rot": qpos[:, 3:7][:, [1, 2, 3, 0]],  # GMR pickle convention is xyzw.
        "dof_pos": qpos[:, 7:],
        "local_body_pos": None,
        "link_body_list": None,
    }
    out_pkl.parent.mkdir(parents=True, exist_ok=True)
    with out_pkl.open("wb") as f:
        pickle.dump(motion, f)
    return out_pkl


def convert_gmr_to_sonic(gmr_pkl: Path, motion_name: str, output_dir: Path, install: bool) -> Path:
    with gmr_pkl.open("rb") as f:
        motion = pickle.load(f)
    fps = float(motion["fps"])
    root_pos = _resample_linear(np.asarray(motion["root_pos"], dtype=np.float64), fps, SONIC_PLAYBACK_HZ)
    root_rot_xyzw = _resample_quat_xyzw(np.asarray(motion["root_rot"], dtype=np.float64), fps, SONIC_PLAYBACK_HZ)
    root_quat_wxyz = _quat_xyzw_to_wxyz(root_rot_xyzw)
    dof_pos_mujoco = _resample_linear(np.asarray(motion["dof_pos"], dtype=np.float64), fps, SONIC_PLAYBACK_HZ)
    dof_pos_sonic = dof_pos_mujoco[:, SONIC_JOINT_FROM_MUJOCO]
    frames = dof_pos_mujoco.shape[0]

    model = mujoco.MjModel.from_xml_path(str(GMR_G1_XML))
    data = mujoco.MjData(model)
    body_ids = np.array([model.body(name).id for name in _sonic_body_names()], dtype=np.int32)
    body_pos = np.zeros((frames, len(BODY_INDEXES), 3), dtype=np.float64)
    body_quat = np.zeros((frames, len(BODY_INDEXES), 4), dtype=np.float64)
    for i in range(frames):
        data.qpos[:3] = root_pos[i]
        data.qpos[3:7] = root_quat_wxyz[i]
        data.qpos[7 : 7 + dof_pos_mujoco.shape[1]] = dof_pos_mujoco[i]
        mujoco.mj_forward(model, data)
        body_pos[i] = data.xpos[body_ids]
        body_quat[i] = data.xquat[body_ids]

    joint_vel = _finite_diff(dof_pos_sonic, SONIC_PLAYBACK_HZ)
    body_lin_vel = _finite_diff(body_pos, SONIC_PLAYBACK_HZ)
    body_ang_vel = _angular_velocity_wxyz(body_quat, SONIC_PLAYBACK_HZ)

    motion_dir = output_dir / motion_name
    _write_csv(motion_dir / "joint_pos.csv", dof_pos_sonic, [f"joint_{i}" for i in range(dof_pos_sonic.shape[1])])
    _write_csv(motion_dir / "joint_vel.csv", joint_vel, [f"joint_vel_{i}" for i in range(joint_vel.shape[1])])
    _write_csv(motion_dir / "body_pos.csv", body_pos, [f"body_{i//3}_{'xyz'[i%3]}" for i in range(body_pos.shape[1] * 3)])
    _write_csv(motion_dir / "body_quat.csv", body_quat, [f"body_{i//4}_{'wxyz'[i%4]}" for i in range(body_quat.shape[1] * 4)])
    _write_csv(motion_dir / "body_lin_vel.csv", body_lin_vel, [f"body_{i//3}_vel_{'xyz'[i%3]}" for i in range(body_lin_vel.shape[1] * 3)])
    _write_csv(motion_dir / "body_ang_vel.csv", body_ang_vel, [f"body_{i//3}_angvel_{'xyz'[i%3]}" for i in range(body_ang_vel.shape[1] * 3)])

    metadata = (
        f"Metadata for: {motion_name}\n"
        "==============================\n\n"
        "Body part indexes:\n"
        f"{BODY_INDEXES}\n\n"
        f"Total timesteps: {frames}\n\n"
        "Data arrays summary:\n"
        f"  joint_pos: {dof_pos_sonic.shape} (float64, SONIC policy joint order)\n"
        f"  joint_vel: {joint_vel.shape} (float64)\n"
        f"  body_pos_w: {body_pos.shape} (float64)\n"
        f"  body_quat_w: {body_quat.shape} (float64)\n"
        f"  body_lin_vel_w: {body_lin_vel.shape} (float64)\n"
        f"  body_ang_vel_w: {body_ang_vel.shape} (float64)\n"
        f"  _body_indexes: {BODY_INDEXES.shape} (int64)\n"
        f"  time_step_total: () (int64)\n"
    )
    (motion_dir / "metadata.txt").write_text(metadata)
    (motion_dir / "info.txt").write_text(
        f"Motion Information: {motion_name}\n"
        "==================================================\n\n"
        f"source_fps: {fps}\nsonic_playback_hz: {SONIC_PLAYBACK_HZ}\nframes: {frames}\nsource_pkl: {gmr_pkl}\n"
        f"velocity_hz: {SONIC_PLAYBACK_HZ}\n"
    )

    if install:
        target = SONIC_REFERENCE_DIR / motion_name
        if target.exists():
            shutil.rmtree(target)
        shutil.copytree(motion_dir, target)
        return target
    return motion_dir


def render_gmr_motion(gmr_pkl: Path, out_mp4: Path, width: int = 960, height: int = 720) -> Path:
    with gmr_pkl.open("rb") as f:
        motion = pickle.load(f)
    fps = float(motion["fps"])
    root_pos = np.asarray(motion["root_pos"], dtype=np.float64)
    root_quat_wxyz = _quat_xyzw_to_wxyz(np.asarray(motion["root_rot"], dtype=np.float64))
    dof_pos = np.asarray(motion["dof_pos"], dtype=np.float64)

    model = mujoco.MjModel.from_xml_path(str(GMR_G1_XML))
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=height, width=width)
    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    with imageio.get_writer(out_mp4, fps=fps) as writer:
        for i in range(len(dof_pos)):
            data.qpos[:3] = root_pos[i]
            data.qpos[3:7] = root_quat_wxyz[i]
            data.qpos[7 : 7 + dof_pos.shape[1]] = dof_pos[i]
            mujoco.mj_forward(model, data)
            cam = mujoco.MjvCamera()
            cam.lookat[:] = data.xpos[1]
            cam.distance = 3.0
            cam.azimuth = 140.0
            cam.elevation = -12.0
            renderer.update_scene(data, camera=cam)
            writer.append_data(renderer.render())
    renderer.close()
    return out_mp4


def compare_gmr(candidate: Path, reference: Path) -> dict[str, Any]:
    # The provided reference pickle was created with NumPy 2.x, whose pickle
    # module paths use numpy._core. GVHMR pins NumPy 1.23, so provide aliases.
    import numpy.core as numpy_core
    import numpy.core.multiarray as numpy_multiarray

    sys.modules.setdefault("numpy._core", numpy_core)
    sys.modules.setdefault("numpy._core.multiarray", numpy_multiarray)
    with candidate.open("rb") as f:
        cand = pickle.load(f)
    with reference.open("rb") as f:
        ref = pickle.load(f)
    summary: dict[str, Any] = {"candidate": str(candidate), "reference": str(reference)}
    for key in ["root_pos", "root_rot", "dof_pos"]:
        a = np.asarray(ref[key], dtype=np.float64)
        b = np.asarray(cand[key], dtype=np.float64)
        n = min(len(a), len(b))
        diff = b[:n] - a[:n]
        summary[key] = {
            "reference_shape": list(a.shape),
            "candidate_shape": list(b.shape),
            "max_abs": float(np.max(np.abs(diff))),
            "mean_abs": float(np.mean(np.abs(diff))),
            "rmse": float(np.sqrt(np.mean(diff * diff))),
        }
    root_pos_ref = np.asarray(ref["root_pos"], dtype=np.float64)
    root_pos_cand = np.asarray(cand["root_pos"], dtype=np.float64)
    root_rot_ref = np.asarray(ref["root_rot"], dtype=np.float64)
    root_rot_cand = np.asarray(cand["root_rot"], dtype=np.float64)
    n = min(len(root_pos_ref), len(root_pos_cand), len(root_rot_ref), len(root_rot_cand))
    if n:
        ref_rot = R.from_quat(root_rot_ref[:n])
        cand_rot = R.from_quat(root_rot_cand[:n])
        raw_angle = (ref_rot.inv() * cand_rot).magnitude()
        align = ref_rot[0] * cand_rot[0].inv()
        cand_pos_aligned = align.apply(root_pos_cand[:n] - root_pos_cand[0]) + root_pos_ref[0]
        aligned_pos_diff = cand_pos_aligned - root_pos_ref[:n]
        aligned_rot_angle = (ref_rot.inv() * (align * cand_rot)).magnitude()
        summary["root_alignment"] = {
            "raw_rotation_angle_rad": {
                "max": float(np.max(raw_angle)),
                "mean": float(np.mean(raw_angle)),
                "rmse": float(np.sqrt(np.mean(raw_angle * raw_angle))),
            },
            "aligned_root_pos": {
                "max_abs": float(np.max(np.abs(aligned_pos_diff))),
                "mean_abs": float(np.mean(np.abs(aligned_pos_diff))),
                "rmse": float(np.sqrt(np.mean(aligned_pos_diff * aligned_pos_diff))),
            },
            "aligned_rotation_angle_rad": {
                "max": float(np.max(aligned_rot_angle)),
                "mean": float(np.mean(aligned_rot_angle)),
                "rmse": float(np.sqrt(np.mean(aligned_rot_angle * aligned_rot_angle))),
            },
        }
    summary["fps"] = {"reference": float(ref["fps"]), "candidate": float(cand["fps"])}
    return summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--videos-dir", type=Path, default=REPO_ROOT / "videos")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--reference-dir", type=Path, default=REPO_ROOT / "motion_pipeline_reference" / "test_run")
    parser.add_argument(
        "--reuse-gmr-dir",
        type=Path,
        default=None,
        help="Reuse precomputed <stem>_smpl.pkl files from this directory when present",
    )
    parser.add_argument("--only", nargs="*", default=None, help="Video stems to process")
    parser.add_argument("--install", action="store_true", help="Install SONIC CSV folders into reference/example")
    parser.add_argument("--motion-name-suffix", default="", help="Suffix for installed/generated SONIC motion names")
    parser.add_argument("--render", action="store_true", help="Render G1 retargeted videos")
    parser.add_argument("--cpu-gvhmr", action="store_true", help="Force GVHMR CPU fallback")
    parser.add_argument("--static-cam", action="store_true", help="Pass -s to GVHMR")
    args = parser.parse_args()
    args.videos_dir = args.videos_dir.resolve()
    args.output_dir = args.output_dir.resolve()
    args.reference_dir = args.reference_dir.resolve()
    if args.reuse_gmr_dir is not None:
        args.reuse_gmr_dir = args.reuse_gmr_dir.resolve()

    videos = sorted(args.videos_dir.glob("*.mp4"))
    if args.only:
        wanted = set(args.only)
        videos = [v for v in videos if v.stem in wanted]
    if not videos:
        raise SystemExit("No videos selected")

    manifest: dict[str, Any] = {"videos": {}, "installed_reference_dir": str(SONIC_REFERENCE_DIR)}
    for video in videos:
        stem = video.stem
        print(f"\n=== {stem} ===", flush=True)
        ref_pred = args.reference_dir / "01_gvhmr_raw" / stem / "hmr4d_results.pt"
        if ref_pred.exists():
            gvhmr_pred = ref_pred
            print(f"Using reference GVHMR prediction: {gvhmr_pred}", flush=True)
        elif (args.output_dir / "01_gvhmr_raw" / stem / "hmr4d_results.pt").exists():
            gvhmr_pred = args.output_dir / "01_gvhmr_raw" / stem / "hmr4d_results.pt"
            print(f"Using cached GVHMR prediction: {gvhmr_pred}", flush=True)
        else:
            gvhmr_pred = run_gvhmr(video, args.output_dir / "01_gvhmr_raw", args.static_cam, args.cpu_gvhmr)

        reused_gmr_pkl = None
        if args.reuse_gmr_dir is not None:
            candidate = args.reuse_gmr_dir / f"{stem}_smpl.pkl"
            if candidate.exists():
                reused_gmr_pkl = candidate
                print(f"Reusing precomputed GMR pickle: {reused_gmr_pkl}", flush=True)

        if reused_gmr_pkl is not None:
            gmr_pkl = reused_gmr_pkl
        else:
            gmr_pkl = args.output_dir / "04_gmr_robot" / f"{stem}_smpl.pkl"
            retarget_gvhmr_to_gmr(gvhmr_pred, gmr_pkl)
        motion_name = f"{stem}{args.motion_name_suffix}"
        sonic_dir = convert_gmr_to_sonic(gmr_pkl, motion_name, args.output_dir / "sonic_reference", args.install)

        record: dict[str, Any] = {
            "video": str(video),
            "gvhmr_pred": str(gvhmr_pred),
            "gmr_pkl": str(gmr_pkl),
            "sonic_motion_name": motion_name,
            "sonic_motion_dir": str(sonic_dir),
        }
        if reused_gmr_pkl is not None:
            record["reused_gmr_pkl"] = str(reused_gmr_pkl)
        if args.render:
            record["g1_render_mp4"] = str(render_gmr_motion(gmr_pkl, args.output_dir / "renders" / f"{stem}_g1.mp4"))
        if stem == "dance_chicken":
            ref_gmr = args.reference_dir / "04_gmr_robot" / "dance_chicken_smpl.pkl"
            if ref_gmr.exists():
                record["gmr_reference_comparison"] = compare_gmr(gmr_pkl, ref_gmr)
        manifest["videos"][stem] = record

    manifest_path = args.output_dir / "manifest.json"
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    manifest_path.write_text(json.dumps(manifest, indent=2))
    print(f"\nWrote {manifest_path}")


if __name__ == "__main__":
    main()
