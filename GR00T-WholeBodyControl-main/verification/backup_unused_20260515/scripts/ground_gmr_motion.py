#!/usr/bin/env python3
"""Apply kinematic foot-grounding root corrections to a GMR motion pickle."""

from __future__ import annotations

import argparse
import json
import pickle
import sys
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import make_motion_variant
import sonic_motion_pipeline as pipeline

FOOT_BODIES = ("left_ankle_roll_link", "right_ankle_roll_link")
SOLE_CORNERS = np.asarray(
    [[x, y, -0.035] for x in (-0.05, 0.12) for y in (-0.03, 0.03)],
    dtype=np.float64,
)


def _load_motion(path: Path) -> dict[str, Any]:
    with path.open("rb") as f:
        return pickle.load(f)


def _foot_corners(model: mujoco.MjModel, data: mujoco.MjData, body_name: str) -> np.ndarray:
    body_id = model.body(body_name).id
    xpos = data.xpos[body_id]
    xmat = data.xmat[body_id].reshape(3, 3)
    return xpos[None, :] + SOLE_CORNERS @ xmat.T


def compute_foot_tracks(motion: dict[str, Any]) -> dict[str, np.ndarray]:
    model = mujoco.MjModel.from_xml_path(str(pipeline.GMR_G1_XML))
    data = mujoco.MjData(model)
    root_pos = np.asarray(motion["root_pos"], dtype=np.float64)
    root_rot = np.asarray(motion["root_rot"], dtype=np.float64)
    dof_pos = np.asarray(motion["dof_pos"], dtype=np.float64)

    foot_min_z = np.zeros((len(dof_pos), len(FOOT_BODIES)), dtype=np.float64)
    foot_xy = np.zeros((len(dof_pos), len(FOOT_BODIES), 2), dtype=np.float64)
    for i in range(len(dof_pos)):
        data.qpos[:3] = root_pos[i]
        data.qpos[3:7] = pipeline._quat_xyzw_to_wxyz(root_rot[i])
        data.qpos[7 : 7 + dof_pos.shape[1]] = dof_pos[i]
        mujoco.mj_forward(model, data)
        for j, body_name in enumerate(FOOT_BODIES):
            corners = _foot_corners(model, data, body_name)
            foot_min_z[i, j] = float(corners[:, 2].min())
            foot_xy[i, j] = corners[:, :2].mean(axis=0)

    fps = float(motion["fps"])
    dt = 1.0 / fps
    foot_xy_speed = np.linalg.norm(np.gradient(foot_xy, dt, axis=0), axis=2)
    foot_z_speed = np.abs(np.gradient(foot_min_z, dt, axis=0))
    return {
        "foot_min_z": foot_min_z,
        "foot_xy": foot_xy,
        "foot_xy_speed": foot_xy_speed,
        "foot_z_speed": foot_z_speed,
    }


def _smooth(values: np.ndarray, radius: int) -> np.ndarray:
    values = np.asarray(values, dtype=np.float64)
    if radius <= 0:
        return values.copy()
    kernel = np.ones(2 * radius + 1, dtype=np.float64)
    kernel /= kernel.sum()
    padded = np.pad(values, (radius, radius), mode="edge")
    return np.convolve(padded, kernel, mode="valid")


def _segments(mask: np.ndarray, min_frames: int) -> list[tuple[int, int]]:
    runs: list[tuple[int, int]] = []
    start: int | None = None
    for i, active in enumerate(mask):
        if active and start is None:
            start = i
        elif not active and start is not None:
            if i - start >= min_frames:
                runs.append((start, i))
            start = None
    if start is not None and len(mask) - start >= min_frames:
        runs.append((start, len(mask)))
    return runs


def _limit_xy(correction: np.ndarray, limit: float) -> np.ndarray:
    if limit <= 0.0:
        return correction
    out = correction.copy()
    norms = np.linalg.norm(out, axis=1)
    over = norms > limit
    out[over] *= (limit / norms[over])[:, None]
    return out


def _foot_lock_xy_correction(
    root_pos: np.ndarray,
    tracks: dict[str, np.ndarray],
    contact: np.ndarray,
    min_contact_frames: int,
    xy_smooth_radius: int,
    xy_correction_limit: float,
) -> tuple[np.ndarray, dict[str, Any]]:
    foot_xy = tracks["foot_xy"]
    raw = np.full((len(root_pos), 2), np.nan, dtype=np.float64)
    segment_count = 0

    for foot_index in range(contact.shape[1]):
        for start, end in _segments(contact[:, foot_index], min_contact_frames):
            anchor = np.median(foot_xy[start:end, foot_index], axis=0)
            segment_correction = anchor[None, :] - foot_xy[start:end, foot_index]
            segment = raw[start:end]
            known = np.isfinite(segment[:, 0])
            segment[~known] = segment_correction[~known]
            segment[known] = 0.5 * (segment[known] + segment_correction[known])
            raw[start:end] = segment
            segment_count += 1

    valid = np.isfinite(raw[:, 0])
    if valid.any():
        frames = np.arange(len(root_pos), dtype=np.float64)
        correction = np.column_stack(
            [np.interp(frames, frames[valid], raw[valid, axis]) for axis in range(2)]
        )
    else:
        correction = np.zeros((len(root_pos), 2), dtype=np.float64)

    for axis in range(2):
        correction[:, axis] = _smooth(correction[:, axis], xy_smooth_radius)
    correction = _limit_xy(correction, xy_correction_limit)

    return correction, {
        "enabled": True,
        "min_contact_frames": int(min_contact_frames),
        "xy_smooth_radius": int(xy_smooth_radius),
        "xy_correction_limit": float(xy_correction_limit),
        "contact_segments": int(segment_count),
        "contact_frame_fraction": float(valid.mean()),
        "correction_norm": {
            "mean": float(np.linalg.norm(correction, axis=1).mean()),
            "max": float(np.linalg.norm(correction, axis=1).max()),
            "rmse": float(np.sqrt(np.mean(correction * correction))),
        },
    }


def ground_motion(
    motion: dict[str, Any],
    ground_all_frames: bool,
    height_threshold: float,
    xy_speed_threshold: float,
    z_speed_threshold: float,
    clearance: float,
    smooth_radius: int,
    lock_foot_xy: bool,
    min_contact_frames: int,
    xy_smooth_radius: int,
    xy_correction_limit: float,
) -> tuple[dict[str, Any], dict[str, Any]]:
    out = dict(motion)
    root_pos = np.asarray(motion["root_pos"], dtype=np.float64)
    tracks = compute_foot_tracks(motion)
    foot_min_z = tracks["foot_min_z"]
    foot_xy_speed = tracks["foot_xy_speed"]
    foot_z_speed = tracks["foot_z_speed"]

    lowest_foot_z = foot_min_z.min(axis=1)
    floor_estimate = float(np.percentile(lowest_foot_z, 1.0))
    low_enough = foot_min_z <= floor_estimate + height_threshold
    slow_enough = (foot_xy_speed <= xy_speed_threshold) | (foot_z_speed <= z_speed_threshold)
    contact = low_enough & slow_enough
    contact_any = contact.any(axis=1)

    raw_correction = clearance - lowest_foot_z
    if ground_all_frames:
        correction = raw_correction
    elif contact_any.any():
        contact_frames = np.flatnonzero(contact_any)
        correction = np.interp(np.arange(len(root_pos)), contact_frames, raw_correction[contact_frames])
    else:
        correction = np.zeros((len(root_pos),), dtype=np.float64)
    correction = _smooth(correction, smooth_radius)

    grounded_root_pos = root_pos.copy()
    grounded_root_pos[:, 2] += correction
    if lock_foot_xy:
        xy_correction, xy_summary = _foot_lock_xy_correction(
            root_pos,
            tracks,
            contact,
            min_contact_frames=min_contact_frames,
            xy_smooth_radius=xy_smooth_radius,
            xy_correction_limit=xy_correction_limit,
        )
        grounded_root_pos[:, :2] += xy_correction
    else:
        xy_summary = {"enabled": False}
    out["root_pos"] = grounded_root_pos.astype(np.float32)

    summary = {
        "variant": "foot_grounded_root_z",
        "source_frames": int(len(root_pos)),
        "fps": float(motion["fps"]),
        "ground_all_frames": bool(ground_all_frames),
        "height_threshold": float(height_threshold),
        "xy_speed_threshold": float(xy_speed_threshold),
        "z_speed_threshold": float(z_speed_threshold),
        "clearance": float(clearance),
        "smooth_radius": int(smooth_radius),
        "floor_estimate": floor_estimate,
        "contact_frame_fraction": float(contact_any.mean()),
        "correction": {
            "mean": float(correction.mean()),
            "min": float(correction.min()),
            "max": float(correction.max()),
            "rmse": float(np.sqrt(np.mean(correction * correction))),
        },
        "root_pos_diff": {
            "rmse": float(np.sqrt(np.mean((grounded_root_pos - root_pos) ** 2))),
            "mean_abs_z": float(np.mean(np.abs(correction))),
            "max_abs_z": float(np.max(np.abs(correction))),
        },
        "foot_lock_xy": xy_summary,
    }
    return out, summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source-gmr", type=Path, required=True)
    parser.add_argument("--motion-name", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--ground-all-frames", action="store_true")
    parser.add_argument("--height-threshold", type=float, default=0.06)
    parser.add_argument("--xy-speed-threshold", type=float, default=0.4)
    parser.add_argument("--z-speed-threshold", type=float, default=0.4)
    parser.add_argument("--clearance", type=float, default=0.005)
    parser.add_argument("--smooth-radius", type=int, default=2)
    parser.add_argument("--lock-foot-xy", action="store_true")
    parser.add_argument("--min-contact-frames", type=int, default=4)
    parser.add_argument("--xy-smooth-radius", type=int, default=8)
    parser.add_argument("--xy-correction-limit", type=float, default=0.15)
    parser.add_argument("--neutral-ramp", action="store_true")
    parser.add_argument("--transition-seconds", type=float, default=2.0)
    parser.add_argument("--hold-seconds", type=float, default=0.5)
    parser.add_argument("--install", action="store_true")
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args()

    args.source_gmr = args.source_gmr.resolve()
    args.output_dir = args.output_dir.resolve()
    motion = _load_motion(args.source_gmr)
    grounded, summary = ground_motion(
        motion,
        ground_all_frames=args.ground_all_frames,
        height_threshold=args.height_threshold,
        xy_speed_threshold=args.xy_speed_threshold,
        z_speed_threshold=args.z_speed_threshold,
        clearance=args.clearance,
        smooth_radius=args.smooth_radius,
        lock_foot_xy=args.lock_foot_xy,
        min_contact_frames=args.min_contact_frames,
        xy_smooth_radius=args.xy_smooth_radius,
        xy_correction_limit=args.xy_correction_limit,
    )
    if args.neutral_ramp:
        grounded, ramp_summary = make_motion_variant.neutral_ramp_variant(
            grounded,
            transition_seconds=args.transition_seconds,
            hold_seconds=args.hold_seconds,
            speed_scale=1.0,
            joint_scales={},
        )
        summary["neutral_ramp"] = ramp_summary

    gmr_out = args.output_dir / "04_gmr_robot" / f"{args.motion_name}_smpl.pkl"
    gmr_out.parent.mkdir(parents=True, exist_ok=True)
    with gmr_out.open("wb") as f:
        pickle.dump(grounded, f)

    sonic_dir = pipeline.convert_gmr_to_sonic(
        gmr_out,
        args.motion_name,
        args.output_dir / "sonic_reference",
        args.install,
    )
    summary.update(
        {
            "source_gmr": str(args.source_gmr),
            "variant_gmr": str(gmr_out),
            "sonic_motion_name": args.motion_name,
            "sonic_motion_dir": str(sonic_dir),
        }
    )
    if args.render:
        render_path = pipeline.render_gmr_motion(
            gmr_out,
            args.output_dir / "renders" / f"{args.motion_name}_g1.mp4",
        )
        summary["g1_render_mp4"] = str(render_path)

    manifest = args.output_dir / f"{args.motion_name}_grounding.json"
    manifest.write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
