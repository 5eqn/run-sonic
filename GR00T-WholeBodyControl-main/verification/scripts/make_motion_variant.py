#!/usr/bin/env python3
"""Create overlay-only GMR/SONIC motion variants for sim2sim experiments."""

from __future__ import annotations

import argparse
import json
import pickle
import re
import sys
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import sonic_motion_pipeline as pipeline


def _is_generated_dance(name: str) -> bool:
    return name.startswith("dance_")


def _parse_default_angles() -> np.ndarray:
    params = (
        pipeline.SONIC_ROOT
        / "gear_sonic_deploy"
        / "src"
        / "g1"
        / "g1_deploy_onnx_ref"
        / "include"
        / "policy_parameters.hpp"
    )
    text = params.read_text()
    match = re.search(r"default_angles\s*=\s*\{(?P<body>.*?)\};", text, re.S)
    if not match:
        raise RuntimeError(f"Could not parse default_angles from {params}")
    values: list[float] = []
    for line in match.group("body").splitlines():
        line = line.split("//", 1)[0].strip().rstrip(",")
        if line:
            values.append(float(line))
    if len(values) != 29:
        raise RuntimeError(f"Expected 29 default angles, found {len(values)}")
    return np.asarray(values, dtype=np.float64)


def _smoothstep(n: int) -> np.ndarray:
    if n <= 0:
        return np.zeros((0,), dtype=np.float64)
    t = np.linspace(0.0, 1.0, n + 2, dtype=np.float64)[1:-1]
    return t * t * (3.0 - 2.0 * t)


def _interp_vec(a: np.ndarray, b: np.ndarray, weights: np.ndarray) -> np.ndarray:
    return a[None, :] * (1.0 - weights[:, None]) + b[None, :] * weights[:, None]


def _interp_quat_xyzw(a: np.ndarray, b: np.ndarray, weights: np.ndarray) -> np.ndarray:
    if len(weights) == 0:
        return np.zeros((0, 4), dtype=np.float64)
    q = np.stack([a, b], axis=0)
    if float(np.dot(q[0], q[1])) < 0.0:
        q[1] *= -1.0
    slerp = Slerp([0.0, 1.0], R.from_quat(q))
    return slerp(weights).as_quat()


def _yaw_only_quat_xyzw(quat_xyzw: np.ndarray) -> np.ndarray:
    yaw = float(R.from_quat(quat_xyzw).as_euler("xyz", degrees=False)[2])
    return R.from_euler("z", yaw).as_quat()


def _grounded_root_pos(xy: np.ndarray, quat_xyzw: np.ndarray, dof_pos: np.ndarray) -> np.ndarray:
    model = mujoco.MjModel.from_xml_path(str(pipeline.GMR_G1_XML))
    data = mujoco.MjData(model)
    data.qpos[:3] = [float(xy[0]), float(xy[1]), 1.0]
    data.qpos[3:7] = pipeline._quat_xyzw_to_wxyz(quat_xyzw)
    data.qpos[7 : 7 + len(dof_pos)] = dof_pos
    mujoco.mj_forward(model, data)
    min_geom_z = float(np.min(data.geom_xpos[:, 2]))
    root_z = 1.0 - min_geom_z + 0.005
    return np.asarray([xy[0], xy[1], root_z], dtype=np.float64)


def _parse_joint_scales(values: list[str]) -> dict[int, float]:
    scales: dict[int, float] = {}
    for value in values:
        if ":" not in value:
            raise ValueError(f"Joint scale must be INDEX:SCALE, got {value!r}")
        index_text, scale_text = value.split(":", 1)
        index = int(index_text)
        scale = float(scale_text)
        if not 0 <= index < 29:
            raise ValueError(f"Joint index out of range: {index}")
        if scale < 0.0:
            raise ValueError(f"Joint scale must be non-negative: {scale}")
        scales[index] = scale
    return scales


def neutral_ramp_variant(
    motion: dict[str, Any],
    transition_seconds: float,
    hold_seconds: float,
    speed_scale: float,
    joint_scales: dict[int, float],
    root_strategy: str = "grounded",
) -> tuple[dict[str, Any], dict[str, Any]]:
    fps = float(motion["fps"])
    root_pos = np.asarray(motion["root_pos"], dtype=np.float64)
    root_rot = np.asarray(motion["root_rot"], dtype=np.float64)
    dof_pos = np.asarray(motion["dof_pos"], dtype=np.float64)
    neutral_dof = _parse_default_angles()

    transition_frames = int(round(transition_seconds * fps))
    hold_frames = int(round(hold_seconds * fps))
    weights = _smoothstep(transition_frames)

    start_neutral_rot = _yaw_only_quat_xyzw(root_rot[0])
    end_neutral_rot = _yaw_only_quat_xyzw(root_rot[-1])
    if root_strategy == "grounded":
        start_neutral_pos = _grounded_root_pos(root_pos[0, :2], start_neutral_rot, neutral_dof)
        end_neutral_pos = _grounded_root_pos(root_pos[-1, :2], end_neutral_rot, neutral_dof)
    elif root_strategy == "stationary":
        # Match HoloMotion's built-in padding: keep the root position at the
        # boundary frame while DOFs and yaw transition. Moving the reference
        # root height during padding creates artificial ref-height/velocity
        # targets that can shake the motion policy before/after the clip.
        start_neutral_pos = root_pos[0].copy()
        end_neutral_pos = root_pos[-1].copy()
    else:
        raise ValueError(f"unknown neutral root strategy: {root_strategy!r}")

    prefix_pos = [np.repeat(start_neutral_pos[None, :], hold_frames + 1, axis=0)]
    prefix_rot = [np.repeat(start_neutral_rot[None, :], hold_frames + 1, axis=0)]
    prefix_dof = [np.repeat(neutral_dof[None, :], hold_frames + 1, axis=0)]
    if transition_frames:
        prefix_pos.append(_interp_vec(start_neutral_pos, root_pos[0], weights))
        prefix_rot.append(_interp_quat_xyzw(start_neutral_rot, root_rot[0], weights))
        prefix_dof.append(_interp_vec(neutral_dof, dof_pos[0], weights))

    suffix_pos = []
    suffix_rot = []
    suffix_dof = []
    if transition_frames:
        suffix_pos.append(_interp_vec(root_pos[-1], end_neutral_pos, weights))
        suffix_rot.append(_interp_quat_xyzw(root_rot[-1], end_neutral_rot, weights))
        suffix_dof.append(_interp_vec(dof_pos[-1], neutral_dof, weights))
    suffix_pos.append(np.repeat(end_neutral_pos[None, :], hold_frames + 1, axis=0))
    suffix_rot.append(np.repeat(end_neutral_rot[None, :], hold_frames + 1, axis=0))
    suffix_dof.append(np.repeat(neutral_dof[None, :], hold_frames + 1, axis=0))

    out = dict(motion)
    out["root_pos"] = np.concatenate([*prefix_pos, root_pos, *suffix_pos], axis=0).astype(np.float32)
    out["root_rot"] = np.concatenate([*prefix_rot, root_rot, *suffix_rot], axis=0).astype(np.float32)
    out_dof = np.concatenate([*prefix_dof, dof_pos, *suffix_dof], axis=0)
    for index, scale in joint_scales.items():
        out_dof[:, index] = neutral_dof[index] + scale * (out_dof[:, index] - neutral_dof[index])
    out["dof_pos"] = out_dof.astype(np.float32)
    out["fps"] = fps * speed_scale

    summary = {
        "variant": "neutral_ramp",
        "source_frames": int(len(dof_pos)),
        "output_frames": int(len(out["dof_pos"])),
        "source_fps": fps,
        "output_fps": float(out["fps"]),
        "speed_scale": speed_scale,
        "transition_seconds": transition_seconds,
        "transition_frames_each_side": transition_frames,
        "hold_seconds": hold_seconds,
        "hold_frames_each_side": hold_frames + 1,
        "root_strategy": root_strategy,
        "start_neutral_root_pos": start_neutral_pos.tolist(),
        "end_neutral_root_pos": end_neutral_pos.tolist(),
        "neutral_dof": neutral_dof.tolist(),
        "joint_scales": {str(k): float(v) for k, v in sorted(joint_scales.items())},
    }
    return out, summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source-gmr", type=Path, required=True)
    parser.add_argument("--motion-name", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--variant", choices=["neutral-ramp"], default="neutral-ramp")
    parser.add_argument("--transition-seconds", type=float, default=2.0)
    parser.add_argument("--hold-seconds", type=float, default=0.5)
    parser.add_argument(
        "--allow-raw-generated-dance",
        action="store_true",
        help=(
            "Bypass the generated-dance neutral2s gate. Use only for deliberate "
            "raw beginning-fall diagnostics, not comparable sim tests."
        ),
    )
    parser.add_argument(
        "--speed-scale",
        type=float,
        default=1.0,
        help="Scale output GMR fps; values below 1.0 make playback slower",
    )
    parser.add_argument(
        "--joint-scale",
        action="append",
        default=[],
        metavar="INDEX:SCALE",
        help="Scale one MuJoCo-order joint around the deploy default angle",
    )
    parser.add_argument("--install", action="store_true")
    parser.add_argument("--render", action="store_true")
    parser.add_argument(
        "--root-strategy",
        choices=["grounded", "stationary"],
        default="grounded",
        help=(
            "How to place neutral intro/outro root frames. Use stationary for "
            "HoloMotion-style padding; grounded preserves the older SONIC "
            "generated-dance behavior."
        ),
    )
    args = parser.parse_args()
    if args.speed_scale <= 0.0:
        raise SystemExit("--speed-scale must be positive")
    if (
        _is_generated_dance(args.motion_name)
        and not args.allow_raw_generated_dance
        and abs(args.transition_seconds - 2.0) > 1e-6
    ):
        raise SystemExit(
            "Generated dance variants must use the standard 2.0s neutral "
            "intro/outro. Pass --transition-seconds 2.0, or use "
            "--allow-raw-generated-dance only for deliberate beginning-fall diagnostics."
        )

    args.source_gmr = args.source_gmr.resolve()
    args.output_dir = args.output_dir.resolve()
    with args.source_gmr.open("rb") as f:
        motion = pickle.load(f)

    variant, summary = neutral_ramp_variant(
        motion,
        transition_seconds=args.transition_seconds,
        hold_seconds=args.hold_seconds,
        speed_scale=args.speed_scale,
        joint_scales=_parse_joint_scales(args.joint_scale),
        root_strategy=args.root_strategy,
    )

    gmr_out = args.output_dir / "04_gmr_robot" / f"{args.motion_name}_smpl.pkl"
    gmr_out.parent.mkdir(parents=True, exist_ok=True)
    with gmr_out.open("wb") as f:
        pickle.dump(variant, f)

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
            "neutral_gate": {
                "generated_dance": _is_generated_dance(args.motion_name),
                "required_transition_seconds": 2.0
                if _is_generated_dance(args.motion_name)
                else None,
                "allow_raw_generated_dance": bool(args.allow_raw_generated_dance),
            },
        }
    )
    if args.render:
        render_path = pipeline.render_gmr_motion(
            gmr_out,
            args.output_dir / "renders" / f"{args.motion_name}_g1.mp4",
        )
        summary["g1_render_mp4"] = str(render_path)

    manifest = args.output_dir / f"{args.motion_name}_variant.json"
    manifest.write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
