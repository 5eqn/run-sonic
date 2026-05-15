#!/usr/bin/env python3
"""Build comparable 2s-neutral + 5s-source + 2s-neutral dance cut clips.

The outputs are verification artifacts, not a replacement for full-motion
pipeline generation.  They reuse cached GMR pickles, SONIC joint-order
conversion, and the same neutral-ramp helper used for generated dance testing.
"""

from __future__ import annotations

import argparse
import json
import pickle
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import gmr_to_holomotion_npz
import make_motion_variant
import sonic_motion_pipeline
import validate_holomotion_npz

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_GMR_DIR = REPO_ROOT / "motion_pipeline_out" / "sonic_pipeline" / "04_gmr_robot"
DEFAULT_OUTPUT_DIR = REPO_ROOT / "motion_pipeline_out" / "dance_cut_clips"


@dataclass(frozen=True)
class CutSpec:
    source_motion: str
    label: str
    start_s: float


DEFAULT_CUTS = [
    CutSpec("dance_chicken", "c03", 12.0),
    CutSpec("dance_chicken", "c04", 13.0),
    CutSpec("dance_phony", "c01", 6.0),
    CutSpec("dance_phony", "c03", 0.0),
    CutSpec("dance_phony", "c04", 12.0),
    CutSpec("dance_heart111", "c01", 4.0),
]


def _load_motion(path: Path) -> dict[str, Any]:
    with path.open("rb") as f:
        return pickle.load(f)


def _write_motion(path: Path, motion: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        pickle.dump(motion, f)


def _slice_motion(motion: dict[str, Any], start_s: float, segment_s: float) -> tuple[dict[str, Any], dict[str, Any]]:
    fps = float(motion["fps"])
    source_frames = int(len(motion["dof_pos"]))
    start_frame = int(round(start_s * fps))
    segment_frames = int(round(segment_s * fps))
    end_frame = start_frame + segment_frames
    if start_frame < 0 or end_frame > source_frames:
        duration_s = source_frames / fps
        raise ValueError(
            f"cut [{start_s:.3f}s, {start_s + segment_s:.3f}s) exceeds "
            f"source duration {duration_s:.3f}s"
        )

    out = dict(motion)
    for key in ("root_pos", "root_rot", "dof_pos"):
        out[key] = np.asarray(motion[key])[start_frame:end_frame].copy()
    summary = {
        "source_fps": fps,
        "source_frames": source_frames,
        "start_s": float(start_s),
        "segment_s": float(segment_s),
        "start_frame": start_frame,
        "end_frame_exclusive": end_frame,
        "segment_frames": segment_frames,
        "frame_count_duration_s": float(segment_frames / fps),
        "endpoint_duration_s": float((segment_frames - 1) / fps) if segment_frames > 1 else 0.0,
    }
    return out, summary


def _parse_cut(raw: str) -> CutSpec:
    parts = raw.split(":")
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("cuts must be MOTION:LABEL:START_SECONDS")
    motion, label, start_text = parts
    if not motion.startswith("dance_"):
        raise argparse.ArgumentTypeError("cut motion names must be generated dance_* motions")
    return CutSpec(motion, label, float(start_text))


def build_cut(
    spec: CutSpec,
    gmr_dir: Path,
    output_dir: Path,
    segment_seconds: float,
    transition_seconds: float,
    install: bool,
    render: bool,
) -> dict[str, Any]:
    source_gmr = gmr_dir / f"{spec.source_motion}_smpl.pkl"
    source_motion = _load_motion(source_gmr)
    raw_cut, cut_summary = _slice_motion(source_motion, spec.start_s, segment_seconds)

    motion_name = f"{spec.source_motion}_{spec.label}_neutral2s"
    raw_cut_path = output_dir / "raw_cut_gmr" / f"{motion_name}_raw_smpl.pkl"
    _write_motion(raw_cut_path, raw_cut)

    ramped_cut, ramp_summary = make_motion_variant.neutral_ramp_variant(
        raw_cut,
        transition_seconds=transition_seconds,
        hold_seconds=0.0,
        speed_scale=1.0,
        joint_scales={},
    )
    ramped_cut_path = output_dir / "04_gmr_robot" / f"{motion_name}_smpl.pkl"
    _write_motion(ramped_cut_path, ramped_cut)

    sonic_dir = sonic_motion_pipeline.convert_gmr_to_sonic(
        ramped_cut_path,
        motion_name,
        output_dir / "sonic_reference",
        install=install,
    )

    render_path = None
    if render:
        render_path = sonic_motion_pipeline.render_gmr_motion(
            ramped_cut_path,
            output_dir / "renders" / f"{motion_name}_g1.mp4",
        )

    holo_npz = output_dir / "holomotion_npz" / f"{motion_name}_holomotion.npz"
    holo_manifest = output_dir / "holomotion_npz" / f"{motion_name}_holomotion.json"
    holo_result = gmr_to_holomotion_npz.convert_motion(
        source_gmr=raw_cut_path,
        out_npz=holo_npz,
        motion_key=f"{motion_name}_holomotion",
        neutral_ramp=True,
        transition_seconds=transition_seconds,
        hold_seconds=0.0,
        neutral_root_strategy="stationary",
    )
    holo_manifest.write_text(json.dumps(holo_result, indent=2) + "\n")
    holo_validation = validate_holomotion_npz.validate(holo_npz)

    return {
        "motion_name": motion_name,
        "source_motion": spec.source_motion,
        "source_gmr": str(source_gmr),
        "raw_cut_gmr": str(raw_cut_path),
        "ramped_cut_gmr": str(ramped_cut_path),
        "sonic_motion_dir": str(sonic_dir),
        "holomotion_npz": str(holo_npz),
        "holomotion_manifest": str(holo_manifest),
        "render_mp4": None if render_path is None else str(render_path),
        "cut": cut_summary,
        "neutral_transition": ramp_summary,
        "holomotion_conversion": holo_result,
        "holomotion_validation": holo_validation,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--gmr-dir", type=Path, default=DEFAULT_GMR_DIR)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--segment-seconds", type=float, default=5.0)
    parser.add_argument("--transition-seconds", type=float, default=2.0)
    parser.add_argument(
        "--cut",
        action="append",
        type=_parse_cut,
        default=[],
        help="Override/add a cut as MOTION:LABEL:START_SECONDS. Defaults build six cuts.",
    )
    parser.add_argument("--no-install", action="store_true")
    parser.add_argument("--render", action="store_true")
    parser.add_argument("--manifest", type=Path)
    args = parser.parse_args()

    if abs(args.segment_seconds - 5.0) > 1e-6:
        raise SystemExit("cut-clip tracker requirement is a 5.0s source segment")
    if abs(args.transition_seconds - 2.0) > 1e-6:
        raise SystemExit("generated dance cut clips must use the standard 2.0s neutral transition")

    cuts = args.cut or DEFAULT_CUTS
    output_dir = args.output_dir.resolve()
    results = [
        build_cut(
            spec=spec,
            gmr_dir=args.gmr_dir.resolve(),
            output_dir=output_dir,
            segment_seconds=args.segment_seconds,
            transition_seconds=args.transition_seconds,
            install=not args.no_install,
            render=args.render,
        )
        for spec in cuts
    ]

    manifest = args.manifest.resolve() if args.manifest else output_dir / "manifest.json"
    payload = {
        "description": "Generated dance cut clips for comparable SONIC/HoloMotion motion tracking.",
        "requirement": "2s neutral transition in, 5s source segment, 2s neutral transition out",
        "segment_seconds": float(args.segment_seconds),
        "transition_seconds": float(args.transition_seconds),
        "install_sonic_reference": not args.no_install,
        "cuts": results,
    }
    manifest.parent.mkdir(parents=True, exist_ok=True)
    manifest.write_text(json.dumps(payload, indent=2) + "\n")
    print(json.dumps(payload, indent=2))


if __name__ == "__main__":
    main()
