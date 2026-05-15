#!/usr/bin/env python3
"""Audit SONIC/HoloMotion joint-order boundaries used by verification.

The final comparison path has several legitimate orders:

- hardware/MJCF order: Unitree bridge LowState/LowCmd, HoloMotion reference
  NPZs, HoloMotion config ``robot.dof_names``, and comparison rendering;
- SONIC policy order: SONIC reference CSV ``joint_pos.csv``;
- HoloMotion ONNX order: exported model metadata.

This script fails if a boundary silently assumes the wrong order or if a
required by-name remap is missing.
"""

from __future__ import annotations

import ast
import json
import re
import sys
from pathlib import Path

import mujoco
import numpy as np
import onnx
from omegaconf import OmegaConf


REPO_ROOT = Path(__file__).resolve().parents[3]
SONIC_ROOT = REPO_ROOT / "GR00T-WholeBodyControl-main"

HARDWARE_DOF_NAMES = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]

SONIC_POLICY_FROM_HARDWARE = [
    0,
    6,
    12,
    1,
    7,
    13,
    2,
    8,
    14,
    3,
    9,
    15,
    22,
    4,
    10,
    16,
    23,
    5,
    11,
    17,
    24,
    18,
    25,
    19,
    26,
    20,
    27,
    21,
    28,
]


def fail(message: str) -> None:
    raise SystemExit(f"joint-order audit failed: {message}")


def parse_literal_from_python(path: Path, name: str):
    tree = ast.parse(path.read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == name:
                    value = node.value
                    if isinstance(value, ast.Call) and getattr(value.func, "attr", "") == "array":
                        value = value.args[0]
                    return ast.literal_eval(value)
    fail(f"{path}: missing literal {name}")


def mjcf_joint_names(path: Path, limit: int = 29) -> list[str]:
    model = mujoco.MjModel.from_xml_path(str(path))
    names: list[str] = []
    for idx in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, idx)
        if not name or "floating" in name or "free" in name:
            continue
        names.append(name)
    return names[:limit]


def assert_named_joints_exist_in_order(label: str, path: Path, expected: list[str]) -> None:
    model = mujoco.MjModel.from_xml_path(str(path))
    qpos_adrs = []
    actuator_ids = []
    for name in expected:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        actuator_id = mujoco.mj_name2id(
            model,
            mujoco.mjtObj.mjOBJ_ACTUATOR,
            name.removesuffix("_joint"),
        )
        if joint_id < 0 or actuator_id < 0:
            fail(f"{label}: missing named joint/actuator {name}")
        qpos_adrs.append(int(model.jnt_qposadr[joint_id]))
        actuator_ids.append(int(actuator_id))
    if len(set(qpos_adrs)) != len(qpos_adrs) or len(set(actuator_ids)) != len(actuator_ids):
        fail(f"{label}: duplicate qpos or actuator addresses in named body order")


def onnx_joint_names(path: Path) -> list[str]:
    model = onnx.load(str(path))
    meta = {item.key: item.value for item in model.metadata_props}
    return [item for item in meta["joint_names"].split(",") if item]


def npz_metadata(path: Path) -> dict:
    with np.load(path, allow_pickle=False) as data:
        meta_raw = data["metadata"]
        meta = json.loads(str(meta_raw.item() if meta_raw.shape == () else meta_raw))
        if data["ref_dof_pos"].shape[1] != 29:
            fail(f"{path}: ref_dof_pos width is not 29")
    return meta


def assert_equal(label: str, actual, expected) -> None:
    if list(actual) != list(expected):
        pairs = [
            f"{idx}: actual={a!r} expected={e!r}"
            for idx, (a, e) in enumerate(zip(list(actual), list(expected)))
            if a != e
        ]
        fail(f"{label} mismatch\n" + "\n".join(pairs[:12]))


def assert_source_contains(path: Path, pattern: str, label: str) -> None:
    if not re.search(pattern, path.read_text(), re.S):
        fail(f"{path}: missing source evidence for {label}")


def exported_actor_schema_terms(config_path: Path) -> list[str]:
    cfg = OmegaConf.load(config_path)
    obs_schema = OmegaConf.to_container(cfg.modules.actor.obs_schema, resolve=True)
    terms: list[str] = []

    def collect(node) -> None:
        if node is None:
            return
        if isinstance(node, dict):
            if "terms" in node and isinstance(node["terms"], list):
                terms.extend(str(term).split("/")[-1] for term in node["terms"])
                return
            for value in node.values():
                collect(value)
            return
        if isinstance(node, list):
            for value in node:
                collect(value)

    collect(obs_schema)
    return terms


def main() -> int:
    scripts = SONIC_ROOT / "verification" / "scripts"
    sonic_pipeline = scripts / "sonic_motion_pipeline.py"
    bridge = scripts / "run_unitree_mujoco_logged.py"
    dds = scripts / "run_holomotion_policy_dds.py"
    renderer = scripts / "render_comparison_video.py"
    holo_converter = scripts / "gmr_to_holomotion_npz.py"
    native_converter = scripts / "sonic_reference_to_holomotion_npz.py"
    metrics = scripts / "collect_holomotion_metrics.py"

    assert_equal(
        "bridge BODY_JOINT_NAMES",
        parse_literal_from_python(bridge, "BODY_JOINT_NAMES"),
        HARDWARE_DOF_NAMES,
    )
    assert_equal(
        "renderer BODY_JOINT_NAMES",
        parse_literal_from_python(renderer, "BODY_JOINT_NAMES"),
        HARDWARE_DOF_NAMES,
    )
    assert_equal(
        "DDS HARDWARE_DOF_NAMES",
        parse_literal_from_python(dds, "HARDWARE_DOF_NAMES"),
        HARDWARE_DOF_NAMES,
    )
    assert_equal(
        "SONIC_JOINT_FROM_MUJOCO",
        parse_literal_from_python(sonic_pipeline, "SONIC_JOINT_FROM_MUJOCO"),
        SONIC_POLICY_FROM_HARDWARE,
    )

    holo_cfg = OmegaConf.load(
        REPO_ROOT
        / "HoloMotion"
        / "deployment"
        / "unitree_g1_ros2_29dof"
        / "src"
        / "models"
        / "motion_tracking_model"
        / "config.yaml"
    )
    assert_equal("HoloMotion config robot.dof_names", holo_cfg.robot.dof_names, HARDWARE_DOF_NAMES)
    actor_terms = exported_actor_schema_terms(
        REPO_ROOT
        / "HoloMotion"
        / "deployment"
        / "unitree_g1_ros2_29dof"
        / "src"
        / "models"
        / "motion_tracking_model"
        / "config.yaml"
    )
    expected_actor_terms = [
        "actor_ref_gravity_projection_cur",
        "actor_ref_base_linvel_cur",
        "actor_ref_base_angvel_cur",
        "actor_ref_dof_pos_cur",
        "actor_ref_root_height_cur",
        "actor_projected_gravity",
        "actor_rel_robot_root_ang_vel",
        "actor_dof_pos",
        "actor_dof_vel",
        "actor_last_action",
        "actor_ref_dof_pos_fut",
        "actor_ref_root_height_fut",
        "actor_ref_gravity_projection_fut",
        "actor_ref_base_linvel_fut",
        "actor_ref_base_angvel_fut",
    ]
    assert_equal("HoloMotion exported actor obs_schema", actor_terms, expected_actor_terms)

    assert_named_joints_exist_in_order(
        "SONIC bundled 43DOF scene",
        SONIC_ROOT
        / "gear_sonic"
        / "data"
        / "robot_model"
        / "model_data"
        / "g1"
        / "scene_43dof.xml",
        HARDWARE_DOF_NAMES,
    )

    for label, path in {
        "Unitree 29DOF scene": REPO_ROOT
        / "unitree_mujoco"
        / "unitree_robots"
        / "g1"
        / "scene_29dof.xml",
        "HoloMotion 29DOF scene": REPO_ROOT
        / "HoloMotion"
        / "assets"
        / "robots"
        / "unitree"
        / "G1"
        / "29dof"
        / "scene_29dof.xml",
    }.items():
        assert_equal(label, mjcf_joint_names(path), HARDWARE_DOF_NAMES)

    onnx_names = onnx_joint_names(
        REPO_ROOT
        / "HoloMotion"
        / "deployment"
        / "unitree_g1_ros2_29dof"
        / "src"
        / "models"
        / "motion_tracking_model"
        / "exported"
        / "model.onnx"
    )
    if sorted(onnx_names) != sorted(HARDWARE_DOF_NAMES):
        fail("HoloMotion ONNX joint names are not the same joint set as hardware")
    if onnx_names == HARDWARE_DOF_NAMES:
        fail("HoloMotion ONNX order unexpectedly equals hardware order; remap assumptions need review")

    assert_source_contains(dds, r"ref_dof_pos_hw\[cur,\s*self\.onnx_to_hw\]", "reference HW -> ONNX obs remap")
    assert_source_contains(dds, r"target_onnx\[self\.hw_to_onnx\]", "action ONNX -> HW command remap")
    assert_source_contains(dds, r"kps_onnx\[self\.hw_to_onnx\]", "gains ONNX -> HW command remap")
    assert_source_contains(
        dds,
        r"obs_schema",
        "direct DDS observation layout matches exported schema",
    )
    assert_source_contains(metrics, r"target\s*=\s*ref\[: len\(q\)\]", "HoloMotion metrics compare HW log to HW NPZ")
    assert_source_contains(holo_converter, r'"ref_dof_pos": ref\.dof_pos', "GMR HoloMotion NPZ remains HW order")
    assert_source_contains(
        native_converter,
        r"dof_pos_mujoco\s*=\s*joint_pos_sonic\[:,\s*MUJOCO_FROM_SONIC_JOINT\]",
        "SONIC CSV policy order -> HoloMotion HW NPZ remap",
    )

    sample_npzs = [
        REPO_ROOT
        / "motion_pipeline_out"
        / "sonic_native_holomotion_npz"
        / "squat_001__A359_holomotion.npz",
        REPO_ROOT
        / "motion_pipeline_out"
        / "dance_cut_clips"
        / "holomotion_npz"
        / "dance_phony_c03_neutral2s_holomotion.npz",
    ]
    for path in sample_npzs:
        meta = npz_metadata(path)
        if int(meta.get("num_dofs", -1)) != 29:
            fail(f"{path}: metadata num_dofs is not 29")

    print(json.dumps(
        {
            "status": "ok",
            "hardware_order": HARDWARE_DOF_NAMES,
            "sonic_policy_from_hardware": SONIC_POLICY_FROM_HARDWARE,
            "holomotion_onnx_order": onnx_names,
            "audited_npz": [str(path) for path in sample_npzs],
        },
        indent=2,
    ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
