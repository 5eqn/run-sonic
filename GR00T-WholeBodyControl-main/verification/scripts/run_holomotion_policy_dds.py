#!/usr/bin/env python3
"""Run HoloMotion motion policy against the verification Unitree DDS bridge.

This is verification-only glue.  It does not modify the stock HoloMotion ROS2
deploy package; instead it reuses the exported HoloMotion ONNX model, subscribes
to the same `rt/lowstate` topic used by SONIC sim2sim, and publishes hardware
order `rt/lowcmd` commands to the shared MuJoCo bridge.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
VENV_SIM_SITE = REPO_ROOT / "GR00T-WholeBodyControl-main" / ".venv_sim" / "lib" / "python3.10" / "site-packages"
UNITREE_SDK = REPO_ROOT / "GR00T-WholeBodyControl-main" / "external_dependencies" / "unitree_sdk2_python"
if str(UNITREE_SDK) not in sys.path:
    sys.path.insert(0, str(UNITREE_SDK))
if str(VENV_SIM_SITE) not in sys.path:
    # Keep .venv_motion's CUDA-enabled packages ahead of .venv_sim. The direct
    # DDS runner borrows Unitree Python packages from .venv_sim, but prepending
    # the whole site-packages directory can shadow onnxruntime-gpu with the
    # simulator venv's CPU package.
    sys.path.append(str(VENV_SIM_SITE))


def ensure_cuda_library_path() -> None:
    marker = "HOLOMOTION_POLICY_DDS_LD_READY"
    cuda_lib_base = REPO_ROOT / ".venv_motion" / "lib" / "python3.10" / "site-packages" / "nvidia"
    cuda_libs = [
        cuda_lib_base / "cublas" / "lib",
        cuda_lib_base / "cudnn" / "lib",
        cuda_lib_base / "cuda_runtime" / "lib",
        cuda_lib_base / "cufft" / "lib",
        cuda_lib_base / "curand" / "lib",
        cuda_lib_base / "cusolver" / "lib",
        cuda_lib_base / "cusparse" / "lib",
        cuda_lib_base / "nvtx" / "lib",
    ]
    existing = [p for p in os.environ.get("LD_LIBRARY_PATH", "").split(":") if p]
    prepend = [str(p) for p in cuda_libs if p.exists() and str(p) not in existing]
    if prepend:
        os.environ["LD_LIBRARY_PATH"] = ":".join(prepend + existing)
        if os.environ.get(marker) != "1":
            os.environ[marker] = "1"
            os.execv(sys.executable, [sys.executable, *sys.argv])


ensure_cuda_library_path()

import onnx
import onnxruntime as ort
from omegaconf import OmegaConf

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_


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

HOLO_BODY_NAMES = [
    "pelvis",
    "left_hip_pitch_link",
    "left_hip_roll_link",
    "left_hip_yaw_link",
    "left_knee_link",
    "left_ankle_pitch_link",
    "left_ankle_roll_link",
    "right_hip_pitch_link",
    "right_hip_roll_link",
    "right_hip_yaw_link",
    "right_knee_link",
    "right_ankle_pitch_link",
    "right_ankle_roll_link",
    "waist_yaw_link",
    "waist_roll_link",
    "torso_link",
    "left_shoulder_pitch_link",
    "left_shoulder_roll_link",
    "left_shoulder_yaw_link",
    "left_elbow_link",
    "left_wrist_roll_link",
    "left_wrist_pitch_link",
    "left_wrist_yaw_link",
    "right_shoulder_pitch_link",
    "right_shoulder_roll_link",
    "right_shoulder_yaw_link",
    "right_elbow_link",
    "right_wrist_roll_link",
    "right_wrist_pitch_link",
    "right_wrist_yaw_link",
]

KEYBODY_NAMES = [
    "left_knee_link",
    "right_knee_link",
    "left_ankle_roll_link",
    "right_ankle_roll_link",
    "left_elbow_link",
    "right_elbow_link",
    "left_wrist_yaw_link",
    "right_wrist_yaw_link",
]


def parse_floats(text: str) -> np.ndarray:
    return np.asarray([float(x) for x in text.split(",") if x], dtype=np.float32)


def parse_names(text: str) -> list[str]:
    return [x for x in text.split(",") if x]


def quat_standardize_wxyz(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float32).copy()
    norm = float(np.linalg.norm(q))
    if norm > 0.0:
        q /= norm
    if q[0] < 0.0:
        q *= -1.0
    return q


def quat_inv_wxyz(q: np.ndarray) -> np.ndarray:
    q = quat_standardize_wxyz(q)
    return np.asarray([q[0], -q[1], -q[2], -q[3]], dtype=np.float32)


def quat_apply_wxyz(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    q = quat_standardize_wxyz(q)
    v_arr = np.asarray(v, dtype=np.float32)
    qvec = q[1:4]
    uv = np.cross(qvec, v_arr)
    uuv = np.cross(qvec, uv)
    return v_arr + 2.0 * (q[0] * uv + uuv)


def quat_rotate_inv_wxyz(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    return quat_apply_wxyz(quat_inv_wxyz(q), v)


def xyzw_to_wxyz(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float32)
    return quat_standardize_wxyz(q[[3, 0, 1, 2]])


def get_gravity_orientation(quaternion_wxyz: np.ndarray) -> np.ndarray:
    qw, qx, qy, qz = [float(v) for v in quat_standardize_wxyz(quaternion_wxyz)]
    return np.asarray(
        [
            2.0 * (-qz * qx + qw * qy),
            -2.0 * (qz * qy + qw * qx),
            1.0 - 2.0 * (qw * qw + qz * qz),
        ],
        dtype=np.float32,
    )


class LatestLowState:
    def __init__(self) -> None:
        self.msg = None
        self.lock = threading.Lock()
        self.count = 0

    def handler(self, msg: LowState_) -> None:
        with self.lock:
            self.msg = msg
            self.count += 1

    def get(self):
        with self.lock:
            return self.msg, self.count


class HoloMotionDdsPolicy:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.motion_npz = Path(args.motion_npz)
        self.onnx_path = Path(args.onnx_path)
        self.artifact_dir = Path(args.artifact_dir)
        self.artifact_dir.mkdir(parents=True, exist_ok=True)
        self.motion_name = args.motion_name or self.motion_npz.stem

        if self.motion_name.startswith("dance_") and "neutral2s" not in self.motion_name and not args.allow_raw_generated_dance:
            raise ValueError(
                "Generated dance HoloMotion DDS runs must use neutral2s inputs. "
                "Use --allow-raw-generated-dance only for explicit beginning-fall diagnostics."
            )

        self.low_state = LatestLowState()
        self.stop_event = threading.Event()
        self.started = False
        self.completed = False
        self.last_action = np.zeros(29, dtype=np.float32)
        self.frame_idx = 0
        self.step_idx = 0

        self._load_motion()
        self._load_model()
        self._load_model_config()
        self._open_logs()

    def _load_motion(self) -> None:
        with np.load(self.motion_npz, allow_pickle=True) as npz:
            metadata_raw = npz["metadata"]
            metadata = json.loads(str(metadata_raw.item() if metadata_raw.shape == () else metadata_raw))
            motion_key = metadata.get("motion_key")
            if motion_key and not self.args.motion_name:
                self.motion_name = motion_key
            if motion_key and motion_key.startswith("dance_") and not self.args.allow_raw_generated_dance:
                summary = metadata.get("neutral_ramp_summary") or {}
                transition_seconds = float(summary.get("transition_seconds", -1.0))
                has_neutral2s = bool(metadata.get("neutral_ramp")) and abs(transition_seconds - 2.0) <= 1e-6
                if not has_neutral2s:
                    raise ValueError(
                        f"{self.motion_npz}: generated dance HoloMotion DDS runs must use "
                        "the standard 2.0s neutral intro/outro metadata."
                    )
            self.ref_dof_pos_hw = np.asarray(npz["ref_dof_pos"], dtype=np.float32)
            self.ref_dof_vel_hw = np.asarray(npz["ref_dof_vel"], dtype=np.float32)
            self.ref_global_translation = np.asarray(npz["ref_global_translation"], dtype=np.float32)
            self.ref_global_rotation_xyzw = np.asarray(npz["ref_global_rotation_quat"], dtype=np.float32)
            self.ref_global_velocity = np.asarray(npz["ref_global_velocity"], dtype=np.float32)
            self.ref_global_angular_velocity = np.asarray(npz["ref_global_angular_velocity"], dtype=np.float32)
        self.n_frames = int(self.ref_dof_pos_hw.shape[0])
        self.root_body_idx = HOLO_BODY_NAMES.index("pelvis")
        self.keybody_indices = np.asarray([HOLO_BODY_NAMES.index(n) for n in KEYBODY_NAMES], dtype=np.int64)

    def _load_model(self) -> None:
        model = onnx.load(str(self.onnx_path))
        meta = {p.key: p.value for p in model.metadata_props}
        self.onnx_dof_names = parse_names(meta["joint_names"])
        self.kps_onnx = parse_floats(meta["joint_stiffness"])
        self.kds_onnx = parse_floats(meta["joint_damping"])
        self.default_onnx = parse_floats(meta["default_joint_pos"])
        self.action_scale_onnx = parse_floats(meta["action_scale"])
        self.hw_to_onnx = np.asarray([self.onnx_dof_names.index(n) for n in HARDWARE_DOF_NAMES], dtype=np.int64)
        self.onnx_to_hw = np.asarray([HARDWARE_DOF_NAMES.index(n) for n in self.onnx_dof_names], dtype=np.int64)

        providers: list[object] = ["CPUExecutionProvider"]
        if self.args.use_cuda and "CUDAExecutionProvider" in ort.get_available_providers():
            providers = [("CUDAExecutionProvider", {"device_id": int(self.args.gpu_id)}), "CPUExecutionProvider"]
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.inter_op_num_threads = 1
        opts.log_severity_level = 3
        self.session = ort.InferenceSession(str(self.onnx_path), sess_options=opts, providers=providers)
        self.providers = self.session.get_providers()
        self.input_names = [node.name for node in self.session.get_inputs()]
        self.output_names = [node.name for node in self.session.get_outputs()]
        self.obs_input_name = next((n for n in self.input_names if "obs" in n), self.input_names[0])
        self.kv_input_name = next((n for n in self.input_names if "past_key_values" in n), None)
        self.step_input_name = next((n for n in self.input_names if "step" in n or "pos" in n), None)
        self.action_output_name = self.output_names[0]
        self.kv_output_name = next((n for n in self.output_names if "present_key_values" in n), None)
        self.kv_cache = None
        if self.kv_input_name is not None:
            shape = next(node.shape for node in self.session.get_inputs() if node.name == self.kv_input_name)
            self.kv_cache = np.zeros([d if isinstance(d, int) else 1 for d in shape], dtype=np.float32)
            self.model_context_len = int(self.kv_cache.shape[3]) if self.kv_cache.ndim > 3 else 0
        else:
            self.model_context_len = 0

    def _load_model_config(self) -> None:
        self.model_config_path = self.onnx_path.parents[1] / "config.yaml"
        config = OmegaConf.load(self.model_config_path)
        self.n_fut = int(config.obs.n_fut_frames)
        self.max_context_len = int(config.algo.config.get("num_steps_per_env", 0))
        if self.model_context_len > 0 and self.max_context_len > 0:
            self.effective_context_len = min(self.model_context_len, self.max_context_len)
        else:
            self.effective_context_len = self.model_context_len

    def _open_logs(self) -> None:
        self.event_f = (self.artifact_dir / "holomotion_sequence_events.csv").open("w", newline="")
        self.event_writer = csv.writer(self.event_f)
        self.event_writer.writerow(["event", "monotonic_s", "wall_time_s", "policy_frame", "detail"])
        self.policy_f = (self.artifact_dir / "holomotion_policy_log.csv").open("w", newline="")
        self.policy_writer = csv.writer(self.policy_f)
        self.policy_writer.writerow(
            [
                "wall_time_s",
                "policy_frame",
                "step_idx_input",
                "lowstate_count",
                "policy_ms",
                *[f"target_q_{i}" for i in range(29)],
                *[f"measured_q_{i}" for i in range(29)],
            ]
        )
        meta = {
            "motion_npz": str(self.motion_npz),
            "motion_name": self.motion_name,
            "onnx_path": str(self.onnx_path),
            "model_config_path": str(self.model_config_path),
            "providers": self.providers,
            "input_names": self.input_names,
            "output_names": self.output_names,
            "frames": self.n_frames,
            "n_fut_frames": self.n_fut,
            "model_context_len": self.model_context_len,
            "max_context_len": self.max_context_len,
            "effective_context_len": self.effective_context_len,
            "policy_hz": float(self.args.policy_hz),
            "neutral2s_required": self.motion_name.startswith("dance_"),
        }
        (self.artifact_dir / "holomotion_policy_meta.json").write_text(json.dumps(meta, indent=2))

    def log_event(self, event: str, detail: str = "") -> None:
        self.event_writer.writerow(
            [event, f"{time.monotonic():.9f}", f"{time.time():.9f}", self.frame_idx, detail]
        )
        self.event_f.flush()

    def lowstate_arrays(self, msg: LowState_) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        q_hw = np.asarray([msg.motor_state[i].q for i in range(29)], dtype=np.float32)
        dq_hw = np.asarray([msg.motor_state[i].dq for i in range(29)], dtype=np.float32)
        quat_wxyz = quat_standardize_wxyz(np.asarray(msg.imu_state.quaternion, dtype=np.float32))
        gyro = np.asarray(msg.imu_state.gyroscope, dtype=np.float32)
        return q_hw, dq_hw, quat_wxyz, gyro

    def ref_idx(self, offset: int = 0) -> int:
        return min(max(self.frame_idx + offset, 0), self.n_frames - 1)

    def ref_root_quat_wxyz(self, idx: int) -> np.ndarray:
        return xyzw_to_wxyz(self.ref_global_rotation_xyzw[idx, self.root_body_idx])

    def ref_gravity_cur(self) -> np.ndarray:
        return get_gravity_orientation(self.ref_root_quat_wxyz(self.ref_idx()))

    def ref_gravity_fut(self) -> np.ndarray:
        return np.concatenate(
            [get_gravity_orientation(self.ref_root_quat_wxyz(self.ref_idx(i + 1))) for i in range(self.n_fut)]
        ).astype(np.float32)

    def ref_base_linvel(self, idx: int) -> np.ndarray:
        return quat_rotate_inv_wxyz(self.ref_root_quat_wxyz(idx), self.ref_global_velocity[idx, self.root_body_idx])

    def ref_base_angvel(self, idx: int) -> np.ndarray:
        return quat_rotate_inv_wxyz(self.ref_root_quat_wxyz(idx), self.ref_global_angular_velocity[idx, self.root_body_idx])

    def ref_keybody_rel(self, idx: int) -> np.ndarray:
        root_pos = self.ref_global_translation[idx, self.root_body_idx]
        key_pos = self.ref_global_translation[idx, self.keybody_indices]
        rel_world = key_pos - root_pos[None, :]
        return quat_rotate_inv_wxyz(self.ref_root_quat_wxyz(idx), rel_world).reshape(-1).astype(np.float32)

    def build_obs(self, msg: LowState_) -> tuple[np.ndarray, np.ndarray]:
        q_hw, dq_hw, quat_wxyz, gyro = self.lowstate_arrays(msg)
        q_onnx = q_hw[self.onnx_to_hw]
        dq_onnx = dq_hw[self.onnx_to_hw]
        cur = self.ref_idx()
        ref_pos_cur = self.ref_dof_pos_hw[cur, self.onnx_to_hw]
        ref_height_cur = np.asarray([self.ref_global_translation[cur, self.root_body_idx, 2]], dtype=np.float32)

        # Direct DDS observation layout matches the exported actor obs_schema
        # term order for the motion model.
        state_parts = [
            self.ref_gravity_cur(),
            self.ref_base_linvel(cur),
            self.ref_base_angvel(cur),
            ref_pos_cur,
            ref_height_cur,
            get_gravity_orientation(quat_wxyz),
            gyro,
            q_onnx - self.default_onnx,
            dq_onnx,
            self.last_action,
        ]
        fut_pos = []
        fut_height = []
        fut_linvel = []
        fut_angvel = []
        for i in range(self.n_fut):
            idx = self.ref_idx(i + 1)
            fut_pos.append(self.ref_dof_pos_hw[idx, self.onnx_to_hw])
            fut_height.append(self.ref_global_translation[idx, self.root_body_idx, 2])
            fut_linvel.append(self.ref_base_linvel(idx))
            fut_angvel.append(self.ref_base_angvel(idx))
        future_parts = [
            np.asarray(fut_pos, dtype=np.float32).reshape(-1),
            np.asarray(fut_height, dtype=np.float32).reshape(-1),
            self.ref_gravity_fut(),
            np.asarray(fut_linvel, dtype=np.float32).reshape(-1),
            np.asarray(fut_angvel, dtype=np.float32).reshape(-1),
        ]
        obs = np.concatenate([np.asarray(p, dtype=np.float32).reshape(-1) for p in state_parts + future_parts])
        if obs.shape[0] != 522:
            raise RuntimeError(f"HoloMotion obs dim mismatch: got {obs.shape[0]}, expected 522")
        return obs[None, :].astype(np.float32), q_hw

    def make_lowcmd(self, target_hw: np.ndarray) -> LowCmd_:
        cmd = unitree_hg_msg_dds__LowCmd_()
        cmd.mode_machine = 5
        cmd.mode_pr = 0
        kps_hw = self.kps_onnx[self.hw_to_onnx]
        kds_hw = self.kds_onnx[self.hw_to_onnx]
        for i in range(29):
            motor = cmd.motor_cmd[i]
            motor.mode = 1
            motor.q = float(target_hw[i])
            motor.dq = 0.0
            motor.tau = 0.0
            motor.kp = float(kps_hw[i])
            motor.kd = float(kds_hw[i])
        return cmd

    def wait_lowstate(self, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            msg, count = self.low_state.get()
            if msg is not None and count > 0:
                self.log_event("lowstate_observed", f"count={count}")
                return
            time.sleep(0.02)
        raise TimeoutError("Timed out waiting for rt/lowstate")

    def publish_prestart_hold(self, pub: ChannelPublisher) -> None:
        target_hw = self.ref_dof_pos_hw[0].astype(np.float32)
        pub.Write(self.make_lowcmd(target_hw))
        msg, count = self.low_state.get()
        if msg is not None:
            measured_q_hw, _, _, _ = self.lowstate_arrays(msg)
            self.policy_writer.writerow(
                [
                    f"{time.time():.9f}",
                    self.frame_idx,
                    -1,
                    count,
                    "0.000000",
                    *[f"{v:.9f}" for v in target_hw],
                    *[f"{v:.9f}" for v in measured_q_hw],
                ]
            )
            self.policy_f.flush()
        self.log_event("prestart_hold_cmd_published", "frame=0")

    def wait_start_file(self, pub: ChannelPublisher) -> None:
        start_file = Path(self.args.start_file)
        self.log_event("policy_ready", f"start_file={start_file}")
        last_hold = 0.0
        while not self.stop_event.is_set() and not start_file.exists():
            now = time.monotonic()
            if now - last_hold >= 1.0 / float(self.args.policy_hz):
                self.publish_prestart_hold(pub)
                last_hold = now
            time.sleep(0.02)
        self.started = True
        self.log_event("motion_start_observed", f"start_file={start_file}")

    def run_step(self, msg: LowState_, count: int, pub: ChannelPublisher) -> None:
        t0 = time.perf_counter()
        obs, measured_q_hw = self.build_obs(msg)
        feed = {self.obs_input_name: obs}
        output_names = [self.action_output_name]
        if self.kv_input_name is not None and self.kv_cache is not None:
            feed[self.kv_input_name] = self.kv_cache
        if self.step_input_name is not None:
            step_idx_input = self.step_idx
            if self.effective_context_len > 0:
                step_idx_input = self.step_idx % self.effective_context_len
            feed[self.step_input_name] = np.asarray([step_idx_input], dtype=np.int64)
        else:
            step_idx_input = -1
        if self.kv_output_name is not None:
            output_names.append(self.kv_output_name)
        outputs = self.session.run(output_names, feed)
        raw_action = np.asarray(outputs[0], dtype=np.float32).reshape(29)
        if len(outputs) > 1:
            self.kv_cache = outputs[1]
        self.last_action = raw_action.copy()
        target_onnx = raw_action * self.action_scale_onnx + self.default_onnx
        target_hw = target_onnx[self.hw_to_onnx]
        pub.Write(self.make_lowcmd(target_hw))
        policy_ms = (time.perf_counter() - t0) * 1000.0
        self.policy_writer.writerow(
            [
                f"{time.time():.9f}",
                self.frame_idx,
                step_idx_input,
                count,
                f"{policy_ms:.6f}",
                *[f"{v:.9f}" for v in target_hw],
                *[f"{v:.9f}" for v in measured_q_hw],
            ]
        )
        if self.frame_idx % 50 == 0:
            self.policy_f.flush()
        self.frame_idx += 1
        self.step_idx += 1
        if self.frame_idx >= self.n_frames:
            self.completed = True
            self.log_event("motion_completed")

    def run(self) -> int:
        ChannelFactoryInitialize(int(self.args.domain), self.args.interface)
        sub = ChannelSubscriber("rt/lowstate", LowState_)
        sub.Init(self.low_state.handler, 10)
        pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        pub.Init()
        self.log_event("policy_process_start", f"providers={self.providers}")
        self.wait_lowstate(float(self.args.lowstate_timeout))

        rate_s = 1.0 / float(self.args.policy_hz)
        last_count = -1
        try:
            self.wait_start_file(pub)
            while not self.stop_event.is_set() and not self.completed:
                loop_t = time.perf_counter()
                msg, count = self.low_state.get()
                if msg is not None and count != last_count:
                    self.run_step(msg, count, pub)
                    last_count = count
                sleep_s = rate_s - (time.perf_counter() - loop_t)
                if sleep_s > 0:
                    time.sleep(sleep_s)
        finally:
            self.policy_f.flush()
            self.policy_f.close()
            self.event_f.close()
        return 0 if self.completed else 1


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--motion-npz", type=Path, required=True)
    parser.add_argument("--artifact-dir", type=Path, required=True)
    parser.add_argument("--start-file", type=Path, required=True)
    parser.add_argument("--motion-name")
    parser.add_argument(
        "--onnx-path",
        type=Path,
        default=REPO_ROOT / "HoloMotion" / "deployment" / "unitree_g1_ros2_29dof" / "src" / "models" / "motion_tracking_model" / "exported" / "model.onnx",
    )
    parser.add_argument("--domain", type=int, default=0)
    parser.add_argument("--interface", default="lo")
    parser.add_argument("--policy-hz", type=float, default=50.0)
    parser.add_argument("--lowstate-timeout", type=float, default=60.0)
    parser.add_argument("--use-cuda", action="store_true", default=True)
    parser.add_argument("--no-cuda", dest="use_cuda", action="store_false")
    parser.add_argument("--gpu-id", type=int, default=0)
    parser.add_argument("--allow-raw-generated-dance", action="store_true")
    args = parser.parse_args()

    try:
        runner = HoloMotionDdsPolicy(args)
    except ValueError as exc:
        print(exc, file=sys.stderr)
        return 2

    def handle_signal(signum: int, _frame: object) -> None:
        runner.log_event("signal", str(signum))
        runner.stop_event.set()

    signal.signal(signal.SIGTERM, handle_signal)
    signal.signal(signal.SIGINT, handle_signal)
    return runner.run()


if __name__ == "__main__":
    raise SystemExit(main())
