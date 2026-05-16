#!/usr/bin/env python3
"""Run a verification-only Unitree MuJoCo G1 bridge with root logging.

This intentionally lives outside the deploy source tree.  It uses a G1 MJCF and
the SDK2 DDS topic contract, but adds deterministic logging and a pre-control
standing hold so the robot does not collapse before the deploy process has
finished initializing.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import (
    unitree_go_msg_dds__SportModeState_,
    unitree_hg_msg_dds__BmsState_,
    unitree_hg_msg_dds__IMUState_,
    unitree_hg_msg_dds__LowCmd_,
    unitree_hg_msg_dds__LowState_,
)
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_, IMUState_, LowCmd_, LowState_


DEFAULT_ANGLES = np.array(
    [
        -0.312,
        0.0,
        0.0,
        0.669,
        -0.363,
        0.0,
        -0.312,
        0.0,
        0.0,
        0.669,
        -0.363,
        0.0,
        0.0,
        0.0,
        0.0,
        0.2,
        0.2,
        0.0,
        0.6,
        0.0,
        0.0,
        0.0,
        0.2,
        -0.2,
        0.0,
        0.6,
        0.0,
        0.0,
        0.0,
    ],
    dtype=np.float64,
)

BODY_JOINT_NAMES = [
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

MUJOCO_TO_ISAACLAB = [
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
ISAACLAB_TO_MUJOCO = [
    0,
    3,
    6,
    9,
    13,
    17,
    1,
    4,
    7,
    10,
    14,
    18,
    2,
    5,
    8,
    11,
    15,
    19,
    21,
    23,
    25,
    27,
    12,
    16,
    20,
    22,
    24,
    26,
    28,
]

ARMATURE_5020 = 0.003609725
ARMATURE_7520_14 = 0.010177520
ARMATURE_7520_22 = 0.025101925
ARMATURE_4010 = 0.00425
NATURAL_FREQ = 10.0 * 2.0 * math.pi
DAMPING_RATIO = 2.0
STIFFNESS_5020 = ARMATURE_5020 * NATURAL_FREQ * NATURAL_FREQ
STIFFNESS_7520_14 = ARMATURE_7520_14 * NATURAL_FREQ * NATURAL_FREQ
STIFFNESS_7520_22 = ARMATURE_7520_22 * NATURAL_FREQ * NATURAL_FREQ
STIFFNESS_4010 = ARMATURE_4010 * NATURAL_FREQ * NATURAL_FREQ
DAMPING_5020 = 2.0 * DAMPING_RATIO * ARMATURE_5020 * NATURAL_FREQ
DAMPING_7520_14 = 2.0 * DAMPING_RATIO * ARMATURE_7520_14 * NATURAL_FREQ
DAMPING_7520_22 = 2.0 * DAMPING_RATIO * ARMATURE_7520_22 * NATURAL_FREQ
DAMPING_4010 = 2.0 * DAMPING_RATIO * ARMATURE_4010 * NATURAL_FREQ

HOLD_KP = np.array(
    [
        STIFFNESS_7520_22,
        STIFFNESS_7520_22,
        STIFFNESS_7520_14,
        STIFFNESS_7520_22,
        2.0 * STIFFNESS_5020,
        2.0 * STIFFNESS_5020,
        STIFFNESS_7520_22,
        STIFFNESS_7520_22,
        STIFFNESS_7520_14,
        STIFFNESS_7520_22,
        2.0 * STIFFNESS_5020,
        2.0 * STIFFNESS_5020,
        STIFFNESS_7520_14,
        2.0 * STIFFNESS_5020,
        2.0 * STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_4010,
        STIFFNESS_4010,
        STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_5020,
        STIFFNESS_4010,
        STIFFNESS_4010,
    ],
    dtype=np.float64,
)

HOLD_KD = np.array(
    [
        DAMPING_7520_22,
        DAMPING_7520_22,
        DAMPING_7520_14,
        DAMPING_7520_22,
        2.0 * DAMPING_5020,
        2.0 * DAMPING_5020,
        DAMPING_7520_22,
        DAMPING_7520_22,
        DAMPING_7520_14,
        DAMPING_7520_22,
        2.0 * DAMPING_5020,
        2.0 * DAMPING_5020,
        DAMPING_7520_14,
        2.0 * DAMPING_5020,
        2.0 * DAMPING_5020,
        DAMPING_5020,
        DAMPING_5020,
        DAMPING_5020,
        DAMPING_5020,
        DAMPING_5020,
        DAMPING_4010,
        DAMPING_4010,
        DAMPING_5020,
        DAMPING_5020,
        DAMPING_5020,
        DAMPING_5020,
        DAMPING_5020,
        DAMPING_4010,
        DAMPING_4010,
    ],
    dtype=np.float64,
)


def sensor_addr(model: mujoco.MjModel, name: str) -> int:
    idx = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
    if idx < 0:
        return -1
    return int(model.sensor_adr[idx])


def quat_to_rpy_wxyz(q: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = [float(v) for v in q]
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def read_csv_frame(path: Path, frame: int, width: int) -> np.ndarray:
    with path.open(newline="") as f:
        reader = csv.reader(f)
        next(reader)
        for row_idx, row in enumerate(reader):
            if row_idx == frame:
                values = [float(v) for v in row if v != ""]
                if len(values) < width:
                    raise ValueError(f"{path} frame {frame} has {len(values)} values, expected {width}")
                return np.asarray(values[:width], dtype=np.float64)
    raise ValueError(f"{path} does not contain frame {frame}")


def apply_reference_initial_state(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    reference_dir: Path,
    frame: int,
    snap_to_ground: bool,
    ground_clearance: float,
) -> None:
    joint_pos = read_csv_frame(reference_dir / "joint_pos.csv", frame, 29)
    body_pos = read_csv_frame(reference_dir / "body_pos.csv", frame, 42)
    body_quat = read_csv_frame(reference_dir / "body_quat.csv", frame, 56)

    data.qpos[0:3] = body_pos[0:3]
    data.qpos[3:7] = body_quat[0:4]
    for i, joint_name in enumerate(BODY_JOINT_NAMES):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        if joint_id < 0:
            raise ValueError(f"Missing joint in model: {joint_name}")
        qpos_adr = int(model.jnt_qposadr[joint_id])
        data.qpos[qpos_adr] = joint_pos[ISAACLAB_TO_MUJOCO[i]]
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)

    if snap_to_ground:
        robot_geom_z = [
            float(data.geom_xpos[i, 2])
            for i in range(model.ngeom)
            if mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) != "floor"
        ]
        if robot_geom_z:
            data.qpos[2] -= min(robot_geom_z) - ground_clearance
            mujoco.mj_forward(model, data)


class UnitreeG1Bridge:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self.model = model
        self.data = data
        self.num_motor = len(BODY_JOINT_NAMES)
        self.body_joint_ids: list[int] = []
        self.body_qpos_adrs: list[int] = []
        self.body_qvel_adrs: list[int] = []
        self.body_actuator_ids: list[int] = []
        for joint_name in BODY_JOINT_NAMES:
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
            actuator_id = mujoco.mj_name2id(
                model,
                mujoco.mjtObj.mjOBJ_ACTUATOR,
                joint_name.removesuffix("_joint"),
            )
            if joint_id < 0 or actuator_id < 0:
                raise ValueError(f"Missing G1 body joint/actuator in scene: {joint_name}")
            self.body_joint_ids.append(joint_id)
            self.body_qpos_adrs.append(int(model.jnt_qposadr[joint_id]))
            self.body_qvel_adrs.append(int(model.jnt_dofadr[joint_id]))
            self.body_actuator_ids.append(actuator_id)

        self.latest_cmd = unitree_hg_msg_dds__LowCmd_()
        self.received_cmd = False
        self.cmd_lock = threading.Lock()

        self.low_state = unitree_hg_msg_dds__LowState_()
        self.low_state.mode_machine = 5
        self.low_state_pub = ChannelPublisher("rt/lowstate", LowState_)
        self.low_state_pub.Init()
        self.low_cmd_sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
        self.low_cmd_sub.Init(self.low_cmd_handler, 10)

        self.sport_state = unitree_go_msg_dds__SportModeState_()
        self.sport_state_pub = ChannelPublisher("rt/sportmodestate", SportModeState_)
        self.sport_state_pub.Init()

        self.secondary_imu = unitree_hg_msg_dds__IMUState_()
        self.secondary_imu_pub = ChannelPublisher("rt/secondary_imu", IMUState_)
        self.secondary_imu_pub.Init()

        self.bms_state = unitree_hg_msg_dds__BmsState_()
        self.bms_state.soc = 100
        self.bms_pub = ChannelPublisher("rt/lf/bmsstate", BmsState_)
        self.bms_pub.Init()

        self.imu_quat_adr = sensor_addr(model, "imu_quat")
        self.imu_gyro_adr = sensor_addr(model, "imu_gyro")
        self.imu_acc_adr = sensor_addr(model, "imu_acc")
        self.frame_pos_adr = sensor_addr(model, "frame_pos")
        self.frame_vel_adr = sensor_addr(model, "frame_vel")
        self.secondary_imu_quat_adr = sensor_addr(model, "secondary_imu_quat")
        self.secondary_imu_gyro_adr = sensor_addr(model, "secondary_imu_gyro")
        self.secondary_imu_acc_adr = sensor_addr(model, "secondary_imu_acc")
        self.torso_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso_link")

    def body_q(self) -> np.ndarray:
        return np.asarray([self.data.qpos[adr] for adr in self.body_qpos_adrs], dtype=np.float64)

    def body_dq(self) -> np.ndarray:
        return np.asarray([self.data.qvel[adr] for adr in self.body_qvel_adrs], dtype=np.float64)

    def body_tau_est(self) -> np.ndarray:
        return np.asarray(
            [self.data.actuator_force[actuator_id] for actuator_id in self.body_actuator_ids],
            dtype=np.float64,
        )

    def low_cmd_handler(self, msg: LowCmd_) -> None:
        with self.cmd_lock:
            self.latest_cmd = msg
            self.received_cmd = True

    def apply_control(self, precontrol_hold: bool) -> bool:
        with self.cmd_lock:
            cmd = self.latest_cmd
            received = self.received_cmd

        q = self.body_q()
        dq = self.body_dq()
        self.data.ctrl[:] = 0.0
        if received:
            for i in range(self.num_motor):
                motor = cmd.motor_cmd[i]
                self.data.ctrl[self.body_actuator_ids[i]] = (
                    motor.tau
                    + motor.kp * (motor.q - q[i])
                    + motor.kd * (motor.dq - dq[i])
                )
            return False
        if precontrol_hold:
            hold_ctrl = HOLD_KP * (DEFAULT_ANGLES - q) - HOLD_KD * dq
            for i in range(self.num_motor):
                self.data.ctrl[self.body_actuator_ids[i]] = hold_ctrl[i]
            return True
        return False

    def publish(self) -> None:
        q = self.data.sensordata
        body_q = self.body_q()
        body_dq = self.body_dq()
        body_tau = self.body_tau_est()
        # Match the stock Unitree MuJoCo bridge: G1 LowState/LowCmd indices are
        # the hardware/MJCF actuator order.  Deploy handles policy-order remaps
        # internally when gathering observations and producing commands.
        for i in range(self.num_motor):
            self.low_state.motor_state[i].q = float(body_q[i])
            self.low_state.motor_state[i].dq = float(body_dq[i])
            self.low_state.motor_state[i].tau_est = float(body_tau[i])

        # Match SONIC's stock MuJoCo bridge in use_sensor=False mode.  The
        # deploy observations were tuned against free-joint base state here,
        # not MuJoCo's site IMU sensor frame.
        base_quat = np.asarray(self.data.qpos[3:7], dtype=np.float64)
        self.low_state.imu_state.quaternion[:] = [float(v) for v in base_quat]
        self.low_state.imu_state.rpy[:] = list(quat_to_rpy_wxyz(base_quat))
        self.low_state.imu_state.gyroscope[:] = [float(v) for v in self.data.qvel[3:6]]
        self.low_state.imu_state.accelerometer[:] = [float(v) for v in self.data.qacc[0:3]]
        self.low_state.tick = int(round(float(self.data.time) * 1000.0))
        self.low_state_pub.Write(self.low_state)

        self.sport_state.position[:] = [float(v) for v in self.data.qpos[0:3]]
        self.sport_state.velocity[:] = [float(v) for v in self.data.qvel[0:3]]
        self.sport_state_pub.Write(self.sport_state)

        if self.torso_body_id >= 0:
            torso_quat = np.asarray(self.data.xquat[self.torso_body_id], dtype=np.float64)
            torso_vel = np.zeros(6, dtype=np.float64)
            mujoco.mj_objectVelocity(
                self.model,
                self.data,
                mujoco.mjtObj.mjOBJ_BODY,
                self.torso_body_id,
                torso_vel,
                1,
            )
            torso_ang = torso_vel[0:3].copy()
            self.secondary_imu.quaternion[:] = [float(v) for v in torso_quat]
            self.secondary_imu.rpy[:] = list(quat_to_rpy_wxyz(torso_quat))
            self.secondary_imu.gyroscope[:] = [float(v) for v in torso_ang]
            self.secondary_imu.accelerometer[:] = [0.0, 0.0, 0.0]
        self.secondary_imu_pub.Write(self.secondary_imu)
        self.bms_pub.Write(self.bms_state)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--domain", type=int, default=0)
    parser.add_argument("--interface", default="lo")
    parser.add_argument("--simulate-dt", type=float, default=0.005)
    parser.add_argument("--viewer-dt", type=float, default=0.02)
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--time-scale", type=float, default=1.0)
    parser.add_argument(
        "--step-sleep-mode",
        choices=["cumulative", "local"],
        default="cumulative",
        help=(
            "cumulative keeps MuJoCo sim time aligned to wall time and catches "
            "up after loop overhead; local preserves the old per-step sleep."
        ),
    )
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--no-precontrol-hold", action="store_true")
    parser.add_argument("--support-height", type=float, default=0.750)
    parser.add_argument("--release-delay-after-cmd", type=float, default=3.5)
    parser.add_argument("--release-file", type=Path)
    parser.add_argument(
        "--publish-every",
        type=int,
        default=1,
        help="publish LowState/SportMode/IMU every N physics steps",
    )
    parser.add_argument(
        "--log-every",
        type=int,
        default=1,
        help="write sim_root_qpos.csv every N physics steps",
    )
    parser.add_argument(
        "--cmd-log-every",
        type=int,
        default=1,
        help="write lowcmd.csv every N physics steps",
    )
    parser.add_argument(
        "--pin-support-joints",
        action="store_true",
        help="restore all qpos/qvel while support is active; default pins only the floating root",
    )
    parser.add_argument("--init-reference", type=Path)
    parser.add_argument("--init-reference-frame", type=int, default=0)
    parser.add_argument("--no-snap-init-to-ground", action="store_true")
    parser.add_argument("--ground-clearance", type=float, default=0.001)
    parser.add_argument("--cmd-log", type=Path)
    args = parser.parse_args()
    args.publish_every = max(1, args.publish_every)
    args.log_every = max(1, args.log_every)
    args.cmd_log_every = max(1, args.cmd_log_every)

    model = mujoco.MjModel.from_xml_path(str(args.scene))
    data = mujoco.MjData(model)
    model.opt.timestep = args.simulate_dt
    data.qpos[0:3] = [0.0, 0.0, args.support_height]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    for i, joint_name in enumerate(BODY_JOINT_NAMES):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        if joint_id < 0:
            raise ValueError(f"Missing joint in model: {joint_name}")
        data.qpos[int(model.jnt_qposadr[joint_id])] = DEFAULT_ANGLES[i]
    mujoco.mj_forward(model, data)
    if args.init_reference is not None:
        apply_reference_initial_state(
            model,
            data,
            args.init_reference,
            args.init_reference_frame,
            not args.no_snap_init_to_ground,
            args.ground_clearance,
        )
        print(
            "[unitree_mujoco] initialized support pose from "
            f"{args.init_reference} frame={args.init_reference_frame} "
            f"root_z={data.qpos[2]:.3f} ncon={data.ncon}"
        )

    ChannelFactoryInitialize(args.domain, args.interface)
    bridge = UnitreeG1Bridge(model, data)
    viewer = None if args.no_viewer else mujoco.viewer.launch_passive(model, data)
    lock = threading.Lock()
    stop_event = threading.Event()

    def handle_signal(signum: int, _frame: object) -> None:
        print(f"Received signal {signum}, stopping simulator.")
        stop_event.set()

    signal.signal(signal.SIGTERM, handle_signal)
    signal.signal(signal.SIGINT, handle_signal)

    args.log.parent.mkdir(parents=True, exist_ok=True)
    cmd_file = args.cmd_log.open("w", newline="") if args.cmd_log is not None else None
    try:
        cmd_writer = csv.writer(cmd_file) if cmd_file is not None else None
        if cmd_writer is not None:
            cmd_writer.writerow(
                [
                    "step",
                    "time_s",
                    "support_active",
                    "cmd_received",
                    *[f"q_{i}" for i in range(29)],
                    *[f"dq_{i}" for i in range(29)],
                    *[f"tau_{i}" for i in range(29)],
                    *[f"kp_{i}" for i in range(29)],
                    *[f"kd_{i}" for i in range(29)],
                    *[f"ctrl_{i}" for i in range(29)],
                    *[f"measured_q_{i}" for i in range(29)],
                    *[f"measured_dq_{i}" for i in range(29)],
                    "wall_time_s",
                ]
            )

        with args.log.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "step",
                    "time_s",
                    "root_x",
                    "root_y",
                    "root_z",
                    "root_qw",
                    "root_qx",
                    "root_qy",
                    "root_qz",
                    "root_vx",
                    "root_vy",
                    "root_vz",
                    "root_wx",
                    "root_wy",
                    "root_wz",
                    "precontrol_hold",
                    "cmd_received",
                    "support_active",
                    "wall_step_s",
                    "wall_time_s",
                ]
            )

            def viewer_loop() -> None:
                if viewer is None:
                    return
                while not stop_event.is_set() and viewer.is_running():
                    with lock:
                        viewer.sync()
                    time.sleep(args.viewer_dt)

            thread = threading.Thread(target=viewer_loop, name="viewer", daemon=True)
            thread.start()

            start_wall = time.perf_counter()
            start_sim = float(data.time)
            sync_wall = start_wall
            sync_sim = start_sim
            first_cmd_wall: float | None = None
            support_released = args.no_precontrol_hold
            support_root_qpos = data.qpos[:7].copy()
            support_root_qvel = data.qvel[:6].copy()
            support_qpos = data.qpos.copy()
            support_qvel = data.qvel.copy()
            step = 0
            fall_warning_count = 0
            last_status = start_wall
            print(
                "Unitree MuJoCo G1 bridge running: "
                f"scene={args.scene}, domain={args.domain}, interface={args.interface}, "
                f"dt={args.simulate_dt}, precontrol_hold={not args.no_precontrol_hold}"
            )
            while not stop_event.is_set() and (viewer is None or viewer.is_running()):
                step_start = time.perf_counter()
                with lock:
                    holding = bridge.apply_control(precontrol_hold=not args.no_precontrol_hold)
                    now_before_step = time.perf_counter()
                    if bridge.received_cmd and first_cmd_wall is None:
                        first_cmd_wall = now_before_step
                        print(
                            "[unitree_mujoco] first lowcmd received; "
                            f"support releases after {args.release_delay_after_cmd:.2f}s"
                        )
                    should_release_for_cmd = (
                        args.release_file is None
                        and first_cmd_wall is not None
                        and now_before_step - first_cmd_wall >= args.release_delay_after_cmd
                    )
                    should_release_for_file = (
                        args.release_file is not None and args.release_file.exists()
                    )
                    if not support_released and (should_release_for_cmd or should_release_for_file):
                        support_released = True
                        sync_wall = time.perf_counter()
                        sync_sim = float(data.time)
                        reason = "release file" if should_release_for_file else "lowcmd delay"
                        print(f"[unitree_mujoco] pre-control support released by {reason}")
                    support_active = not support_released
                    if support_active:
                        if args.pin_support_joints:
                            data.qpos[:] = support_qpos
                            data.qvel[:] = support_qvel
                        else:
                            data.qpos[:7] = support_root_qpos
                            data.qvel[:6] = support_root_qvel
                        mujoco.mj_forward(model, data)
                    mujoco.mj_step(model, data)
                    if support_active:
                        if args.pin_support_joints:
                            data.qpos[:] = support_qpos
                            data.qvel[:] = support_qvel
                        else:
                            data.qpos[:7] = support_root_qpos
                            data.qvel[:6] = support_root_qvel
                        mujoco.mj_forward(model, data)
                    if step % args.publish_every == 0:
                        bridge.publish()
                    row = None
                    if step % args.log_every == 0:
                        row_wall = time.time()
                        row = [
                            step,
                            f"{data.time:.9f}",
                            *[f"{v:.9f}" for v in data.qpos[:7]],
                            *[f"{v:.9f}" for v in data.qvel[:6]],
                            int(holding),
                            int(bridge.received_cmd),
                            int(support_active),
                            f"{time.perf_counter() - step_start:.9f}",
                            f"{row_wall:.9f}",
                        ]
                    if (
                        cmd_writer is not None
                        and bridge.received_cmd
                        and step % args.cmd_log_every == 0
                    ):
                        with bridge.cmd_lock:
                            cmd = bridge.latest_cmd
                            cmd_writer.writerow(
                                [
                                    step,
                                    f"{data.time:.9f}",
                                    int(support_active),
                                    int(bridge.received_cmd),
                                    *[f"{cmd.motor_cmd[i].q:.9f}" for i in range(29)],
                                    *[f"{cmd.motor_cmd[i].dq:.9f}" for i in range(29)],
                                    *[f"{cmd.motor_cmd[i].tau:.9f}" for i in range(29)],
                                    *[f"{cmd.motor_cmd[i].kp:.9f}" for i in range(29)],
                                    *[f"{cmd.motor_cmd[i].kd:.9f}" for i in range(29)],
                                    *[
                                        f"{data.ctrl[bridge.body_actuator_ids[i]]:.9f}"
                                        for i in range(29)
                                    ],
                                    *[f"{v:.9f}" for v in bridge.body_q()],
                                    *[f"{v:.9f}" for v in bridge.body_dq()],
                                    f"{time.time():.9f}",
                                ]
                            )
                if row is not None:
                    writer.writerow(row)
                step += 1

                if data.qpos[2] < 0.2:
                    fall_warning_count += 1
                    print(f"Warning: Robot has fallen, height: {data.qpos[2]:.3f} m")

                now = time.perf_counter()
                if now - last_status >= 1.0:
                    print(
                        f"[unitree_mujoco] sim_t={data.time:.2f}s root_z={data.qpos[2]:.3f} "
                        f"cmd_received={bridge.received_cmd} precontrol_hold={int(holding)} "
                        f"support_active={int(support_active)} "
                        f"fall_warnings={fall_warning_count}"
                    )
                    last_status = now
                    f.flush()
                    if cmd_file is not None:
                        cmd_file.flush()

                if args.duration > 0 and now - start_wall >= args.duration:
                    stop_event.set()

                if args.step_sleep_mode == "cumulative":
                    target_wall = sync_wall + (float(data.time) - sync_sim) / max(args.time_scale, 1e-6)
                    sleep_s = target_wall - time.perf_counter()
                else:
                    sleep_s = args.simulate_dt / max(args.time_scale, 1e-6) - (time.perf_counter() - step_start)
                if sleep_s > 0:
                    time.sleep(sleep_s)
    finally:
        if cmd_file is not None:
            cmd_file.close()

    print("Unitree MuJoCo G1 bridge stopped.")
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"run_unitree_mujoco_logged.py failed: {exc}", file=sys.stderr)
        raise
