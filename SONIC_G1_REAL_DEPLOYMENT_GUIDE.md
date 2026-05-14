# SONIC G1 PC2 / Jetson Orin 实机部署指南

本文说明如何把当前 SONIC Sim2Sim 验证路径迁移到 Unitree G1 PC2
Jetson Orin 实机部署。当前 Sim2Sim 已经使用 stock
`g1_deploy_onnx_ref` 通过 Unitree DDS 收发低层消息；迁移到实机时，
不要搬运 MuJoCo wrapper，只保留 deploy binary 直接连接 G1 的 DDS
低层通道。

## 1. 架构差异

Sim2Sim 当前链路：

```text
g1_deploy_onnx_ref
  -> rt/lowcmd
  -> Python MuJoCo verification bridge
  -> fake rt/lowstate / rt/secondary_imu
  -> g1_deploy_onnx_ref
```

实机链路：

```text
g1_deploy_onnx_ref
  -> real rt/lowcmd
  -> G1 low-level controller
  -> real rt/lowstate / rt/secondary_imu
  -> g1_deploy_onnx_ref
```

关键点：

- 实机不要启动 `verification/scripts/run_unitree_mujoco_logged.py`、
  `gear_sonic/scripts/run_sim_loop.py` 或任何 support/release helper。
- 实机不要传 `--disable-crc-check`；CRC 必须保持开启。
- `g1_deploy_onnx_ref` 会订阅 `rt/lowstate`、`rt/secondary_imu`，
  发布 `rt/lowcmd`，并在初始化时尝试释放 Unitree motion service mode。
- 手部 Dex3 命令也会通过 Unitree DDS 发布到 `rt/dex3/...` topic；
  初次实机建议用 `--max-close-ratio 0.2` 限制闭合幅度。

## 2. 前置条件

硬件和系统：

- G1 PC2 / Jetson Orin 可 SSH 登录。
- PC2 已连接 G1 低层控制网，通常有 `192.168.123.x` 网卡。
- JetPack 6.x。项目文档要求 G1 onboard Orin 使用 JetPack 6。
- TensorRT 10.7 for Jetson / G1 onboard Orin，并设置：

```bash
export TensorRT_ROOT=$HOME/TensorRT
```

仓库和模型：

```bash
cd /workspace/run-sonic/GR00T-WholeBodyControl-main
git lfs pull
test -f gear_sonic_deploy/policy/release/model_decoder.onnx
test -f gear_sonic_deploy/policy/release/model_encoder.onnx
test -f gear_sonic_deploy/planner/target_vel/V2/planner_sonic.onnx
```

现场安全：

- 只在开阔场地、有人看护、可物理急停的条件下运行。
- 初次只做站立初始化、CONTROL 进入、慢速 planner smoke test。
- 不要直接上当前仍失败的 generated dance motion，例如
  `dance_phony` / `dance_readyforit` 变体。

## 3. 推荐 Docker 运行方式

项目已有 Jetson-aware Docker launcher，会使用 host network、挂载
TensorRT、CUDA toolkit 和 Jetson GPU device。DDS 发现需要 host network。

在 PC2 host 上：

```bash
ssh -tt unitree@<g1-pc2-ip>

export TensorRT_ROOT=$HOME/TensorRT
cd /workspace/run-sonic/GR00T-WholeBodyControl-main/gear_sonic_deploy
./docker/run-ros2-dev.sh
```

进入容器后：

```bash
source scripts/setup_env.sh
just build
ip -4 addr | grep 192.168.123
```

记录真实机器人网卡名，例如 `eth0`、`enP8p1s0`、`eno1`。第一次实机
建议显式传网卡名，不依赖 `deploy.sh real` 的自动 fallback。

## 4. SSH stdin 键盘控制

适合第一次 bring-up，因为所有控制都能从 SSH TTY 直接输入。必须使用
`ssh -tt`，并保持 Docker `-it`。

容器内运行：

```bash
cd /workspace/g1_deploy
source scripts/setup_env.sh

target/release/g1_deploy_onnx_ref <robot_iface> \
  policy/release/model_decoder.onnx \
  reference/example/ \
  --obs-config policy/release/observation_config.yaml \
  --encoder-file policy/release/model_encoder.onnx \
  --planner-file planner/target_vel/V2/planner_sonic.onnx \
  --input-type keyboard \
  --output-type zmq \
  --enable-csv-logs \
  --logs-dir logs/real_keyboard_smoke \
  --max-close-ratio 0.2
```

也可以通过 wrapper：

```bash
bash deploy.sh --input-type keyboard real
```

键盘顺序：

1. 等待 `Init Done`。此时 robot 已从当前实测姿态插值到 policy
   `default_angles`，程序处于 `WAIT_FOR_CONTROL`。
2. 按 `]` 进入 `CONTROL`。终端应出现 CONTROL transition 和后续
   `Loop timing`。
3. 初次不要按 `T` 播放大动作。先按 `ENTER` 进入 planner，再按 `1`
   选择 slow walk。
4. 短按 `W` 做很小的前进 smoke test；需要停下可按 `R` / `` ` `` /
   `~` 清 movement momentum。
5. 急停并退出按 `O`。

常用键：

```text
]       start control
O       emergency stop and exit
ENTER   toggle planner mode
W/A/S/D planner movement
1/2/3   slow walk / walk / run in locomotion set
9/0     decrease / increase speed in planner mode
F       print motor temperature report
T       play current reference motion
R       restart reference motion, or planner momentum stop in planner mode
```

## 5. Unitree 手柄控制

手柄输入来自 G1 `LowState.wireless_remote`，不是容器本地
`/dev/input`，因此 Docker 通常不需要额外挂 joystick device。适合现场
操作，但第一次仍建议先用 keyboard smoke test。

运行：

```bash
cd /workspace/g1_deploy
source scripts/setup_env.sh

target/release/g1_deploy_onnx_ref <robot_iface> \
  policy/release/model_decoder.onnx \
  reference/example/ \
  --obs-config policy/release/observation_config.yaml \
  --encoder-file policy/release/model_encoder.onnx \
  --planner-file planner/target_vel/V2/planner_sonic.onnx \
  --input-type gamepad \
  --output-type zmq \
  --enable-csv-logs \
  --logs-dir logs/real_gamepad_smoke \
  --max-close-ratio 0.2
```

或：

```bash
bash deploy.sh --input-type gamepad real
```

手柄基础流程：

1. 等待 `Init Done`。
2. 按 `Start` 进入 CONTROL。
3. 按 `F1` 切 planner mode。
4. 左摇杆控制移动方向，右摇杆控制朝向。
5. `L1` / `R1` 切 locomotion mode。
6. `B` 停 planner 动量 / 回 idle。
7. `Select` 急停并退出。

## 6. 推荐 bring-up 阶段

### 阶段 A：只验证通信和初始化

目标：

- 程序能收到 real `LowState`。
- CRC 无错误。
- 能打印 G1 type。
- 能完成 `Init Done`。

不要按 `]` 前释放任何外部保护；实机没有 Sim2Sim 的 support release
步骤，但现场仍应确保机器人物理状态可控。

### 阶段 B：进入 CONTROL 但不大幅移动

按 `]` 或手柄 `Start` 后确认：

- 有 `Loop timing - LowState age: ... IMU age: ...`。
- `LowState age` 和 `IMU age` 没有持续大幅增长。
- 没有 motor error、temperature warning、CRC error。
- `Obs 2 Motor Command` 在毫秒级，而不是持续超过 20 ms。

### 阶段 C：慢速 planner smoke test

优先使用 slow walk。只做短促输入，观察：

- 是否能保持站立。
- 是否出现脚步明显发散、上身异常甩动、关节打限位。
- 电机温度和 motorstate 是否正常。

### 阶段 D：参考 motion 测试

只使用已通过 Sim2Sim 的 motion，例如 macarena releaseproof 路径中对应的
known-good motion。不要直接播放未验证或 Sim2Sim 中仍失败的 generated
motions。

## 7. 日志和复盘

建议每次实机 run 都加：

```bash
--enable-csv-logs \
--logs-dir logs/<run_name> \
--target-motion-logfile logs/<run_name>/target_motion.csv \
--planner-motion-logfile logs/<run_name>/planner_motion.csv \
--policy-input-logfile logs/<run_name>/policy_input.csv
```

实机后检查：

```bash
ls logs/<run_name>
head logs/<run_name>/q.csv
head logs/<run_name>/dq.csv
head logs/<run_name>/action.csv
```

可视化 debug ZMQ 输出：

```bash
python visualize_motion.py --realtime_debug_url tcp://<g1-pc2-ip>:5557
```

默认 debug output 是 `tcp://*:5557`，topic 为 `g1_debug`。

## 8. 常见问题

### 一直等待 LowState

检查：

```bash
ip -4 addr
```

确认传入的是 G1 低层网络接口，通常 IP 为 `192.168.123.x`。Docker 必须是
`--network host`。

### CRC error

实机不要用 `--disable-crc-check`。如果仍有 CRC error，优先怀疑 DDS topic
类型/SDK 版本/网络接口选错，而不是策略本身。

### `Init Done` 后按键无效

SSH 必须 `ssh -tt`，Docker 必须 interactive。若用了 `deploy.sh`，确认
输入焦点在 deploy 终端。

### planner 输出异常

确认 TensorRT 版本。项目文档要求 Jetson / G1 onboard Orin 使用
TensorRT 10.7；不匹配版本可能导致 planner 输出错误。

### 手柄没有反应

手柄数据来自 `LowState.wireless_remote`。先确认 `LowState` 正常、G1
原生手柄已和机器人连接；容器本地 `/dev/input` 不是关键路径。

## 9. 不要迁移到实机的 Sim2Sim 组件

以下只属于验证基建，不应在实机运行：

- `verification/scripts/run_unitree_mujoco_logged.py`
- `verification/scripts/run_motion_sequence.py`
- `verification/scripts/run_velocity_sequence.py`
- `verification/scripts/release_unitree_support.sh`
- `verification/scripts/run_verified_sonic_sim2sim.sh`
- MuJoCo support height、root pin、release file、support_active 相关逻辑
- `--publish-every` / `--log-every` / `--cmd-log-every` fastbridge 参数

实机部署只需要 `gear_sonic_deploy` 中的 C++ deploy、模型、reference
motions、planner 和 Unitree DDS 网络。

