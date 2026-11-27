<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 MIT 前馈控制工作区

在 [OpenArm](https://github.com/enactic) 官方 `OpenArmHW` 硬件接口之上，用 ros2_control 实现带前馈的完整 MIT 控制。上层接入 MoveIt 轨迹执行，以及基于 Quest 2 + WebXR 的双臂遥操作。控制主机运行 PREEMPT_RT 内核，`controller_manager` 以 1 kHz 运行。

本仓库根目录既是 git 仓库，也是 colcon 工作区（ROS 2 Jazzy，Ubuntu 24.04）。

## 架构

```mermaid
flowchart TB
    moveit[MoveIt move_group] -->|FollowJointTrajectory| jtc[左/右 JTC<br/>样条插值]
    quest[Quest 2 WebXR] --> dora[dora: webxr → IK → ros2 桥接]
    dora -->|~/reference| mit
    jtc -->|链式参考接口<br/>position / velocity / acceleration| mit[左/右 openarm_mit_controller<br/>重力 · 摩擦 · 科氏 · 惯量前馈 + 阻抗]
    moveit -->|GripperCommand| grip[左/右独立夹爪控制器]
    dora -->|Float64 reference| grip
    mit -->|q_d, q̇_d, τ_ff, kp, kd| hw[OpenArmHW]
    grip -->|position, kp, kd| hw
    hw --> can[openarm_can] --> motor[达妙电机 MIT 模式]
```

在 impedance 模式下，每个关节的输出力矩为

```
τ = kp·(q_d − q) + kd·(q̇_d − q̇) + τ_ff
τ_ff = clamp( g(q)·s_g + C(q,q̇)·s_c + f(q̇)·s_f + s_s·Fs·tanh((q_d−q)/es) + diag(M(q))·q̈_d·s_m , ±τ_max )
```

动力学复用 `openarm_teleop` 的 KDL `Dynamics` 类。速度摩擦模型和系数来自 teleop 的 follower 配置。

`openarm_mode` 可选择参考来源或 MIT 控制律。`trajectory` 与 `teleop` 通过一次 STRICT 请求切换两侧 JTC。`gravity` 与 `impedance` 分别向两侧 MIT 发送服务请求。

| 模式 | 双臂 | 双夹爪 |
| --- | --- | --- |
| `trajectory`（默认） | JTC → MIT 链式参考接口，供 MoveIt 使用 | 常驻控制器接收 `~/gripper_cmd` |
| `teleop` | MIT 直接订阅 `/{side}_mit_controller/reference` | 同一控制器接收 `~/reference` |
| `impedance`（默认控制律） | 跟踪当前选定的参考，启用阻抗及各项前馈 | 沿用当前输入 |
| `gravity`（拖动示教） | kp=0，小阻尼，仅重力和速度摩擦前馈 | 沿用当前输入 |

切回 impedance 会恢复 JTC 旧保持点或 `~/reference` 最后值。拖动后应先对齐参考，遥操作期间不要切到 gravity。[切换步骤](src/openarm_mit_bringup/README.md#拖动示教与恢复阻抗)

## 目录

| 路径 | 内容 |
| --- | --- |
| `src/openarm_mit_controller/` | MIT 前馈控制器插件，可链式。[说明](src/openarm_mit_controller/README.md) |
| `src/openarm_control_msgs/` | MIT 控制律切换服务 `SetControlMode` |
| `src/openarm_gripper_controller/` | 单关节夹爪 action、流式参考、限速与力限钳位。[说明](src/openarm_gripper_controller/README.md) |
| `src/openarm_mit_bringup/` | 控制器配置、launch（纯控制链 / MoveIt）、`openarm_mode` 模式切换、假硬件冒烟测试。[说明](src/openarm_mit_bringup/README.md) |
| `src/openarm_ros2/` | 子模块：官方 OpenArmHW 等，增加了 `kp`/`kd` 命令接口 |
| `src/openarm_description/` | 子模块：URDF/xacro，在 ros2_control 中声明 `kp`/`kd` 接口 |
| `src/openarm_mit_controller/third_party/openarm_teleop/` | 子模块：`Dynamics` 类，补丁改为预分配缓冲区，实时回路内零分配 |
| `vr_teleop/` | Quest 2 WebXR 遥操作（uv 环境 + dora 数据流 + ROS 2 桥接），不是 colcon 包。[说明](vr_teleop/README.md) |
| `vr_teleop/third_party/dora-openarm-webxr/` | 子模块：官方 WebXR / IK dora 节点 |
| `docs/` | [ROS 2 环境](docs/ROS2_SETUP.zh-CN.md) · [控制框架](docs/CONTROL_FRAMEWORK.zh-CN.md) · [实时内核](docs/RT_KERNEL.zh-CN.md) |
| `setup.bash` | 加载 Jazzy 和本工作区 |

`build/`、`install/`、`log/`、`setup_logs/`、`processing/`（任务说明与验证记录）不纳入版本控制。

## 构建

```bash
git clone --recurse-submodules <本仓库> openarm && cd openarm
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
colcon test --base-paths src --packages-select openarm_mit_controller openarm_gripper_controller openarm_mit_bringup
```

必须显式指定 `/usr/bin/python3`：本机 `~/.local` 下另有 Python 3.12，CMake 可能选中它而缺少 `catkin_pkg`。遥操作环境另需运行 `vr_teleop/scripts/setup_venv.sh`。

## 快速开始（假硬件）

在每个终端选择同一个假硬件域。

```bash
export ROS_DOMAIN_ID=197 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# 控制链：1 kHz controller_manager + 双臂 MIT + JTC + 夹爪
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true

# 控制链 + MoveIt + RViz
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py arm_type:=v1.0 use_fake_hardware:=true

# 切换模式
ros2 run openarm_mit_bringup openarm_mode teleop
ros2 run openarm_mit_bringup openarm_mode trajectory
```

默认使用 `arm_type:=v1.0`。无头显时运行 `vr_teleop/scripts/run.sh v1 scripted --stop-after 28s` 验证脚本画圆。使用 `arm_type:=v2.0` 的控制链时将脚本参数 `v1` 换为 `v2`。[Quest 2 启动说明](vr_teleop/README.md)

## 实时性

- 内核为 `6.18.65-rt-openarm`（主线 PREEMPT_RT，HZ=1000），GRUB 默认引导；`minipc` 属于 `realtime` 组（rtprio 98，memlock unlimited）。
- `ros2_control_node` 以 SCHED_FIFO 50 运行并锁页；空载 cyclictest 最大延迟 35 µs。
- MIT 控制器的 `on_activate` 和 `update` 已由 `test_realtime_allocations` 验证为零堆分配，覆盖两种控制律和切换拍。
- 本次 v1、v2 假硬件上，控制链冒烟和脚本遥操作均各记录 1 次 overrun，MoveIt 冒烟均为 0 次。既往 60 s 满载测试见 [RT_KERNEL](docs/RT_KERNEL.zh-CN.md)。

## 当前状态与上真机注意事项

此前 v1 真机已通过 MIT 保持、单关节运动、MoveIt 执行和脚本遥操作。去除逐拍 `refresh_all()` 后，每路 CAN 约 8k 帧/s。此次变更已用假硬件验证。真机使用 `can_left` 和 `can_right`，先单臂低增益复测。

1. 激活会自动回零，先为两侧手臂留足空间。七轴和夹爪都需返回有效首帧，才能以实测位置安全开始 2 s 回零。运行中任一轴反馈中断超过 20 ms 时，默认 `feedback_timeout_action:=warn` 逐轴告警，控制器继续使用该轴的过期反馈。设为 `stop` 会停用该侧整臂，电机失能后手臂会变软。
2. 在相同的 1 kHz 负载下记录读耗时、overrun 和各轴回复率。
3. 标定重力比例、拖动阻尼、右臂 joint2 静摩擦与 v1 夹爪的到位及堵转力矩。科氏和惯量默认关闭。
4. Quest 2 头显仍待低速实测。按 B 键退出遥操作并交还 JTC。

## 子模块分支

四个子模块带本地补丁，分支均为 `doctor-openarm`，提交只保存在本机，推送前需要先 fork，再修改 `.gitmodules` 的 URL：

| 子模块 | 分支 | 改动 |
| --- | --- | --- |
| `src/openarm_ros2` | `doctor-openarm` | 臂和夹爪增益接口、逐轴反馈超时、从实测位置回零 |
| `src/openarm_description` | `doctor-openarm` | OpenArmHW 与对应假硬件的臂、夹爪关节均声明 `kp`/`kd` |
| `.../third_party/openarm_teleop` | `doctor-openarm` | `Dynamics` 复用预分配的 KDL 缓冲区 |
| `vr_teleop/third_party/dora-openarm-webxr` | `doctor-openarm` | v1 末端执行器、Quest Pro 手柄型号 |

