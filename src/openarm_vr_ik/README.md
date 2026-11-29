<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 VR 逆运动学

`ik_node` 运行节点 `/openarm_vr_ik`，用 mink 和 MuJoCo 将双手末端目标转换为七轴轨迹和夹爪开度。可选的 `/scripted_target` 从实测姿态出发，在 XY 平面画半径 8 mm、周期 6 s 的圆，同时开合夹爪。

```text
WebXR → vr-ros2-pub ─┐
                     ├→ /vr/{input_source}/{side}/target → openarm_vr_ik
scripted_target ─────┘                                      ├→ JTC → MIT → 手臂
/robot_description、/joint_states → 两个节点                 └→ 夹爪控制器
```

## 节点与话题

`input_source` 选择 `webxr`（默认）或 `scripted`。IK 只订阅所选源的目标和启停话题。`{side}` 取 `left` 或 `right`。QoS 均为 KEEP_LAST，数字表示队列深度，锁存的状态见表，其余为 VOLATILE。

| 话题 | ROS 消息 | 发布 → 订阅 | QoS |
| --- | --- | --- | --- |
| `/vr/{input_source}/{side}/target` | `openarm_control_msgs/EndEffectorTarget` | VR 桥或脚本 → IK，位姿相对 `vr_arm_origin`，位置单位 m | BEST_EFFORT 1 |
| `/vr/enable_request` | `std_msgs/Bool` | 外部操作员 → IK，全局绝对使能或暂停 | RELIABLE 1 |
| `/vr/{input_source}/enable_request` | `std_msgs/Bool` | 当前源 → IK，绝对启停，源退出时发送 `false` | RELIABLE 10 |
| `/vr/webxr/toggle` | `std_msgs/Empty` | B 每次上升沿 → IK，按执行器处理顺序切换 | RELIABLE 10 |
| `/vr/enable`、`/vr/active` | `std_msgs/Bool` | IK → 脚本或监视端，分别为实际使能和实际接管状态 | RELIABLE 1，TRANSIENT_LOCAL |
| `/{side}_mit_controller/control_mode` | `std_msgs/String` | 两侧 MIT → IK，均为 `impedance` 才允许接管 | RELIABLE 1，TRANSIENT_LOCAL |
| `/{side}_joint_trajectory_controller/controller_state` | `control_msgs/JointTrajectoryControllerState` | JTC → IK，全局接管的七轴参考起点 | BEST_EFFORT 1（订阅） |
| `/{side}_gripper_controller/controller_state` | `control_msgs/DynamicJointState` | 夹爪控制器 → IK，停车时取最近有效开度 | BEST_EFFORT 1（订阅） |
| `/joint_states` | `sensor_msgs/JointState` | 状态广播器 → IK 和脚本，含每侧七轴和主动指关节 | BEST_EFFORT 1（订阅） |
| `/robot_description` | `std_msgs/String` | 状态发布器 → IK 和脚本，提供两臂七轴位置限位及夹爪全开端点 | RELIABLE 1，TRANSIENT_LOCAL（订阅） |
| `/{side}_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | IK → JTC，单点七轴位置 | RELIABLE 1（发布） |
| `/{side}_gripper_controller/reference` | `std_msgs/Float64` | IK → 夹爪控制器，主动指关节位置 | RELIABLE 1（发布） |

## 接管、跟踪与退出

bringup 在 `home:=true` 时预留 `bringup` 租约，回零成功后启动 IK。IK 默认暂停。接管需要两侧 JTC active、MIT active 且链式、控制律为 `impedance`、新鲜的关节测量和 JTC 参考、双手有效目标及 `vr` 租约。Jazzy 的锁存 `/controller_manager/activity` 通知生命周期变化，`/controller_manager/list_controllers` 每 0.5 s 核实链式状态，结果最多使用 1 s。

- `header.frame_id` 为 `vr_arm_origin`。IK 按 `header.stamp` 的采样年龄核验目标，拒绝零戳、未来戳、过期戳和无效位姿。WebXR 使用头显与控制主机共同的 Unix 时间基准，设备须校时。平滑重发沿用原戳。
- 首次接管从实测同步求解器，从 JTC 当前参考限速输出。单手失联时保持最后发送的七轴参考和最近实测开度。该侧恢复时用实测重同步求解器，从保持参考限步衔接。
- 主动暂停、控制链变化、双手失联、反馈或有效输出超时、SIGINT/SIGTERM 均在有效租期内先停两臂两爪，再 release。夹爪使用完整关节帧和夹爪控制器两者中更新的有效测量。到达本地期限、续租被拒或 token 改变后立即停止写入。网关在 release、到期和重启时停车，停车期间拒绝申请。`/vr/active=false` 只表示 IK 已退出跟踪。下一持有者须获自己的租约。
- VR 依赖硬件默认 `feedback_timeout_action=stop`。`warn` 下 `/joint_states` 的整帧时间戳可能掩盖某一轴的旧采样，IK 无法据此判定逐轴新鲜度。
- 每侧首步采用 `1 / tick_hz`，后续位置步长受实际输出间隔、轨迹到达时间和 10 ms 上限约束。JTC 对只含位置的点在一个定时器周期内作线性插值，并在到达端点后保持零速度。
- 夹爪从所选 MJCF 和实际 URDF 的主动指关节分别读取带符号全开端点，按开度比例互换。零表示闭合。v1 两侧全开均为 0.044 m，v2 左侧为 +π/4 rad、右侧为 −π/4 rad。

## 模型与参数

`arm` 选择 [v1.yaml](config/v1.yaml) 或 [v2.yaml](config/v2.yaml)。v2 的模型和坐标系沿用 `openarm_control` 默认值。两版在初始化求解器前均从 `/robot_description` 读取双臂各七轴的位置上下限，应用到 MuJoCo 关节与位置执行器。

| 参数 | v1 | v2 | 含义 |
| --- | --- | --- | --- |
| `xml` | 包内 `models/openarm_v1_bimanual.xml` | `openarm_mujoco/v2/cell.xml` | MuJoCo 模型 |
| `frame_right` / `frame_left` | `right_ee_control_point` / `left_ee_control_point` | 同 v1 | 右 / 左末端控制点 |
| `origin_frame` | `arm_origin` | 同 v1 | 目标位姿的参考系 |
| `keyframe` | `home` | 同 v1 | 模型初始关键帧 |
| `mode` | `bimanual` | 同 v1 | 双臂求解 |
| `tick_hz` | 100 Hz | 同 v1 | IK 和脚本的定时器频率。求解步长和 JTC 点的 `time_from_start` 均为 `1 / tick_hz` |
| `max_iters` | 1 | 同 v1 | 每次求解的迭代上限 |
| `damping` | 0.1 | 同 v1 | 求解器全局正则化系数 |
| `posture_cost` | 0.0 | 同 v1 | 姿态任务权重，0 为关闭 |
| `lm_damping` | 0.01 | 同 v1 | 各任务的 LM 阻尼 |
| `limit_velocity` | `true` | 同 v1 | 启用求解器的关节位置和速度限制 |
| `enabled` | `false` | 同 v1 | 初始使能，运行时通过 `/vr/enable_request` 切换 |
| `target_timeout` | 0.1 s | 同 v1 | 从该侧最后一次有效跟踪采样计时 |
| `feedback_timeout` | 0.1 s | 同 v1 | 自最近完整、有效关节帧的采样时间起计时 |
| `solve_timeout` | 0.1 s | 同 v1 | 从接管或最近有效输出计时，达到期限即丢弃当拍解并停车 |
| `velocity_limits` | `[2, 2, 3.14, 3.14, 6.3, 6.3, 6.3]` | 同 v1 | 输出限幅，单位 rad/s，默认取自 `openarm_control` |

100 ms 是接受目标、测量和解的期限。单线程求解期间定时器及订阅回调会延后。首轮 N250 假硬件曾记录单次求解墙钟 125.221 ms、线程 CPU 10.739 ms。

## 启动

按[安装文档](../../docs/SETUP.zh-CN.md)准备 `vr_teleop/.venv` 并构建工作区。每个 ROS 终端从仓库根目录执行 `source setup.bash`，安装的两个可执行文件会直接使用该虚拟环境。`ros2 run openarm_vr_ik ik_node` 使用节点自身的默认参数，下列 launch 会加载对应臂型的 YAML。

```bash
# 脚本验收，在回零后启动选择 scripted 的 IK
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true input_source:=scripted

# 在第二个终端给上述假硬件发布画圆目标
ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1 ik:=false scripted:=true
```

脚本在空闲期间发布实测位姿，收到 `/vr/active=true` 后以新测量重新确定圆心及夹爪相位。另开终端请求使能，脚本退出时自动请求暂停。

```bash
ros2 topic pub --once /vr/enable_request std_msgs/msg/Bool '{data: true}'
```

独立调试时可在 bringup 命令末尾加 `vr_ik:=false`，然后单独启动 IK。`arm` 可选 `v1`（默认）或 `v2`，`ik` 默认为 `true`，`scripted` 默认为 `false`，同一 launch 中 `scripted:=true` 会同时选择脚本源。独立启动应在回零成功之后。

```bash
ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1
```
