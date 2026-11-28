<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 VR 逆运动学

`ik_node` 运行节点 `/openarm_vr_ik`，用 mink 和 MuJoCo 将双手末端目标转换为七轴轨迹和夹爪开度。可选的 `/scripted_target` 从实测姿态出发，在 XY 平面画半径 8 mm、周期 6 s 的圆，同时开合夹爪。

```text
WebXR → vr-ros2-pub ─┐
                     ├→ /vr/{side}/target → openarm_vr_ik
scripted_target ─────┘                                      ├→ JTC → MIT → 手臂
/robot_description、/joint_states → 两个节点                 └→ 夹爪控制器
```

## 节点与话题

`{side}` 取 `left` 或 `right`。QoS 均为 KEEP_LAST，数字表示队列深度，锁存的状态见表，其余为 VOLATILE。

| 话题 | ROS 消息 | 发布 → 订阅 | QoS |
| --- | --- | --- | --- |
| `/vr/{side}/target` | `openarm_control_msgs/EndEffectorTarget` | VR 桥或脚本 → IK，位姿相对 `vr_arm_origin`，位置单位 m | BEST_EFFORT 1 |
| `/vr/enable_request` | `std_msgs/Bool` | VR 桥、脚本或外部发布者 → IK，请求使能或暂停 | RELIABLE 1 |
| `/vr/enable`、`/vr/active` | `std_msgs/Bool` | IK → 桥、脚本或监视端，分别为实际使能和实际接管状态 | RELIABLE 1，TRANSIENT_LOCAL |
| `/{side}_mit_controller/control_mode` | `std_msgs/String` | 两侧 MIT → IK，均为 `impedance` 才允许接管 | RELIABLE 1，TRANSIENT_LOCAL |
| `/joint_states` | `sensor_msgs/JointState` | 状态广播器 → IK 和脚本，含每侧七轴和主动指关节 | BEST_EFFORT 1（订阅） |
| `/robot_description` | `std_msgs/String` | 状态发布器 → IK 和脚本，提供两侧夹爪限位 | RELIABLE 1，TRANSIENT_LOCAL（订阅） |
| `/{side}_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | IK → JTC，单点七轴位置 | RELIABLE 1（发布） |
| `/{side}_gripper_controller/reference` | `std_msgs/Float64` | IK → 夹爪控制器，主动指关节位置 | RELIABLE 1（发布） |

## 接管、跟踪与退出

默认启动为暂停。接管需要两侧 MIT 均为 `impedance`、完整且新鲜的关节测量、两侧有效目标，并由 `openarm_command_gateway` 的 `/openarm/control/acquire` 授予 `vr` 租约。回到阻抗模式后等待新的测量。VR 使用返回的 token 续租和调用 `/openarm/control/release`。网关缺席或拒绝申请时保持空闲。

- 目标位置单位 m，`header.frame_id` 必须为 `vr_arm_origin`。无效数值或退化四元数不刷新接收时刻。每次全局或单手接管都从当前测量起步。WebXR 和脚本共享目标话题，一次只运行一个源。
- 单手目标超时，锁存该侧实测七轴及夹爪开度，另一侧继续。暂停、离开阻抗模式、双手失联、反馈失效或持续无解时，仍持租的 IK 发送最后的七轴参考和最近有效测量的夹爪开度，随后释放租约。失租立即停止写指令。
- 每侧首步采用 `1 / tick_hz`，后续位置步长受实际输出间隔、轨迹到达时间和 10 ms 上限约束。JTC 对只含位置的点在一个定时器周期内作线性插值，并在到达端点后保持零速度。
- 夹爪从所选 MJCF 和实际 URDF 的主动指关节分别读取带符号全开端点，按开度比例互换。零表示闭合。v1 两侧全开均为 0.044 m，v2 左侧为 +π/4 rad、右侧为 −π/4 rad。

## 模型与参数

`arm` 选择 [v1.yaml](config/v1.yaml) 或 [v2.yaml](config/v2.yaml)。v2 的模型和坐标系沿用 `openarm_control` 默认值。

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
| `target_timeout` | 0.1 s | 同 v1 | 自该侧最后一次收到有效目标起计时 |
| `feedback_timeout` | 0.1 s | 同 v1 | 自最近完整、有效关节帧的采样时间起计时 |
| `solve_timeout` | 0.1 s | 同 v1 | 从接管或最近一次有效解起，连续无解达到此期限即停车 |
| `velocity_limits` | `[2, 2, 3.14, 3.14, 6.3, 6.3, 6.3]` | 同 v1 | 输出限幅，单位 rad/s，默认取自 `openarm_control` |

N250 假硬件画圆时，双臂求解耗时 P95 为 6.8 ms（v1）和 7.1 ms（v2）。100 Hz 的 10 ms 周期为同一执行器中的订阅和续租留出时间。`joint_state_broadcaster` 跟随 1 kHz 控制器循环，WebXR 和脚本的名义目标周期分别为 2 ms、10 ms。实测 100 Hz 时，关节反馈回调间隔 P99 为 21 ms，两侧目标均低于 42 ms。反馈和目标期限各取 100 ms，覆盖上述调度抖动。求解期限允许约十个周期连续无解。

## 启动

按[安装文档](../../docs/SETUP.zh-CN.md)准备 `vr_teleop/.venv` 并构建工作区。每个 ROS 终端从仓库根目录执行 `source setup.bash`，安装的两个可执行文件会直接使用该虚拟环境。`ros2 run openarm_vr_ik ik_node` 使用节点自身的默认参数，下列 launch 会加载对应臂型的 YAML。

```bash
# 常规入口，双臂和 MoveIt bringup 都默认启动与 arm_type 匹配的 IK
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true

# 在第二个终端给上述假硬件发布画圆目标
ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1 ik:=false scripted:=true
```

脚本在空闲期间发布实测位姿，收到 `/vr/active=true` 后以新测量重新确定圆心及夹爪相位。另开终端请求使能，脚本退出时自动请求暂停。

```bash
ros2 topic pub --once /vr/enable_request std_msgs/msg/Bool '{data: true}'
```

独立调试时可在 bringup 命令末尾加 `vr_ik:=false`，然后单独启动 IK。`arm` 可选 `v1`（默认）或 `v2`，`ik` 默认为 `true`，`scripted` 默认为 `false`。

```bash
ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1
```
