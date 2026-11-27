<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 VR 逆运动学

`ik_node` 运行节点 `/openarm_vr_ik`，用 mink 和 MuJoCo 将双手末端目标转换为七轴轨迹和夹爪开度。可选的 `/scripted_target` 从实测姿态出发，在 XY 平面画半径 8 mm、周期 6 s 的圆，同时开合夹爪。

```text
WebXR → vr-ros2-pub ─┐
                     ├→ /vr/{side}/target、/vr/enable → openarm_vr_ik
scripted_target ─────┘                                      ├→ JTC → MIT → 手臂
/robot_description、/joint_states → 两个节点                 └→ 夹爪控制器
```

## 节点与话题

`{side}` 取 `left` 或 `right`。QoS 均为 KEEP_LAST，数字表示队列深度，`/vr/enable` 和 `/robot_description` 为 TRANSIENT_LOCAL，其余为 VOLATILE。

| 话题 | ROS 消息 | 发布 → 订阅 | QoS |
| --- | --- | --- | --- |
| `/vr/{side}/target` | `openarm_control_msgs/EndEffectorTarget` | VR 桥或脚本 → IK，位姿相对 `vr_arm_origin`，位置单位 m | BEST_EFFORT 1 |
| `/vr/enable` | `std_msgs/Bool` | VR 桥、脚本或外部发布者 → IK，控制接管和停止 | RELIABLE 1，TRANSIENT_LOCAL |
| `/joint_states` | `sensor_msgs/JointState` | 状态广播器 → IK 和脚本，含每侧七轴和主动指关节 | BEST_EFFORT 1（订阅） |
| `/robot_description` | `std_msgs/String` | 状态发布器 → IK 和脚本，提供两侧夹爪限位 | RELIABLE 1，TRANSIENT_LOCAL（订阅） |
| `/{side}_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | IK → JTC，单点七轴位置与速度 | RELIABLE 1（发布） |
| `/{side}_gripper_controller/reference` | `std_msgs/Float64` | IK → 夹爪控制器，主动指关节位置 | RELIABLE 1（发布） |

## 接管、跟踪与退出

- **IDLE → ACTIVE**。使能且空闲时等待接管。收到 URDF、完整关节反馈，且双手各有一条新鲜目标后，用最新实测位置（含夹爪）调用一次 `sync`。新鲜度按本机单调时钟自接收起算。
- **ACTIVE**。只要一侧在 `target_timeout` 内更新，就继续解双臂 IK。超时的一侧沿用最后的位姿和夹爪目标。接管后 IK 开环积分，实测关节仅供下次接管使用。无解的周期跳过发布。
- **ACTIVE → IDLE**。双手均超时或收到 `/vr/enable=false` 时，给每侧 JTC 各发一次最后的参考位置和七轴零速度，清除目标，停止发布。两侧 JTC 保持 active，MoveIt 可继续执行轨迹。禁用期间仍接收目标，收到 `true` 后才能再次接管。仅因超时回到 IDLE 时，双手目标恢复即可接管。

`limit_reference` 从上次发布的位置计算七轴增量。首个有效解从实测位置出发，取 `dt = 1 / tick_hz`。之后 `dt` 为两次有效输出的实际间隔。各轴位移限于 `±velocity_limits[i] × min(dt, 0.01 s)`，输出速度为限幅后的位移除以实际使用的 `dt`。

目标消息的 `gripper` 与 IK 模型使用相同单位，0 表示闭合。取 URDF 中 `openarm_{side}_finger_joint1` 的 `lower`、`upper` 中绝对值较大者为全开端点 `e`，并令 `s = copysign(ik_open_angle, e)`。发给夹爪的参考为 `e × clip(IK 开度 / s, 0, 1)`，接管时反向换算为 `s × clip(实测位置 / e, 0, 1)`。v1 两侧全开均为 0.044 m，v2 左侧为 +π/4 rad、右侧为 −π/4 rad。

## 模型与参数

`arm` 选择 [v1.yaml](config/v1.yaml) 或 [v2.yaml](config/v2.yaml)。v2 的模型和坐标系沿用 `openarm_control` 默认值。

| 参数 | v1 | v2 | 含义 |
| --- | --- | --- | --- |
| `xml` | 包内 `models/openarm_v1_bimanual.xml` | `openarm_mujoco/v2/cell.xml` | MuJoCo 模型 |
| `frame_right` / `frame_left` | `right_ee_control_point` / `left_ee_control_point` | 同 v1 | 右 / 左末端控制点 |
| `origin_frame` | `arm_origin` | 同 v1 | 目标位姿的参考系 |
| `keyframe` | `home` | 同 v1 | 模型初始关键帧 |
| `ik_open_angle` | 0.044 m | π/4 rad | IK 夹爪全开幅值 |
| `mode` | `bimanual` | 同 v1 | 双臂求解 |
| `tick_hz` | 500 Hz | 同 v1 | IK 和脚本目标的定时器频率 |
| `max_iters` | 1 | 同 v1 | 每次求解的迭代上限 |
| `damping` | 0.1 | 同 v1 | 求解器全局正则化系数 |
| `posture_cost` | 0.0 | 同 v1 | 姿态任务权重，0 为关闭 |
| `lm_damping` | 0.01 | 同 v1 | 各任务的 LM 阻尼 |
| `limit_velocity` | `true` | 同 v1 | 启用求解器的关节位置和速度限制 |
| `enabled` | `true` | 同 v1 | 只读的启动使能值，运行中由 `/vr/enable` 切换 |
| `target_timeout` | 0.1 s | 同 v1 | 单侧目标的新鲜度期限 |
| `time_from_start` | 0.01 s | 同 v1 | JTC 单点轨迹的到达时间 |
| `velocity_limits` | `[2, 2, 3.14, 3.14, 6.3, 6.3, 6.3]` | 同 v1 | 输出限幅，单位 rad/s，默认取自 `openarm_control` |

## 启动

按[安装文档](../../docs/SETUP.zh-CN.md)准备 `vr_teleop/.venv` 并构建工作区。每个 ROS 终端从仓库根目录执行 `source setup.bash`，安装的两个可执行文件会直接使用该虚拟环境。`ros2 run openarm_vr_ik ik_node` 使用节点自身的默认参数，下列 launch 会加载对应臂型的 YAML。

```bash
# 常规入口，双臂和 MoveIt bringup 都默认启动与 arm_type 匹配的 IK
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true

# 在第二个终端给上述假硬件发布画圆目标
ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1 ik:=false scripted:=true
```

脚本目标依赖 IK 的启动使能值，在 Ctrl+C 或 SIGTERM 时发布 `/vr/enable=false`。同一 IK 进程中再次运行脚本时，可通过 `/vr/enable` 重新启用。

独立调试时可在 bringup 命令末尾加 `vr_ik:=false`，然后单独启动 IK。`arm` 可选 `v1`（默认）或 `v2`，`ik` 默认为 `true`，`scripted` 默认为 `false`。

```bash
ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1
```
