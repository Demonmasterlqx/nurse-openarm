<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 遥操作约定

## 数据流、接管与退出

启动顺序为 bringup（默认带 IK）→ `scripts/run.sh <v1|v2> webxr`。WebXR 每 2 ms 输出平滑目标 `[x,y,z,qw,qx,qy,qz,gripper]`。`vr-ros2-pub` 在收到每个目标时立即发布 `EndEffectorTarget`，用当前 ROS 时间盖戳，坐标系为 `vr_arm_origin`，位置单位 m。动态 TF 以最高 90 Hz 批量发布，各侧 target TF 随该侧 controller 采样。

- **接管**。`/vr/enable` 为 `true` 时允许接管。空闲时 IK 不发手臂或夹爪指令。收到 URDF、完整的双臂测量和两侧新鲜目标后，以右八轴、左八轴的实测值重新初始化 IK，再开始积分。首个有效解从同侧实测七轴起步，最多允许一个 2 ms 周期的位移。
- **跟踪**。500 Hz 定时器每轮使用两侧最后的目标解一次 IK。某侧丢失时继续保持该侧最后的末端目标，另一侧正常跟踪。WebXR 在缺少手柄、扳机或头部参考时暂停对应手的目标，连续 0.2 s 没有新帧也会暂停。目标新鲜度按 IK 收到消息时的单调时钟判定。
- **输出**。每侧发一条零时间戳单点 `JointTrajectory` 到 JTC 的 `joint_trajectory` 话题。位置步长上限为 `velocity_limits × min(实际间隔, 10 ms)`，速度为限幅后位置的有限差分。`time_from_start` 默认 10 ms。IK 无解时跳过该 tick。夹爪参考直接发送到 `/{side}_gripper_controller/reference`。
- **暂停和恢复**。桥启动时发布 `/vr/enable=true`，并订阅该话题。右手 **B** 的上升沿将当前值取反。桥结束或脚本目标收到 Ctrl+C、SIGTERM 时发布 `false`。禁用后即使持续收到目标，IK 也保持空闲。跟踪中禁用或双侧目标均超过 `target_timeout`（默认 0.1 s）时，两臂各发一次最后参考位置和七轴零速度。JTC 持续 active，可执行 MoveIt action。
- **跟踪状态**。桥在 `/vr/status` 发布 `waiting`，收到 WebXR 的 `ready` 后发布 `ready`。双手目标最近 0.1 s 都更新过时进入 `tracking`。跟踪后任一侧超时进入 `lost`，双手恢复后重新进入 `tracking`，结束时发布 `ended`。该状态只反映输入新鲜度，暂停 IK 期间仍会更新。手柄原始输入和 QoS 见[VR 话题表](../../docs/OPERATION.zh-CN.md#vr-话题)。

`src/openarm_vr_ik/config/{v1,v2}.yaml` 选择模型和求解参数。v1 使用包内 `models/openarm_v1_bimanual.xml`，v2 使用 `openarm_mujoco` 的默认模型。`velocity_limits` 默认取 `ARM_JOINT_VELOCITY_LIMITS_RAD_S`（rad/s），`ik_open_angle` 的幅值分别为 0.044 m 和 π/4 rad。

## 夹爪单位与模型坐标

v1 dataflow 选择 `parallel_link`，扳机从释放到按到底时，两侧滑动关节均由 `0.044 m` 线性变为 `0 m`。v2 保留 `pinch_gripper` 的角度标定，右侧由 `−45°` 到 `+10°`，左侧由 `+45°` 到 `−10°`。IK 透传第八项。设 `s` 为带符号的 IK 全开位置，`e` 为当前 URDF 的全开位置，IK 节点发送 `e × clip(qpos[7] / s, 0, 1)`，同步反馈时使用 `s × clip(实测位置 / e, 0, 1)`。

| 当前 ROS preset | 左 `finger_joint1` 闭 → 开 | 右 `finger_joint1` 闭 → 开 | OpenArmHW 命令约定 |
| --- | --- | --- | --- |
| v1 `parallel_link` | `0 → 0.044 m` | `0 → 0.044 m` | 平移量按行程换算为电机角 |
| v2 `pinch_gripper` | `0 → +0.7854 rad` | `0 → −0.7854 rad` | 旋转关节角直接交给电机 |

硬件的转换由 `ee_type` 选择。IK 节点从两侧主动关节各自的 URDF 限位确定 `e`，同步与命令使用同一对端点。[OpenArmHW 换算实现](../../src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp)

默认 v1 MJCF 在双肩中点设置 `arm_origin`，相对 `openarm_body_link0` 为 `(0, 0, 0.697) m`，坐标轴平行。两侧控制点与 MIT 使用的 `openarm_{side}_hand` 原点和朝向重合。WebXR 用 `targetRaySpace` 的 `−Z` 表示指向。v1 的 TCP 沿 hand 的 `+Z`，v2 夹爪则朝工具的 `−Z`。v1 在 WebXR 目标端绕工具本地 X 轴补偿 180°。手柄中立时，hand 的 `+X` 朝上、开合轴 `+Y` 朝右、`+Z` 朝前，与双臂 `joint4 = +90°`、其余关节为零时的腕部姿态一致。脚本目标直接用 hand 的 FK。每侧 200 组随机构型中，v1 最大平移误差为 `0.000084 mm`，最大姿态误差为 `0.000004°`。v2 保留原有约 1 mm 的肩座差异。[模型生成脚本](../scripts/build_v1_mjcf.py) · [一致性测试](../tests/test_model_consistency.py)
