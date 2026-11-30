<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 遥操作约定

## 数据流、接管与退出

启动顺序为 bringup（默认带 IK）→ `scripts/run.sh <v1|v2> webxr`。WebXR 每 10 ms 取最新一帧，把原始位姿、手柄输入和双手平滑目标 `[x,y,z,qw,qx,qy,qz,gripper]` 合为一条 dora 消息。两拍之间收到的按键变化按顺序转发。`vr-ros2-pub` 在收到每个目标时立即发布 `EndEffectorTarget`，坐标系为 `vr_arm_origin`，位置单位 m。主机每秒在 WebRTC 控制通道发送一次 Unix 时间。头显记录收到它的本地单调时刻，用帧与该时刻的差换算采样戳。首次同步前或连续 3 s 未收到时钟时暂停生成手部目标。同步消息的传输、帧传输、平滑和转发延迟都计入目标年龄。动态 TF 以最高 90 Hz 批量发布，各侧 target TF 随该侧 controller 采样。

- **接管**。启动时 IK 锁存 `/vr/enable=false`。右手 **B** 每次上升沿发 `/vr/webxr/toggle`。IK 按到达执行器的顺序切换。两侧 JTC active、MIT 链式且均为阻抗模式、关节反馈与双手目标均新鲜时，IK 从实测位置开始跟踪。`/vr/active` 表示 IK 实际接管状态。IK 通过 `input_source` 订阅唯一源的目标和启停请求，外部 `/vr/enable_request` 保留全局绝对语义。
- **跟踪与停车**。WebXR 对缺少手柄、扳机或头部参考的一侧暂停目标，连续 0.2 s 无新帧也会暂停。平滑重发保留原采样时间。单手超时保持该侧最后的七轴参考和实测夹爪，恢复时重新同步求解器。双手超时、模式变化、反馈失效、持续无解或请求暂停时，IK 向两臂和两爪发送最后的保持点并停止发布。
- **输出**。每侧 JTC 接收零起始戳的七轴位置点，在一个 IK 周期内线性插值（默认 10 ms），到达后保持。夹爪使用独立的位置参考。参数与服务见 [IK 节点说明](../../src/openarm_vr_ik/README.md)。
- **跟踪状态**。桥在 `/vr/status` 发布 `waiting`，收到 WebXR 的 `ready` 后发布 `ready`。双手目标最近 0.1 s 都更新过时进入 `tracking`。跟踪后任一侧超时进入 `lost`，双手恢复后重新进入 `tracking`，结束时发布 `ended`。桥遇到 dora 输入流错误会记录原因并结束会话，轮询超时继续等待。该状态只反映输入新鲜度，暂停 IK 期间仍会更新。手柄原始输入和 QoS 见[VR 话题表](../../docs/OPERATION.zh-CN.md#vr-话题)。

`src/openarm_vr_ik/config/{v1,v2}.yaml` 选择模型和求解参数。v1 使用包内 `models/openarm_v1_bimanual.xml`，v2 使用 `openarm_mujoco` 的默认模型。`velocity_limits` 默认取 `ARM_JOINT_VELOCITY_LIMITS_RAD_S`（rad/s）。

## 夹爪单位与模型坐标

v1 dataflow 选择 `parallel_link`，扳机从释放到按到底时，两侧滑动关节均由 `0.044 m` 线性变为 `0 m`。v2 保留 `pinch_gripper` 的角度标定，右侧由 `−45°` 到 `+10°`，左侧由 `+45°` 到 `−10°`。IK 透传第八项。设 `s` 为带符号的 IK 全开位置，`e` 为当前 URDF 的全开位置，IK 节点发送 `e × clip(qpos[7] / s, 0, 1)`，同步反馈时使用 `s × clip(实测位置 / e, 0, 1)`。

| 当前 ROS preset | 左 `finger_joint1` 闭 → 开 | 右 `finger_joint1` 闭 → 开 | OpenArmHW 命令约定 |
| --- | --- | --- | --- |
| v1 `parallel_link` | `0 → 0.044 m` | `0 → 0.044 m` | 平移量按行程换算为电机角 |
| v2 `pinch_gripper` | `0 → +0.7854 rad` | `0 → −0.7854 rad` | 旋转关节角直接交给电机 |

硬件的转换由 `ee_type` 选择。IK 节点从两侧主动关节各自的 URDF 限位确定 `e`，同步与命令使用同一对端点。[OpenArmHW 换算实现](../../src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp)

默认 v1 MJCF 在双肩中点设置 `arm_origin`，相对 `openarm_body_link0` 为 `(0, 0, 0.697) m`，坐标轴平行。两侧控制点与 MIT 使用的 `openarm_{side}_hand` 原点和朝向重合。WebXR 用 `targetRaySpace` 的 `−Z` 表示指向。v1 的 TCP 沿 hand 的 `+Z`，v2 夹爪则朝工具的 `−Z`。v1 在 WebXR 目标端绕工具本地 X 轴补偿 180°。手柄中立时，hand 的 `+X` 朝上、开合轴 `+Y` 朝右、`+Z` 朝前，与双臂 `joint4 = +90°`、其余关节为零时的腕部姿态一致。脚本目标直接用 hand 的 FK。每侧 200 组随机构型中，v1 最大平移误差为 `0.000084 mm`，最大姿态误差为 `0.000004°`。v2 保留原有约 1 mm 的肩座差异。[模型生成脚本](../scripts/build_v1_mjcf.py) · [一致性测试](../tests/test_model_consistency.py)
