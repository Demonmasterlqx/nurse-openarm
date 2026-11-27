<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 遥操作约定

## 数据流、接管与退出

- `dataflows/v1/webxr.yaml` 在 2 ms 定时 tick 上工作。每侧目标为 `[x,y,z,qw,qx,qy,qz,gripper]`，位置单位 m。默认 IK 使用 `vr_teleop/models/openarm_v1_bimanual.xml`，该模型由 v1 双臂 URDF 生成，控制点为 `openarm_{left,right}_hand`。开启 `--limit-velocity`，每次双臂求解使用一个 QP 子步。连续信号队列深度为 1，500 Hz 为定时器频率，实际求解和发布频率受主机负载影响。v2 的遥操作和脚本位于 `dataflows/v2/`。
- 桥接通过 bringup 安装的 Python 模块复用 CLI 的 `switch_mode()`。一次 `STRICT`、`activate_asap` 请求切换控制器。接管后订阅 `/robot_description` 和 `/joint_states`，每个 tick 调用 `rclpy.spin_once(timeout_sec=0)`。目标源和 IK 均就绪、夹爪限位和完整测量均已收到后，桥接在该 tick 仅发送一次 `position`（右八轴、左八轴），从下一 tick 起才允许目标源发布位姿。IK 从这份测量起步，随后逐步积分自身构型。这样在负载导致关节滞后时，MIT 的位置参考可以继续沿目标运动，PD 控制器可以根据累积的位置误差产生恢复力矩。
- `JointTrajectoryPoint.positions` 是桥接限幅后的七轴参考。`velocities` 是这些参考按单调时钟计算的有限差分，`accelerations` 留空。首帧从同侧测量位置起步，最多允许 2 ms 的位移。后续每帧逐轴最多移动 `v_max × min(实际间隔, 10 ms)`，输入暂停不会积累下一步可用位移。
- 上游的死人开关取决于是否收到有效的手柄位姿、扳机数据和头部参考。扳机值为零表示有效的开爪命令。缺任一项时 WebXR 暂停发布该手，连续 0.2 s 无新帧也会暂停。上游双臂 IK 每轮等待两侧新目标，丢一手时双臂可能一起保持。桥接在一侧 IK 输出中断 0.1 s 后将该侧参考速度置零并保持最后的位置，夹爪保持最后的开度。浏览器断开后，HTTPS 托管模式可继续等待重连。[上游节点](../third_party/dora-openarm-webxr/src/dora_openarm_webxr/main.py)
- **B**、`dora run` 的 Ctrl+C、bridge 的 SIGINT、上游输入关闭都走退出清理并切回 trajectory。重新激活的 JTC 从实测状态开始。该恢复需要桥接进程及 ROS 管理器仍能执行服务调用。进程被 SIGKILL 或管理器失联后，应核对控制器列表，按当前状态恢复 trajectory。

桥接启动参数如下。v1 默认 `ik_open_angle:=0.044`，v2 dataflow 显式传入 `--ros-args -p ik_open_angle:=0.7853981633974483`。其它参数可在 dataflow 的 `id: ros2-bridge` 下覆盖。IK 的 `--limit-velocity` 独立生效。

| 参数 | 单位及默认值 | 作用 |
| --- | --- | --- |
| `velocity_limits` | rad/s，`[2, 2, 3.14, 3.14, 6.3, 6.3, 6.3]` | 七轴正速度上限，两臂共用，默认读取 IK 库常量 |
| `ik_open_angle` | v1 为 `0.044 m`，v2 为 `π/4 rad` | IK 全开位置的绝对值。符号取自本侧 URDF 全开端点 |

## 夹爪单位与模型坐标

v1 dataflow 选择 `parallel_link`，扳机从释放到按到底时，两侧滑动关节均由 `0.044 m` 线性变为 `0 m`。v2 保留 `pinch_gripper` 的角度标定，右侧由 `−45°` 到 `+10°`，左侧由 `+45°` 到 `−10°`。IK 透传第八项。设 `s` 为带符号的 IK 全开位置，`e` 为当前 URDF 的全开位置，桥接发送 `e × clip(qpos[7] / s, 0, 1)`，同步反馈时使用 `s × clip(实测位置 / e, 0, 1)`。

| 当前 ROS preset | 左 `finger_joint1` 闭 → 开 | 右 `finger_joint1` 闭 → 开 | OpenArmHW 命令约定 |
| --- | --- | --- | --- |
| v1 `parallel_link` | `0 → 0.044 m` | `0 → 0.044 m` | 平移量按行程换算为电机角 |
| v2 `pinch_gripper` | `0 → +0.7854 rad` | `0 → −0.7854 rad` | 旋转关节角直接交给电机 |

硬件的转换由 `ee_type` 选择。桥接从两侧主动关节各自的 URDF 限位确定 `e`，同步与命令使用同一对端点。[OpenArmHW 换算实现](../../src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp)

默认 v1 MJCF 在双肩中点设置 `arm_origin`，相对 `openarm_body_link0` 为 `(0, 0, 0.697) m`，坐标轴平行。两侧控制点与 MIT 使用的 `openarm_{side}_hand` 原点和朝向重合。WebXR 用 `targetRaySpace` 的 `−Z` 表示指向。v1 的 TCP 沿 hand 的 `+Z`，v2 夹爪则朝工具的 `−Z`。v1 在 WebXR 目标端绕工具本地 X 轴补偿 180°。手柄中立时，hand 的 `+X` 朝上、开合轴 `+Y` 朝右、`+Z` 朝前，与双臂 `joint4 = +90°`、其余关节为零时的腕部姿态一致。脚本目标直接用 hand 的 FK。每侧 200 组随机构型中，v1 最大平移误差为 `0.000084 mm`，最大姿态误差为 `0.000004°`。v2 保留原有约 1 mm 的肩座差异。[模型生成脚本](../scripts/build_v1_mjcf.py) · [一致性测试](../tests/test_model_consistency.py)
