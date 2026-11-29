<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 MIT 控制链启动包

在工作区根目录加载环境，按用途选一个入口。两个入口都启动 `robot_state_publisher`、1 kHz 的 `controller_manager` 和对应臂型的 [VR IK](../openarm_vr_ik/README.md)。

```bash
cd /home/minipc/openarm
source setup.bash

# 启动 JTC → MIT 控制链和 VR IK
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=true
```

```bash
# 同时启动 move_group 和带 MotionPlanning 面板的 RViz
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py use_fake_hardware:=false arm_type:=v1.0

# 无显示器时，例如使用 v1 模型
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py \
  arm_type:=v1.0 use_fake_hardware:=true rviz:=false
```

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `arm_type` | `v1.0` | 选 `v1.0` 或 `v2.0`。也接受 `v10`、`v1_0`、`v20`、`v2_0` 以及带 `openarm_` 前缀的写法 |
| `use_fake_hardware` | `true` | 两侧均使用 `mock_components/GenericSystem` |
| `left_can_interface`、`right_can_interface` | `can1`、`can0` | 左右臂 CAN 接口名 |
| `can_fd` | `true` | 传给描述包的 CAN FD 开关 |
| `feedback_timeout_ms` | `20` | 硬件逐轴反馈超时时间（正整数，ms），检查包括夹爪 |
| `missing_motor_warning_cycles` | `100` | 故障持续时的日志间隔，按每侧硬件 `read()` 次数计算。缺电机按关节报 `WARN`，缺 CAN 口按接口报 `ERROR`。1 kHz 下默认约 100 ms |
| `feedback_timeout_action` | `stop` | 周期反馈超时时，`warn` 告警并继续用该轴最后一次反馈控制。`stop` 停用该侧整臂，电机失能后手臂会变软 |
| `control_mode` | `impedance` | 两侧 MIT 的初始控制律，可选 `gravity` 进入拖动示教；两侧 JTC 均按常规激活 |
| `vr_ik` | `true` | 启动 `openarm_vr_ik`，等待双手目标 |
| `input_source` | `webxr` | 常驻 IK 的输入源，画圆验收使用 `scripted` |
| `rviz` | 控制入口 `false`，MoveIt 入口 `true` | 控制入口使用双臂显示配置，MoveIt 入口使用对应版本的规划面板 |

## 真机使能与失能

启动时双臂失能，只激活 `joint_state_broadcaster`。控制管理器配置好两侧 MIT、手臂 JTC 和夹爪控制器后，MoveIt 和 VR IK 即可启动。即使所有电机离线或 CAN 口缺失，硬件组件也保持 `ACTIVE`。CAN 口消失或变为 `DOWN` 时，该侧停止运动输出，失能结果为 `unconfirmed`。端口恢复后驱动自动重连、请求失能并重新采样，须再次显式使能才能运动。`/joint_states` 只包含已取得位置测量的关节。启动时不发送回零轨迹或夹爪闭合目标。

在另一个已加载工作区环境的终端操作。失能后电机失去主动支撑，先承托手臂。

```bash
ros2 run openarm_mit_bringup openarm_enable enable
ros2 control list_controllers --chained-interfaces
# 结束操作并承托双臂后
ros2 run openarm_mit_bringup openarm_enable disable
```

公共话题 `/openarm/enable` 使用 `std_msgs/msg/Bool`，`true` 使能，`false` 失能。驱动只接受在线时的新命令。每侧独立校验全部配置轴（含夹爪）的新鲜反馈，使能首帧保持实测姿态。收到该侧电机使能确认后，`drive_controllers` 激活该侧三个运动控制器。失能会停止该侧运动控制器，再次使能从新的实测位置接管。默认 `stop` 下运行中缺轴会使该侧失能，补接后需重新请求使能。

CLI 分别打印左右侧的电机回报。只有本次请求在两侧都获确认才返回 0。`rejected`、`unconfirmed` 或 `no acknowledgement` 返回 1，另一侧可能已经执行成功。状态话题为 `/openarm/left/drive_state` 和 `/openarm/right/drive_state`（`openarm_control_msgs/msg/DriveState`）。CLI 返回后可用上面的 `list_controllers` 确认运动控制器已就绪。假硬件直接激活七个控制器。

需要主动回零时，在双侧运动控制器激活后执行 `ros2 run openarm_mit_bringup openarm_home`。它通过两侧 JTC 同步回零，再依次闭合左右夹爪，不检查路径碰撞。

## 轨迹从 MoveIt 到关节的路径

| MoveIt 规划组 | 控制器 | 命令目标 |
| --- | --- | --- |
| `left_arm` | `left_joint_trajectory_controller` | `left_mit_controller` 的七轴位置、速度、加速度参考 |
| `right_arm` | `right_joint_trajectory_controller` | `right_mit_controller` 的七轴位置、速度、加速度参考 |
| `left_gripper` | `left_gripper_controller` | `openarm_left_finger_joint1` 的 position、kp、kd |
| `right_gripper` | `right_gripper_controller` | `openarm_right_finger_joint1` 的 position、kp、kd |

两臂使用 `~/follow_joint_trajectory`（`FollowJointTrajectory`）。两侧夹爪使用 `~/gripper_cmd`（`GripperCommand`），MoveIt 从规划轨迹最后一点取主动关节位置。`parallel: false` 与 `command_joint` 指定单关节，`max_effort: 0.0` 使用控制器的误差上限。[夹爪参数与调力](../openarm_gripper_controller/README.md)

手臂 JTC 做样条插值，MIT 在每个控制周期写入位置、速度、前馈力矩和 kp/kd。管理器按 URDF 限制最终命令。控制律和直接话题用法见[控制器说明](../openarm_mit_controller/README.md)。

上游 `openarm_bimanual_moveit_config/demo.launch.py` 使用 100 Hz 的直接位置控制，MoveIt 侧把夹爪配置为 `GripperCommand`，实际启动的夹爪 JTC 提供 `FollowJointTrajectory`。本入口从本包加载四个 action 的映射。SRDF、运动学、关节限位、Pilz 笛卡尔限位和 RViz 配置取自上游对应版本，规划管线沿用 OMPL。[本包的执行配置](config/moveit_controllers.yaml)

两个入口通过 `openarm_description/urdf/openarm.urdf.xacro` 和 `v1/default_bimanual` 或 `v2/default_bimanual` 生成模型。MoveIt 入口只展开一次，再将同一份 XML 提供给 `move_group` 和控制链。Jazzy 的管理器从 `robot_state_publisher` 发布的 `/robot_description` 取得硬件模型。v1 继续使用 `openarm_{left,right}_hand` 作为 MIT 动力学链末端。

执行时间上限为规划时长的 `1.2` 倍加 `0.5 s`。额外的 20% 随轨迹时长增长，固定余量覆盖短轨迹的 action 通信及完成通知。执行前允许的关节起点偏差为 `0.01`，旋转关节对应 10 mrad，v1 平移夹爪对应 10 mm。这样能容纳小幅测量差异，同时拦截起点明显不符的轨迹。

## 调试用 MIT 直发

仅在调试或标定时使用下列命令。先停止正在执行的轨迹以及 VR 输出。

```bash
ros2 run openarm_mit_bringup openarm_debug_route direct
ros2 control list_controllers --chained-interfaces
ros2 run openarm_mit_bringup openarm_debug_route chained
```

`openarm_debug_route direct` 用一次 `STRICT` 请求停用两个 JTC，使 MIT 接收 `/{side}_mit_controller/reference`。`chained` 重新激活两个 JTC。夹爪控制器持续工作。上线的 VR、护理、回零和 MoveIt 都使用链式配置。


### 拖动示教与恢复阻抗

`ros2 run openarm_mit_bringup openarm_mode gravity` 和 `openarm_mode impedance` 分别调用左右 MIT 的 `~/set_control_mode` 服务，JTC 保持当前状态。可用 `ros2 topic echo /left_mit_controller/control_mode --qos-durability transient_local --once` 读取已生效的模式。

从 gravity 恢复 impedance 前先停止其他参考发布者。CLI 确认两侧服务就绪，读取实测位置，向链式 JTC 发送带关节名的零速保持点并等待其回报该参考；非链式时 MIT 在恢复阻抗的控制周期锁存实测参考。两侧服务返回后分别核对实际控制律。


## v1 摩擦标定

启动 `openarm_friction.launch.py`，真机执行 `openarm_enable enable` 并确认控制器 active，再执行 `openarm_debug_route direct`。标定要求两侧 MIT 为独立模式，参考话题仅允许标定程序自身发布。该入口关闭 VR。标定夹爪时加 `grippers:=left` 或 `grippers:=right`（两侧均测用 `both`）；选定夹爪在载入时使用零 `friction_breakaway`，MIT 参数保持当前值。结束后按常规入口重启以恢复夹爪补偿。手臂关节标定期间临时关闭同侧 MIT 的两项摩擦 scale，退出时恢复并回读核实。保护触发后以新鲜实测保持当前位置，等待操作员处置。

## 假硬件验证

以下命令在工作区根目录执行。`smoke_drive_enable.py` 在独立网络命名空间内创建两条 vcan，运行真实硬件插件，验证缺轴、冷启动缺口、运行中端口 `DOWN/UP` 与同名重建、使能回执和实测位置接管，需要 Linux 的 vcan 和用户命名空间支持。其余两个脚本启动并关闭假硬件节点。MoveIt 测试通过 `/move_action` 依次执行左臂关节目标、由 FK 构造的右臂位姿目标和左夹爪目标，并从 `/joint_states` 与左 MIT 状态核对实际运动。

```bash
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
colcon test --base-paths src --packages-select openarm_mit_controller openarm_gripper_controller --return-code-on-test-failure
colcon test-result --test-result-base build/openarm_mit_controller --verbose

set -o pipefail
log_dir="$PWD/processing/mit_moveit"
export ROS_LOG_DIR="$log_dir/ros"
mkdir -p "$ROS_LOG_DIR"
tests="$(ros2 pkg prefix --share openarm_mit_bringup)/test"
/usr/bin/python3 -u "$tests/smoke_drive_enable.py"
/usr/bin/python3 -u "$tests/smoke_moveit.py" --arm-type v1.0 2>&1 | tee "$log_dir/moveit-v1.log"
/usr/bin/python3 -u "$tests/smoke_moveit.py" --arm-type v2.0 2>&1 | tee "$log_dir/moveit-v2.log"
/usr/bin/python3 -u "$tests/smoke_fake_hardware.py" --arm-type v1.0 2>&1 | tee "$log_dir/control-v1.log"
/usr/bin/python3 -u "$tests/smoke_fake_hardware.py" --arm-type v2.0 2>&1 | tee "$log_dir/control-v2.log"
```
