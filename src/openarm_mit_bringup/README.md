<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 MIT 控制链启动包

在工作区根目录加载环境，按用途选一个入口。两个入口都会启动 `robot_state_publisher`、一个 1 kHz 的 `controller_manager` 和七个 active 控制器，其中两侧夹爪始终 active。两个入口也默认启动对应臂型的 [VR IK](../openarm_vr_ik/README.md)。

```bash
cd /home/minipc/openarm
source setup.bash

# 启动控制链和 IK，供 FollowJointTrajectory 客户端或直接 reference 调试使用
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
| `home` | `true` | 七个控制器激活后持 `bringup` 租约回零。`false` 跳过 |
| `feedback_timeout_ms` | `20` | 硬件逐轴反馈超时时间（正整数，ms），检查包括夹爪 |
| `feedback_timeout_action` | `stop` | 周期反馈超时时，`warn` 告警并继续用该轴最后一次反馈控制。`stop` 停用该侧整臂，电机失能后手臂会变软 |
| `control_mode` | `impedance` | 两侧 MIT 的初始控制律，可选 `gravity` 进入拖动示教；两侧 JTC 均按常规激活 |
| `vr_ik` | `true` | 启动 `openarm_vr_ik`，等待双手目标 |
| `rviz` | 控制入口 `false`，MoveIt 入口 `true` | 控制入口使用双臂显示配置，MoveIt 入口使用对应版本的规划面板 |

硬件激活时须收到本侧全部电机的新反馈，首拍保持实测姿态。默认启动回零时，双臂在阻抗模式下从实测关节位置同步起步。回零程序不检查路径碰撞，也不要求手臂或夹爪静止。两侧 JTC 执行起止速度为零的五次样条，按最大位移和 0.35 rad/s 峰值计算共同的轨迹时长，至少 2 s。手臂轨迹使用 JTC 默认容差。两侧 action 都返回后，回零程序先给左夹爪发送零开度目标，收到结果后再发送右侧目标。JTC 因容差中止或夹爪报告堵转时，流程照常继续。等待结果超时或丢失租约时，回零失败。请求 `gravity` 时回零后切换。看到 `Startup homing complete` 后再发送运动命令。左右 CAN 接口名必须不同。管理器按 URDF 限制最终硬件命令。

## 轨迹从 MoveIt 到关节的路径

| MoveIt 规划组 | 控制器 | 命令目标 |
| --- | --- | --- |
| `left_arm` | `left_joint_trajectory_controller` | `left_mit_controller` 的七轴位置、速度、加速度参考 |
| `right_arm` | `right_joint_trajectory_controller` | `right_mit_controller` 的七轴位置、速度、加速度参考 |
| `left_gripper` | `left_gripper_controller` | `openarm_left_finger_joint1` 的 position、kp、kd |
| `right_gripper` | `right_gripper_controller` | `openarm_right_finger_joint1` 的 position、kp、kd |

两臂使用 `~/follow_joint_trajectory`（`FollowJointTrajectory`）。两侧夹爪使用 `~/gripper_cmd`（`GripperCommand`），MoveIt 从规划轨迹最后一点取主动关节位置。`parallel: false` 与 `command_joint` 指定单关节，`max_effort: 0.0` 使用控制器的误差上限。[夹爪参数与调力](../openarm_gripper_controller/README.md)

真机两侧硬件初始为 `INACTIVE`。管理器开始周期查询后，`activate_hardware` 在 2 s 内重试未就绪侧，两侧均激活才启动 spawner。假硬件直接启动 spawner。单个 spawner 依次激活关节状态广播器、两侧 MIT、两侧手臂 JTC 和夹爪。手臂 JTC 做样条插值，MIT 控制器在每个控制周期写入位置、速度、前馈力矩和 kp/kd。控制律和直接话题用法见[控制器说明](../openarm_mit_controller/README.md)。

上游 `openarm_bimanual_moveit_config/demo.launch.py` 使用 100 Hz 的直接位置控制，MoveIt 侧把夹爪配置为 `GripperCommand`，实际启动的夹爪 JTC 提供 `FollowJointTrajectory`。本入口从本包加载四个 action 的映射。SRDF、运动学、关节限位、Pilz 笛卡尔限位和 RViz 配置取自上游对应版本，规划管线沿用 OMPL。[本包的执行配置](config/moveit_controllers.yaml)

两个入口通过 `openarm_description/urdf/openarm.urdf.xacro` 和 `v1/default_bimanual` 或 `v2/default_bimanual` 生成模型。MoveIt 入口只展开一次，再将同一份 XML 提供给 `move_group` 和控制链。Jazzy 的管理器从 `robot_state_publisher` 发布的 `/robot_description` 取得硬件模型。v1 继续使用 `openarm_{left,right}_hand` 作为 MIT 动力学链末端。

执行时间上限为规划时长的 `1.2` 倍加 `0.5 s`。额外的 20% 随轨迹时长增长，固定余量覆盖短轨迹的 action 通信及完成通知。执行前允许的关节起点偏差为 `0.01`，旋转关节对应 10 mrad，v1 平移夹爪对应 10 mm。这样能容纳小幅测量差异，同时拦截起点明显不符的轨迹。

## 切换轨迹与遥操作模式

两个 launch 默认使用 trajectory。待 spawner 完成后，执行以下命令切换双臂。

```bash
ros2 run openarm_mit_bringup openarm_mode teleop
ros2 control list_controllers --chained-interfaces
ros2 run openarm_mit_bringup openarm_mode trajectory
```

`openarm_mode` 向 `/controller_manager/switch_controller` 发送一次 `STRICT`、`activate_asap` 请求。进入 teleop 时停用两个手臂 JTC，使两侧 MIT 接收 `/{side}_mit_controller/reference`。切回时重新激活两个手臂 JTC。两侧夹爪始终接收 `gripper_cmd` 和 `/{side}_gripper_controller/reference`（`std_msgs/msg/Float64`），后到的有效输入生效。两侧已处于目标模式时直接成功；两侧 JTC 状态不一致时报告各侧状态。WebXR 和脚本目标都使用 trajectory 模式，IK 接管和退出期间两侧 JTC 保持 active。[遥操作说明](../../vr_teleop/README.md)

MIT 双臂和 MoveIt 入口都启动 `command_gateway`，即使设置了 `vr_ik:=false`。VR 接管双手前和 `care_motion_server` 执行动作前，都向 Gateway 申请双臂与夹爪的独占租约。护理动作持权时 VR 保持空闲，VR 持权时动作请求返回 `NOT_OWNER`。

### 拖动示教与恢复阻抗

`ros2 run openarm_mit_bringup openarm_mode gravity` 和 `openarm_mode impedance` 分别调用左右 MIT 的 `~/set_control_mode` 服务，JTC 保持当前状态。可用 `ros2 topic echo /left_mit_controller/control_mode --qos-durability transient_local --once` 读取已生效的模式。

从 gravity 恢复 impedance 前先停止其他参考发布者。CLI 确认两侧服务就绪，读取实测位置，向链式 JTC 发送带关节名的零速保持点并等待其回报该参考；非链式时 MIT 在恢复阻抗的控制周期锁存实测参考。两侧服务返回后分别核对实际控制律。

网关启动、租约释放和租约过期都进入 `parking`。网关按 `/controller_manager/activity` 逐侧选择保持路径。JTC active 时按新鲜参考与实测的最大轴差及 `parking_speed`（默认 0.5 rad/s）设置保持时长。JTC inactive 时向活动 MIT 发送七轴实测位置及零速度、零加速度。网关保持双爪实测开度并取消两侧 JTC action。启动隔离 5 s 后再次停车，覆盖旧持有者在本地期限前提交的最后一条命令。等保持段和两侧撤销应答完成后才授予新租约。正常交接等待保持点时长加 0.3 s，反馈超出 120 ms 时继续等待。新申请使用空 token；续租和释放须匹配当前 token。直接 MoveIt 执行绕过租约。

## v1 摩擦标定

标定要求 `teleop` 且网关空闲。切至 `teleop` 后等 `/openarm/control/owner` 的 `parking=false` 且 owner 为空再开始标定。专用入口为 `openarm_friction.launch.py`。该入口关闭 VR。标定夹爪时加 `grippers:=left` 或 `grippers:=right`（两侧均测用 `both`）；选定夹爪在载入时使用零 `friction_breakaway`，MIT 参数保持当前值。结束后按常规入口重启以恢复夹爪补偿。手臂关节标定期间临时关闭同侧 MIT 的两项摩擦 scale，退出时恢复并回读核实。保护触发后以新鲜实测保持当前位置，等待操作员处置。

## 假硬件验证

以下命令在工作区根目录执行。两个脚本自行隔离测试、启动并关闭假硬件节点。MoveIt 测试通过 `/move_action` 依次执行左臂关节目标、由 FK 构造的右臂位姿目标和左夹爪目标，并从 `/joint_states` 与左 MIT 状态核对实际运动。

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
/usr/bin/python3 -u "$tests/smoke_moveit.py" --arm-type v1.0 2>&1 | tee "$log_dir/moveit-v1.log"
/usr/bin/python3 -u "$tests/smoke_moveit.py" --arm-type v2.0 2>&1 | tee "$log_dir/moveit-v2.log"
/usr/bin/python3 -u "$tests/smoke_fake_hardware.py" --arm-type v1.0 2>&1 | tee "$log_dir/control-v1.log"
/usr/bin/python3 -u "$tests/smoke_fake_hardware.py" --arm-type v2.0 2>&1 | tee "$log_dir/control-v2.log"
```
