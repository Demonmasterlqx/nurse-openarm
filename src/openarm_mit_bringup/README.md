<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# OpenArm 双臂 MIT 控制链启动包

在工作区根目录加载环境，按用途选一个入口。两个入口都会启动 `robot_state_publisher`、一个 1 kHz 的 `controller_manager` 和七个 active 控制器，其中两侧夹爪始终 active。

```bash
cd /home/minipc/openarm
source setup.bash

# 只启动控制链，供 FollowJointTrajectory 客户端或直接 reference 调试使用
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=true
```

```bash
# 同时启动 move_group 和带 MotionPlanning 面板的 RViz
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py use_fake_hardware:=true

# 无显示器时，例如使用 v1 模型
ros2 launch openarm_mit_bringup openarm_mit_moveit.launch.py \
  arm_type:=v1.0 use_fake_hardware:=true rviz:=false
```

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `arm_type` | `v2.0` | 选 `v1.0` 或 `v2.0`。也接受 `v10`、`v1_0`、`v20`、`v2_0` 以及带 `openarm_` 前缀的写法 |
| `use_fake_hardware` | `true` | 两侧均使用 `mock_components/GenericSystem` |
| `left_can_interface`、`right_can_interface` | `can1`、`can0` | 传给描述包的左右臂 CAN 接口名 |
| `can_fd` | `true` | 传给描述包的 CAN FD 开关 |
| `rviz` | 控制入口 `false`，MoveIt 入口 `true` | 控制入口使用双臂显示配置，MoveIt 入口使用对应版本的规划面板 |

## 轨迹从 MoveIt 到关节的路径

| MoveIt 规划组 | 控制器 | 命令目标 |
| --- | --- | --- |
| `left_arm` | `left_joint_trajectory_controller` | `left_mit_controller` 的七轴位置、速度、加速度参考 |
| `right_arm` | `right_joint_trajectory_controller` | `right_mit_controller` 的七轴位置、速度、加速度参考 |
| `left_gripper` | `left_gripper_controller` | `openarm_left_finger_joint1` 的 position、kp、kd |
| `right_gripper` | `right_gripper_controller` | `openarm_right_finger_joint1` 的 position、kp、kd |

两臂使用 `~/follow_joint_trajectory`（`FollowJointTrajectory`）。两侧夹爪使用 `~/gripper_cmd`（`GripperCommand`），MoveIt 从规划轨迹最后一点取主动关节位置。`parallel: false` 与 `command_joint` 指定单关节，`max_effort: 0.0` 使用控制器的误差上限。[夹爪参数与调力](../openarm_gripper_controller/README.md)

单个 spawner 等待管理器就绪，再依次激活关节状态广播器、两侧 MIT、两侧手臂 JTC 和夹爪。手臂 JTC 做样条插值，MIT 控制器在每个控制周期写入位置、速度、前馈力矩和 kp/kd。控制律和直接话题用法见[控制器说明](../openarm_mit_controller/README.md)。

上游 `openarm_bimanual_moveit_config/demo.launch.py` 使用 100 Hz 的直接位置控制，MoveIt 侧把夹爪配置为 `GripperCommand`，实际启动的夹爪 JTC 提供 `FollowJointTrajectory`。本入口从本包加载四个 action 的映射。SRDF、运动学、关节限位、Pilz 笛卡尔限位和 RViz 配置取自上游对应版本，规划管线沿用 OMPL。[本包的执行配置](config/moveit_controllers.yaml)

两个入口通过 `openarm_description/urdf/openarm.urdf.xacro` 和 `v1/default_bimanual` 或 `v2/default_bimanual` 生成模型。MoveIt 入口只展开一次，再将同一份 XML 提供给 `move_group` 和控制链。Jazzy 的管理器从 `robot_state_publisher` 发布的 `/robot_description` 取得硬件模型。v1 继续使用 `openarm_{left,right}_hand` 作为 MIT 动力学链末端。

执行时间上限为规划时长的 `1.2` 倍加 `0.5 s`。额外的 20% 随轨迹时长增长，固定余量覆盖短轨迹的 action 通信及完成通知。执行前允许的关节起点偏差为 `0.01`，旋转关节对应 10 mrad，v1 平移夹爪对应 10 mm。这样能容纳小幅测量差异，同时拦截起点明显不符的轨迹。

## 切换轨迹与遥操作模式

两个 launch 默认使用 trajectory。待 spawner 完成后，在同一 ROS 域执行以下命令切换双臂。

```bash
ros2 run openarm_mit_bringup openarm_mode teleop
ros2 control list_controllers --chained-interfaces
ros2 run openarm_mit_bringup openarm_mode trajectory
```

`openarm_mode` 向 `/controller_manager/switch_controller` 发送一次 `STRICT`、`activate_asap` 请求。进入 teleop 时停用两个手臂 JTC，使两侧 MIT 接收 `/{side}_mit_controller/reference`。切回时重新激活两个手臂 JTC。两侧夹爪始终接收 `gripper_cmd` 和 `/{side}_gripper_controller/reference`（`std_msgs/msg/Float64`），后到的有效输入生效。严格切换要求当前处于相反模式。使用 WebXR 或脚本 dataflow 时由桥接统一接管和交还。[遥操作说明](../../teleop/README.md)

## 假硬件验证

以下命令在工作区根目录执行。两个脚本在指定的本地 ROS 域中自行启动、验证并关闭节点。MoveIt 测试通过 `/move_action` 依次执行左臂关节目标、由 FK 构造的右臂位姿目标和左夹爪目标，并从 `/joint_states` 与左 MIT 状态核对实际运动。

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
/usr/bin/python3 -u "$tests/smoke_moveit.py" --arm-type v1.0 --domain 191 2>&1 | tee "$log_dir/moveit-v1.log"
/usr/bin/python3 -u "$tests/smoke_moveit.py" --arm-type v2.0 --domain 192 2>&1 | tee "$log_dir/moveit-v2.log"
/usr/bin/python3 -u "$tests/smoke_fake_hardware.py" --arm-type v1.0 --domain 188 2>&1 | tee "$log_dir/control-v1.log"
/usr/bin/python3 -u "$tests/smoke_fake_hardware.py" --arm-type v2.0 --domain 189 2>&1 | tee "$log_dir/control-v2.log"
```
