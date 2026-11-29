<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 假硬件验收与性能测试

先按仓库安装文档准备包含双臂 bringup 的工作区，再从仓库根目录运行。

```bash
export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=54 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source setup.bash
colcon build --packages-select openarm_vr_ik
colcon test --packages-select openarm_vr_ik --return-code-on-test-failure
source setup.bash
source vr_teleop/.venv/bin/activate
python -m pytest -q src/openarm_vr_ik/test vr_teleop/tests
```

pytest 检查接管与退出、首帧限幅、夹爪换算、WebXR 转发、TF 和两版参数。模型一致性测试对每版每臂的 200 组构型比较 MuJoCo 与 URDF/KDL 的 FK，并逐轴核对求解器模型和位置执行器的上下限与 URDF 完全一致。

## 脚本画圆

在控制主机上分别验收两种型号。每次开始前用 `uptime` 确认 1 分钟负载低于 3，未达标时每两分钟复查一次。终端 1 启动假硬件和常驻 IK。默认启用启动回零，回零成功后才启动 IK。检查程序确认 IK 是轨迹和夹爪参考话题的唯一发布者，并采集实际命令与控制器反馈。两个终端均设置相同的测试域和 `LOCALHOST`。终端 2 的检查程序会验证两侧均为 `mock_components/GenericSystem`，请求使能后执行 `ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1 ik:=false scripted:=true`。脚本提供双手目标，无需头显或 dora。

```bash
# 终端 1
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py \
  arm_type:=v1.0 use_fake_hardware:=true input_source:=scripted rviz:=false

# 终端 2
source setup.bash
source vr_teleop/.venv/bin/activate
mkdir -p processing/vr_ik_ros2
python vr_teleop/tests/check_scripted.py processing/vr_ik_ros2/ik-v1.log --arm-type v1.0
```

脚本以实测姿态为起点，在 `arm_origin` 的 XY 平面画半径 8 mm、周期 6 s 的圆，同时开合夹爪。检查程序比较 `/joint_states` 的 KDL FK 和同期目标，取预热 1 s 后的两个完整周期，检查 IK 连续接管及每侧参考间隔不超过 100 ms。每侧 XY 行程均须大于 10 mm，平移误差 P95 小于 5 mm，最大姿态误差小于 0.5°。夹爪在 URDF 限位内移动超过一半行程。

检查程序先暂停目标进程，检查最后目标到保持点的延迟不超过 200 ms（100 ms 目标期限及 100 ms 调度和传输余量）。恢复跟踪后单独正常停止脚本，确认从 SIGINT 到两侧 JTC 实际参考到达零速终点且夹爪 target 到达保持开度均在 100 ms 内。核实两侧控制器已采用 IK 发出的保持点后，直接发送一个右臂 `FollowJointTrajectory` 小目标，核对实测终点及 IK 空闲期间的静默，全程监测控制器状态变更。结束后关闭终端 1 的假硬件。v2 验收将两处 `v1.0` 改为 `v2.0` 并另存日志。

2026-11-29 在 N250 上用独立 ROS 域复测。两版均连续跟踪两圈，随后通过断流保持、正常暂停和右臂 action 接续检查。表中各列取两侧较大值。

| 型号 | 连续跟踪时最大参考间隔 | 末端平移误差 P95 | 目标断流至保持 | 正常暂停至保持 |
| --- | ---: | ---: | ---: | ---: |
| v1 | 70.87 ms | 0.390 mm | 104.54 ms | 28.48 ms |
| v2 | 71.92 ms | 1.231 mm | 110.31 ms | 30.80 ms |

同机还运行着既有真机进程。默认调度下两版均曾因目标或反馈超过 100 ms 而退出跟踪。上表取调整假硬件测试进程 CPU 亲和性后的通过轮次，三个 100 ms 期限保持原值。独立 ROS 域隔离话题，进程仍共享 CPU。

## 头显跟踪与性能

先启动 bringup，常驻 IK 此时空闲。再用 `run.sh` 启动头显输入。比较 `v1 webxr` 与 `v1 webxr_camera` 时，使用相同假硬件和手柄运动。双臂开始跟踪后预热 2 s，分别采样 60 s，记录轨迹发布频率、同期 `ros2_control_node` 的 `Overrun detected!` 条数和 WebRTC 解码帧数。IK 的定时器频率由 `tick_hz` 设置，默认 100 Hz。实际输出取决于求解与调度耗时。

```bash
ros2 topic hz /left_joint_trajectory_controller/joint_trajectory
ros2 topic hz /right_joint_trajectory_controller/joint_trajectory
```
