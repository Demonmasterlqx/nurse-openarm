<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 假硬件验收与性能测试

从仓库根目录运行。选一个空闲的私有 ROS 域，所有验收终端使用相同的环境。

```bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
source setup.bash
colcon build --base-paths src --packages-select openarm_control_msgs openarm_vr_ik openarm_mit_bringup --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
source vr_teleop/.venv/bin/activate
python -m pytest -q src/openarm_vr_ik/test vr_teleop/tests
```

pytest 检查接管与退出、首帧限幅、夹爪换算、WebXR 转发、TF 和两版参数。模型一致性测试对每臂 200 组构型比较 MJCF 与 URDF/KDL 的 FK 及关节限位。

## 脚本画圆

终端 1 启动假硬件。终端 2 使用上述环境运行检查程序，它会验证两侧都是 `mock_components/GenericSystem` 后启动 `run_ik.sh v1 scripted:=true`。脚本提供双手目标，无需头显或 dora。

```bash
# 终端 1
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true

# 终端 2
mkdir -p processing/vr_ik_ros2
python vr_teleop/tests/check_scripted.py processing/vr_ik_ros2/ik-v1.log --arm-type v1.0
```

脚本以实测姿态为起点，在 `arm_origin` 的 XY 平面画半径 8 mm、周期 6 s 的圆，同时开合夹爪。检查程序比较 `/joint_states` 的 KDL FK 和同期目标，取预热 1 s 后的两个完整周期。每侧 XY 行程均须大于 10 mm，平移误差 P95 小于 5 mm，最大姿态误差小于 0.5°。夹爪在 URDF 限位内移动超过一半行程。

检查程序先暂停目标进程，记录双侧失联超时、零速度终点及保持位置。恢复跟踪后单独正常停止脚本，确认从 SIGINT 到两侧收到零速度终点均在 100 ms 内。随后发送一个右臂 `FollowJointTrajectory` 小目标，核对实测终点及 IK 空闲期间的静默，全程监测控制器状态变更。结束后关闭终端 1 的假硬件。v2 验收将两处 `v1.0` 改为 `v2.0` 并另存日志。

## 头显跟踪与性能

按 bringup → `run_ik.sh` → `run.sh` 顺序启动。仅启动前两项时，IK 保持空闲。比较 `v1 webxr` 与 `v1 webxr_camera` 时，使用相同假硬件和手柄运动。双臂开始跟踪后预热 2 s，分别采样 60 s，记录轨迹发布频率、同期 `ros2_control_node` 的 `Overrun detected!` 条数和 WebRTC 解码帧数。500 Hz 是定时器频率，实际输出取决于求解与调度耗时。

```bash
ros2 topic hz /left_joint_trajectory_controller/joint_trajectory
ros2 topic hz /right_joint_trajectory_controller/joint_trajectory
```
