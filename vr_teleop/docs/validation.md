<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 假硬件验收与性能测试

在仓库根目录构建遥操作环境后，在验收终端加载 ROS 和 venv。所有参与终端使用同一假硬件域。

```bash
export ROS_DOMAIN_ID=197 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
source setup.bash
source vr_teleop/.venv/bin/activate
python -m pytest -q vr_teleop/tests
```

模型测试对每臂 200 组随机构型比较 MJCF 与 URDF/KDL 的 FK 和关节限位。需查看各侧最大误差时运行 `python -m pytest -qs vr_teleop/tests/test_model_consistency.py`。dataflow 测试按 v1、v2 分别检查 IK 参数，并核对脚本的模型配置。

## 脚本画圆

在另一终端按[启动步骤](../../docs/OPERATION.zh-CN.md#1-控制链)运行假硬件。等待控制器全部就绪，在验收终端运行以下命令。检查程序会确认两臂的硬件插件、调用 `scripts/run.sh` 运行 28 秒，并在流程退出后检查控制器状态。

```bash
mkdir -p processing/webxr_teleop
python vr_teleop/tests/check_scripted.py processing/webxr_teleop/scripted-v1.log --arm-type v1.0
```

脚本从实测位置出发，在 `arm_origin` 的 XY 平面画半径 8 mm、周期 6 s 的圆，同时开合夹爪。检查程序按 `/joint_states` 时间戳对齐脚本目标与 KDL FK，取预热 1 s 后的两个完整周期。每侧 XY 各轴行程须大于 10 mm，平移误差 P95 小于 5 mm，最大姿态误差小于 0.5°。夹爪在 URDF 限位内移动超过一半行程。退出后两侧 MIT 应恢复链式模式，JTC 与夹爪控制器应为 active。

验收 v2 时让 bringup 使用 `arm_type:=v2.0`，并将检查命令改为 `--arm-type v2.0`。[JPEG 往返与真相机预览](head_camera.md)可单独运行。

## 性能测量

比较 `v1 webxr` 与 `v1 webxr_camera` 时，两次使用相同的 v1 假硬件、手柄输入频率和目标运动。在两侧开始发布参考后预热 2 s，分别采样 60 s。记录每侧 `/{side}_mit_controller/reference` 的接收条数除以采样时长、同一时间窗内 `ros2_control_node` 的 `Overrun detected!` 条数，以及 WebRTC 客户端解码帧数。进程 CPU 用采样首尾的 CPU 时间差除以经过的墙钟时间，100% 对应一个逻辑核。

交互检查时，将下列两条命令分别放在一个终端运行。dora 的 2 ms tick 给出 500 Hz 定时频率，实际参考频率取决于求解和发布负载。

```bash
ros2 topic hz /left_mit_controller/reference
ros2 topic hz /right_mit_controller/reference
```
