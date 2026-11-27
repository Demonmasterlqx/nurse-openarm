<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# VR 双臂遥操作

Meta Quest 通过 WebXR 发送头部和手柄位姿。dora 的 `vr-ros2-pub` 将手柄目标发到 `/vr/{right,left}/target`，转发 `/vr/command` 并发布 TF。ROS 2 包 `openarm_vr_ik` 在 500 Hz 定时器上用 mink/MuJoCo 解双臂 IK。两侧 JTC 在遥操作期间保持 active，经链式接口驱动 MIT。头部相机可通过 WebRTC 回传画面。

```
Quest → webxr → vr-ros2-pub → /vr/{right,left}/target → openarm_vr_ik ← /joint_states
                                                           ├→ JTC → MIT → 手臂
                                                           └→ 夹爪控制器
```

## 安装与启动

按[安装文档](../docs/SETUP.zh-CN.md)构建工作区、准备虚拟环境与证书。三个终端均从仓库根目录运行，使用同一个 ROS 域。以下为 v1 假硬件示例，每个终端先设置 `export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`，其中 87 应为本机空闲域。

```bash
# 终端 1
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true

# 终端 2，七个控制器 active 后启动常驻 IK
vr_teleop/scripts/run_ik.sh v1

# 终端 3，启动头显输入
adb reverse tcp:8443 tcp:8443
vr_teleop/scripts/run.sh v1 webxr
```

在头显打开 `https://localhost:8443/`，点击 **Start**，用扳机控制夹爪。`v1 webxr_camera` 增加头部视频。v2 使用 `arm_type:=v2.0`、`run_ik.sh v2` 和 `run.sh v2 webxr`。真机的 CAN 检查和启动参数见[操作手册](../docs/OPERATION.zh-CN.md)。

双手目标都新鲜时，IK 从当前实测关节位置接管。单手失去追踪时该侧保持最后目标。按 **B** 退出或双手目标均超时后，IK 发出零速度终点并停止发布，MoveIt 可继续向同一对 JTC 下发轨迹。未连接头显时，常驻 IK 空闲。假硬件上可用 `run_ik.sh v1 scripted:=true` 启动脚本目标和 IK，跳过头显输入终端。

## 代码与验证

- `dataflows/{v1,v2}/` 连接 WebXR、`nodes/vr_teleop/vr_ros2_pub.py` 及可选的 C++ 相机节点。`config/views/` 和 `config/rviz/` 分别配置头显和 RViz。
- `src/openarm_vr_ik/` 包含 IK、脚本目标、两版参数与 v1 MJCF。`scripts/build_v1_mjcf.py` 从 URDF 生成 v1 MJCF。
- [坐标、夹爪与接管约定](docs/conventions.md) · [假硬件验收](docs/validation.md) · [相机预览与编解码](docs/head_camera.md)
