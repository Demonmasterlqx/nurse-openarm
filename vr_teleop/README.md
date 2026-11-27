<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# VR 双臂遥操作

Meta Quest 通过 WebXR 发送头部和手柄位姿。dora 的 `vr-ros2-pub` 将手柄目标发到 `/vr/{right,left}/target`，发布手柄按键、摇杆、侧握值、跟踪状态和 TF。ROS 2 包 `openarm_vr_ik` 在 500 Hz 定时器上用 mink/MuJoCo 解双臂 IK。两侧 JTC 在遥操作期间保持 active，经链式接口驱动 MIT。头部相机可通过 WebRTC 回传画面。

```
Quest → webxr → vr-ros2-pub → /vr/{right,left}/target → openarm_vr_ik ← /joint_states
                                                           ├→ JTC → MIT → 手臂
                                                           └→ 夹爪控制器
```

## 安装与启动

按[安装文档](../docs/SETUP.zh-CN.md)构建工作区、准备虚拟环境与证书。下面的 v1 假硬件示例使用两个终端，均从仓库根目录运行。

```bash
# 终端 1，bringup 同时启动 IK
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true

# 终端 2，七个控制器 active 后启动头显输入
adb reverse tcp:8443 tcp:8443
vr_teleop/scripts/run.sh v1 webxr
```

在头显打开 `https://localhost:8443/`，点击 **Start**，用扳机控制夹爪。`v1 webxr_camera` 增加头部视频。v2 使用 `arm_type:=v2.0` 和 `run.sh v2 webxr`。真机的 CAN 检查和启动参数见[操作手册](../docs/OPERATION.zh-CN.md)。

桥启动时发布 `/vr/enable=true`。双手目标都新鲜时，IK 从实测关节位置接管。右手 **B** 每按下一次切换使能，暂停期间仍能看视频和接收手柄输入。结束 dataflow 会发布 `false`。禁用或双手目标均超时后，IK 各发一次零速度终点并停止发布。单手超时时该侧保持最后目标。未连接头显时，常驻 IK 空闲。假硬件上可在终端 2 加载 `setup.bash`，执行 `ros2 launch openarm_vr_ik vr_ik.launch.py arm:=v1 ik:=false scripted:=true`，用脚本目标代替头显输入。

## 代码与验证

- `dataflows/{v1,v2}/` 连接 WebXR、`nodes/vr_teleop/vr_ros2_pub.py` 及可选的 C++ 相机节点。ROS 话题名称、类型与 QoS 见[操作手册的话题表](../docs/OPERATION.zh-CN.md#vr-话题)。`config/views/` 和 `config/rviz/` 分别配置头显和 RViz。
- `src/openarm_vr_ik/` 包含 IK、脚本目标、两版参数与 v1 MJCF。`scripts/build_v1_mjcf.py` 从 URDF 生成 v1 MJCF。
- [坐标、夹爪与接管约定](docs/conventions.md) · [假硬件验收](docs/validation.md) · [相机预览与编解码](docs/head_camera.md)
