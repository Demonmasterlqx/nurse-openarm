<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# VR 双臂遥操作

Meta Quest 通过 WebXR 发送头部和手柄位姿。dora 的 `vr-ros2-pub` 将手柄目标发到 `/vr/webxr/{right,left}/target`，发布手柄按键、摇杆、侧握值、跟踪状态和 TF。ROS 2 包 `openarm_vr_ik` 用 mink/MuJoCo 解双臂 IK，定时器默认 100 Hz。两侧 JTC 在遥操作期间保持 active，经链式接口驱动 MIT。头部相机可通过 WebRTC 回传画面。

```
Quest → webxr → vr-ros2-pub → /vr/webxr/{right,left}/target → openarm_vr_ik ← /joint_states
                                                           ├→ JTC → MIT → 手臂
                                                           └→ 夹爪控制器
```

## 安装与启动

按[安装文档](../docs/SETUP.zh-CN.md)构建工作区、准备虚拟环境与证书。`scripts/prepare_tls.sh` 复用 `config/tls/` 时要求 `root.crt`、`server.crt`、`server.key` 构成有效的服务器证书链且公私钥匹配，到期时用原 CA 续签，文件缺失时从身份备份恢复。下面的 v1 假硬件示例使用两个终端，均从仓库根目录运行。

```bash
# 终端 1，bringup 同时启动 IK
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true

# 终端 2，控制链就绪后启动头显输入
adb reverse tcp:8443 tcp:8443
vr_teleop/scripts/run.sh v1 webxr
```

只用 USB 时，主机需有 `coturn` 提供的 `turnserver`。唤醒头显，在第三个终端运行 `vr_teleop/scripts/usb_webxr.sh`，保持中继运行并在头显打开或刷新 `https://localhost:8443/`。头显能直接通过局域网访问主机时，可在头显打开 `https://localhost:8443/`。点击 **Start**，用扳机控制夹爪。`v1 webxr_camera` 增加头部视频。v2 使用 `arm_type:=v2.0` 和 `run.sh v2 webxr`。真机的 CAN 检查和启动参数见[操作手册](../docs/OPERATION.zh-CN.md)。

启动时暂停。右手 **B** 每次上升沿发送 `/vr/webxr/toggle`，由 IK 切换使能。右手 **A** 每次上升沿按 `/openarm/{left,right}/drive_state` 向 `/openarm/enable` 发送电机使能或失能：任一侧已使能或正在使能时发 `false`，否则发 `true`。两侧 JTC active、MIT 链式且处于阻抗模式，反馈和目标新鲜时，IK 从实测同步求解器，从当前 JTC 参考限速输出。单手失联时保持该侧最后的关节参考和实测夹爪开度。结束会话时桥请求暂停。暂停期间仍能看视频和接收手柄输入。假硬件脚本使用 `input_source:=scripted`，启动和使能命令见 [IK 说明](../src/openarm_vr_ik/README.md#启动)。

## 代码与验证

- `dataflows/{v1,v2}/` 连接 WebXR、`nodes/vr_teleop/vr_ros2_pub.py` 及可选的 C++ 相机节点。IK 输入、输出及 QoS 见[本包话题表](../src/openarm_vr_ik/README.md#节点与话题)。`config/views/` 和 `config/rviz/` 分别配置头显和 RViz。
- `src/openarm_vr_ik/` 包含 IK、脚本目标、两版参数与 v1 MJCF。`scripts/build_v1_mjcf.py` 从 URDF 生成 v1 MJCF。
- [坐标、夹爪与接管约定](docs/conventions.md) · [假硬件验收](docs/validation.md) · [相机预览与编解码](docs/head_camera.md)
