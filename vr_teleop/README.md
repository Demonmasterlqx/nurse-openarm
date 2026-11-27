<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# VR 双臂遥操作

Meta Quest 的浏览器把头部和两个手柄的位姿通过 WebXR 发给主机。dora 数据流把它们换算成两臂的目标，求解 IK，然后由桥接发给 ROS 2 Jazzy 的 MIT 控制器和夹爪控制器。可以选择让头部相机的画面经 WebRTC 回传到头显里显示。

```
Quest 浏览器 ◀─HTTPS 8443 / WebRTC─▶ webxr ──pose_left/right──▶ ik ──position_left/right──▶ ros2-bridge ──▶ ROS 2
   ▲ 视频轨                           ▲   (arm_origin 坐标系)    (mink/MuJoCo)  ▲                  │ 1 kHz MIT / 夹爪
   └────────────────── camera (C++) ──┘ H264                                   └── 实测关节种子 ───┘ /joint_states
                        scripted ──（替代 webxr，无头显时用）──▶ ik
```

dataflow 的 YAML 决定节点之间怎么连接。每个节点的 `path:` 对应一个可执行文件，见下表。

| 节点 | 可执行文件 | 代码位置 |
| --- | --- | --- |
| `webxr` | `dora-openarm-webxr` | 子模块 `third_party/dora-openarm-webxr/`，以 editable 方式安装 |
| `ik` | `dora-openarm-ik` | PyPI 包 `dora-openarm-kinematics`，在 `.venv` 的 site-packages 里 |
| `ros2-bridge` | `openarm-ros2-bridge` | `nodes/vr_teleop/ros2_bridge.py` |
| `scripted` | `openarm-scripted-target` | `nodes/vr_teleop/scripted_target.py` |
| `vr-tf` | `openarm-ros2-tf` | `nodes/vr_teleop/ros2_bridge.py` 中的 `TfBridge`，把 VR 坐标系发布到 TF |
| `camera` | `nodes/head_camera/build/openarm-orbbec-camera` | `nodes/head_camera/`（C++） |

## 目录

```
vr_teleop/
├── nodes/vr_teleop/      Python 包：bridge、夹爪换算与限幅、脚本目标
├── nodes/head_camera/    C++ 相机节点（Orbbec SDK + dora C++ API）
├── dataflows/v1/ v2/     dora 数据流：webxr、webxr_camera、camera_preview（仅 v1）、scripted
├── config/views/         头显视角：none（无视频）、camera（单路画面，面板固定在房间里）
├── config/rviz/          RViz 配置：机器人模型 + vr_* 坐标系
├── config/tls/           生成的证书（gitignore）
├── models/               IK 用的 v1 双臂 MJCF（由 scripts/build_v1_mjcf.py 从 URDF 生成）
├── scripts/              setup_venv.sh、prepare_tls.sh、run.sh、build_v1_mjcf.py
├── tests/                pytest：映射、桥接、模型一致性、dataflow 参数一致性
└── third_party/dora-openarm-webxr/
```

## 安装与启动

- 安装：见 [SETUP 第 5、6、8 节](../docs/SETUP.zh-CN.md#5-vr-遥操作的-python-环境)，包括 uv 虚拟环境、相机节点和证书。
- 启动：见 [OPERATION 第 2 节](../docs/OPERATION.zh-CN.md#2-vr-遥操作)。

最常用的是真机加头显，步骤如下。

```bash
# 终端 1：真机控制链
source setup.bash
export ROS_DOMAIN_ID=192 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=false
```

```bash
# 终端 2：7 个控制器都 active 之后再启动
adb reverse tcp:8443 tcp:8443
ROS_DOMAIN_ID=192 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST vr_teleop/scripts/run.sh v1 webxr
```

然后在头显里：

1. 打开 `https://localhost:8443/`，点击 **Start**。
2. 扳机控制夹爪开合。
3. 按右手 **B** 键结束遥操作，系统会自动交还给轨迹控制器。

## 细节文档

- [坐标、夹爪与接管约定](docs/conventions.md)
- [头部相机：构建、序列号、预览、往返测试](docs/head_camera.md)，GPU 硬件编码见 [SETUP 第 7 节](../docs/SETUP.zh-CN.md#7-gpu-硬件编解码可选)
- [在 RViz 中查看 VR 坐标系](../docs/OPERATION.zh-CN.md#4-在-rviz-中查看-vr-坐标系)
- [假硬件验收与性能测试](docs/validation.md)
