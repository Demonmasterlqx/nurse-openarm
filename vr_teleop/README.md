<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# Quest 2 双臂遥操作

Quest 2 浏览器把头部和手柄位姿送入 WebXR 节点。ROS 2 Jazzy 的 MIT 控制器接收七轴位置、速度参考，夹爪接收各自的主动关节位置。

```mermaid
flowchart LR
    headset[Quest 2 浏览器] -->|HTTPS 8443 / WebRTC| webxr[WebXR]
    camera[Orbbec 头部相机] -->|JPEG| webxr
    webxr -->|arm_origin 下的手柄目标| ik[mink / MuJoCo IK]
    script[脚本圆周目标] -->|替代 WebXR| ik
    ik -->|每侧七轴 + 夹爪| bridge[dora / rclpy 桥接]
    bridge -->|直接 reference| mit[左右 MIT 控制器]
    bridge -->|Float64 reference| fingers[左右独立夹爪控制器]
    mit --> hw[ros2_control · 1 kHz]
    fingers --> hw
    hw -->|/joint_states| bridge
    bridge -->|接管时一次实测 qpos · 先右后左| ik
```

## 构建

从仓库根目录运行。先按[工作区构建说明](../README.md#构建)编译 ROS 2 Jazzy 包，再用 `uv` 和系统 Python 3.12 安装遥操作节点。

```bash
git submodule update --init vr_teleop/third_party/dora-openarm-webxr
vr_teleop/scripts/setup_venv.sh
```

使用头显时运行 `vr_teleop/scripts/prepare_tls.sh`，在头显上信任生成的 `vr_teleop/config/tls/root.crt`。带相机运行时还需[编译头部相机节点](docs/head_camera.md)。

## 启动

每个终端在仓库根目录选择同一个 ROS 域。以下用 197 运行假硬件。

```bash
export ROS_DOMAIN_ID=197 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

第一个终端启动 v1 双臂，等待 spawner 退出且七个控制器均为 active。接管前先结束正在执行的轨迹，保持默认 trajectory 模式。

```bash
source setup.bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py \
  arm_type:=v1.0 use_fake_hardware:=true rviz:=false
```

第二个终端按用途运行一条命令。`run.sh` 加载 ROS 和 venv，并将证书路径传给 WebXR。

| 用途 | 命令 |
| --- | --- |
| Quest 2 遥操作 | `vr_teleop/scripts/run.sh v1 webxr` |
| 遥操作并显示头部相机 | `vr_teleop/scripts/run.sh v1 webxr_camera` |
| 无头显，脚本画圆 28 秒 | `vr_teleop/scripts/run.sh v1 scripted --stop-after 28s` |

头显和主机接入同一局域网。在 Meta Quest Browser 打开 `https://<主机名>.local:8443/`，唤醒两个手柄，点击 **Start** 进入沉浸式 VR。扳机从释放到按到底对应夹爪从开到闭。按右手 **B** 或在终端按 Ctrl+C 结束，桥接会将控制权交还给轨迹控制器。

使用 v2 时，启动参数改为 `arm_type:=v2.0`，然后运行 `vr_teleop/scripts/run.sh v2 webxr` 或 `vr_teleop/scripts/run.sh v2 scripted`。

[坐标、夹爪与接管约定](docs/conventions.md) · [相机预览与 JPEG 往返](docs/head_camera.md) · [假硬件验收与性能测试](docs/validation.md)
