<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# Quest 2 双臂遥操作

Quest 2 浏览器把头部和手柄位姿送入 WebXR 节点。ROS 2 Jazzy 的 MIT 控制器接收七轴位置、速度参考，夹爪接收各自的主动关节位置。以下命令均在假硬件上运行。

```mermaid
flowchart LR
    headset[Quest 2 浏览器] -->|HTTPS 8444 / WebRTC| webxr[WebXR]
    webxr -->|arm_origin 下的手柄目标| ik[mink / MuJoCo IK]
    script[脚本圆周目标] -->|替代 WebXR| ik
    ik -->|每侧七轴 + 夹爪| bridge[dora / rclpy 桥接]
    webxr -->|头显、手柄、目标| tf[ROS 2 TF 桥接]
    script -->|目标| tf
    bridge -->|直接 reference| mit[左右 MIT 控制器]
    bridge -->|Float64 reference| fingers[左右独立夹爪控制器]
    mit --> hw[ros2_control · 1 kHz]
    fingers --> hw
    hw -->|/joint_states| bridge
    bridge -->|接管时一次实测 qpos · 先右后左| ik
```

## 安装与启动

在 Linux x86-64 主机使用 `uv`、系统 Python 3.12 和已有的 Jazzy 工作区。本次安装使用 uv 0.13.7。`uv.lock` 固定 Python 依赖、来源和哈希。WebXR 从 Git 固定的子模块 editable 安装，`rclpy`、ROS 消息和用于验证的 PyKDL 来自系统环境。

```bash
cd /home/minipc/openarm
git submodule update --init vr_teleop/third_party/dora-openarm-webxr
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DPython3_EXECUTABLE=/usr/bin/python3
vr_teleop/scripts/setup_venv.sh
```

每个终端先在仓库根目录加载同一环境。`LOCALHOST` 将 ROS 发现限制在主机上，头显通过 HTTPS 和 WebRTC 连接。

```bash
cd /home/minipc/openarm
source setup.bash
source vr_teleop/.venv/bin/activate
export ROS_DOMAIN_ID=198 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1 PORT=8444
```

第一个终端启动控制链。等待 spawner 退出，`ros2 control list_controllers` 应显示七个 active 控制器。需要 MoveIt 时可换用同包的 `openarm_mit_moveit.launch.py`，同样传 `use_fake_hardware:=true rviz:=false`。

```bash
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py \
  arm_type:=v1.0 use_fake_hardware:=true rviz:=false
```

| 模式 | 双臂 | 双夹爪 |
| --- | --- | --- |
| trajectory，启动默认 | JTC action → MIT 导出的参考接口 | `/{side}_gripper_controller/gripper_cmd` |
| teleop | 独立 MIT 订阅 `/{side}_mit_controller/reference` | `/{side}_gripper_controller/reference`（`Float64`） |

桥接启动时从 trajectory 接管，同时停用两个手臂 JTC。夹爪持续 active，第一条有效流式参考中止正在执行的夹爪 action。先结束正在执行的轨迹。单独调试模式切换时使用 `ros2 run openarm_mit_bringup openarm_mode teleop` 或 `trajectory`。运行 dataflow 前保持 trajectory 模式。[启动包说明](../src/openarm_mit_bringup/README.md)

遥操作流通过本机 Unix socket 分发位姿。独立的 `vr-tf` 节点从 URDF 推导 `vr_arm_origin` 相对 `openarm_body_link0` 的固定关系。WebXR 流发布 `vr_world`、`vr_head`、两个 `vr_*_controller` 和两个 `vr_*_target`，脚本流发布 `vr_arm_origin` 与两个目标帧。WebXR 每收到手柄位姿就采样对应的 IK 目标。脚本流直接采样目标。动态 TF 最高 90 Hz，时间戳使用 ROS 时钟。

在第三个终端加载同一环境并启动 RViz。`vr_world` 使用前、左、上的轴向。`vr_*_controller` 显示原始瞄准位姿，`vr_*_target` 显示滤波和限速后送入 IK 的目标。运动时两者可有短时偏差。RViz 同时标出 v1 的 `openarm_*_hand` 或 v2 的 `openarm_*_ee_base_link`。

```bash
rviz2 -d vr_teleop/config/rviz/vr_teleop.rviz
```

## Quest 2 操作

1. 头显与主机接入同一局域网，确保头显能解析主机的 `.local` 名称并访问主机的 HTTPS 和 WebRTC 端口。首次运行时在仓库根目录生成证书。上游脚本会进入启动脚本所在目录，通过符号链接调用可将证书和私钥全部写入 `vr_teleop/tls/`。

   ```bash
   mkdir -p vr_teleop/tls
   ln -sf ../third_party/dora-openarm-webxr/example/prepare_tls.sh vr_teleop/tls/prepare_tls.sh
   vr_teleop/tls/prepare_tls.sh "$(hostname).local"
   ```

2. 在加载好环境的第二个终端导出绝对路径并启动。dataflow 继承这三个上游环境变量。`view_none.yaml` 选择 `view: none` 和 `immersive-vr`，不需要头部相机。

   ```bash
   export TLS_CERTIFICATE_FILE="$PWD/vr_teleop/tls/server.crt"
   export TLS_KEY_FILE="$PWD/vr_teleop/tls/server.key"
   export VIEW_CONFIGURATION_FILE="$PWD/vr_teleop/dataflows/view_none.yaml"
   dora run vr_teleop/dataflows/webxr_teleop.yaml
   ```

3. 在 Quest 2 的 Meta Quest Browser 打开 `https://<主机名>.local:8444/`。自签名证书首次访问会提示警告，核对主机名后继续，并允许进入沉浸式会话。如果浏览器将页面判作不安全上下文，须使浏览器信任 `root.crt` 后重新加载。主机可用 `curl -k https://localhost:8444/` 查看页面。
4. 唤醒两个 Touch 控制器，点击 **Start**。页面向浏览器查询 `isSessionSupported` 后请求配置指定的模式。Meta 的 Quest 2 设备配置列出 `immersive-vr`、`immersive-ar` 和 Touch v3。上游页面识别 `oculus-touch-v3`。本配置使用沉浸式 VR，Quest 2 的黑白透视不参与操作。扳机从释放到按到底对应夹爪从开到闭。按右手 **B** 结束整条 dataflow。[Meta Quest 2 设备配置](https://github.com/meta-quest/immersive-web-emulation-runtime/blob/main/packages/iwer/src/device/configs/headset/meta.ts) · [上游页面](third_party/dora-openarm-webxr/src/dora_openarm_webxr/static/ar.js)

## 头部相机

用 USB 3 数据线将头部的 Orbbec Gemini 335 接到主机。`openarm-orbbec-camera` 是原生 C++20 dora 节点，使用系统 Orbbec SDK（本机为 2.10.6）和 CLI11。WebXR 和 ROS 继续使用 `vr_teleop/.venv` 的 NumPy 1.26.4。

C++ 节点 API 来自 `dora-rs/dora` 的 `v0.5.0` 标签，与 teleop 的 dora 版本一致。本机在 `~/opt/dora-rs-0.5.0` 已有编译产物。首次构建该 API 时运行以下命令。

```bash
git clone --branch v0.5.0 https://github.com/dora-rs/dora ~/opt/dora-rs-0.5.0
(cd ~/opt/dora-rs-0.5.0 && cargo build --locked --release --package dora-node-api-cxx)
```

在 OpenArm 仓库根目录构建采集节点并读取相机序列号。若 dora 源码在别处，在配置 CMake 时传 `-DDORA_ROOT=/实际路径`。

```bash
cmake -S vr_teleop/orbbec_camera -B vr_teleop/orbbec_camera/build -DCMAKE_BUILD_TYPE=Release
cmake --build vr_teleop/orbbec_camera/build -j2
lsusb -v -d 2bc5:0800 | grep iSerial
```

在已激活 `vr_teleop/.venv` 的终端，将 `JPEG_FILE` 指向本地 JPEG 的绝对路径，即可从仓库根目录验证 WebXR 收到的 10 帧与原图逐字节相同。

```bash
(cd vr_teleop/orbbec_camera/tests && JPEG_FILE=/绝对路径/frame.jpg dora run jpeg_roundtrip.yaml)
```

dataflow 中 `camera` 节点的 `--serial` 已填头部相机 `CP0T963000FC`，换相机时改成 `iSerial` 最后一列。默认采集彩色 MJPG，1280×720、30 fps。要调整，在同一行追加例如 `--width 640 --height 480 --fps 30`。若三项参数与相机的 MJPG 模式不匹配，节点会列出可用组合并退出。

按上文生成 TLS 证书后，可在本机单独启动预览。

```bash
export TLS_CERTIFICATE_FILE="$PWD/vr_teleop/tls/server.crt"
export TLS_KEY_FILE="$PWD/vr_teleop/tls/server.key"
dora run vr_teleop/dataflows/camera_preview.yaml
```

在头显打开 `https://<主机名>.local:8444/` 并按 **Start**。左右眼看到同一画面，面板固定在会话开始时正前方 1.3 m 处，宽 1.5 m。视频走 WebRTC UDP，头显需要通过局域网访问主机。`adb reverse` 只能转发 TCP。按右手 **B** 或在终端按 Ctrl+C 结束预览。

要同时遥操作 v1 双臂，先结束预览，在同一独立 `ROS_DOMAIN_ID` 中按上文启动 `use_fake_hardware:=true` 的 v1 控制链，再运行带相机的 dataflow。它会自动加载 `view_camera.yaml`，沿用无视频配置的手部映射。

```bash
dora run vr_teleop/dataflows/webxr_teleop_camera.yaml
```

## 数据流、接管与退出

- `webxr_teleop.yaml` 在 2 ms 定时 tick 上工作。每侧目标为 `[x,y,z,qw,qx,qy,qz,gripper]`，位置单位 m。默认 IK 使用 `vr_teleop/models/openarm_v1_bimanual.xml`，该模型由 v1 双臂 URDF 生成，控制点为 `openarm_{left,right}_hand`。开启 `--limit-velocity`，每次双臂求解使用一个 QP 子步。连续信号队列深度为 1，500 Hz 为定时器频率，实际求解和发布频率受主机负载影响。v2 保留在 `webxr_teleop_v2.yaml` 和 `scripted_teleop_v2.yaml`。
- 桥接通过 bringup 安装的 Python 模块复用 CLI 的 `switch_mode()`。一次 `STRICT`、`activate_asap` 请求切换控制器。接管后订阅 `/robot_description` 和 `/joint_states`，每个 tick 调用 `rclpy.spin_once(timeout_sec=0)`。目标源和 IK 均就绪、夹爪限位和完整测量均已收到后，桥接在该 tick 仅发送一次 `position`（右八轴、左八轴），从下一 tick 起才允许目标源发布位姿。IK 从这份测量起步，随后逐步积分自身构型。这样在负载导致关节滞后时，MIT 的位置参考可以继续沿目标运动，PD 控制器可以根据累积的位置误差产生恢复力矩。
- `JointTrajectoryPoint.positions` 是桥接限幅后的七轴参考。`velocities` 是这些参考按单调时钟计算的有限差分，`accelerations` 留空。首帧从同侧测量位置起步，最多允许 2 ms 的位移。后续每帧逐轴最多移动 `v_max × min(实际间隔, 10 ms)`，输入暂停不会积累下一步可用位移。
- 上游的死人开关取决于是否收到有效的手柄位姿、扳机数据和头部参考。扳机值为零表示有效的开爪命令。缺任一项时 WebXR 暂停发布该手，连续 0.2 s 无新帧也会暂停。上游双臂 IK 每轮等待两侧新目标，丢一手时双臂可能一起保持。桥接在一侧 IK 输出中断 0.1 s 后将该侧参考速度置零并保持最后的位置，夹爪保持最后的开度。浏览器断开后，HTTPS 托管模式可继续等待重连。[上游节点](third_party/dora-openarm-webxr/src/dora_openarm_webxr/main.py)
- **B**、`dora run` 的 Ctrl+C、bridge 的 SIGINT、上游输入关闭都走退出清理并切回 trajectory。重新激活的 JTC 从实测状态开始。该恢复需要桥接进程及 ROS 管理器仍能执行服务调用。进程被 SIGKILL 或管理器失联后，应核对控制器列表，按当前状态恢复 trajectory。

桥接启动参数如下。v1 默认 `ik_open_angle:=0.044`，v2 dataflow 显式传入 `--ros-args -p ik_open_angle:=0.7853981634`。其它参数可在 dataflow 的 `id: ros2-bridge` 下覆盖。IK 的 `--limit-velocity` 独立生效。

| 参数 | 单位及默认值 | 作用 |
| --- | --- | --- |
| `velocity_limits` | rad/s，`[2, 2, 3.14, 3.14, 6.3, 6.3, 6.3]` | 七轴正速度上限，两臂共用，默认读取 IK 库常量 |
| `ik_open_angle` | v1 为 `0.044 m`，v2 为 `π/4 rad` | IK 全开位置的绝对值。符号取自本侧 URDF 全开端点 |

### 夹爪单位与模型坐标

v1 dataflow 选择 `parallel_link`，扳机从释放到按到底时，两侧滑动关节均由 `0.044 m` 线性变为 `0 m`。v2 保留 `pinch_gripper` 的角度标定，右侧由 `−45°` 到 `+10°`，左侧由 `+45°` 到 `−10°`。IK 透传第八项。设 `s` 为带符号的 IK 全开位置，`e` 为当前 URDF 的全开位置，桥接发送 `e × clip(qpos[7] / s, 0, 1)`，同步反馈时使用 `s × clip(实测位置 / e, 0, 1)`。

| 当前 ROS preset | 左 `finger_joint1` 闭 → 开 | 右 `finger_joint1` 闭 → 开 | OpenArmHW 命令约定 |
| --- | --- | --- | --- |
| v1 `parallel_link` | `0 → 0.044 m` | `0 → 0.044 m` | 平移量按行程换算为电机角 |
| v2 `pinch_gripper` | `0 → +0.7854 rad` | `0 → −0.7854 rad` | 旋转关节角直接交给电机 |

硬件的转换由 `ee_type` 选择。桥接从两侧主动关节各自的 URDF 限位确定 `e`，同步与命令使用同一对端点。[OpenArmHW 换算实现](../src/openarm_ros2/openarm_hardware/src/openarm_simple_hardware.cpp)

默认 v1 MJCF 在双肩中点设置 `arm_origin`，相对 `openarm_body_link0` 为 `(0, 0, 0.697) m`，坐标轴平行。两侧控制点与 MIT 使用的 `openarm_{side}_hand` 原点和朝向重合。WebXR 用 `targetRaySpace` 的 `−Z` 表示指向；v1 的 TCP 沿 hand 的 `+Z`，v2 夹爪则朝工具的 `−Z`。v1 在 WebXR 目标端绕工具本地 Y 轴补偿 180°，保留两指开合方向。脚本目标直接用 hand 的 FK。每侧 200 组随机构型中，v1 最大平移误差为 `0.000084 mm`，最大姿态误差为 `0.000004°`。v2 保留原有约 1 mm 的肩座差异。[模型生成脚本](scripts/build_v1_mjcf.py) · [一致性测试](tests/test_model_consistency.py)

## 无头显验证

`scripted_teleop.yaml` 使用相同的同步、IK、桥接与退出路径。脚本从实测构型在同一 MJCF 上求 FK，固定起始姿态，在 `arm_origin` 的 XY 平面画半径 8 mm、周期 6 s 的圆。夹爪从当前开度平滑进入开合周期。

```bash
dora run vr_teleop/dataflows/scripted_teleop.yaml --stop-after 28s
python -m pytest -q vr_teleop/tests/test_mapping.py vr_teleop/tests/test_bridge.py
python -m pytest -q -s vr_teleop/tests/test_model_consistency.py
```

也可在已经启动的 v1 假硬件上运行下列验收脚本。它检查硬件插件，启动并停止 v1 dataflow，以 `/joint_states` 时间戳将 KDL FK 与同一时刻的脚本目标相比较，报告两圈的平移和姿态误差、行程及切回后的控制器状态。

```bash
mkdir -p processing/webxr_teleop
python vr_teleop/tests/check_scripted.py processing/webxr_teleop/scripted-run-v1.log --arm-type v1.0
```

使用 v2 时，先以 `arm_type:=v2.0 use_fake_hardware:=true` 启动控制链。头显使用 `webxr_teleop_v2.yaml`；脚本验收运行 `python vr_teleop/tests/check_scripted.py processing/webxr_teleop/scripted-run-v2.log --arm-type v2.0`。

本次验证覆盖假硬件、HTTPS 页面及无位姿的 WebRTC 按键退出。头显实际追踪、真实负载和硬实时性能仍待实测。
