<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 故障排查

本文收录的都是实际遇到过的问题，按出问题的环节分组。

## 日志定位

在仓库根目录执行 `source setup.bash`，使用与目标节点相同的 `ROS_DOMAIN_ID` 和发现设置。先监听，再复现。下面以技能、护理动作和表情为例：

```bash
ros2 topic echo --no-daemon /rosout rcl_interfaces/msg/Log \
  --filter "m.name in ('skill_server','care_motion_player','openarm_face')"
```

**回查 ROS 节点**：用启动节点的用户和环境。Python 日志文件名常以 `python3_` 或 `python_` 开头，按内容中的节点名找，不要只看 `latest/launch.log`。

```bash
logs=${ROS_LOG_DIR:-${ROS_HOME:-$HOME/.ros}/log}
find "$logs" -maxdepth 1 -name '*.log' -mmin -60 -exec \
  grep -HE '\[(skill_server|care_motion_player|openarm_face|head_camera|thermal|thermal_fusion|openarm_vr_ros2_pub|openarm_vr_ik|webxr_head_camera)\]' {} +
```

技能有 `request_id` 时，在上条命令末尾加 `| grep -F -- '实际请求 ID'`。护理播放器按动作名查，ROS 日志不写终端，`--json` 的标准输出只含进度和结果。表情 `submitted` 仅表示本地提交，不是设备确认。`WebXR status=tracking` 表示双手目标新鲜，是否接管看 `/vr/active`。

**其他输出**：`log/latest_build` 只含最近一次 colcon 构建涉及的包，不是节点运行日志。CAN 守护服务查 journal。VR 查 `run.sh` 所在终端或对应 dataflow 运行目录，按时间选本次的 `log_webxr.txt`、`log_vr-ros2-pub.txt` 或 `log_camera.txt`。

```bash
tail -n 50 log/latest_build/openarm_face/stdout_stderr.log  # 换成该次构建的包名
journalctl -b -u openarm-can-setup.service -n 50 --no-pager
ls -lt vr_teleop/dataflows/out/*/log_*.txt | head
```

## 启动

### `[Errno 98] address already in use`（端口 8443）

**原因**：之前的 WebXR 服务没有退出，8443 端口还被它占着。

**处理**：先看是哪个进程占用了端口，确认是自己启动的那个 dataflow 之后，再结束它。

```bash
ss -ltnp | grep 8443
pkill -INT -f "dora run vr_teleop/dataflows/webxr.yaml"   # 按实际启动的 dataflow 填
```

### `uv: command not found`、找不到 `codex`、找不到 `cargo`

**原因**：非交互的 SSH 会话不加载 `~/.bashrc`，这些工具所在的目录不在 PATH 里。

**处理**：

```bash
export PATH=$HOME/.local/bin:$HOME/.cargo/bin:$HOME/node/bin:$PATH
```

### colcon 编译时报找不到 `catkin_pkg`

**原因**：CMake 选中了 `~/.local/bin/python3.12`，那个 Python 里没有 `catkin_pkg`。

**处理**：编译时加上 `-DPython3_EXECUTABLE=/usr/bin/python3`，完整命令见 [SETUP 第 3 节](SETUP.zh-CN.md#3-ros-2-jazzy-与工作区)。

### 导入 rclpy 或消息类型时崩溃，提示与 numpy 有关

**原因**：VR 虚拟环境里的 numpy 被升级到了 2.x，而系统 ROS 的 C 扩展是按 numpy 1.26 编译的。

**处理**：不要在 `vr_teleop/.venv` 里手动 `pip install`。删掉虚拟环境，再用 `vr_teleop/scripts/setup_venv.sh` 按 lock 文件重建。

## 头显连接

### Quest 浏览器打不开页面，或提示证书错误后无法继续

**原因**：通过 `adb reverse` 访问时，地址是 `https://localhost:8443/`，服务器证书的 SAN 里必须有 `localhost`。

**检查**：

```bash
openssl x509 -in vr_teleop/config/tls/server.crt -noout -ext subjectAltName
adb reverse --list          # 应看到 tcp:8443 tcp:8443
```

**处理**：如果 SAN 里没有 `localhost`，删掉 `vr_teleop/config/tls/`，重新运行 `vr_teleop/scripts/prepare_tls.sh` 生成证书。

### 页面能打开，但 Start 没反应或看不到视频

**原因**：单独转发 TCP 8443 可以加载网页和交换连接参数。视频、手柄位姿和按键还需要一条可达的 WebRTC 连接。

**处理**：

- 纯 USB 连接时，唤醒头显，运行 `vr_teleop/scripts/usb_webxr.sh` 并在头显刷新 `https://localhost:8443/`。
- 使用局域网时，确认头显和主机可以直接互相访问。
- 检查主机防火墙有没有拦截 UDP：`sudo ufw status`。
- 主机上能看到 WebRTC 连接建立、但收不到帧时，先用 `camera_preview` 单独排查相机这一段。

### 进入 VR 之后机械臂不动

头显状态牌显示 IK 的两个锁存状态。主机上可用 `ros2 topic echo /vr/enable --qos-durability transient_local --once` 查看使能，将话题换成 `/vr/active` 查看接管。

| 按右手 B 后的状态 | 从哪里查 |
| --- | --- |
| 仍显示「已暂停」 | 用 `ros2 topic echo /vr/webxr/toggle` 监听，再按一次 B，应收到一条消息。若没有，唤醒两个手柄，用 `ros2 topic echo /vr/right/b --qos-reliability best_effort` 检查按键。若有，确认 `/openarm_vr_ik` 的 `input_source` 为 `webxr`。 |
| 显示「等待接管…」 | B 已生效。用 `ros2 topic delay /vr/webxr/right/target` 和对应的 `left` 话题检查目标年龄。首次接管要求双手均有 500 ms 内的目标。头部参考和手柄位姿须在同一帧里出现。更新 WebXR 后重启 dataflow 并刷新头显页面，以加载配套的时钟同步代码。 |
| 两手目标新鲜，仍在等待 | 检查 `/joint_states` 与两侧 JTC 的 `controller_state` 是否持续更新，确认两侧 MIT 处于 `impedance`。`ros2 control list_controllers --chained-interfaces` 应显示两侧 JTC active 且连接到 MIT。真机另需完成电机使能。 |

## 相机

### 相机节点启动时报 `No color MJPG profile ...`，然后退出

**原因**：请求的分辨率、帧率组合，相机不支持。

**处理**：从报错列出的组合中选择一个，在 `head_sensors.launch.py` 上显式传 `width:=... height:=... fps:=...`。

### 相机节点打不开设备

**原因**：相机同一时刻只能被一个进程打开，或者序列号对不上。

**检查与处理**：

- 用 `fuser /dev/video*` 检查采集进程；VR 和对话应用只订阅 ROS 话题，不应打开设备。
- 用 `lsusb -v -d 2bc5:0800 | grep iSerial` 读出序列号，核对 ROS 驱动的 `serial` 参数。
- 用 `lsusb -t` 确认相机走的是 USB 3（显示 5000M）。

### 开视频后，遥操作的参考频率明显下降

**原因**：在软件编码路径下，WebXR 节点要在 Python 里先解 MJPEG、再软件编码，单这一项就占将近一个核。主机只有 4 核，这会挤占控制链的 CPU。

**处理**：

- 用 GPU 硬件编码，见 [SETUP 第 7 节](SETUP.zh-CN.md#7-gpu-硬件编解码可选)。
- 或者降低分辨率，例如给相机加上 `--width 640 --height 480`。

### `vainfo` 报 `iHD_drv_video.so init failed`，或报 `has no function __vaDriverInit_1_0`

**原因**：

- 前一个错误：用的是系统自带的 iHD 24.1，它在 xe 内核驱动下无法初始化。
- 后一个错误：新驱动是自己编译的，但运行时加载的还是系统的旧 libva 2.20。

**处理**：运行时把下面三个环境变量都设上，再检查当前用户是否在 `render` 组里。

```bash
LD_LIBRARY_PATH=$HOME/opt/intel-media/lib
LIBVA_DRIVERS_PATH=$HOME/opt/intel-media/lib/dri
LIBVA_DRIVER_NAME=iHD
```

### 没有 `/dev/dri/renderD128`

**原因**：xe 驱动没有接管核显。RT 内核不能用 i915。

**处理**：确认 `/etc/modprobe.d/xe-openarm.conf` 存在并已写进 initramfs。想不重启马上生效，可以执行：

```bash
sudo modprobe -r xe && sudo modprobe xe force_probe=46d3
```

## 控制链

### 某个关节持续报 `feedback timeout`

**原因**：这个关节的电机不回包，常见是供电、电机线或连接器问题。激活时缺少新鲜样本会报告 `Activation refused, missing fresh/ready feedback`，随后列出轴名、未匹配的帧数及最后一个未匹配 ID。运行中 `feedback_timeout_action:=stop`（默认）使超时侧停机，`warn` 会继续使用最后的反馈。

**处理**：

- 停掉控制链后用 `openarm-can-health can1 3 7` 只读检查，`recv/sent` 为 0 的那个 ID 就是不回包的电机（ID 1–7 对应 joint1–7）。
- 检查该电机的电源指示灯、电机线和连接器，重新上电后再检查一次。
- 用 `ip -br link | grep can` 确认接口是 UP。

### 日志出现 `motor status (0)`

**原因**：电机回报自己处于失能状态，例如短时掉电后重新上电。硬件接口每 100 ms 至多补发一次使能帧。在默认 `stop` 配置下，300 ms 内仍无 `ENABLED` 确认会报告 `ENABLED confirmation timeout` 并撤销整侧命令权。

**处理**：偶发一次无需处理。持续出现时，说明电机反复掉使能，检查该电机的供电和线缆。重新使能后电机立刻按当前参考出力，注意手臂会被拉回参考位置。

### 运行中出现 `Overrun detected!`

**处理**：

- 先确认 `ros2_control_node` 的启动日志里有 `FIFO RT scheduling policy with priority 50`。
- 再查看主机上同时还在运行哪些高负载进程，例如视频编码、编译、压测。
- 延迟的基线和优化方向见 [RT_KERNEL.zh-CN.md](RT_KERNEL.zh-CN.md)。

### 关闭 MoveIt 后 `move_group` 以 `-11` 退出

本机 Jazzy 的 MoveIt 2.12.4 在双臂假硬件上复现过退出时的段错误，回溯位于 `TrajectoryExecutionManager` 析构过程。验收时分别核对运行中的 action 结果与关停阶段的子进程退出码。冒烟脚本仅将关停期间的 `move_group -11` 记为已知问题。

### 遥操作退出后，MoveIt 无法执行

暂停 VR，确认 `/vr/enable` 和 `/vr/active` 均为 `false`。IK 的最后一个保持点生效后，两侧 JTC 轨迹话题应停止收到 IK 命令。确认两侧 JTC 为 active、MIT 为 chained 后再发送 MoveIt 目标。见[停止与恢复](OPERATION.zh-CN.md#停止与恢复)。
