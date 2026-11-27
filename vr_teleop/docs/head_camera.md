<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 头部相机

用 USB 3 数据线将头部的 Orbbec Gemini 335 接到主机。`openarm-orbbec-camera` 是原生 C++20 dora 节点，使用系统 Orbbec SDK（本机为 2.10.6）和 CLI11。WebXR 和 ROS 继续使用 `vr_teleop/.venv` 的 NumPy 1.26.4。

## 构建

C++ 节点 API 来自 `dora-rs/dora` 的 `v0.5.0` 标签，与 teleop 的 dora 版本一致。本机在 `~/opt/dora-rs-0.5.0` 已有编译产物。首次构建该 API 时运行以下命令。

```bash
git clone --branch v0.5.0 https://github.com/dora-rs/dora ~/opt/dora-rs-0.5.0
(cd ~/opt/dora-rs-0.5.0 && cargo build -j2 --locked --release --package dora-node-api-cxx)
```

在 OpenArm 仓库根目录构建采集节点并读取相机序列号。若 dora 源码在别处，在配置 CMake 时传 `-DDORA_ROOT=/实际路径`。

```bash
cmake -S vr_teleop/nodes/head_camera -B vr_teleop/nodes/head_camera/build -DCMAKE_BUILD_TYPE=Release
cmake --build vr_teleop/nodes/head_camera/build -j2
lsusb -v -d 2bc5:0800 | grep iSerial
```

## 序列号与预览

[v1 预览](../dataflows/v1/camera_preview.yaml)和[带相机遥操作](../dataflows/v1/webxr_camera.yaml)中 `camera` 节点的 `--serial` 已填头部相机 `CP0T963000FC`，换相机时改成 `iSerial` 最后一列。默认采集彩色 MJPG，1280×720、30 fps。两个 dataflow 都加了 `--codec h264`，在核显上转成 H264 再发出，环境和参数见 [SETUP 第 7 节](../../docs/SETUP.zh-CN.md#7-gpu-硬件编解码可选)。要调整，在同一行追加例如 `--width 640 --height 480 --fps 30`。若三项参数与相机的 MJPG 模式不匹配，节点会列出可用组合并退出。

把 `ROS_DOMAIN_ID` 设为本次测试域（例如 197），生成 TLS 证书后即可单独启动预览。

```bash
export ROS_DOMAIN_ID=197 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
vr_teleop/scripts/prepare_tls.sh
vr_teleop/scripts/run.sh v1 camera_preview
```

在另一终端从仓库根目录检查 HTTPS 服务。

```bash
curl --cacert vr_teleop/config/tls/root.crt -fsS -o /dev/null -w '%{http_code}\n' https://localhost:8443/
```

先执行 `adb reverse tcp:8443 tcp:8443`，在头显打开 `https://localhost:8443/`（或局域网内的 `https://<主机名>.local:8443/`）并按 **Start**。左右眼看到同一画面，面板固定在会话开始时正前方 1.3 m 处，宽 1.5 m。视频走 WebRTC UDP，头显需要通过局域网访问主机。`adb reverse` 只能转发 TCP。按右手 **B** 或在终端按 Ctrl+C 结束预览。

## 往返测试

将 `JPEG_FILE` 指向本地 JPEG 的绝对路径，即可从仓库根目录验证 WebXR 收到的 10 帧与原图逐字节相同。

```bash
source vr_teleop/.venv/bin/activate
(cd vr_teleop/nodes/head_camera/tests && JPEG_FILE=/绝对路径/frame.jpg dora run jpeg_roundtrip.yaml)
```

`h264_roundtrip.yaml` 用同一张 JPEG，经过真实的 VAAPI 编码器和 WebXR 视频轨验证：61 个访问单元都能解码出 1280×720，并且 IDR 出现在第 0、30、60 帧，每个 IDR 前都带 SPS/PPS。运行前要先设好 SETUP 第 7.3 节里的三个 LIBVA 环境变量。

```bash
(cd vr_teleop/nodes/head_camera/tests && JPEG_FILE=/绝对路径/frame.jpg dora run h264_roundtrip.yaml --stop-after 15s)
```
