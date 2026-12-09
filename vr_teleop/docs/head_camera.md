<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 头部相机

用 USB 3 数据线将 Orbbec Gemini 335 接到主机。只有 `openarm_head_camera` 使用 SDK；C++20 dora 节点 `openarm-ros-camera` 订阅 `/head_camera/color/image_raw/compressed` 并复用原有 VAAPI H264 编码器。

## 构建

C++ 节点 API 来自 `dora-rs/dora` 的 `v0.5.0` 标签，与 teleop 的 dora 版本一致。本机在 `~/opt/dora-rs-0.5.0` 已有编译产物。首次构建该 API 时运行以下命令。

```bash
git clone --branch v0.5.0 https://github.com/dora-rs/dora ~/opt/dora-rs-0.5.0
(cd ~/opt/dora-rs-0.5.0 && cargo build -j2 --locked --release --package dora-node-api-cxx)
```

在 OpenArm 仓库根目录构建采集节点并读取相机序列号。若 dora 源码在别处，在配置 CMake 时传 `-DDORA_ROOT=/实际路径`。

```bash
source setup.bash
cmake -S vr_teleop/nodes/head_camera -B vr_teleop/nodes/head_camera/build -DCMAKE_BUILD_TYPE=Release
cmake --build vr_teleop/nodes/head_camera/build -j2
lsusb -v -d 2bc5:0800 | grep iSerial
```

## 序列号与预览

先按[启动与标定](../../docs/OPERATION.zh-CN.md#3-头部相机预览)启动 ROS 传感器。换相机时传 `serial:=<iSerial>`，调整采集传 `width:=640 height:=480 fps:=30`。不支持的 MJPG 组合会列出可用模式并退出。两个 dataflow 默认 `--codec h264`；其 `--fps` 仅设置编码器的标称帧率，不能改变相机 profile。环境和参数见 [SETUP 第 7 节](../../docs/SETUP.zh-CN.md#7-gpu-硬件编解码可选)。

生成 TLS 证书后即可单独启动预览。

```bash
vr_teleop/scripts/prepare_tls.sh
vr_teleop/scripts/run.sh camera_preview
```

在另一终端从仓库根目录检查 HTTPS 服务。

```bash
curl --cacert vr_teleop/config/tls/root.crt -fsS -o /dev/null -w '%{http_code}\n' https://localhost:8443/
```

先执行 `adb reverse tcp:8443 tcp:8443`，在头显打开 `https://localhost:8443/`（或局域网内的 `https://<主机名>.local:8443/`）并按 **Start**。左右眼看到同一画面，面板固定在会话开始时正前方 1.3 m 处，宽 1.5 m。视频走 WebRTC UDP，头显需要通过局域网访问主机。`adb reverse` 只能转发 TCP。在终端按 Ctrl+C 结束预览。

## 往返测试

将 `JPEG_FILE` 指向本地 JPEG 的绝对路径，即可从仓库根目录验证 WebXR 收到的 10 帧与原图逐字节相同。

```bash
source vr_teleop/.venv/bin/activate
(cd vr_teleop/nodes/head_camera/tests && JPEG_FILE=/绝对路径/frame.jpg dora run jpeg_roundtrip.yaml)
```

`h264_roundtrip.yaml` 用同一张 JPEG，经过本机 VAAPI 编码器和 WebXR 视频轨。测试在完整 JPEG 之间注入空帧和截断帧，编码器记录并跳过这两帧。61 个有效访问单元均解码成输入尺寸，第 0、30、60 帧为 IDR，前面各有 SPS/PPS。运行前要先设好 SETUP 第 7.3 节里的三个 LIBVA 环境变量。

```bash
(cd vr_teleop/nodes/head_camera/tests && JPEG_FILE=/绝对路径/frame.jpg dora run h264_roundtrip.yaml --stop-after 15s)
```
