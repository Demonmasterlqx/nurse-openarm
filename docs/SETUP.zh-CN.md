<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 安装与环境

本文按顺序说明，怎样从一台全新的 Ubuntu 24.04 x86-64 主机，把整套系统装到可以运行。文中的版本号和路径都以当前控制主机为准。这台主机是 Intel N250 NUC（4 核，11 GiB 内存），用户名 `minipc`，仓库位于 `/home/minipc/openarm`。

只跑假硬件时，可以跳过第 1 节的电机部分、第 2 节的 RT 内核，以及第 6、7 节的相机和 GPU。

先将本仓库克隆到本机。后续服务安装脚本和编译命令均在此目录运行。

```bash
git clone <本仓库> /home/minipc/openarm
cd /home/minipc/openarm
```

## 1. 硬件与连接

| 设备 | 连接方式 | 主机上的名字 |
| --- | --- | --- |
| OpenArm 左臂、右臂 | 各接一个 gs_usb CAN FD 适配器（USB `1d50:606f`），仲裁段 1 Mbps，数据段 5 Mbps | `can_left`、`can_right` |
| Orbbec Gemini 335 头部相机 | USB 3（`2bc5:0800`）。必须插 USB 3 口，`lsusb -t` 里应显示 5000M | 序列号 `CP0T963000FC` |
| Meta Quest（已测试 Quest Pro） | 和主机在同一局域网，同时用 USB 线连 adb | `adb devices` 能列出 |

### CAN 接口命名与自动恢复

两个 CAN 适配器插入的先后顺序不固定，所以主机用两个 systemd 服务，按适配器的 USB 序列号固定接口名：

| 文件 | 作用 |
| --- | --- |
| `/etc/udev/rules.d/70-openarm-can-names.rules` | gs_usb 网卡出现时，触发 `openarm-can-names.service` |
| `/etc/default/openarm-can-names` | 序列号与接口名的对应关系，即 `CAN_NAMES="<序列号>=can_right <序列号>=can_left"` |
| `/usr/local/libexec/openarm-can-names` | 按序列号把网卡改名为 `can_left` 或 `can_right` |
| `/etc/default/openarm-can-setup` | 被监视的接口（`can_left can_right`）和检查周期（1 s） |
| `/usr/local/libexec/openarm-can-setup` | `openarm-can-setup.service` 常驻运行它。发现接口 down 时，用 `bitrate 1000000 dbitrate 5000000 fd on` 重新拉起 |

在各适配器对应的 `/sys/class/net/<接口名>/device/../serial` 读取序列号，核对左右接线后，在仓库根目录安装服务。示例假定右臂为 `can0`、左臂为 `can1`，请按本机接线替换。每个序列号和目标接口名各出现一次。

```bash
right_serial=$(cat /sys/class/net/can0/device/../serial)
left_serial=$(cat /sys/class/net/can1/device/../serial)
sudo ./service/openarm-can-names/install.sh "$right_serial=can_right" "$left_serial=can_left"
sudo ./service/openarm-can-setup/install.sh can_left can_right
systemctl is-enabled openarm-can-names.service openarm-can-setup.service
```

检查方法：`ip -br link | grep can` 应看到 `can_left`、`can_right` 都是 `UP`。

### 相机与头显的 udev 规则

- `/etc/udev/rules.d/99-obsensor-libusb.rules`：由 Orbbec SDK 安装，让普通用户也能访问相机。
- `/etc/udev/rules.d/99-meta-quest.rules`：内容是 `SUBSYSTEM=="usb", ATTR{idVendor}=="2833", MODE="0660", GROUP="plugdev", TAG+="uaccess"`，让 `plugdev` 组的用户能直接运行 adb。

`minipc` 用户需要加入以下这些组：

| 组 | 用途 |
| --- | --- |
| `plugdev` | adb |
| `video` | 相机、GPU |
| `realtime` | 实时调度 |
| `render` | GPU 硬件编码 |

```bash
sudo groupadd -f realtime                                # 实时权限见第 2 节
sudo usermod -aG plugdev,video,realtime,render minipc   # 重新登录后生效
```

## 2. PREEMPT_RT 内核

控制主机默认引导自己编译的主线 PREEMPT_RT 内核 `6.18.65-rt-openarm`，HZ=1000。源码、两个 deb 安装包和构建日志都放在 `~/rt-kernel/`。在另一台同型号主机上，可以直接安装这两个 deb：

```bash
sudo dpkg -i ~/rt-kernel/linux-image-6.18.65-rt-openarm_6.18.65-2_amd64.deb \
             ~/rt-kernel/linux-headers-6.18.65-rt-openarm_6.18.65-2_amd64.deb
```

实时权限由 `/etc/security/limits.d/90-openarm-realtime.conf` 配置。它给 `realtime` 组设了 `rtprio 98` 和 `memlock unlimited`。

内核配置、GRUB 默认项的固定方法、回退步骤和延迟实测，见 [RT_KERNEL.zh-CN.md](RT_KERNEL.zh-CN.md)。

> PREEMPT_RT 内核不能使用 i915 显卡驱动（Kconfig 里写着 `depends on !PREEMPT_RT`），核显改由 xe 驱动接管，见第 7 节。

检查方法：`uname -r` 输出 `6.18.65-rt-openarm`。`ros2_control_node` 启动后，日志里应出现 `Successful set up FIFO RT scheduling policy with priority 50`。

## 3. ROS 2 Jazzy 与工作区

### 软件源与系统包

ROS 2 的 apt 源由官方的 `ros2-apt-source` 配置，在国内主机上换成了清华镜像。`libopenarm-can-dev` 来自 OpenArm 的 PPA。

```bash
sudo add-apt-repository ppa:openarm/main
sudo apt install ros-jazzy-desktop ros-dev-tools \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-moveit \
  libopenarm-can-dev openarm-can-utils
```

`openarm_ros2` 在 `package.xml` 里把 CAN 库的依赖名写作 `openarm_can`，而系统里对应的 apt 包叫 `libopenarm-can-dev`。所以要在 rosdep 里登记这个映射：

```bash
sudo tee /etc/ros/rosdep/openarm-local.yaml >/dev/null <<'EOF'
openarm_can:
  ubuntu:
    noble: [libopenarm-can-dev]
EOF
echo 'yaml file:///etc/ros/rosdep/openarm-local.yaml' | sudo tee /etc/ros/rosdep/sources.list.d/10-openarm-local.list
rosdep update --rosdistro jazzy
```

### 编译工作区

```bash
cd /home/minipc/openarm
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DPython3_EXECUTABLE=/usr/bin/python3
source setup.bash
colcon test --base-paths src --packages-select openarm_mit_controller openarm_gripper_controller openarm_mit_bringup
```

- **必须显式指定 `-DPython3_EXECUTABLE=/usr/bin/python3`。** `~/.local/bin` 下还有一个 uv 装的 Python 3.12，CMake 可能会选中它，而那个 Python 里没有 `catkin_pkg`，编译会失败。
- **编译只用两个并行任务。** 主机只有 4 核，开满容易耗尽内存。
- **`setup.bash` 已写入 `~/.bashrc`。** 新开的交互式终端会自动加载 ROS 和本工作区。非交互的 SSH 命令不会加载 `~/.bashrc`，需要手动 `source setup.bash`。

## 4. 分支

主仓库的工作分支是 `doctor-openarm`。`openarm_ros2`、`openarm_description`、`openarm_teleop`、`dora-openarm-webxr` 这四个上游项目已经并入主仓库，不再是子模块，普通 `git clone` 就能拿到全部代码。相对上游的补丁见[根 README](../README.md#上游代码的本地补丁)。

## 5. VR 遥操作的 Python 环境

`vr_teleop/` 用 [uv](https://docs.astral.sh/uv/) 管理一个独立的虚拟环境，所有依赖版本都锁在 `vr_teleop/uv.lock` 里。

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh     # 装到 ~/.local/bin/uv，当前版本 0.13.7
export PATH=$HOME/.local/bin:$PATH                   # 非交互 SSH 默认找不到 uv
cd /home/minipc/openarm
vr_teleop/scripts/setup_venv.sh
```

`setup_venv.sh` 会用系统的 `/usr/bin/python3.12` 建 `vr_teleop/.venv`，再执行 `uv sync --locked`。需要注意两点：

- **`--system-site-packages`**：rclpy 和 ROS 消息类型直接用系统 ROS Jazzy 自带的，不重复安装。所以运行前必须先 `source setup.bash`，`vr_teleop/scripts/run.sh` 会自动加载。
- **numpy 必须保持 1.26.4**：系统 ROS 的 C 扩展是按 numpy 1.x 编译的。numpy 升到 2.x 后，rclpy 和消息类型会在导入时崩溃。所以不要往这个环境里装要求 numpy 2 的包，例如 `pyorbbecsdk2`。相机改用 C++ 节点，就是这个原因。

venv 里写死了绝对路径。挪动 `vr_teleop/` 目录后，要先删掉 `vr_teleop/.venv` 再重新运行 `setup_venv.sh`。

检查方法：

```bash
vr_teleop/.venv/bin/python -c "import numpy, vr_teleop; print(numpy.__version__)"   # 1.26.4
source setup.bash && vr_teleop/.venv/bin/python -m pytest -q vr_teleop/tests
```

## 6. 头部相机节点（可选）

相机节点 `openarm-orbbec-camera` 是用 C++20 写的 dora 节点，源码在 `vr_teleop/nodes/head_camera/`。只有带相机的 dataflow 才用到它。

| 依赖 | 本机版本 | 安装方式 |
| --- | --- | --- |
| Orbbec SDK | 2.10.6（包名 `orbbecsdk`，装在 `/usr/local/lib`） | 从 [OrbbecSDK v2 的 Release 页](https://github.com/orbbec/OrbbecSDK_v2/releases)下载 amd64 deb，用 `sudo dpkg -i` 安装。安装时会一并装上 udev 规则 |
| CLI11 | 2.4.1 | `sudo apt install libcli11-dev` |
| FFmpeg 开发包 | 6.1.1 | `sudo apt install libavcodec-dev libavutil-dev`，用于 GPU 编码（第 7 节） |
| Rust | 1.100.0 | `curl https://sh.rustup.rs -sSf \| sh`，装到 `~/.rustup` 和 `~/.cargo` |
| dora C++ 节点 API | v0.5.0 | 从源码编译，见下文。版本必须和 venv 里的 `dora-rs==0.5.0` 一致 |

```bash
# dora C++ API（只需编译一次，产物在 ~/opt/dora-rs-0.5.0/target/）
git clone --branch v0.5.0 https://github.com/dora-rs/dora ~/opt/dora-rs-0.5.0
(cd ~/opt/dora-rs-0.5.0 && cargo build -j2 --locked --release --package dora-node-api-cxx)

# 相机节点
cd /home/minipc/openarm
cmake -S vr_teleop/nodes/head_camera -B vr_teleop/nodes/head_camera/build -DCMAKE_BUILD_TYPE=Release
cmake --build vr_teleop/nodes/head_camera/build -j2
```

CMake 默认从 `~/opt/dora-rs-0.5.0` 找 dora。放在别的位置时，配置时加 `-DDORA_ROOT=<路径>`。

换了相机的话，用 `lsusb -v -d 2bc5:0800 | grep iSerial` 读出新序列号，改到 dataflow 中 `camera` 节点的 `--serial` 参数里。序列号、分辨率、预览和往返测试见 [head_camera.md](../vr_teleop/docs/head_camera.md)。

## 7. GPU 硬件编解码（可选）

主机 CPU 只有 4 核。如果视频在 Python 里做软件编码（MJPEG 解码后再编码），单这一项就要吃掉将近一个核。所以相机节点改成在核显上完成全部视频处理：这块核显是 Alder Lake-N，带 QuickSync。相机输出的 4:2:2 MJPEG 先在 GPU 上解码，再用 `scale_vaapi` 转成 NV12，然后用 `h264_vaapi` 编码。整个过程画面一直留在 GPU 上，不回读到 CPU。WebXR 节点拿到的是编码好的 H264 包，直接交给 aiortc 打成 RTP 包，不做任何解码或编码。

| 1280×720@30，真相机 | 头显端解码帧率 | camera + webxr 的 CPU | 遥操作 reference（左） |
| --- | ---: | ---: | ---: |
| 不开视频 | — | — | 209 Hz |
| JPEG 软件编码 | 19 fps | 116% | 115 Hz |
| H264 硬件编码 | 30 fps | 42% | 158 Hz |

CPU 一栏以一个核满载为 100%。

### 7.1 内核驱动：xe

RT 内核用不了 i915（i915 的 Kconfig 里写着 `depends on !PREEMPT_RT`），只能让 xe 驱动强制接管这块核显：

```bash
echo 'options xe force_probe=46d3' | sudo tee /etc/modprobe.d/xe-openarm.conf
sudo update-initramfs -u -k 6.18.65-rt-openarm
# 不想重启，可以直接重新加载 xe：
sudo modprobe -r xe && sudo modprobe xe force_probe=46d3
```

装好后应该能看到 `/dev/dri/renderD128`，并且 `lspci -k -s 00:02.0` 显示 `Kernel driver in use: xe`。

### 7.2 用户态驱动：自编 libva + iHD

Ubuntu 24.04 自带的 iHD 24.1 在 xe 下初始化失败。因此另外编译一套用户态驱动，装到 `~/opt/intel-media`，系统里原有的库不动：

| 组件 | 版本 |
| --- | --- |
| GmmLib | 22.10.2 |
| libva | 2.24.1 |
| iHD（media-driver） | 26.4.3 |

构建脚本是 `~/processing/hwcodec/build_media.sh`，源码在 `~/opt/src/`。在 4 核上编完要 40 分钟左右。脚本的步骤是：

```bash
sudo apt install autoconf automake libtool libdrm-dev libavcodec-dev libavutil-dev
P=$HOME/opt/intel-media
cd ~/opt/src
git clone --depth 1 --branch intel-gmmlib-22.10.2 https://github.com/intel/gmmlib
git clone --depth 1 --branch 2.24.1 https://github.com/intel/libva
git clone --depth 1 --branch intel-media-26.4.3 https://github.com/intel/media-driver
cmake -S gmmlib -B gmmlib/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$P
cmake --build gmmlib/build -j3 && cmake --install gmmlib/build
(cd libva && ./autogen.sh --prefix=$P --libdir=$P/lib --with-drivers-path=$P/lib/dri && make -j3 && make install)
export PKG_CONFIG_PATH=$P/lib/pkgconfig
cmake -S media-driver -B media-driver/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$P \
  -DCMAKE_INSTALL_LIBDIR=lib -DENABLE_NONFREE_KERNELS=ON -DBUILD_CMRTLIB=OFF -DMEDIA_BUILD_FATAL_WARNINGS=OFF
cmake --build media-driver/build -j3 && cmake --install media-driver/build
```

必须先装好新版 libva，再编译 media-driver。media-driver 26.x 用到了 libva 2.20 里没有的常量（`VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_3`）。

### 7.3 运行时环境与权限

相机节点用的是系统的 libavcodec。要让它加载新编译的 libva 和 iHD，带相机的 dataflow 在 `camera` 节点上设置了三个环境变量：

```yaml
    env:
      LD_LIBRARY_PATH: /home/minipc/opt/intel-media/lib
      LIBVA_DRIVER_NAME: iHD
      LIBVA_DRIVERS_PATH: /home/minipc/opt/intel-media/lib/dri
```

dataflow 里写的是绝对路径。换主机或换用户名时，要把这三处路径一起改掉。

运行用户还要在 `render` 组里（第 1 节已经加入）。

检查方法：

```bash
LD_LIBRARY_PATH=$HOME/opt/intel-media/lib LIBVA_DRIVERS_PATH=$HOME/opt/intel-media/lib/dri LIBVA_DRIVER_NAME=iHD \
  vainfo --display drm --device /dev/dri/renderD128
```

输出里应该有 `VAProfileH264ConstrainedBaseline : VAEntrypointEncSlice` 和 `VAProfileJPEGBaseline : VAEntrypointVLD`。

### 7.4 编码参数

带相机的两个 dataflow（`v1/webxr_camera`、`v1/camera_preview`）默认用 `--codec h264`。不加这个参数时，相机节点按 `jpeg` 输出，也就是原样转发 JPEG，由 WebXR 节点在 CPU 上做软件编码。可以拿它来对比，或者在 GPU 不可用时作为后备。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--codec` | `jpeg`（dataflow 里设为 `h264`） | `jpeg` 或 `h264` |
| `--bitrate` | `4000000` | H264 码率，单位 bit/s。720p30 下平均约 16.7 kB/帧 |
| `--gop` | `30` | 每隔多少帧出一个 IDR。丢包后最长要等这么久才能恢复画面 |

H264 的 profile 是 Constrained Baseline 3.1，不用 B 帧，每个 IDR 前都带 SPS/PPS。WebXR 节点在 SDP 里只接受 H264。webxr 节点给相机输入留了 4 个队列位置。原因是 P 帧依赖前面的帧，调度出现短暂停顿时，前面的帧不能被丢掉。

### 7.5 回滚

```bash
sudo rm /etc/modprobe.d/xe-openarm.conf && sudo update-initramfs -u -k 6.18.65-rt-openarm
mv ~/opt/intel-media ~/opt/intel-media.disabled
```

然后把两个带相机的 dataflow 里 `camera` 节点的 `--codec h264` 去掉，再删掉它的 `env:`。

## 8. TLS 证书与头显

WebXR 只能在 HTTPS 页面里运行，所以 WebXR 节点需要一张证书。

```bash
vr_teleop/scripts/prepare_tls.sh
```

这个脚本会在 `vr_teleop/config/tls/` 下生成根 CA（`root.crt`）和服务器证书（`server.crt`、`server.key`）。目录里已经有证书时，它不会覆盖。`vr_teleop/scripts/run.sh` 会自动使用这里的证书。

服务器证书的 SAN 同时包含 `localhost`、`127.0.0.1`、`<主机名>.local` 和本机所有的非回环 IPv4。其中 `localhost` 不能少：头显通过 `adb reverse` 访问时，地址是 `https://localhost:8443/`，SAN 里没有 `localhost` 的话，浏览器会拒绝这张证书。

在头显上，第一次打开页面会提示证书不受信任，选择继续访问即可。

头显端的准备：

1. 打开开发者模式，用 USB 线连上主机，在头显里允许 USB 调试。然后在主机上执行 `adb devices`，应能看到设备。
2. 让头显和主机连到同一个局域网。页面走 adb 转发的 TCP，WebRTC 视频走 UDP，而 `adb reverse` 不转发 UDP，所以视频必须直接走局域网。

## 9. 自检清单

| 检查 | 命令 | 期望结果 |
| --- | --- | --- |
| 内核 | `uname -r` | `6.18.65-rt-openarm` |
| CAN | `ip -br link \| grep can` | `can_left`、`can_right` 都是 UP |
| 相机 | `lsusb -t` | Orbbec 显示 5000M |
| 头显 | `adb devices` | 列出设备 |
| ROS 包 | `colcon test ...`（见第 3 节） | 全部通过 |
| VR 环境 | `vr_teleop/.venv/bin/python -m pytest -q vr_teleop/tests` | 全部通过 |
| 假硬件全链路 | [根 README 的快速开始](../README.md#快速开始假硬件) | 双手画圆，退出后恢复 trajectory 模式 |
