<!-- Copyright 2026 linge. SPDX-License-Identifier: Apache-2.0 -->

# 安装与环境

本文按顺序说明，怎样从一台全新的 Ubuntu 24.04 x86-64 主机，把整套系统装到可以运行。文中的版本号和路径都以当前控制主机为准。这台主机是 Intel N250 NUC（4 核，11 GiB 内存），用户名 `minipc`，仓库位于 `/home/minipc/openarm`。

只跑假硬件时，可以跳过第 1 节的电机部分、第 2 节的 RT 内核，以及第 6、7 节的相机和 GPU。

先将本仓库克隆到本机，检出包含 `src/nursing_openarm_model/urdf/nursing_openarm.urdf` 的版本。后续服务安装脚本和编译命令均在此目录运行。

```bash
git clone <本仓库> /home/minipc/openarm
cd /home/minipc/openarm
```

## 1. 硬件与连接

| 设备 | 连接方式 | 主机上的名字 |
| --- | --- | --- |
| OpenArm 左臂、右臂 | 各接一个 gs_usb CAN FD 适配器（USB `1d50:606f`），仲裁段 1 Mbps，数据段 5 Mbps | `can1`、`can0` |
| Orbbec Gemini 335 头部相机 | USB 3（`2bc5:0800`）。必须插 USB 3 口，`lsusb -t` 里应显示 5000M | 序列号 `CP0T963000FC` |
| Meta Quest（已测试 Quest Pro） | 和主机在同一局域网，同时用 USB 线连 adb | `adb devices` 能列出 |

### CAN 自动恢复

默认右臂为 `can0`、左臂为 `can1`。`openarm-can-setup.service` 监视这两个接口：

| 文件 | 作用 |
| --- | --- |
| `/etc/default/openarm-can-setup` | 被监视的接口（`can0 can1`）和检查周期（1 s） |
| `/usr/local/libexec/openarm-can-setup` | `openarm-can-setup.service` 常驻运行它。发现接口 down 时，用 `bitrate 1000000 dbitrate 5000000 fd on` 重新拉起 |

在仓库根目录安装服务：

```bash
sudo ./service/openarm-can-setup/install.sh can0 can1
systemctl is-enabled openarm-can-setup.service
```

检查方法：`ip -br link | grep can` 应看到 `can0`、`can1` 都是 `UP`。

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

在 rosdep 中登记本机的 CAN、Orbbec SDK 和 TI2 解压库映射：

```bash
sudo tee /etc/ros/rosdep/openarm-local.yaml >/dev/null <<'EOF'
openarm_can:
  ubuntu:
    noble: [libopenarm-can-dev]
orbbecsdk:
  ubuntu:
    noble: [orbbecsdk]
liblzo2-2:
  ubuntu:
    noble: [liblzo2-2]
EOF
echo 'yaml file:///etc/ros/rosdep/openarm-local.yaml' | sudo tee /etc/ros/rosdep/sources.list.d/10-openarm-local.list
rosdep update --rosdistro jazzy
```

### 编译工作区

先安装第 6 节的 Orbbec SDK，否则 `openarm_head_camera` 无法配置。要运行融合测试，先创建第 6 节的 OpenVINO venv。

在仓库根目录打开干净的构建 shell。控制主机的 `~/.bashrc` 会自动加载旧工作区，单独再执行 `source /opt/ros/jazzy/setup.bash` 仍会保留已加载的包路径。

```bash
cd /home/minipc/openarm
env -i HOME="$HOME" USER="$USER" LANG=C.UTF-8 PATH="$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin" bash --noprofile --norc
source /opt/ros/jazzy/setup.bash
```

#### 已有工作区迁移

先按[编译工作区](#编译工作区)进入只加载 Jazzy 的干净 shell。首次安装可直接进入[构建与检查](#构建与检查)。已有工作区拉取护理车模型后，在停机维护窗口移走旧包的构建缓存和安装目录。下面的命令适用于本仓库默认的 colcon `isolated` 布局，只备份护理车包及已退役的描述包，保留工作区内的其他安装。

```bash
(
  set -e
  test "$(cat install/.colcon_install_layout)" = isolated
  packages=$(colcon list --packages-up-to openarm openarm_care_motions openarm_skills --names-only)
  mkdir -p processing
  backup=$(mktemp -d "$PWD/processing/nursing-packages.XXXXXX")
  for tree in build install; do
    mkdir -p "$backup/$tree"
    for pkg in $packages openarm_description; do
      if [[ -d "$tree/$pkg" ]]; then mv "$tree/$pkg" "$backup/$tree/"; fi
    done
  done
  echo "$backup"
)
```

#### 构建与检查

继续使用同一 shell。先安装第 5 节的 `uv` 并同步锁定的 VR 环境。默认 bringup 启动 IK，`openarm_vr_ik` 在 CMake 配置时也要用这个环境注册 Python 测试。

```bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
vr_teleop/scripts/setup_venv.sh
MAKEFLAGS=-j2 colcon build --packages-up-to openarm openarm_care_motions openarm_skills openarm_thermal_fusion
source setup.bash
ros2 pkg prefix --share nursing_openarm_model
test -s "$(ros2 pkg prefix --share nursing_openarm_model)/urdf/nursing_openarm.urdf"
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py --show-args
colcon test --packages-select nursing_openarm_model openarm_mit_controller openarm_gripper_controller openarm_mit_bringup openarm_vr_ik --return-code-on-test-failure
```

模型路径应为 `/home/minipc/openarm/install/nursing_openarm_model/share/nursing_openarm_model`。`ros2 pkg prefix openarm_description` 应报告找不到包。构建完成后，在新运行终端加载 `source setup.bash`，使控制链、IK 和对话应用使用同一份安装。

`colcon_defaults.yaml` 将包发现范围设为 `src/`，使用系统 Python `/usr/bin/python3`、`RelWithDebInfo` 和符号链接安装。默认最多同时构建两个包，`MAKEFLAGS=-j2` 将每个包的 Make 编译任务也限制为两个。

## 4. 代码来源

护理车模型与 ROS、VR 源码由主仓库直接管理。整车 CAD 与双臂网格的来源见[模型说明](../src/nursing_openarm_model/README.md#资源来源)，上游项目的本地补丁见[根 README](../README.md#上游代码的本地补丁)。

## 5. VR 遥操作的 Python 环境

`vr_teleop/` 用 [uv](https://docs.astral.sh/uv/) 管理独立环境。首次安装 `uv`：

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$PATH"
```

[构建与检查](#构建与检查)中的 `vr_teleop/scripts/setup_venv.sh` 用 `/usr/bin/python3.12` 创建或复用 `vr_teleop/.venv`，按 `vr_teleop/uv.lock` 同步 Mink、MuJoCo 和 DAQP。源码和已有环境一并更新后，IK 从本包加载生成的整车 MJCF。

- `--system-site-packages` 让该环境使用 Jazzy 的 rclpy 和 ROS 消息类型。`run.sh` 为所有 dataflow 加载 `setup.bash`。
- **numpy 必须保持 1.26.4**：系统 ROS 的 C 扩展是按 numpy 1.x 编译的。numpy 升到 2.x 后，rclpy 和消息类型会在导入时崩溃。所以不要往这个环境里装要求 numpy 2 的包，例如 `pyorbbecsdk2`。相机改用 C++ 节点，就是这个原因。

venv 里写死了绝对路径。挪动 `vr_teleop/` 目录后，要先删掉 `vr_teleop/.venv` 再重新运行 `setup_venv.sh`。

检查方法：

```bash
source setup.bash
vr_teleop/.venv/bin/python -c "import daqp, mink, mujoco; from openarm_vr_ik.solver import ArmSetup; ArmSetup()"
vr_teleop/.venv/bin/python -m pytest -q vr_teleop/tests
```

## 6. 头部相机节点（可选）

ROS 驱动 `openarm_head_camera` 独占 Gemini，`openarm_thermal_camera` 读取 TI2。可选的 C++20 dora 节点 `openarm-ros-camera` 订阅 ROS JPEG，不打开 USB 设备。

| 依赖 | 本机版本 | 安装方式 |
| --- | --- | --- |
| Orbbec SDK | 2.10.6（包名 `orbbecsdk`，装在 `/usr/local/lib`） | 从 [OrbbecSDK v2 的 Release 页](https://github.com/orbbec/OrbbecSDK_v2/releases)下载 amd64 deb，用 `sudo dpkg -i` 安装。安装时会一并装上 udev 规则 |
| CLI11 | 2.4.1 | `sudo apt install libcli11-dev` |
| FFmpeg 开发包 | 6.1.1 | `sudo apt install libavcodec-dev libavfilter-dev libavutil-dev`，仅用于 VR 编码（第 7 节） |
| Rust | 1.100.0 | `curl https://sh.rustup.rs -sSf \| sh`，装到 `~/.rustup` 和 `~/.cargo` |
| dora C++ 节点 API | v0.5.0 | 从源码编译，见下文。版本必须和 venv 里的 `dora-rs==0.5.0` 一致 |

```bash
# dora C++ API（只需编译一次，产物在 ~/opt/dora-rs-0.5.0/target/）
git clone --branch v0.5.0 https://github.com/dora-rs/dora ~/opt/dora-rs-0.5.0
(cd ~/opt/dora-rs-0.5.0 && cargo build -j2 --locked --release --package dora-node-api-cxx)

# 相机节点
cd /home/minipc/openarm
source setup.bash
cmake -S vr_teleop/nodes/head_camera -B vr_teleop/nodes/head_camera/build -DCMAKE_BUILD_TYPE=Release
cmake --build vr_teleop/nodes/head_camera/build -j2
```

CMake 默认从 `~/opt/dora-rs-0.5.0` 找 dora。放在别的位置时，配置时加 `-DDORA_ROOT=<路径>`。

TI2、融合运行时及标定工具（在仓库根目录）：

```bash
sudo apt install python3-venv python3-usb liblzo2-2 python3-opencv ros-jazzy-cv-bridge \
  ros-jazzy-message-filters ros-jazzy-rqt-reconfigure ros-jazzy-rqt-image-view ros-jazzy-compressed-image-transport
sudo install -m 644 src/openarm_thermal_camera/udev/70-atk-ti2.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=usb --attr-match=idVendor=1a86 --attr-match=idProduct=9001
python3 -m venv --system-site-packages src/openarm_thermal_fusion/.venv
src/openarm_thermal_fusion/.venv/bin/pip install 'numpy<2' 'openvino==2026.4.1'
```

核显计算运行时见第 7.6 节。用 `lsusb -v -d 2bc5:0800 | grep iSerial` 核对 `head_sensors.launch.py` 的 `serial` 参数。分辨率、预览和往返测试见 [head_camera.md](../vr_teleop/docs/head_camera.md)。

## 7. GPU 硬件编解码（可选）

主机 CPU 只有 4 核。如果视频在 Python 里做软件编码（MJPEG 解码后再编码），单这一项就要吃掉将近一个核。所以相机节点改成在核显上完成全部视频处理：这块核显是 Alder Lake-N，带 QuickSync。相机输出的 4:2:2 MJPEG 先在 GPU 上解码，再用 `scale_vaapi` 转成 NV12，然后用 `h264_vaapi` 编码。整个过程画面一直留在 GPU 上，不回读到 CPU。WebXR 节点拿到的是编码好的 H264 包，直接交给 aiortc 打成 RTP 包，不做任何解码或编码。

| 1280×720@30，真相机 | 头显端解码帧率 | camera + webxr 的 CPU | 遥操作 reference（左） |
| --- | ---: | ---: | ---: |
| 不开视频 | — | — | 209 Hz |
| JPEG 软件编码 | 19 fps | 116% | 115 Hz |
| H264 硬件编码 | 30 fps | 42% | 158 Hz |

表中数据采自护理车模型迁移前的控制链。CPU 一栏以一个核满载为 100%。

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
      LD_LIBRARY_PATH: /home/minipc/opt/intel-media/lib:${LD_LIBRARY_PATH}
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

带相机的两个 dataflow（`webxr_camera`、`camera_preview`）默认用 `--codec h264`。不加这个参数时，相机节点按 `jpeg` 输出，也就是原样转发 JPEG，由 WebXR 节点在 CPU 上做软件编码。可以拿它来对比，或者在 GPU 不可用时作为后备。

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

### 7.6 OpenCL 与 OpenVINO（N250 / xe）

Noble 自带的 `intel-opencl-icd` 23.43 在本机枚举不到 GPU。保留当前 `xe` 内核驱动，只更新用户态。2026-12-09 核对的 Intel 最新正式版为 [compute-runtime 26.44.40734.8](https://github.com/intel/compute-runtime/releases/tag/26.44.40734.8)，配套 GmmLib 22.10.2 和 [IGC 2.43.9，build 23453](https://github.com/intel/intel-graphics-compiler/releases/tag/v2.43.9)。上游运行时验证平台是 Ubuntu 26.04；以下六个 amd64 包的依赖在本机 24.04 满足。调试符号不需要。

从仓库根目录执行。文件名和官方 SHA256 见[校验清单](intel-compute-26.44.sha256)。

```bash
(
  set -e
  sums=$PWD/docs/intel-compute-26.44.sha256
  cd "$(mktemp -d)"
  neo=https://github.com/intel/compute-runtime/releases/download/26.44.40734.8
  igc=https://github.com/intel/intel-graphics-compiler/releases/download/v2.43.9
  while read -r digest file; do
    case "$file" in intel-igc-*) base=$igc ;; *) base=$neo ;; esac
    curl -fL --retry 2 "$base/$file" -o "$file"
  done < "$sums"
  sha256sum -c "$sums"
  sudo apt-get --no-remove install ./*.deb clinfo
)
clinfo -l
src/openarm_thermal_fusion/.venv/bin/python -c 'import openvino as ov; print(ov.Core().available_devices)'
```

本机应分别列出 `Intel(R) Graphics` 和 `GPU`。保持第 7.3 节的环境变量仅作用于媒体进程，按[头部相机往返测试](../vr_teleop/docs/head_camera.md#往返测试)检查 H264；不要为 OpenCL 全局覆盖 `LD_LIBRARY_PATH`。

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
| CAN | `ip -br link \| grep can` | `can1`、`can0` 都是 UP |
| 相机 | `lsusb -t` | Orbbec 显示 5000M |
| 头显 | `adb devices` | 列出设备 |
| ROS 包 | `colcon test ...`（见第 3 节） | 全部通过 |
| VR 环境 | `vr_teleop/.venv/bin/python -m pytest -q vr_teleop/tests` | 全部通过 |
| 假硬件全链路 | [根 README 的快速开始](../README.md#快速开始假硬件) | 双手画圆，退出后恢复 trajectory 模式 |
