# 头部相机与热像融合：2026-12-09 至 2026-12-10

**结论：P0 通过。** Intel 官方 compute-runtime 26.44.40734.8 在原 `xe` 内核驱动上枚举出 `Intel(R) Graphics`；OpenVINO 设备为 `['CPU', 'GPU']`（`p0-gpu-upgrade.log`）。显式指定 `GPU` 的两模型均完成推理，未启用 CPU 回退。此前 Noble 23.43 未枚举出平台（`p0-gpu.log`）。

主机为四核 Intel N250，核显 PCI ID `8086:46d3`，内核 `6.18.65-rt-openarm`。Intel 官方最新 release 发布于 2026-11-26，12 月 10 日复核仍为 26.44.40734.8。逐包下载、`sha256sum -c` 全部通过后，`apt-get --no-remove install ./*.deb` 升级两个包、新装四个。未改内核、`force_probe` 或 VAAPI 库路径。可执行步骤及校验清单见 [SETUP §7.6](../../docs/SETUP.zh-CN.md#76-opencl-与-openvinon250--xe)。

| 已安装的 amd64 包（官方下载） | SHA256 |
|---|---|
| [intel-opencl-icd 26.44.40734.8-0](https://github.com/intel/compute-runtime/releases/download/26.44.40734.8/intel-opencl-icd_26.44.40734.8-0_amd64.deb) | `9d54a23957cb695a9602d389e70d124b3734331a732e7e20074bb6894e221d22` |
| [intel-ocloc 26.44.40734.8-0](https://github.com/intel/compute-runtime/releases/download/26.44.40734.8/intel-ocloc_26.44.40734.8-0_amd64.deb) | `fc73b67627c85682c2f9c47266f30fe20922801a65e62f863923af07fd67617e` |
| [libze-intel-gpu1 26.44.40734.8-0](https://github.com/intel/compute-runtime/releases/download/26.44.40734.8/libze-intel-gpu1_26.44.40734.8-0_amd64.deb) | `9e0a335ffeee6d38974b275d074ef2a95c48ddddbd507af810418857278e8142` |
| [libigdgmm12 22.10.2](https://github.com/intel/compute-runtime/releases/download/26.44.40734.8/libigdgmm12_22.10.2_amd64.deb) | `053fceadb84a1d2f9a30a0d1bc9b16424b3f1a90cc49900fcd80aadcf25c8a4d` |
| [intel-igc-core-2 2.43.9 build 23453](https://github.com/intel/intel-graphics-compiler/releases/download/v2.43.9/intel-igc-core-2_2.43.9%2B23453_amd64.deb) | `552916f771d8ec69a04e88f7c5a760f29c9cb2302dbf721ebde2144eae94817f` |
| [intel-igc-opencl-2 2.43.9 build 23453](https://github.com/intel/intel-graphics-compiler/releases/download/v2.43.9/intel-igc-opencl-2_2.43.9%2B23453_amd64.deb) | `aec09bf2e1f30f6bfb79597a42b3f7d9935c5835c5cfbf863f28ceff48fc88d6` |

按头部相机文档重新构建测试程序，在 §7.3 的 VAAPI 环境下，以同一 JPEG 在升级前后运行 `h264_roundtrip.yaml`。两次均解码 61 张 1280×720 帧，第 0、30、60 帧为带 SPS/PPS 的 IDR，两个节点均成功退出。

## P0 测量

OpenVINO 2026.4.1，NumPy 1.26.4，OpenCV 4.6.0。同步调用，编译后预热 3 次、连续测 30 次；CPU 占用按进程 CPU 时间除以墙钟时间，100% 为一个逻辑核。整帧从 JPEG 解码到叠加图 JPEG 编码，含原图和 180° 两次检测，每个保留框做一次分割，不含采集等待或 ROS 传输。

| 设备 / 输入 | 操作 | 中位数 ms | P95 ms | CPU 占用 |
|---|---|---:|---:|---:|
| CPU / 单脸 | YOLO 单次 | 35.23 | 41.33 | 371.4% |
| CPU / 单脸 | Selfie 单次 | 82.31 | 83.34 | 371.4% |
| CPU / 单脸 | 整帧（2 检测 + 1 分割） | 187.53 | 220.37 | 369.2% |
| CPU / 真机空景 | YOLO 单次 | 36.66 | 63.62 | 317.1% |
| CPU / 真机空景 | 整帧（2 检测，无分割） | 102.67 | 105.40 | 366.8% |
| GPU / 单脸 | YOLO 单次 | 10.05 | 11.39 | 295.3% |
| GPU / 单脸 | Selfie 单次 | 40.83 | 40.94 | 111.8% |
| GPU / 单脸 | 整帧 | 92.33 | 92.83 | 312.2% |
| GPU / 真机空景 | YOLO 单次 | 10.35 | 11.15 | 293.9% |
| GPU / 真机空景 | 整帧 | 48.18 | 50.07 | 323.1% |

真机 ZIP 由参考 `preview.py` 采集，Gemini 1280×720 与 TI2 256×192 的接收时差为 −17.494 ms。两后端在此帧均未检出人脸。为覆盖分割与面温路径，另用 Matplotlib 样图 `grace_hopper.jpg` 居中放在 1280×720 画布上，配合成温度梯度，保存为 `p0-portrait-pair.zip`。两份输入均用零旋转、零平移、800 mm 工作距离。

下表为相同输入张量逐元素最大绝对误差：YOLO 对照 ONNX Runtime 1.23.2，按输出名取两方向最大值；Selfie 对照 ai-edge-litert 2.4.1，使用参考检测框的同一裁切。

| OpenVINO 设备 / 输入 | YOLO `output0` | YOLO `884` | YOLO `892` | Selfie `Identity` |
|---|---:|---:|---:|---:|
| CPU / 真机空景 | 8.39e-5 | 9.92e-5 | 2.03e-5 | 无人脸 |
| CPU / 合成单脸 | 5.72e-5 | 1.03e-4 | 1.92e-5 | 5.15e-5 |
| GPU / 真机空景 | 1.00901 | 0.98868 | 0.09632 | 无人脸 |
| GPU / 合成单脸 | 0.82972 | 0.63879 | 0.15743 | 0.24331 |

单脸样本的三个后端都得到框 `[563, 170, 175, 221]`、面温 36.2 °C、估计口温 37.33 °C。GPU 置信度为 0.817、取样 3271 像素；参考及 OpenVINO CPU 为 0.819、3282 像素。非逐位一致，但这两份输入中未改变人脸数、整像素框或面温。此项不验证真人测温准确度。

## 复测与交接

从仓库根目录运行（参考目录只读）：

```bash
ref=/home/minipc/code/try_align_camera_infrared
bench=processing/thermal_fusion
PYTHONPATH="$ref:$ref/.venv/lib/python3.12/site-packages" \
  src/openarm_thermal_fusion/.venv/bin/python -B "$bench/p0_benchmark.py" GPU "$bench/p0-portrait-pair.zip"
```

## 阶段与测试

| 阶段 | 提交 | 验证 |
|---|---|---|
| P0 基准、初次停止、核显复测 | `2ca55b2`、`cdf621e`、`5d45e50` | 原工作区 278 项、参考 8 项通过；OpenCL、GPU 推理及 VAAPI 结果如上 |
| P1 感知消息 | `7ce4f22` | 建立两个接口，Python 序列化/反序列化含 NaN 的人脸数组 |
| P2 Gemini | `f149c8b` | 真实 MJPEG 和 CameraInfo；不支持的 profile 列出可用组合并返回非零 |
| P3 TI2 | `3e4c6e5` | pytest 3 项通过；USB 真机发布 `16SC1`，正常关流 |
| P4 融合 | `b2e120f` | 几何、原生像素、配对、定格重绘/保存、回放；最终 CPU/GPU 均对同一 ZIP 检查参考框、面温和估计口温，7 项通过 |
| P5 WebXR | `9d878c8` | JPEG SHA256 往返匹配；H264 61 帧解码，坏帧按预期丢弃 |
| P6 对话相机 | `a77719a` | `conversation_app` 173 项通过，含未收到帧、恰好 1 秒和过期帧 |
| P7 启动与联调 | `79b7a98` | `colcon build` 16 个包；`colcon test-result --all` 288 项，0 失败、0 跳过；VR pytest 32 项通过 |

## 真机结果与限制

- Gemini `CP0T963000FC` 实际连接速率为 480 Mbit/s。SDK 拒绝默认 1280×720@30；以下明确传 `fps:=15`，未自动降档。此 profile 的 `(fx, fy, cx, cy) = (689.312866211, 689.160034180, 639.890258789, 360.881225586)`，与参考 `RGB_K` 各项相差不到 `5e-7` 像素。SDK 畸变按 ROS 顺序为 `(0.00612824, −0.04413597, 0.00036782, −0.00040101, 0.03003278, 0, 0, 0)`。
- 三路 `ros2 topic hz` 的最后窗口：RGB JPEG **14.984 Hz**（122）、TI2 温度 **25.025 Hz**（150）、融合 JPEG **2.998 Hz**（16）。另一个 20 s 订阅窗口收到 53 条 `/thermal_fusion/faces`，场景无人脸；`RGB−TI2` 的最小/中位/P95/最大为 **1.40 / 20.52 / 38.81 / 41.51 ms**。
- 同一窗口从 RGB 主机接收时间戳到订阅者收到融合结果的最小/中位/P95/最大为 **74.91 / 85.39 / 145.30 / 146.91 ms**，含等配对、限频、推理、编码及 ROS 传输。GPU 融合进程平均 CPU **135.3%**（单核=100%）。不包含传感器曝光时间；有脸负载见 P0 单脸基准。
- `head_sensors` 与 `camera_preview` 并行时，本地 WebRTC 对端实际协商 `H264/90000` 并解码 30 张 1280×720 图像。对话应用复用其真实 `RosBridge` 和 `Camera` 工具，同期返回 `captured`，附加并解码了 84,166 字节的 1280×720 JPEG；未调用云端模型。
- `use_fake_hardware:=true vr_ik:=false`，确认左右臂均为 `mock_components/GenericSystem`，控制循环 1000 Hz、FIFO 优先级 50。两台相机保持相同 profile；融合关闭/开启各观察 20 s，controller_manager 均未记录 timeout 或 overrun。仅为短时日志观察，不保证长期实时性。未启动真机电机使能。
- 真实服务验证：冻结后设 `tx_mm=12.5` 成功，`distance_mm=-1` 被拒绝；`save_calibration` 返回成功，临时 YAML 保留 `distance_mm=800`。未修改包内标定。默认 720p30 需换 USB 3.x 连接再验收；未用实体头显或参考体温计测试。

复现并发与采样：从仓库根目录 `source setup.bash`，在未使用的 ROS domain 中运行 `ROS_DOMAIN_ID=74 PYTHONUNBUFFERED=1 python3 processing/thermal_fusion/p7_live.py`。需要上述 720p15 profile、两台设备、已构建的 VR 节点、TLS 证书和空闲的 8443 端口。该脚本只启动假硬件；窗口日志保存在本目录 `p7-*.log`。
