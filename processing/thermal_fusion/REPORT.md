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

## 复审：主机 CPU 与推理精度（12 月 10 日）

`review_profile.py` 直接调用生产 `prepare` 和 `analyze`，单脸 ZIP，3 Hz，预热 3 帧后测 18 帧。每段同时测墙钟和**整个进程**的 CPU 时间；后者包括其他线程在该段内的工作，不是主线程独占时间。旧节点两次 YOLO 合计 24.7 ms 墙钟 / 24.6 ms CPU，分割 41.9 / 41.9；推理等待确实占核，但最大的浪费发生在帧结束之后：

| 单因素对照（旧代码，GPU f16） | 整帧墙钟 ms | 帧内 CPU ms | 帧间 sleep 的 CPU ms | 平均核占用，单核=100% |
|---|---:|---:|---:|---:|
| 原设置 | 103.9 | 142.8 | 382.3 | 157.5% |
| 只限 OpenCV 1 线程 | 114.4 | 158.7 | 364.6 | 157.0% |
| 只限 OpenBLAS 1 线程 | 101.8 | 117.3 | 0.04 | 35.2% |
| 两者均限 1 线程 | 114.1 | 113.9 | 0.05 | 34.2% |
| 再将 GPU 队列节流设为 LOW | 117.7 | 61.6 | 0.05 | 18.5% |

旧路径每帧对常量 `THERMAL_K` 求逆；限制 OpenBLAS 后，帧间 CPU 从 382 ms 降至不足 0.1 ms。现只求逆一次，并只给融合子进程设 `OPENBLAS_NUM_THREADS=1`。OpenCV 单线程限制图像算子的瞬时用核。两者单线程、默认 GPU 队列下，单脸每帧 JPEG 解码/编码分别占 8.5/4.3 ms CPU，rotate 3.8、resize/blob 0.9/5.4、三次 warpPerspective 合计 15.1、normalize/applyColorMap 合计 0.35、addWeighted/copyTo 合计 2.0 ms。LOW 节流将两次 YOLO 的主机 CPU 从 24.7 降至 5.9 ms，分割从 41.8 降至 2.8 ms。不改绘制、配对或检测算法。GPU 插件原已是 LATENCY、1 stream，没有再覆盖，也未全局设置 OMP。历史 P0 的连续调用计入同进程的参考后端及并发工作线程，不可把 295% 解读成 GPU 推理固定需要三个主机核。

对旧 P0 的 30 次 GPU YOLO 单独做 `perf record -e cpu-clock:u -F 999`，只分析预热后的 298 ms：575 个用户态样本中，**51.65% 在 ONNX Runtime 参考库，37.74% 在 Intel OpenCL 驱动，2.78% 在 OpenVINO GPU 插件**。旧基准的 mock 持有参考会话；现只保留输入张量，已用弱引用核实计时前两个参考引擎都已释放。此干扰不在生产节点中。

修正后的 P0 基准：核 0–2、OpenCV/OpenBLAS 单线程、LOW 队列，预热 3 次、测 30 次。时间是中位数；误差为同一输入张量相对参考的逐元素最大绝对值（YOLO 合并两个方向）。

| GPU / 输入 | YOLO / 分割 / 整帧 ms | YOLO output0 / 884 / 892 误差 | 分割误差 | 叠加图最大通道差（8-bit） |
|---|---|---|---:|---:|
| f16 空景 | 12.24 / — / 57.02 | 1.00901 / 0.98868 / 0.09632 | — | 0 |
| f32 空景 | 15.58 / — / 64.09 | 1.03e−4 / 1.45e−4 / 3.69e−5 | — | 0 |
| f16 单脸 | 12.17 / 40.15 / 106.03 | 0.82972 / 0.63879 / 0.15743 | 0.24331 | 0 |
| f32 单脸 | 15.62 / 69.39 / 142.92 | 1.03e−4 / 1.07e−4 / 2.09e−5 | 3.04e−5 | 0 |

**选 f32，无回退。** 单脸整帧增加 36.89 ms，仍低于 333 ms 帧预算；连续运行时 YOLO / 分割 / 整帧的主机 CPU 为 31.0% / 5.3% / 38.5%。置信度、原生皮肤取样数从 f16 的 0.817、3271 恢复为参考的 0.819、3282。两个精度在单脸样本的框、36.2 °C 面温和绘制标签均一致。`test_reference_portrait` 现在检查完整逐脸记录和参考 PNG 解码后 BGR 像素的 SHA256，不依赖 PNG/JPEG 压缩器输出字节相同。

### 3 Hz 融合节点：同输入前后对照

不启动相机和控制器，独立 ROS 发布进程循环送同一 ZIP：RGB JPEG + K 15 Hz、原生温度 25 Hz，时间戳取发送时刻。节点始终按默认 3 Hz 处理最新配对。每场景预热 6 s 后取 30 s，以融合 PID 的用户态+内核态 CPU 时间差除以墙钟，发布者/观察者不计入。前为 `c23467d` 默认设置，后为最终 launch 的亲和性和线程设置。四个窗口各收到 **90 条 faces（3.00 Hz）**，每帧检出数分别为 0 或 1。

| 输入 | CPU 前 → 后（100% = 一核） | RGB 到 faces P50 前 → 后 ms | P95 前 → 后 ms |
|---|---:|---:|---:|
| 真机空景 ZIP 回放 | 149.5% → **21.4%** | 132.97 → 133.77 | 136.01 → 137.46 |
| 合成单脸 ZIP 回放 | 159.6% → **23.2%** | 163.71 → 203.67 | 168.09 → 206.45 |

最终单脸路径离线逐段复测：每帧 156.27 ms 墙钟、63.36 ms CPU；其中两次 YOLO 与一次分割分别只占 6.24/3.35 ms CPU，帧间 0.06 ms CPU。代价是单脸结果约晚 40 ms，不是靠丢帧降负载。

## 复审：控制核与五分钟窗口

原配置 `ros2_control_node` PID 99692，FIFO 50 的 TID 99722 允许核 0–3；十次 `ps -L` 采样在四个核上都见到它。本次两组共用同一个 1 kHz 管理器（PID 101831、TID 101861），左右插件均为 `mock_components/GenericSystem`，七个控制器 active、无运动指令，关闭 VR IK 和 RViz。`taskset -pc 101861` 为 **3**；融合 PID 103907 在窗口首尾的 **31 个线程全部只允许 0–2**。未绑系统 IRQ 或两台相机，未启用真机电机。

两组均启动真 Gemini 720p15 与 TI2 25 Hz，预热后分别观察 302 s，没有同时跑基准或构建。`review_window.py` 按管理器日志字节偏移计数；用 `perf record -e syscalls:sys_exit_clock_nanosleep -t <FIFO线程TID> -- sleep 302` 记录该线程每次睡眠返回。下表按 `perf script --ns -F time` 相邻时间戳之差计算，是控制线程实际唤醒间隔，不是 ROS 话题到达间隔。P99 是相对 1000 µs 的**绝对**偏差。

| 融合 | 周期数 | 均值 / 标准差 µs | P99 绝对偏差 µs | 最短 / 最长 µs | overrun / timeout 日志 |
|---|---:|---:|---:|---:|---:|
| 关 | 302001 | 999.991 / 2.923 | 11.20 | 849.62 / 1156.76 | 0 / 0 |
| 开，空景 | 302000 | 999.990 / 3.758 | 13.58 | 715.44 / 1283.29 | 0 / 0 |

开启时收到 899 帧融合结果（含订阅发现时间 **2.98 Hz**、0 张脸），融合进程平均 **25.4% CPU**，RGB 时间戳到 faces 回调 P50/P95 为 **135.64/164.91 ms**。旧 P7 空景为 135.3% CPU、85.39/145.30 ms，窗口时长和并发条件不同。开、关窗口 `/diagnostics` 中都有 1000 Hz 配置；`periodicity.standard_deviation` 截至各窗口末为 3.33/4.07 Hz（分别为关/开，从管理器启动起累计，不当作窗口抖动）。**启动预热不等于稳态**：12 月 10 日 01:04:45 CST，启动传感器和融合后、采样前有一次 `Overrun detected`，1.041391 ms，日志报告 missed cycles: 2。即使稳态无告警，开启时的实测抖动仍较高；这不是实机 CAN 或最坏延迟保证。

### 复现

从仓库根目录 `source setup.bash` 并选用空闲 ROS domain；沿用上文的 `bench`、`ref`。回放时无需启动 USB 设备：

```bash
OPENBLAS_NUM_THREADS=1 taskset -c 0-2 "$OPENARM_FUSION_PYTHON" \
  "$(ros2 pkg prefix openarm_thermal_fusion)/lib/openarm_thermal_fusion/thermal_fusion" & fusion_pid=$!
"$OPENARM_FUSION_PYTHON" "$bench/review_replay.py" "$fusion_pid" \
  "$bench/p0-camera-pair.zip" src/openarm_thermal_fusion/test/data/camera-pair.zip
kill -TERM "$fusion_pid"; wait "$fusion_pid"
```

剖析用同一 venv 运行 `review_profile.py <ZIP> --cv-threads 1`，设 `OPENBLAS_NUM_THREADS=1`、`taskset -c 0-2`。精度对照在上文 P0 复测命令加同样的环境与核集合，分别传 `--gpu-precision f16`、`--gpu-precision f32`。控制复测则将假硬件 bringup 输出重定向至独立日志；用 `fps:=15` 启动 head_sensors，分别传 `fusion:=false` 和 `fusion:=true`，稳定后各运行一次 `python3 "$bench/review_window.py" <管理器日志>`（开时加 `--fusion-pid <PID>`），同步运行上述 perf 命令。原始记录在本机 `review-{stage,clean,window,perf,affinity}-*`。

复审回归：16 个包构建和测试完成；`colcon test-result --all` 合计 288，含旧 `openarm_command_gateway` 的 13 条，本轮 275 条结果无失败、无跳过。融合包单跑 7/7（含 CPU/GPU 参考回放），VR 32/32，对话应用 173/173。另从含空格的工作区别名在 `/tmp` 加载 `setup.bash`，不传 `fusion_python`、传 `fusion_cpus:=1-2`，实收 faces，融合全部线程的允许集合为 `{1,2}`。
