# 头部相机与热像融合：P0 验证（2026-12-09）

**结论：P0 不通过，停止于 P0。** 安装 Ubuntu 24.04 的 `intel-opencl-icd`（23.43.27642.40-1ubuntu3）后，`clinfo` 报告 0 个 OpenCL 平台，OpenVINO 的 `Core().available_devices` 只有 `CPU`。YOLO ONNX 和 Selfie TFLite 分别显式指定 `GPU` 编译，均报 `[GPU] Context was not initialized for 0 device`（`p0-gpu.log`）。未改驱动方案，未将 CPU 用作回退。

主机为四核 Intel N250，核显 PCI ID `8086:46d3`，内核 `6.18.65-rt-openarm`，DRM 驱动 `xe`。当前用户可读写 `/dev/dri/renderD128`；`strace` 确认 `clinfo` 已打开 `intel.icd`、`libigdrcl.so` 和核显 render 节点。设备文件存在，但当前计算运行时未枚举出可用于推理的设备。

## P0 测量

OpenVINO 2026.4.1，NumPy 1.26.4，OpenCV 4.6.0。同步调用，编译后预热 3 次、连续测 30 次；CPU 占用按进程 CPU 时间除以墙钟时间，100% 为一个逻辑核。整帧从 JPEG 解码到叠加图 JPEG 编码，含原图和 180° 两次检测，每个保留框做一次分割，不含采集等待或 ROS 传输。

| 设备 / 输入 | 操作 | 中位数 ms | P95 ms | CPU 占用 |
|---|---|---:|---:|---:|
| CPU / 单脸 | YOLO 单次 | 35.23 | 41.33 | 371.4% |
| CPU / 单脸 | Selfie 单次 | 82.31 | 83.34 | 371.4% |
| CPU / 单脸 | 整帧（2 检测 + 1 分割） | 187.53 | 220.37 | 369.2% |
| CPU / 真机空景 | YOLO 单次 | 36.66 | 63.62 | 317.1% |
| CPU / 真机空景 | 整帧（2 检测，无分割） | 102.67 | 105.40 | 366.8% |
| GPU | 两模型及整帧 | — | — | —（编译失败，未执行） |

真机 ZIP 由参考 `preview.py` 采集，Gemini 1280×720 与 TI2 256×192 的接收时差为 −17.494 ms。两后端在此帧均未检出人脸。为覆盖分割与面温路径，另用 Matplotlib 样图 `grace_hopper.jpg` 居中放在 1280×720 画布上，配合成温度梯度，保存为 `p0-portrait-pair.zip`。两份输入均用零旋转、零平移、800 mm 工作距离。

下表为相同输入张量逐元素最大绝对误差：YOLO 对照 ONNX Runtime 1.23.2，按输出名取两方向最大值；Selfie 对照 ai-edge-litert 2.4.1，使用参考检测框的同一裁切。

| OpenVINO CPU 输入 | YOLO `output0` | YOLO `884` | YOLO `892` | Selfie `Identity` |
|---|---:|---:|---:|---:|
| 真机空景 | 8.39e-5 | 9.92e-5 | 2.03e-5 | 无人脸 |
| 合成单脸 | 5.72e-5 | 1.03e-4 | 1.92e-5 | 5.15e-5 |

两条完整流程独立检测同一单脸输入，都得到框 `[563, 170, 175, 221]`、3282 个温度采样像素、面温 36.2 °C、估计口温 37.33 °C。这是合成样本的一致性检查，不是真人测温验证。GPU 未产生输出，不能据此推断 GPU 精度。

## 复测与交接

从仓库根目录运行（参考目录只读）：

```bash
ref=/home/minipc/code/try_align_camera_infrared
bench=processing/thermal_fusion
PYTHONPATH="$ref:$ref/.venv/lib/python3.12/site-packages" \
  src/openarm_thermal_fusion/.venv/bin/python -B "$bench/p0_benchmark.py" CPU "$bench/p0-portrait-pair.zip"
```

- P0 提交：`2ca55b2`。`colcon build` 构建 12 个包；`colcon test` / `colcon test-result --all`：278 项通过，0 失败、0 跳过。参考仓库 8 项单元测试通过；这些结果不代表 GPU 验证通过。
- 待解决：在保留实时控制约束的前提下，使 OpenCL 和 OpenVINO 枚举出核显，再用 `GPU` 重跑相同基准并比较框和面温。
- P1–P7 未开始，无阶段提交；未测 VAAPI 并发或控制周期影响，未启动真机电机使能。
