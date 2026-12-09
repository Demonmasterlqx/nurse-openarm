# 头部相机与热像融合：P0 验证（2026-12-09）

**结论：P0 通过。** Intel 官方 compute-runtime 26.44.40734.8 在原 `xe` 内核驱动上枚举出 `Intel(R) Graphics`；OpenVINO 设备为 `['CPU', 'GPU']`（`p0-gpu-upgrade.log`）。显式指定 `GPU` 的两模型均完成推理，未启用 CPU 回退。此前 Noble 23.43 未枚举出平台（`p0-gpu.log`）。

主机为四核 Intel N250，核显 PCI ID `8086:46d3`，内核 `6.18.65-rt-openarm`。安装时从 [NEO 26.44.40734.8](https://github.com/intel/compute-runtime/releases/download/26.44.40734.8/) 下载 OpenCL ICD、ocloc、Level Zero 及 GmmLib 22.10.2，从 [IGC v2.43.9](https://github.com/intel/intel-graphics-compiler/releases/download/v2.43.9/) 下载 core/opencl build 23453。下载地址为各前缀加[清单中的文件名；同一清单列出逐包 SHA256](../../docs/intel-compute-26.44.sha256)。六项 `sha256sum -c` 均通过，`apt-get --no-remove install ./*.deb` 升级两个包、新装四个，未动内核。可执行步骤见 [SETUP §7.6](../../docs/SETUP.zh-CN.md#76-opencl-与-openvinon250--xe)。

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

- P0 提交：`2ca55b2`。`colcon build` 构建 12 个包；`colcon test` / `colcon test-result --all`：278 项通过，0 失败、0 跳过。参考仓库 8 项单元测试通过；这些结果不代表 GPU 验证通过。
- 未启动真机电机使能。
