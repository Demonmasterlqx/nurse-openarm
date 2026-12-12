# RGB / TI2 融合

`device` 默认为 `GPU`，加载失败不回退。`config/thermal_calibration.yaml` 保存当前工作平面的标定；启动时可用 `calibration_file` 指向其他可写路径。在线使用相机发布的 K；参考预览 ZIP 不含 K，回放使用参考 Gemini 出厂值。`replay camera-pair.zip --output overlay.png` 输出参考格式的逐脸 JSON；在融合 venv 的 Python 下运行。

`/thermal_fusion/rgb_faces/compressed`（`sensor_msgs/CompressedImage`，JPEG，best effort）沿用配对 RGB 的时间戳、坐标和原色，标出与 `/thermal_fusion/faces` 一致的人脸框、编号和 `face_max_c`（°C）；缺温只标框和编号，无脸直传该帧 RGB。

| 文件 | 来源 | SHA256 |
|---|---|---|
| `yolov8-lite-t.onnx` | derronqi/yolov8-face；hpc203/yolov8-face-landmarks-opencv-dnn，`1f91851f7d8d9475e5b4f0c1d6e5e385aa9bf0f4` | `caa9eb121eee8fbf25a5985d3cee4e314df5a08feb4bb8c224fecdeb4afd9b86` |
| `selfie_multiclass.tflite` | Google MediaPipe selfie_multiclass_256x256/float32/1；cvtsh248/passporttool，`e556aa4c122d45742477ab7aa2863da42656bf68` | `c6748b1253a99067ef71f7e26ca71096cd449baefa8f101900ea23016507e0e0` |
| `oral_estimate.json` | FDA DBP/OSEL FLIR Group 1，数据版本 `3e93ef31c89cf9a4e624d8aa8d5d55eb1d4a9dda` | `229d328b8dcbc68daf8cf10b74ee9c2c3e7aa3782b6e5da62c52dbd665efdc7e` |

`estimated_oral_c` 是实验性回归估计，未在本设备验证临床准确度，不用于诊断。`test/data` 使用 Matplotlib 的 Grace Hopper 样图和合成温度梯度；`expected.json` 由只读参考实现对同一个 ZIP 生成。
