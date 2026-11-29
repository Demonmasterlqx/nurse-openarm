# 本机普通话合成

在 `~/openarm/voice_server/tts` 执行。服务绑定 `127.0.0.1:8880`，App 使用 `TTS_BASE_URL=http://127.0.0.1:8880/v1`、`TTS_MODEL=kokoro`、`TTS_VOICE=zf_xiaobei`、`TTS_SAMPLE_RATE=24000`，`TTS_API_KEY` 留空。

默认使用 OpenVINO CPU、FP32 `model.onnx` 和两个推理线程，逐子句输出 PCM。

安装前看 `cat /proc/loadavg`，第一项小于 3 再执行各个重步骤。本机 `xe` 驱动使用 Intel 的 Ubuntu 24.04 OpenCL 用户态包。脚本将校验过的包解到 `~/voice_data/tts/`。`opencl.env` 只在引用它的服务中生效。`fetch-model.sh` 按 `assets.sha256` 校验 FP32 模型、音色和词表。

```bash
nice -n 19 ./setup-opencl.sh
nice -n 19 env UV_CONCURRENT_BUILDS=1 UV_CONCURRENT_DOWNLOADS=2 UV_CONCURRENT_INSTALLS=1 uv sync --frozen
nice -n 19 ./fetch-model.sh
```

1. **首次启动**。允许补齐本地模型，启用用户服务。

   ```bash
   printf 'DOWNLOAD_MODEL=true\nHF_HUB_OFFLINE=0\n' > ~/voice_data/tts/runtime.env && systemctl --user enable --now "$PWD/openarm-tts.service"
   ```

2. **预热**。CPU 服务在监听前合成一次短子句以加载 jieba 并初始化推理。服务就绪后用探测脚本验证输出。jieba 的词典索引在 `~/voice_data/tts/current/cache/jieba.cache`。

   ```bash
   python3 probe.py -o ~/voice_data/tts/warmup.pcm
   ```

3. **切离线**。关闭下载并重启，CPU 服务从本地加载模型、音色和词表。

   ```bash
   printf 'DOWNLOAD_MODEL=false\nHF_HUB_OFFLINE=1\n' > ~/voice_data/tts/runtime.env && systemctl --user restart openarm-tts
   ```

4. **探测**。更换普通话短句。输出文件是 24 kHz 单声道小端 PCM16。首字节和总时延均从合成 POST 发出时计。

   ```bash
   python3 probe.py '桌上有三只杯子。' -o ~/voice_data/tts/offline.pcm
   ```

5. **回滚模型**。`current` 指向模型、音色、词表和前端缓存的同一版目录。将 `REV` 设为保留的旧目录名，在离线配置下执行。

   ```bash
   ln -sfnT "${REV:?请先设置已保留的模型版本}" ~/voice_data/tts/current && systemctl --user restart openarm-tts
   ```

`start.sh` 是服务的前台入口。核显复测时在 `~/voice_data/tts/runtime.env` 增加 `TTS_DEVICE=GPU` 并重启，首次核显启动会从本地 FP32 权重生成 `model-gpu.onnx`。复测后移除该行并重启即可恢复 CPU。
