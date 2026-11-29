# 本机 FunASR 2pass

在 `~/openarm/voice_server/stt/` 执行。服务使用 `127.0.0.1:10095`，锁定的四个 ONNX 模型共 763.45 MB。预取和安装前检查 `/proc/loadavg`，第一项低于 3 时执行。

| 操作 | 命令 |
|---|---|
| 安装与预取 | `env UV_CONCURRENT_BUILDS=1 UV_CONCURRENT_DOWNLOADS=2 nice -n 19 uv sync --frozen && ./prefetch.sh` |
| 启动 | `systemctl --user enable --now "$PWD/openarm-stt.service"` |
| 就绪与清段探测 | `uv run --script probe.py ~/voice_data/stt/probe.wav` |
| 回滚 | 在上一发布的 STT 工作目录执行 `env UV_CONCURRENT_BUILDS=1 UV_CONCURRENT_DOWNLOADS=2 nice -n 19 uv sync --frozen && ./prefetch.sh && systemctl --user daemon-reload && systemctl --user restart openarm-stt`。用户单元从 `~/openarm/voice_server/stt/` 启动，请将上一发布还原到该路径。 |

`prefetch.sh` 按 `models.lock` 内容的 SHA-256 保存完整快照，全部下载成功后切换 `~/voice_data/stt/models`。已有版本可离线切回。systemd 服务与前台命令 `./start.sh` 默认都在 CPU 上加载四个模型。

复测三模型核显配置时，先用 `systemctl --user stop openarm-stt` 释放端口，再运行以下前台命令。

```bash
(
  set -a
  source ~/voice_data/tts/opencl.env
  exec nice -n 5 ./start.sh --gpu online vad punc
)
```

在另一终端运行表中的探测命令。复测结束后按 Ctrl-C，再运行 `systemctl --user start openarm-stt` 恢复默认服务。

`probe.wav` 是一句裁去首尾静音的 16 kHz 单声道 PCM16 普通话录音。可复用本机已准备的“欢迎大家来体验”，来自 FunASR 样例的 0.86–2.36 秒。默认发两句、清空一次有声语段，再发第三句；`--sentences 20` 做连续时延采样。[原始录音](https://github.com/modelscope/FunASR/blob/3445cd9652c71757507216ee68eb75699b32867c/runtime/funasr_api/asr_example.wav)
