# conversation_app 本地语音服务方案

Intel N250 本机运行 FunASR Paraformer-large 2pass 和 Kokoro ONNX。`conversation_app` 通过回环地址访问两个 systemd 用户服务。推理使用普通调度优先级，与麦克风、扬声器和 1 kHz PREEMPT_RT 控制链共机。对话仍使用 `CHAT_*` 端点，若配置外网端点，转写文本会发往该端点。[App 部署约定](../conversation_app/Readme.md#部署)

## 一次对话如何运行

| 环节 | 服务与接口 | 行为 |
|---|---|---|
| 收音和识别 | `ws://127.0.0.1:10095` | App 每 20 ms 送出一帧 16 kHz 单声道 PCM16。Paraformer 在线模型输出 `2pass-online` 临时字幕。服务端 FSMN-VAD 判定句尾后，离线模型给出 `2pass-offline`，App 将非空终稿提交给 LLM。 |
| 合成和播放 | `POST http://127.0.0.1:8880/v1/audio/speech` | App 按标点或 60 字切句，发送 `model=kokoro`、`voice=zf_xiaobei`、`input` 和 `response_format=pcm`。服务返回 24 kHz 单声道小端 PCM16。相邻句可以同时合成，App 按原顺序播放。 |
| 用户插话 | N250 本机 | 保留本地 Silero VAD，检测到用户开口后可以立即清空播放队列并取消回复。后端首条在线转写也能触发打断。免提测试使用带硬件 AEC 的会议麦克风，检查机器人播音会不会被误识别成用户输入。 |

[App 的语音协议实现](../conversation_app/src/nurse_conversation/backends/pipeline.py) · [会话打断处理](../conversation_app/src/nurse_conversation/conversation_handler.py) · [FunASR WebSocket 协议](https://github.com/modelscope/FunASR/blob/main/runtime/docs/websocket_protocol_zh.md)

## 模型与部署

STT 加载四个 ModelScope 量化 ONNX 快照。流式 Paraformer（含编码器与解码器）238.33 MB，离线 Paraformer 238.50 MB，FSMN-VAD 0.52 MB，实时 CT-Transformer 标点 286.09 MB，合计 763.45 MB。模型清单锁定完整提交号，Python 依赖由各自的 `uv.lock` 锁定。当前 STT 使用贪心解码，未接入独立的 ITN 和 n-gram FST。[STT 模型清单](stt/models.lock)

STT 的 systemd 服务默认在 CPU 上运行全部四个模型。本机相近负载下各测 20 句，全 CPU 的停声到终稿 p50 为 893 ms，进程 CPU p50 为 27%。把在线识别、VAD 和标点移到核显后，两项分别为 1,013 ms 和 38.5%。`--gpu` 可按模型复测。

1. 在本机按服务说明安装、预取、启用 systemd 用户服务，再用真实语音探测。模型分别保存在 `~/voice_data/stt/` 和 `~/voice_data/tts/`。需要使用核显推理时，按对应服务说明配置 Intel 计算运行时。相机编码的 VAAPI 配置见设备文档。[STT 命令](stt/README.md) · [TTS 命令](tts/README.md) · [硬件编码环境](../docs/SETUP.zh-CN.md#7-gpu-硬件编解码可选)
2. 将以下值合入 `conversation_app/.env`，沿用已有的聊天端点、模型和凭据。TTS 端口提供 `/v1/audio/speech`，App 会补上 `/audio/speech`。`basic` 和 `nurse` 配置都可使用 `TTS_VOICE`。[App 配置校验](../conversation_app/src/nurse_conversation/config.py)

   ```dotenv
   NURSE_BACKEND=pipeline
   ASR_WS_URL=ws://127.0.0.1:10095
   TTS_BASE_URL=http://127.0.0.1:8880/v1
   TTS_MODEL=kokoro
   TTS_VOICE=zf_xiaobei
   TTS_SAMPLE_RATE=24000
   TTS_API_KEY=
   LOCAL_VAD_ENABLED=true
   ```

3. 启动仓库的假硬件控制链和护理动作服务，在 `conversation_app/` 执行 `uv run nurse-conversation --backend pipeline --profile basic` 做声音联调，再以 `--profile nurse` 验证护理问候语。使用板载声卡时沿用项目的 ALSA 设置。[假硬件与声卡启动说明](../conversation_app/Readme.md#仿真测试)

## 验收与交付

| 场景 | 通过条件 |
|---|---|
| 两句与清空语段 | 用 App 相同的握手和 20 ms 音频帧，在同一个 WS 上说两句，中间只送静音。观察临时字幕，每句各有一次非空终稿并各提交一次。再模拟上行丢帧，依次发 `is_speaking=false` 和带新 `wav_name` 的 `true`。旧终稿被丢弃，下一句仍能提交。 |
| 识别与发音 | 用至少 3 名说话人录制 30 条普通话短句，覆盖短指令、否定、左右、数字和中英混说，例如“别动左手”“我在三零二床”“请读一下 OK”。标注原文，记录字错率、关键词漏识和误识。建议首轮安静环境字错率 ≤10%，涉及否定和左右的测试句语义全部正确。现场噪声和口音单列。两名听众复述 TTS 的数字、否定和左右，与原文逐项核对。 |
| 打断与多句播放 | 机器人播放两句回复时插话说“等一下”，随后说“帮我叫护士”。旧回复停播且后续句不会恢复，插话进入新一轮。人员静默时，播音不产生用户终稿。假硬件下做呼叫意图测试，使用测试通知端点。 |
| 时延与资源 | 预热后至少测 50 轮，记录 p50、p95 和两个服务进程的峰值内存。建议首轮 p95 目标为用户停声到 STT 终稿 ≤1.2 s、App 发出首句 TTS 请求到收到首段 PCM ≤0.6 s、插话起声到扬声器停播 ≤0.3 s。另记停声到机器人出声的总时延及 LLM 生成首句耗时，冷启动单列。若 CPU 有一项持续超标，只调整对应服务后复测。 |
| 断线与恢复 | 中断 TTS 后 App 报本轮回复错误，恢复后下一轮可播。关闭 STT 后 App 明确报连接中断，重启 STT 并重新启动会话可继续转写。两服务离线重启后，仍能分别完成语音探测。 |

实施顺序为先在本机验证两个独立接口，再用假硬件跑完整对话，最后用目标麦克风、扬声器和现场噪声复测。现有 `test_pipeline.py` 的四项用例已通过，覆盖模拟服务的消息、音频顺序和取消行为。现场听感、噪声和完整交互时延按上表实测。[现有协议测试](../conversation_app/tests/test_pipeline.py)
