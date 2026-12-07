# conversation_app

面向 nurse-openarm 双臂机器人的具身语音 Agent。用户用语音和机器人对话，LLM 通过 Function Calling 请求护理动作，动作交给机器人侧的护理动作播放器执行。

> 状态：阶段 1–5 已实现，并在假硬件上验证；`chat` 后端已与真实模型（DeepSeek）完成动作闭环对话。真机验证按 [真机验证清单](docs/REAL_ROBOT_CHECKLIST.md) 在现场进行。

## 目录

- [功能](#功能)
- [架构](#架构)
- [耦合边界](#耦合边界)
- [模块](#模块)
- [运行时模型](#运行时模型)
- [Tool 调用与动作闭环](#tool-调用与动作闭环)
- [护理动作播放器与执行接口](#护理动作播放器与执行接口)
- [Profile](#profile)
- [Web UI](#web-ui)
- [安全边界](#安全边界)
- [部署](#部署)
- [配置与运行](#配置与运行)
- [仿真测试](#仿真测试)
- [目录结构](#目录结构)
- [添加 Tool](#添加-tool)
- [开发路线](#开发路线)

## 功能

| 功能 | V1 | 说明 |
|---|---|---|
| 实时语音对话、用户打断 | ✓ | 空闲时直接对话，播报时用角色称呼插话 |
| LLM Function Calling | ✓ | Tool Registry 生成 schema，参数按 schema 校验 |
| 预置护理动作 | ✓ | `wave` / `salute`；`hug` / `handover` 仅 `demo` Profile |
| 动作查询与取消 | ✓ | 对话与动作并行，动作期间可继续说话 |
| MoveIt 技能 | ✓ | `move_arm` / `gripper` 经 `/openarm/execute_skill`，通过 MoveIt 执行 |
| Web UI | ✓ | 对话记录、动作进度、取消、事件流、文本输入 |
| 无模型仿真 | ✓ | `scripted` 后端 + 假硬件 |
| 纯文本对接普通 LLM | ✓ | `chat` 后端，任意 OpenAI 兼容 chat completions |
| 语音对话流水线 | ✓ | `pipeline` 使用腾讯云流式识别、chat completions；模型通过 `speak` 工具发声 |
| 摄像头与视觉理解 | ✓ | `camera` 工具抓一帧交给模型，Web UI 显示所拍画面 |
| 长期记忆 | ✓ | `remember` / `forget`，JSON 文件，会话开始时写进说明 |
| 呼叫护理人员 | ✓ | `call_caregiver`：Webhook 通知 + Web UI 醒目提示 + 人员确认回执 |
| 说话时的伴随动作 | 否 | 见[动作类别](#动作类别) |

## 架构

```mermaid
flowchart TD
    Human[操作者] <--> IO[麦克风 / 扬声器 / 相机 / Web UI]
    IO <--> App[对话应用 · Profile / 工具 / 任务管理]
    App <--> AI[语音与模型后端]
    App --> Care[护理动作播放器]
    App --> Skill[技能服务]
    Skill --> MoveIt[MoveIt]
    Care --> JTC[各侧 JTC]
    MoveIt --> JTC
    VR[VR IK] --> JTC
    JTC --> MIT[各侧 MIT 控制器] --> HW[OpenArmHW]
    Care --> Gripper[各侧夹爪控制器]
    MoveIt --> Gripper
    VR --> Gripper
    Gripper --> HW
```

系统分为四个相互独立的子系统：

| 子系统 | 主要职责 | 实现方式 | 位置 |
|---|---|---|---|
| Conversation App | 人机交互、会话、工具调用 | Python + asyncio | 本目录 |
| AI 后端 | 语音识别、对话与合成 | 腾讯云语音服务及配置的 LLM | 外部服务 |
| 护理动作播放器 | 关键帧插值、进场和执行 | 一次性 ROS 2 节点 | `src/openarm_care_motions` |
| OpenArm Control System | 实时轨迹跟踪、电机控制 | 现有 C++ 控制链 | `src/openarm_mit_*` 等 |

子系统之间只有三条接口：

| 接口 | 两端 | 协议 |
|---|---|---|
| 语音会话 | Conversation App ↔ AI Backend | `ConversationBackend`（WebSocket / HTTP） |
| 动作请求 | Conversation App ↔ 护理动作播放器 | 子进程参数、进度和结果 |
| 机器人命令 | 护理动作播放器 / VR → 控制链 | 手臂轨迹发给 JTC，夹爪开度发给夹爪控制器 |

## 耦合边界

只有护理动作播放器和控制链与机械臂的 ROS 2 环境紧耦合。Conversation App 内部再按“每个模块最多耦合一种外部事物”划分：

```mermaid
flowchart LR
    subgraph CORE["核心 · 纯 Python，不依赖 ROS / 声卡 / 网络"]
        H[conversation_handler]
        T[task_manager]
        R[tools/*]
        P[profile]
        AS[assistance / captures]
        E[event_bus / events]
    end
    PORTS[["ports.py<br/>协议定义"]]
    CORE --> PORTS
    subgraph ADP["适配器 · 各自只耦合一种外部事物"]
        B1[backends/realtime · chat · pipeline] -.网络.- X1((AI 服务))
        B2[backends/scripted]
        A[audio/stream] -.声卡.- X2((Mic/Speaker))
        RO[robot/*] -.子进程.- X3((护理动作播放器))
        C[camera/v4l2] -.ffmpeg.- X5((头部相机))
        MM[memory/json_store] -.文件.- X6((memory.json))
        CG[caregiver/webhook] -.HTTP.- X7((通知服务))
        U[ui/server] -.HTTP/WS.- X4((浏览器))
    end
    ADP -.实现.-> PORTS
    M[main.py] --> CORE
    M --> ADP
    X4 --- FE[ui/static 前端]
```

| 层 | 模块 | 耦合对象 | 可脱离硬件测试 |
|---|---|---|---|
| 核心 | `events` `event_bus` `ports` `profile` `task_manager` `conversation_handler` `assistance` `captures` `tools/*` | 无 | ✓，用假 port |
| 适配器 | `backends/realtime` | Realtime WebSocket | 用本地假 WS 服务 |
| | `backends/chat` | chat completions（HTTP SSE） | 用本地假 HTTP 服务 |
| | `backends/pipeline` | 腾讯云 ASR / TTS WebSocket、chat completions | 用本地假服务 |
| | `backends/scripted` | 无 | ✓ |
| | `camera/v4l2` | V4L2 设备、ffmpeg | 需相机，或用 ffmpeg 测试源 |
| | `memory/json_store` | 文件系统 | ✓，临时目录 |
| | `caregiver/webhook` | HTTP | 用本地假 HTTP 服务 |
| | `audio/stream` `audio/vad` | 声卡、onnxruntime | 需声卡 |
| | `robot/ros` `robot/motion_client` `robot/state_client` | rclpy、`openarm_control_msgs` | 需假硬件 bringup |
| | `ui/server` | aiohttp | ✓ |
| 装配 | `main.py` | 全部 | — |
| 前端 | `ui/static/*` | 仅 [`ui/PROTOCOL.md`](src/nurse_conversation/ui/PROTOCOL.md) | 浏览器 |
| 机器人侧 | `openarm_care_motions.executor` 的 `Playback` / `stop_segment()` | NumPy、ROS topic | ✓ |
| | `player` `motion_io` | rclpy、JTC、夹爪 | 需假硬件 bringup |

规则：

- 核心模块不导入任何适配器，也不导入 `rclpy`、`sounddevice`、`aiohttp`、`websockets`。
- `rclpy` 和 `openarm_control_msgs` 只出现在 `robot/`。
- 适配器之间互不导入；`main.py` 是唯一同时导入核心和适配器的模块。
- 前端只依赖 `PROTOCOL.md`；协议改动两侧同时修改。

## 模块

### ports.py

核心与外界之间的全部协议：`ConversationBackend`、`AudioIO`、`MotionPort` / `MotionHandle`、`RobotStatePort`，以及它们交换的数据类型。应用内音频统一为 PCM16、单声道、24 kHz、20 ms 帧；适配器在自己的边界重采样。

### Conversation Handler

会话核心，并发运行三个循环：

1. 上行：麦克风帧 → `backend.send_audio()`。
2. 下行：后端事件 → 对话文本、工具调度、发布事件。
3. 本地语音起止事件控制识别流。`PipelineBackend` 在每个识别语段开始时记录当前发言，通过打断判断的终稿才进入主对话和递物确认。

Realtime 只调度已完成回复中状态为 `completed` 的函数项。多个工具的结果写入后共同触发一次续答。`cancel_motion` 等待停稳期间可以继续对话。

### Conversation Backend

| Backend | 实现 | 用途 |
|---|---|---|
| `RealtimeBackend` | OpenAI-compatible Realtime WebSocket | 纯文本对话，配合 `--text` |
| `ChatBackend` | OpenAI 兼容 `/chat/completions`，流式 + tool calling | 纯文本，接任意普通 LLM（只能配合 `--text`） |
| `PipelineBackend` | 腾讯云流式 ASR + 同一套 chat completions | 使用 `speak` 工具播放语音，支持插话 |
| `ScriptedBackend` | 无模型，`/wave`、`/salute side=left` 直接转成 Tool 调用 | 仿真、UI 开发、测试 |

`inject(text, respond)` 把系统侧消息写进会话上下文，`respond=True` 时让模型据此说话；Task Manager 用它回报动作结果。`attach_image(jpeg, note)` 让模型在下一次回复中看到相机画面。`SessionConfig.audio=False`（`--text`）时后端不产生音频。

`ChatBackend` 与 `PipelineBackend` 共用 `ChatSession`：消息历史、工具轮次（一条助手消息里的全部工具结果到齐后才续写）、图片插在工具结果之后、打断时丢弃半截回复。

```mermaid
flowchart LR
    MIC[麦克风 24k] -->|16k| ASR[腾讯云 STT 2.0]
    MIC --> VAD[本地 VAD] -->|起止| ASR
    ASR --> G{开口时正在播报？}
    G -->|空闲| UI[Web UI]
    G -->|空闲时的终稿| CS[ChatSession]
    G -->|是| W[称呼匹配与打断判断]
    W -->|称呼加请求获准| CS
    W -->|确认直接呼叫| STOP[停止当前与排队发言]
    CS -->|普通文本| UI
    CS -->|调用 speak| TTS[腾讯云实时语音合成]
    TTS -->|24 kHz PCM| SPK[扬声器]
```

### Tool Registry

每个 Tool 一个模块，文件名等于 `Tool.name`。Registry 导入 `tools/` 下所有 Tool，按 Profile 白名单过滤，生成 function schema。模型的调用参数是外部输入：未知工具或参数不符合 schema 时返回 `{"error": ...}` 给模型。

### Task Manager

管理动作 goal 的生命周期，无队列。`start_motion()` 等到动作开始或被拒绝后返回；之后在后台跟踪 feedback 与结果，发布 `Motion*` 事件，并通过 `inject` 告知模型。

### Audio Stream

会话就绪后才启动全双工 sounddevice 流。待发音频最多 500 ms。本地 VAD 独立于网络发送。队列溢出或待发帧已超过 500 ms 时清除未提交语段，等本地语音结束再恢复。关闭本地 VAD 时丢失语段，或单次上行等待超过 500 ms，需要重新连接。V1 依赖带硬件 AEC 的会议麦克风；软件 AEC 以后在 `audio/stream.py` 内接入，不改 port。本地 Silero VAD 产出用户说话起止事件。

### Robot 客户端

`RosBridge` 在独立线程中 spin 一个 rclpy 节点，回调通过 `loop.call_soon_threadsafe` 交回 asyncio。`CarePlayer` 和技能客户端 `MotionClient` 实现 `MotionPort`，`StateClient` 实现 `RobotStatePort`。

## 运行时模型

### 进程与线程

| 执行单元 | 内容 |
|---|---|
| asyncio 主循环 | Handler、Backend、Tool、Task Manager、UI Server |
| PortAudio 回调线程 | 只做帧拷贝 |
| rclpy 线程 | `SingleThreadedExecutor` spin |

远端为 Ubuntu 24.04 + ROS 2 Jazzy，系统 Python 3.12 与 `rclpy` ABI 一致，因此用 `--system-site-packages` 的 uv 虚拟环境直接导入 ROS 包，不需要单独的 ROS Bridge 进程。

1 kHz 控制链运行在 PREEMPT_RT 下的独立进程中。Conversation App、护理动作播放器都是普通优先级进程，不设置实时调度。

### 事件

定义在 [`events.py`](src/nurse_conversation/events.py)，经 `EventBus` 分发给 Handler、UI Server 等订阅者，`to_json()` 即 Web UI 的线上格式。

| 事件 | 来源 | 触发时机 |
|---|---|---|
| `UserSpeechStarted` / `UserSpeechEnded` | Audio | 本地 VAD |
| `AssistantSpeechStarted` / `AssistantSpeechEnded` | SpeechPlayback | 首帧 TTS 播放 / 播放结束或被打断 |
| `TranscriptDelta` | Handler / SpeechPlayback | 用户、助手文字或开口时的发言原文 |
| `BackendStatus` / `ResponseError` | Handler | 后端连接状态及原因 / 单次回复错误 |
| `ToolCallRequested` / `ToolCallFinished` | Handler | Tool 调用前后 |
| `MotionStarting` / `MotionAccepted` / `MotionRejected` | Task Manager | 提交 / 动作开始 / 被拒绝 |
| `MotionProgress` | Task Manager | Motion feedback，10 Hz |
| `MotionCompleted` / `MotionFailed` / `MotionCanceled` | Task Manager | 动作结果 |
| `SafetyTriggered` | Task Manager | 安全层介入 |
| `RobotStateChanged` | StateClient | 关节反馈、本地护理动作和技能服务合并后的状态变化 |

### 打断

播报时，叫一声「护士！」会让机器人停下来听下一句。同一句直接提出请求也可以，例如「護士，唔該等陣」或 “Nurse, can you help me?”。单独的称呼等识别终稿，明确的称呼加请求可在临时识别阶段停播。播报回声按当前发言文本匹配过滤。获准的请求只提交一次。空闲时可以直接说话。停止机械臂仍通过 `cancel_motion` 或 Web UI 操作。

在 `.env` 设置 `INTERRUPT_MODE` 后重启。默认 `shadow` 由上述规则控制停播，含称呼但语义不明确的终稿另发一次独立分类请求。请求复用 `CHAT_*`，仅携带配置的称呼、本句识别文本和播报原文。日志 `wake_intent` 记录语段 ID、模式、决定、是否仍有效和耗时。现场对照验收后可切到 `active` 让有效的 `interrupt` 分类也停播。`ignore`、`wait`、超过 2 秒或无效响应均继续播放。`rules` 可关闭分类请求。只有通过判断的语音才显示在会话字幕或进入工具调用流程。

### 对话与动作并行

```mermaid
sequenceDiagram
    participant U as 用户
    participant H as Conversation Handler
    participant B as AI Backend
    participant T as Task Manager
    participant M as 护理动作播放器

    U->>H: “跟我打个招呼”
    H->>B: 音频流
    B->>H: tool_call wave()
    H->>T: start_motion("wave")
    T->>M: 启动 wave 播放器
    M-->>T: feedback(entering)
    T-->>H: {status: accepted, task_id}
    H->>B: tool result
    B->>H: speak(text="你好呀！", language="zh-CN")
    M-->>T: feedback(executing, progress)
    U->>H: “护士，请停止挥手”
    B->>H: tool_call cancel_motion()
    T->>M: 关闭标准输入
    M-->>T: feedback(stopping)
    M-->>T: result(CANCELED)
    T-->>H: {status: canceled}
    H->>B: tool result
    B->>H: speak(text="好的，已经停下了。", language="zh-CN")
```

## Tool 调用与动作闭环

### Tools

| Tool | 功能 | `nurse` | `demo` | `basic` |
|---|---|---|---|---|
| `speak` | 语音模式下按指定语言、音量和音色说话 | ✓ | ✓ | ✓ |
| `wave` | 双手挥手 | ✓ | ✓ | ✓ |
| `salute` | 敬礼，参数 `side` | ✓ | ✓ | ✓ |
| `hug` | 预置环抱动作，仅无人接触演示 | | ✓ | |
| `handover` | 提示定时松爪，用户按提示确认左／右手后提交 | | ✓ | |
| `get_robot_state` | 空闲/执行、当前动作、进度 | ✓ | ✓ | ✓ |
| `get_task_status` | 动作任务的阶段和进度 | ✓ | ✓ | ✓ |
| `cancel_motion` | 取消本会话的待决动作，报告终态或未确认 | ✓ | ✓ | ✓ |
| `camera` | 头部相机拍一帧，连同用户的问题交给模型 | ✓ | | |
| `remember` / `forget` | 记住或删除用户明确要求的事实（不含健康信息） | ✓ | | |
| `call_caregiver` | 通知护理人员，`urgency` 为 `normal` / `urgent` | ✓ | | |
| `move_arm` | MoveIt 规划到 SRDF 姿态 `home` / `hands_up`，`side` 为 `left` / `right` / `both` | | ✓ | |
| `gripper` | MoveIt 张开或闭合夹爪，`side` 为 `left` / `right` / `both` | | ✓ | |

Profile 启用了某个工具而它依赖的服务未配置时，启动直接失败：`camera` 需要 `CAMERA_DEVICE`，`call_caregiver` 需要 `CAREGIVER_WEBHOOK_URL`，`move_arm` / `gripper` 需要 `/openarm/execute_skill`（技能服务与 MoveIt 入口）。`basic` 提供语音和基础动作工具，用于没有相机和通知服务的调试与仿真。

### 呼叫护理人员

```mermaid
sequenceDiagram
    participant U as 用户
    participant M as 模型
    participant D as AssistanceDesk
    participant W as 通知 Webhook
    participant UI as Web UI（护士站/床旁）
    U->>M: “我摔倒了”
    M->>D: call_caregiver(reason, urgent)
    D->>W: POST 呼叫
    W-->>D: 2xx（或失败）
    D-->>UI: CaregiverCalled（delivered）
    D-->>M: delivered / not_delivered
    M->>U: “护士已经收到通知” / “请按床头呼叫铃”
    UI->>D: caregiver_ack
    D-->>M: inject(“护理人员已收到呼叫”, respond)
    M->>U: “护士正在过来”
```

通知失败不重试，呼叫保持打开，Web UI 顶部持续提示直到有人点“已响应”。

动作 Tool 只暴露动作名和 `side`。LLM 不能提交关节角、速度、末端坐标或 `speed_scale`；速度由 Profile 决定，动作参数由护理动作播放器的 ROS 参数决定。

### Tool 返回值

| 情况 | 返回 |
|---|---|
| 动作开始 | `{"status": "accepted", "task_id": "..."}` |
| 动作被拒绝 | `{"status": "rejected", "reason": "failed" \| "busy" \| "invalid_goal" \| ..., "message": "..."}` |
| 取消 | 本会话无目标时返回 `idle`。有目标时返回实际终态、`cancel_rejected` 或 `unconfirmed`。同时有多个待决目标时按 `results` 逐个报告 |
| 查询 | 数据本身 |

### 结果回报

动作结束时 Task Manager 调用 `backend.inject()`：

| 结果 | `respond` |
|---|---|
| 成功 | `False`，只写进上下文 |
| 失败、安全层介入 | `True`，模型向用户说明 |
| 被取消（由 `cancel_motion` 发起） | `False`，该 Tool 调用已经回答 |
| 被取消（由 Web UI 发起） | `True` |

### 动作类别

| 类别 | 示例 | 调度 |
|---|---|---|
| Functional | 递物、抓取 | 需要协调双臂与夹爪 |
| Expressive | 挥手、敬礼 | 仅在空闲时执行 |
| Idle | 说话时的小幅姿态调整 | V1 不实现 |

Reachy Mini 在头部主动作上叠加说话摆动。双臂不能这样做：叠加会破坏预置轨迹已通过的碰撞与限速检查。

## 护理动作播放器与执行接口

### 护理动作

每个护理任务启动一次 `care_motion_player`，在控制主机上直接发布双臂轨迹和夹爪开度。App 读取子进程的进度和结果，关闭其标准输入请求受控停止。应用状态合并本地播放、关节反馈和可选的技能服务状态。进场和放行条件见[护理动作说明](../docs/CARE_MOTIONS.zh-CN.md#假硬件播放与预览)。

### ExecuteSkill（MoveIt 技能）

[`ExecuteSkill.action`](../src/openarm_control_msgs/action/ExecuteSkill.action) 由 [`openarm_skills`](../src/openarm_skills/README.md) 的 `skill_server` 提供，第 4 位错误码为 `PLANNING_FAILED`，反馈阶段为 `planning` / `executing` / `stopping`。服务通过 `move_group` 的 `/move_action` 规划并执行到 SRDF 姿态；`side=both` 时两侧依次执行。它需要 `openarm_mit_moveit.launch.py` 提供的 `move_group`。

Task Manager 通过 `MotionPort` 将 `ports.CARE_MOTIONS` 交给本地播放器，将 `ports.SKILLS` 发往技能服务。

OpenPI 等学习策略可以实现同一 `ExecuteSkill` 契约（或新增技能名）接入。

### 命令来源

护理动作、MoveIt 技能、RViz 和 VR 可独立发起命令。双臂轨迹交给各侧 JTC，经链式接口驱动 MIT。夹爪命令交给专用控制器。切换来源时，由操作者决定何时暂停 VR 或结束当前动作。状态面板显示护理动作和技能的执行情况。

## Profile

每个 Profile 是 `profiles/<name>/profile.md`：`+++` 之间是 TOML 元数据，其后的 Markdown 正文是系统 Prompt。

| 键 | 必需 | 说明 |
|---|---|---|
| `schema_version` | ✓ | 固定为 1 |
| `tools` | ✓ | 工具白名单，未列出的工具不出现在 schema 中 |
| `speed_scale` | ✓ | 所有动作的速度系数，(0, 1] |
| `voice` | | 兼容旧 Profile 的字段。每次发言的音色由 `speak` 选择 |
| `greeting` | | 启动时让模型说出的问候 |
| `wake_words` | | 可打断播报的称呼列表。护理角色配置 `["护士", "護士", "nurse"]`，省略时为 `["助手", "assistant"]`。支持多词英文名、大小写和简繁中文。修改后重启 |

内置 [`nurse`](profiles/nurse/profile.md)（默认）、[`demo`](profiles/demo/profile.md) 和 [`basic`](profiles/basic/profile.md)。

记住的事实在会话开始时以“## 记住的信息”一节追加在 Profile 正文之后，每条带编号，供 `forget` 使用。会话中新增的事实由工具结果告知模型，下次会话开始时进入说明。

## Web UI

浏览器打开 `http://<机器人 IP>:7860/`。

- 对话记录：用户、机器人、Tool 调用与结果。
- 动作名称和执行状态。
- 本会话的启动中、运行中任务可按 ID 取消。页面保留活动任务与最近 50 条终态记录。
- Profile、可用工具、后端连接状态。
- 护理人员呼叫：页面顶部醒目横幅（紧急呼叫闪烁），未送达时提示现场人员，点“已响应”确认。
- 相机：模型每次看的画面以缩略图显示在对话中。
- 记住的信息：当前所有事实及编号。
- 事件流。
- 文本输入：作为一轮用户输入；`scripted` 后端下用 `/wave`、`/salute side=left` 直接触发 Tool。

前端在 `ui/static/`，后端在 `ui/server.py`，二者唯一的约定是 [`ui/PROTOCOL.md`](src/nurse_conversation/ui/PROTOCOL.md)。

## 安全边界

Conversation App 按 Profile 调用预设动作。

| 层 | 职责 |
|---|---|
| Profile | 决定模型能看到哪些动作 |
| Tool Registry | 按 schema 校验模型参数 |
| 护理动作播放器 | 轨迹生成、起点到位确认、受控停止 |
| 控制链与硬件 | 关节限位、力矩限制、硬件急停 |

已知限制：

- 自碰撞验证仅用于动作设计和离线测试。
- `hug` 只允许无人接触的演示。
- `handover` 按固定时间松爪，接取检测实现前只在 `demo` Profile 开放。
- AI 后端断线时，正在执行的动作照常完成，播放器所在主机保持运行。

## 部署

```
┌──────────── Intel N250 · 机器人控制主机 ────────────┐      ┌──── AI 推理服务器 ────┐
│ Conversation App + Web UI  (普通优先级)             │      │ ASR / LLM / TTS       │
│ 护理动作播放器             (普通优先级)             │◄────►│ 腾讯云语音 + LLM API   │
│ 1 kHz ros2_control         (PREEMPT_RT)             │ WS   └───────────────────────┘
└──────────────────────────────────────────────────────┘
```

N250 需要保证 1 kHz 控制链，不在其上运行 ASR、LLM、TTS 模型。推理服务器断开时，机械臂控制和安全机制独立工作。

## 配置与运行

在 `conversation_app/` 复制 `.env.example` 为 `.env`。示例配置默认使用 `pipeline`。该凭据文件已被 Git 忽略。

| 变量 | 默认 | 说明 |
|---|---|---|
| `NURSE_BACKEND` | `scripted` | `realtime` / `chat` / `pipeline` / `scripted`。`chat` 和 `realtime` 需要 `--text` |
| `REALTIME_WS_URL` / `REALTIME_API_KEY` / `REALTIME_MODEL` | — | 远端使用密钥时须用 `wss://`。模型变量为空时沿用 URL 查询参数 |
| `CHAT_BASE_URL` / `CHAT_API_KEY` / `CHAT_MODEL` | — | `chat` 与 `pipeline` 的 LLM，例如 `https://api.deepseek.com/v1`、`http://<gpu>:8000/v1`。远端带密钥须 `https://` |
| `CHAT_TEMPERATURE` | 服务默认 | 可选 |
| `TENCENT_APP_ID` / `TENCENT_SECRET_ID` / `TENCENT_SECRET_KEY` | — | 腾讯云 STT 与 TTS 使用的账号 AppID 和密钥 |
| `CAMERA_DEVICE` / `CAMERA_SIZE` | — / `1280x720` | 头部相机彩色 V4L2 节点（MJPG）。VR 相机 dataflow 运行时设备被占用，`camera` 返回 unavailable |
| `MEMORY_PATH` | `~/.local/share/nurse_conversation/memory.json` | 长期记忆文件 |
| `CAREGIVER_WEBHOOK_URL` / `CAREGIVER_WEBHOOK_TOKEN` | — | 呼叫通知 Webhook，见[呼叫护理人员](#呼叫护理人员) |
| `ROBOT_NAME` | 主机名 | 随呼叫发送，标明是哪台机器人 |
| `NURSE_PROFILE` | `nurse` | 启动 Profile |
| `AUDIO_INPUT_DEVICE` / `AUDIO_OUTPUT_DEVICE` | 系统默认 | 声卡名或索引 |
| `LOCAL_VAD_ENABLED` | `true` | `pipeline` 语音模式需要启用 |
| `UI_HOST` / `UI_PORT` | `0.0.0.0` / `7860` | Web UI |
| `UI_ALLOWED_ORIGINS` | UI 自身来源 | 逗号分隔的操作台完整来源，含协议和非默认端口 |

```bash
cd /home/minipc/openarm && source setup.bash
cd conversation_app
uv venv --python /usr/bin/python3.12 --system-site-packages
uv sync
uv run nurse-conversation --text                       # 终端文本输入，无声卡
uv run nurse-conversation --backend chat --text        # 纯文本接普通 LLM
uv run nurse-conversation --backend realtime --text    # Realtime 文本对话
uv run nurse-conversation --backend pipeline           # ASR + LLM + TTS 语音
uv run nurse-conversation --profile basic --backend scripted --text
```

启动控制链后可用护理动作。启用技能工具的 Profile 还需要技能服务。

语音模式需要系统 PortAudio：`sudo apt-get install -y libportaudio2`。本机板载声卡（HDA Intel PCH ALC256，设备 0）原生不支持 24 kHz，需经 ALSA 转换：

```bash
PA_ALSA_PLUGHW=1 AUDIO_INPUT_DEVICE=0 AUDIO_OUTPUT_DEVICE=0 uv run nurse-conversation --backend pipeline
```

单独选择 `sysdefault` 设备时 PortAudio 会崩溃，不要使用。

### 语音服务（pipeline）

在 `conversation_app/.env` 填写已开通语音识别和合成的腾讯云账号凭据。模型可以只回复文字，也可以调用 `speak(text, language, volume=0, voice="female")`。`language` 支持 `zh-CN`（普通话）、`en`（英语）、`yue`（粤语）。每种语言默认女声，可选 `male`。音量为 -10 至 10，0 为正常音量。工具播放 `text` 原文，长文本分段合成，音频为 24 kHz 单声道 PCM16。播放结束返回 `spoken`，插话返回 `interrupted`，合成失败返回 `failed`。同一轮多句依次播放，插话会一并清除待播发言。[腾讯云实时语音合成协议](https://cloud.tencent.com/document/product/1073/94308)

腾讯实时识别使用 `16k_zh_en_2.0`，账号须有实时识别大模型 2.0 额度或已开通对应后付费。每轮开口前保留 200 ms 音频，按 200 ms 发送 16 kHz 单声道 PCM16。本地 VAD 停声后再等 300 ms，期间继续讲话会沿用同一轮。空闲时界面按分句更新字幕，云端确认整轮完成后提交；播报重叠语段按上面的称呼规则筛选。[腾讯实时识别协议](https://cloud.tencent.com/document/product/1093/131127)

语音模式要求 `LOCAL_VAD_ENABLED=true`，确认用户呼叫时会清空本地播放队列并取消当前合成。

## 仿真测试

两个终端都先 `source setup.bash`：

```bash
# 1. 假硬件控制链（含 VR IK）
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=true
# 2. Conversation App，scripted 后端，无相机与通知服务
cd conversation_app && uv run nurse-conversation --profile basic --backend scripted --text
```

在终端或 Web UI 输入 `/wave`、`/salute side=left`、`/cancel_motion`、`/get_robot_state`，验证：

- 动作开始后立即返回 `accepted`，进度事件持续到 `MotionCompleted`。
- 执行中 `/cancel_motion` 在停稳后返回 `canceled`，关节速度归零且无跳变。
- 暂停 VR 后发 `/wave`，验证播放器返回结果。

真机上的逐项检查见 [真机验证清单](docs/REAL_ROBOT_CHECKLIST.md)。

## 目录结构

```
conversation_app/
├── Readme.md
├── pyproject.toml
├── .env.example
├── profiles/{nurse,demo,basic}/profile.md
├── src/nurse_conversation/
│   ├── main.py                  # 装配：唯一同时导入核心与适配器
│   ├── config.py
│   ├── events.py                # 核心
│   ├── event_bus.py             # 核心
│   ├── ports.py                 # 核心与外界的全部协议
│   ├── profile.py               # 核心
│   ├── task_manager.py          # 核心
│   ├── conversation_handler.py  # 核心
│   ├── assistance.py            # 核心：护理人员呼叫与确认
│   ├── captures.py              # 核心：最近 10 张相机画面
│   ├── tools/                   # 核心：core.py registry.py + 每个 Tool 一个文件
│   ├── backends/                # 适配器：realtime.py chat.py pipeline.py scripted.py
│   ├── audio/                   # 适配器：stream.py vad.py
│   ├── robot/                   # 适配器：care_player.py、motion_client.py、state_client.py、ros.py
│   ├── camera/                  # 适配器：v4l2.py
│   ├── memory/                  # 适配器：json_store.py
│   ├── caregiver/               # 适配器：webhook.py
│   └── ui/
│       ├── PROTOCOL.md          # 前后端约定
│       ├── server.py            # 适配器
│       └── static/              # 前端：index.html app.js style.css
└── tests/
```

机器人侧：

```
src/openarm_control_msgs/
    msg/MotionManagerState.msg
src/openarm_care_motions/openarm_care_motions/
    executor.py        # 进场、播放和减速停止
    motion_io.py       # 控制器 topic
    player.py          # 改为 executor 的 CLI 前端
src/openarm_skills/            # MoveIt 技能服务 /openarm/execute_skill
src/openarm_control_msgs/action/ExecuteSkill.action
src/openarm_vr_ik/             # 向双臂 JTC 发布轨迹
```

## 添加 Tool

1. 在 `src/nurse_conversation/tools/` 新建 `<name>.py`，文件名与 `Tool.name` 一致。
2. 继承 `Tool`，填写 `name`、面向模型的 `description`、`parameters_schema` 和 `async __call__`。
3. 只通过 `ToolContext` 访问机器人，不在 Tool 内创建 ROS 节点。
4. 耗时的机器人操作交给 `ctx.tasks`，立即返回 `task_id`。
5. 把名字加入需要它的 Profile 的 `tools`。

新动作需要先在护理动作播放器中实现并通过离线测试，再加对应 Tool。

## 开发路线

| 阶段 | 内容 | 完成标准 |
|---|---|---|
| 1. 护理动作播放器 | 直接向控制器发布轨迹 | 假硬件上验证到位、执行与取消 |
| 2. Text Agent | 核心、`scripted` / `realtime` 后端、Web UI 后端 | `--text` 与 Web UI 下动作请求、查询、取消闭环 |
| 3. Voice Agent | 声卡、VAD、打断；`chat` 与 `pipeline` 后端 | 实时语音、打断、动作期间持续对话；普通 LLM 文本对话与腾讯云语音链路 |
| 4. Multimodal Agent | 相机、记忆、人工协助 | `camera`、`call_caregiver`、长期记忆 |
| 5. Manipulation Agent | MoveIt 技能服务、`move_arm` / `gripper` 工具 | 通过 MoveIt 执行命名姿态和夹爪动作 |

## 参考

- [Reachy Mini Conversation App](https://github.com/pollen-robotics/reachy_mini_conversation_app)：会话处理、Tool Registry、Profile 格式、后台任务的设计来源。动作系统与其 SDK 耦合，未沿用。
- [护理动作设计](../docs/CARE_MOTIONS.zh-CN.md)：四个预置动作的轨迹、时长和安全校验。
