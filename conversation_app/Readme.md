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
| 实时语音对话、用户打断 | ✓ | 默认 `qwen` 全双工语音，支持自然插话及 Web UI 文字输入 |
| LLM Function Calling | ✓ | Tool Registry 生成 schema，参数按 schema 校验 |
| 预置护理动作 | ✓ | `wave` / `salute`，`hug` 仅 `demo` Profile |
| 动作查询与取消 | ✓ | 对话与动作并行，动作期间可继续说话 |
| MoveIt 技能 | ✓ | `move_arm` 经 `/openarm/execute_skill`，通过 MoveIt 执行 |
| Web UI | ✓ | 对话记录、动作进度、取消、事件流、文本输入 |
| 无模型仿真 | ✓ | `scripted` 后端 + 假硬件 |
| 纯文本对接普通 LLM | ✓ | `chat` 后端，任意 OpenAI 兼容 chat completions |
| 屏幕表情 | ✓ | `set_face_expression` 通过 ROS 服务切换脸部表情 |
| 摄像头与视觉理解 | ✓ | Web UI 显示三路本地画面，`camera` 工具按需抓一帧 RGB 图交给模型 |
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
```

系统分为四个相互独立的子系统：

| 子系统 | 主要职责 | 实现方式 | 位置 |
|---|---|---|---|
| Conversation App | 人机交互、会话、工具调用 | Python + asyncio | 本目录 |
| AI 后端 | 实时语音或纯文本对话 | Qwen 实时会话、Realtime 或 Chat Completions 文本接口 | 外部服务 |
| 护理动作播放器 | 关键帧插值、进场和执行 | 一次性 ROS 2 节点 | `src/openarm_care_motions` |
| OpenArm Control System | 实时轨迹跟踪、电机控制 | 现有 C++ 控制链 | `src/openarm_mit_*` 等 |

子系统之间只有三条接口：

| 接口 | 两端 | 协议 |
|---|---|---|
| 语音会话 | Conversation App ↔ AI Backend | `ConversationBackend`（WebSocket / HTTP） |
| 动作请求 | Conversation App ↔ 护理动作播放器 | 子进程参数、进度和结果 |
| 机器人命令 | 护理动作播放器 / VR → 控制链 | 手臂轨迹发给 JTC |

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
        B1[backends/qwen · realtime · chat] -.网络.- X1((AI 服务))
        B2[backends/scripted]
        B1 -->|仅 Qwen 语音| A[audio/qwen] -.声卡.- X2((Mic/Speaker))
        RO[robot/*] -.子进程.- X3((护理动作播放器))
        C[robot/camera_client] -.ROS JPEG.- X5((头部相机))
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
| 适配器 | `backends/qwen`、`audio/qwen` | Qwen WebSocket、PortAudio 或 PulseAudio | 用本地假 WS 服务与模拟声卡 |
| | `backends/realtime` | Realtime WebSocket | 用本地假 WS 服务 |
| | `backends/chat` | chat completions（HTTP SSE） | 用本地假 HTTP 服务 |
| | `backends/scripted` | 无 | ✓ |
| | `robot/camera_client` | RosBridge 的压缩图订阅 | 可回放 ROS JPEG |
| | `memory/json_store` | 文件系统 | ✓，临时目录 |
| | `caregiver/webhook` | HTTP | 用本地假 HTTP 服务 |
| | `robot/face_client` | `/openarm/face/set_expression` | 可用模拟 ROS 服务 |
| | `robot/ros` `robot/motion_client` `robot/state_client` | rclpy、`openarm_control_msgs` | 需假硬件 bringup |
| | `ui/server` | aiohttp | ✓ |
| 装配 | `main.py` | 全部 | — |
| 前端 | `ui/static/*` | 仅 [`ui/PROTOCOL.md`](src/nurse_conversation/ui/PROTOCOL.md) | 浏览器 |
| 机器人侧 | `openarm_care_motions.executor` 的 `Playback` / `stop_segment()` | NumPy、ROS topic | ✓ |
| | `player` `motion_io` | rclpy、JTC | 需假硬件 bringup |

规则：

- 核心模块不导入任何适配器，也不导入 `rclpy`、`sounddevice`、`aiohttp`、`websockets`。
- `rclpy` 和 `openarm_control_msgs` 只出现在 `robot/`。
- `main.py` 装配核心与适配器，Qwen 后端负责音频设备的生命周期。
- 前端只依赖 `PROTOCOL.md`；协议改动两侧同时修改。

## 模块

### ports.py

核心通过 `ConversationBackend` 收发对话事件，通过 `MotionPort`、`RobotStatePort`、`FacePort`、`CameraPort`、`MemoryPort` 和 `CaregiverPort` 访问设备与服务。

### Conversation Handler

会话建立后，Handler 发送 Profile 问候，向事件总线转发字幕、语音起止和连接状态，并发调度工具。等待 `cancel_motion` 确认停稳期间可以继续对话。Qwen 在执行工具和提交相机画面前检查请求所属轮次，丢弃已被打断或断线前的过期请求。

### Conversation Backend

| Backend | 实现 | 用途 |
|---|---|---|
| `QwenBackend` | Qwen Audio 3.1 或 Omni 实时 WebSocket | 语音与文字多轮对话，服务端 VAD、实时播音、工具调用 |
| `RealtimeBackend` | OpenAI-compatible Realtime WebSocket | 纯文本对话，配合 `--text` |
| `ChatBackend` | OpenAI 兼容 `/chat/completions`，流式 + tool calling | 纯文本，接任意普通 LLM（只能配合 `--text`） |
| `ScriptedBackend` | 无模型，`/wave`、`/salute side=left` 直接转成 Tool 调用 | 仿真、UI 开发、测试 |

`inject(text, respond)` 把系统侧消息写进会话上下文，`respond=True` 时请求模型回应。Task Manager 用它回报动作结果。

Qwen 的 Web UI 和终端文字输入作为用户消息 `input_text` 发送，然后请求回复。Audio 3.1 也用这组事件发起问候和即时通知。模型调用工具时，应用按 `call_id` 返回结果，等当前回复结束且该轮结果到齐后再请求续答。

Audio 3.1 会话中，每次调用 `camera` 都用同一工作空间的凭据将一帧新鲜 RGB JPEG 和问题发送给 `qwen3-vl-plus`。工作空间需开通该模型。工具结果的 `observation` 提供文字观察，取图或识别失败返回 `unavailable`，打断或断线后丢弃迟到的观察。Omni 通过原会话接收图像。总览三路画面仅供本地查看。

### Tool Registry

每个 Tool 一个模块，文件名等于 `Tool.name`。Registry 导入 `tools/` 下所有 Tool，按 Profile 白名单过滤，生成 function schema。模型的调用参数是外部输入：未知工具或参数不符合 schema 时返回 `{"error": ...}` 给模型。

### Task Manager

管理动作 goal 的生命周期，无队列。`start_motion()` 等到动作开始或被拒绝后返回；之后在后台跟踪 feedback 与结果，发布 `Motion*` 事件，并通过 `inject` 告知模型。

### Qwen 音频

Qwen 会话就绪后启动一对录音和播放流，断线重连复用设备。服务端 VAD 标记用户语音起止，本地播放器在缓冲区播完或用户插话时报告结束。纯文本模式只使用终端和 Web UI。

### Robot 客户端

`RosBridge` 在独立线程中 spin 一个 rclpy 节点，回调通过 `loop.call_soon_threadsafe` 交回 asyncio。`CarePlayer` 和技能客户端 `MotionClient` 实现 `MotionPort`，`StateClient` 实现 `RobotStatePort`。

## 运行时模型

### 进程与线程

| 执行单元 | 内容 |
|---|---|
| asyncio 主循环 | Handler、Backend、Tool、Task Manager、UI Server |
| PortAudio 工作线程或 PulseAudio 子进程 | Qwen 麦克风读取和扬声器播放 |
| rclpy 线程 | `SingleThreadedExecutor` spin |

远端为 Ubuntu 24.04 + ROS 2 Jazzy，系统 Python 3.12 与 `rclpy` ABI 一致，因此用 `--system-site-packages` 的 uv 虚拟环境直接导入 ROS 包，不需要单独的 ROS Bridge 进程。

1 kHz 控制链运行在 PREEMPT_RT 下的独立进程中。Conversation App、护理动作播放器都是普通优先级进程，不设置实时调度。

### 事件

事件定义在 [`events.py`](src/nurse_conversation/events.py)，经 `EventBus` 分发给 Web UI 和终端。`to_json()` 定义 Web UI 消息格式。

| 事件 | 来源 | 触发时机 |
|---|---|---|
| `UserSpeechStarted` / `UserSpeechEnded` | QwenBackend | 服务端 VAD 检测到用户开口或停声 |
| `AssistantSpeechStarted` / `AssistantSpeechEnded` | QwenBackend | 开始播放 / 音频播完或被打断 |
| `TranscriptDelta` | Handler | 用户和助手的文字输入、回复或语音字幕 |
| `BackendStatus` / `ResponseError` | Handler | 后端连接状态及原因 / 单次回复错误 |
| `ToolCallRequested` / `ToolCallFinished` | Handler | Tool 调用前后 |
| `MotionStarting` / `MotionAccepted` / `MotionRejected` | Task Manager | 提交 / 动作开始 / 被拒绝 |
| `MotionProgress` | Task Manager | Motion feedback，10 Hz |
| `MotionCompleted` / `MotionFailed` / `MotionCanceled` | Task Manager | 动作结果 |
| `SafetyTriggered` | Task Manager | 安全层介入 |
| `RobotStateChanged` | StateClient | 关节反馈、本地护理动作和技能服务合并后的状态变化 |

### 打断

`qwen` 播放时持续采音。服务端检测到新一轮语音时，本地立即停播并清空旧音频。用户明确说“停止手臂动作”时，`cancel_motion` 等待播放器确认停稳。语音终稿或键盘输入可以触发一次明确的动作，模型对同一动作的工具调用复用任务结果。动作速度取自 Profile。

### 对话与动作并行

```mermaid
sequenceDiagram
    participant U as 用户
    participant H as Conversation Handler
    participant B as Qwen Backend
    participant T as Task Manager
    participant M as 护理动作播放器

    U->>B: “请挥挥手”
    B->>H: tool_call wave()
    H->>T: start_motion("wave")
    T->>M: 启动 wave 播放器
    M-->>T: feedback(entering)
    T-->>H: {status: accepted, task_id}
    H->>B: tool result
    B->>U: 实时语音“你好呀！”
    M-->>T: feedback(executing, progress)
    U->>B: “停止手臂动作”
    B->>H: tool_call cancel_motion()
    H->>T: cancel_current()
    T->>M: 关闭标准输入
    M-->>T: feedback(stopping)
    M-->>T: result(CANCELED)
    T-->>H: {status: canceled}
    H->>B: tool result
    B->>U: 实时语音“好的，已经停下了。”
```

## Tool 调用与动作闭环

### Tools

| Tool | 功能 | `nurse` | `demo` | `basic` |
|---|---|---|---|---|
| `set_face_expression` | 切换脸部屏幕表情，支持 `eyes`、`serious`、`smile`、`wink`、`think` | ✓ | ✓ | ✓ |
| `wave` | 双手挥手 | ✓ | ✓ | ✓ |
| `salute` | 敬礼，参数 `side` | ✓ | ✓ | ✓ |
| `hug` | 预置环抱动作，仅无人接触演示 | | ✓ | |
| `get_robot_state` | 空闲/执行、当前动作、进度 | ✓ | ✓ | ✓ |
| `get_task_status` | 动作任务的阶段和进度 | ✓ | ✓ | ✓ |
| `cancel_motion` | 取消本会话的待决动作，报告终态或未确认 | ✓ | ✓ | ✓ |
| `camera` | 头部相机拍一帧，连同用户的问题交给模型 | ✓ | | |
| `remember` / `forget` | 记住或删除用户明确要求的事实（不含健康信息） | ✓ | | |
| `call_caregiver` | 通知护理人员，`urgency` 为 `normal` / `urgent` | ✓ | | |
| `move_arm` | MoveIt 规划到 SRDF 姿态 `home` / `hands_up`，`side` 为 `left` / `right` / `both` | | ✓ | |

Qwen 收到“请让脸部屏幕显示微笑”这类明确的语音或文字指令后，直接通过 `set_face_expression` 提交。当前轮次内相同的模型调用复用提交结果，下一轮再次请求会重新提交。Web UI 的工具结果显示实际提交状态。

`nurse` 启动时检查 `camera` 的 `CAMERA_TOPIC` 和 `call_caregiver` 的 `CAREGIVER_WEBHOOK_URL`。`demo` 的 `move_arm` 需要 `/openarm/execute_skill`。`basic` 提供语音和基础动作工具，用于没有相机和通知服务的调试与仿真。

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
| Expressive | 挥手、敬礼 | 仅在空闲时执行 |
| Idle | 说话时的小幅姿态调整 | V1 不实现 |

Reachy Mini 在头部主动作上叠加说话摆动。双臂不能这样做：叠加会破坏预置轨迹已通过的碰撞与限速检查。

## 护理动作播放器与执行接口

### 护理动作

每个护理任务启动一次 `care_motion_player`，在控制主机上直接发布双臂轨迹。App 读取子进程的进度和结果，关闭其标准输入请求受控停止。应用状态合并本地播放、关节反馈和可选的技能服务状态。进场和放行条件见[护理动作说明](../docs/CARE_MOTIONS.zh-CN.md#假硬件播放与预览)。

### ExecuteSkill（MoveIt 技能）

[`ExecuteSkill.action`](../src/openarm_control_msgs/action/ExecuteSkill.action) 由 [`openarm_skills`](../src/openarm_skills/README.md) 的 `skill_server` 提供，第 4 位错误码为 `PLANNING_FAILED`，反馈阶段为 `planning` / `executing` / `stopping`。服务通过 `move_group` 的 `/move_action` 规划并执行到 SRDF 姿态；`side=both` 时两侧依次执行。它需要 `openarm_mit_moveit.launch.py` 提供的 `move_group`。

Task Manager 通过 `MotionPort` 将 `ports.CARE_MOTIONS` 交给本地播放器，将 `ports.SKILLS` 发往技能服务。

OpenPI 等学习策略可以实现同一 `ExecuteSkill` 契约（或新增技能名）接入。

### 命令来源

护理动作、MoveIt 技能、RViz 和 VR 可独立发起命令。双臂轨迹交给各侧 JTC，经链式接口驱动 MIT。切换来源时，由操作者决定何时暂停 VR 或结束当前动作。状态面板显示护理动作和技能的执行情况。

## Profile

每个 Profile 是 `profiles/<name>/profile.md`：`+++` 之间是 TOML 元数据，其后的 Markdown 正文是系统 Prompt。

| 键 | 必需 | 说明 |
|---|---|---|
| `schema_version` | ✓ | 固定为 1 |
| `tools` | ✓ | 工具白名单，未列出的工具不出现在 schema 中 |
| `speed_scale` | ✓ | 所有动作的速度系数，(0, 1] |
| `voice` | | Qwen 会话音色，留空时使用 `QWEN_VOICE` |
| `greeting` | | 启动问候，留空时等待用户输入 |

内置 [`nurse`](profiles/nurse/profile.md)（默认）、[`demo`](profiles/demo/profile.md) 和 [`basic`](profiles/basic/profile.md)。

记住的事实在会话开始时以“## 记住的信息”一节追加在 Profile 正文之后，每条带编号，供 `forget` 使用。会话中新增的事实由工具结果告知模型，下次会话开始时进入说明。

## Web UI

加载工作区的 `setup.bash` 后，在 `conversation_app/` 运行 `uv run nurse-conversation --backend scripted --profile basic --text`，浏览器打开 `http://<机器人 IP>:7860/`。这个入口可在没有语音服务时查看整车总览。

顶部依次显示 TI2 热成像（按当前帧温度范围着色）、`CAMERA_TOPIC` 的 RGB 原图和融合节点标注人脸框及面部最高温的 RGB 图。需要 ROS 2 `sensor_msgs` 和相应话题的发布节点，热像由浏览器 Canvas 渲染。各路独立更新，帧龄达到 2 秒标为过期，收到新帧后自动恢复。总览只在本地 Web UI 展示，`basic` 或关闭 Agent 视觉时也可用。`--no-ui` 仅在角色启用 `camera` 工具时订阅 RGB。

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
- AI 后端断线时，正在执行的动作照常完成，播放器所在主机保持运行。

## 部署

机器人控制主机运行 Conversation App、Web UI 和护理动作播放器。Qwen 通过 WebSocket 提供实时语音与文字服务，`chat` 和 `realtime` 分别通过 HTTP 和 WebSocket 对接文本模型。模型连接中断时，机械臂控制和安全机制独立工作。

## 配置与运行

首次配置可参照 `conversation_app/.env.example`。按命令行、进程环境、当前目录 `.env`、程序默认值的顺序选择后端。

| 变量 | 默认 | 说明 |
|---|---|---|
| `NURSE_BACKEND` | `qwen` | `qwen` 默认语音，加 `--text` 切换到文字。`chat` 和 `realtime` 需要 `--text`，`scripted` 自动使用文字模式 |
| `QWEN_API_KEY` / `QWEN_WORKSPACE_ID` | — | 也可使用 `DASHSCOPE_API_KEY` / `DASHSCOPE_WORKSPACE_ID`。`QWEN_WS_URL` 可指定工作空间的安全 WebSocket 地址 |
| `QWEN_MODEL` / `QWEN_REGION` | `qwen-audio-3.1-realtime-flash` / `cn-beijing` | 用于构建工作空间连接地址。显式 `QWEN_WS_URL` 中的模型优先 |
| `QWEN_VOICE` / `QWEN_VAD` | `longanlingxin_v3.1` 女声 / `server_vad` | Audio 3.1 也支持 `smart_turn_v2`。选用 `qwen3.8-omni-flash-realtime` 时两项留空默认 `Tina` / `semantic_vad_ec`。Profile 中的音色优先 |
| `QWEN_RECONNECTS` | `3` | 断线重试次数 |
| `QWEN_AUDIO_TRANSPORT` | `portaudio` | ALSA 声卡名或索引沿用 `AUDIO_INPUT_DEVICE` / `AUDIO_OUTPUT_DEVICE`。`pulse_native` 用 `parec` / `pacat`，可选择已配置回声消除的源和接收端 |
| `QWEN_ACTION_ALLOWLIST` | Profile 手臂动作 | 逗号分隔的手臂动作工具名。`QWEN_ACTIONS_ENABLED=0` 关闭手臂动作，`QWEN_EXPLICIT_COMMANDS_ENABLED=0` 要求模型同时调用匹配的手臂工具。停止与屏幕表情独立生效 |
| `QWEN_VISION_ENABLED` | `1` | 设为 `0` 时从 Qwen 会话中移除相机工具 |
| `REALTIME_WS_URL` / `REALTIME_API_KEY` / `REALTIME_MODEL` | — | 远端使用密钥时须用 `wss://`。模型变量为空时沿用 URL 查询参数 |
| `CHAT_BASE_URL` / `CHAT_API_KEY` / `CHAT_MODEL` | — | `chat` 使用的模型服务。远端带密钥须 `https://` |
| `CHAT_TEMPERATURE` | 服务默认 | 可选 |
| `CAMERA_TOPIC` | `/head_camera/color/image_raw/compressed` | 与 VR 共享 `openarm_head_camera` 的 JPEG；无帧或帧龄超过 1 s 时工具返回 unavailable |
| `MEMORY_PATH` | `~/.local/share/nurse_conversation/memory.json` | 长期记忆文件 |
| `CAREGIVER_WEBHOOK_URL` / `CAREGIVER_WEBHOOK_TOKEN` | — | 呼叫通知 Webhook，见[呼叫护理人员](#呼叫护理人员) |
| `ROBOT_NAME` | 主机名 | 随呼叫发送，标明是哪台机器人 |
| `NURSE_PROFILE` | `nurse` | 启动 Profile |
| `AUDIO_INPUT_DEVICE` / `AUDIO_OUTPUT_DEVICE` | 系统默认 | 声卡名或索引 |
| `UI_HOST` / `UI_PORT` | `0.0.0.0` / `7860` | Web UI |
| `UI_SENSOR_SOURCE_LABEL` | 空 | 图像区的可选来源说明，如 `样例回放 · 合成热像`。只改变显示文字，数据始终取自 ROS |
| `UI_ALLOWED_ORIGINS` | UI 自身来源 | 逗号分隔的操作台完整来源，含协议和非默认端口 |

```bash
cd /home/minipc/openarm && source setup.bash
cd conversation_app
uv venv --python /usr/bin/python3.12 --system-site-packages
uv sync --extra audio
uv run nurse-conversation --backend qwen               # 实时语音及 Web UI
uv run nurse-conversation --text                       # 终端文本输入，无声卡
uv run nurse-conversation --backend chat --text        # 纯文本接普通 LLM
uv run nurse-conversation --backend realtime --text    # Realtime 文本对话
uv run nurse-conversation --profile basic --backend scripted --text
```

启动控制链后可用护理动作。启用技能工具的 Profile 还需要技能服务。

`qwen` 跟随用户的粤语、普通话或英语，明确指定语言时按要求切换。语音使用 16 kHz 单声道 PCM16 上行和 24 kHz 单声道 PCM16 下行，按 20 ms 分帧。PortAudio 可在 48 kHz 或 44.1 kHz 声卡上重采样。原生 PulseAudio 模式优先使用 `AUDIO_*_DEVICE` 指定的设备名，也可用 `QWEN_INPUT_SOURCE` / `QWEN_OUTPUT_SINK`。

PortAudio 模式需要系统库 `libportaudio2` 和 Python 的 `audio` 额外依赖。板载 ALSA 声卡可设置 `PA_ALSA_PLUGHW=1` 使用格式转换。在本机选择具体设备名或索引，避免单独选择 `sysdefault`。

## 仿真测试

两个终端都先 `source setup.bash`：

```bash
# 1. 假硬件控制链
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py use_fake_hardware:=true vr_ik:=false rviz:=false
# 2. Conversation App，scripted 后端，无相机与通知服务
cd conversation_app && uv run nurse-conversation --profile basic --backend scripted --text
```

在终端或 Web UI 输入 `/wave`、`/salute side=left`、`/cancel_motion`、`/get_robot_state`，验证：

- 动作开始后立即返回 `accepted`，进度事件持续到 `MotionCompleted`。
- 执行中 `/cancel_motion` 在停稳后返回 `canceled`，关节速度归零且无跳变。
- 停稳后再次输入 `/wave`，验证播放器可以开始下一次动作。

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
│   ├── backends/                # 适配器：qwen.py realtime.py chat.py scripted.py
│   ├── audio/                   # 适配器：qwen.py
│   ├── robot/                   # 适配器：care_player.py、motion_client.py、state_client.py、camera_client.py、face_client.py、ros.py
│   ├── memory/                  # 适配器：json_store.py
│   ├── caregiver/               # 适配器：webhook.py
│   └── ui/
│       ├── PROTOCOL.md          # 前后端约定
│       ├── server.py            # 适配器
│       └── static/              # 前端：index.html app.js sensors.js style.css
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
| 2. Text Agent | 核心、`scripted` / `realtime` / `chat` 后端、Web UI 后端 | `--text` 与 Web UI 下动作请求、查询、取消闭环 |
| 3. Voice Agent | Qwen 实时语音、服务端 VAD、打断 | 动作期间持续对话，插话后旧回复停止播放 |
| 4. Multimodal Agent | 相机、记忆、人工协助 | `camera`、`call_caregiver`、长期记忆 |
| 5. Manipulation Agent | MoveIt 技能服务、`move_arm` 工具 | 通过 MoveIt 执行命名姿态 |

## 参考

- [Reachy Mini Conversation App](https://github.com/pollen-robotics/reachy_mini_conversation_app)：会话处理、Tool Registry、Profile 格式、后台任务的设计来源。动作系统与其 SDK 耦合，未沿用。
- [护理动作设计](../docs/CARE_MOTIONS.zh-CN.md)：四个预置动作的轨迹、时长和安全校验。
