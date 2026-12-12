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
- [终端排查与会话日志](#会话日志)
- [仿真测试](#仿真测试)
- [目录结构](#目录结构)
- [添加 Tool](#添加-tool)
- [开发路线](#开发路线)

## 功能

| 功能 | V1 | 说明 |
|---|---|---|
| 实时语音对话、用户打断 | ✓ | 默认 `qwen` 实时语音；可选 `pipeline` 使用腾讯云识别、DeepSeek 对话与腾讯云播报。两者都接受 Web UI 输入 |
| LLM Function Calling | ✓ | Tool Registry 生成 schema，参数按 schema 校验 |
| 预置护理动作 | ✓ | `wave` / `salute`，`hug` 仅 `demo`、`pipeline` 的隔空演示 |
| 动作查询与取消 | ✓ | 对话与动作并行，动作期间可继续说话 |
| MoveIt 技能 | ✓ | `move_arm` 经 `/openarm/execute_skill`，通过 MoveIt 执行 |
| Web UI | ✓ | 对话记录、动作进度、取消、事件流、文本输入 |
| 无模型仿真 | ✓ | `scripted` 后端 + 假硬件 |
| 纯文本对接普通 LLM | ✓ | `chat` 后端，任意 OpenAI 兼容 chat completions |
| 屏幕表情 | ✓ | `set_face_expression` 通过 ROS 服务切换脸部表情 |
| 摄像头与视觉理解 | ✓ | Web UI 显示三路本地画面，`camera` 按需选择 RGB、热像或面部标注图 |
| 长期记忆 | ✓ | `remember` / `forget`，JSON 文件，会话开始时写进说明 |
| 呼叫护理人员 | ✓ | `call_caregiver`：Webhook 通知 + Web UI 醒目提示 + 人员确认回执 |
| 说话时的伴随动作 | ✓ | `nurse` 语音播放期间的低优先级小幅动作，受空闲、反馈和停止条件约束 |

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
        B1[backends/qwen · pipeline · realtime · chat] -.网络.- X1((AI 服务))
        B2[backends/scripted]
        B1 -->|语音| A[audio/qwen · stream] -.声卡.- X2((Mic/Speaker))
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
| `PipelineBackend` | DeepSeek Chat Completions、腾讯云实时识别和合成 | 本地断句，模型按需说话，支持纯文字 |
| `QwenBackend` | Qwen Audio 3.1 或 Omni 实时 WebSocket | 语音与文字多轮对话，服务端 VAD、实时播音、工具调用 |
| `RealtimeBackend` | OpenAI-compatible Realtime WebSocket | 纯文本对话，配合 `--text` |
| `ChatBackend` | OpenAI 兼容 `/chat/completions`，流式 + tool calling | 纯文本，接任意普通 LLM（只能配合 `--text`） |
| `ScriptedBackend` | 无模型，`/wave`、`/salute side=left` 直接转成 Tool 调用 | 仿真、UI 开发、测试 |

`inject(text, respond)` 把系统侧消息写进会话上下文，`respond=True` 时请求模型回应。Task Manager 用它回报动作结果。

Qwen 的 Web UI 和终端文字输入作为用户消息 `input_text` 发送，然后请求回复。Audio 3.1 也用这组事件发起问候和即时通知。模型调用工具时，应用按 `call_id` 返回结果，等当前回复结束且该轮结果到齐后再请求续答。

`camera` 每次按 `source` 取一张带时间戳、帧龄不超过 1 秒的图。`rgb`（默认）与 `faces` 分别直通原始 JPEG 和 `/thermal_fusion/rgb_faces/compressed` 的标注 JPEG。`thermal` 读取 `/thermal/temperature` 的有符号 16SC1（0.1 °C），按帧内范围生成带摄氏色阶的伪彩 JPEG。可在一轮中分别观察三路。某路缺帧或过期只影响该路。

`pipeline`、DeepSeek `chat` 和 Qwen Audio 3.1 每次观察都将所选画面和问题发送到已配置工作空间的 `qwen3-vl-plus`，将文字观察随结果返回。需开通该视觉模型。未配置、关闭视觉或识别失败时返回 `unavailable`。Omni 沿用原生图像输入。总览不会自动上传画面。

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

| Tool | 功能 | `nurse` | `demo` | `basic` | `pipeline` |
|---|---|---|---|---|---|
| `set_face_expression` | `eyes`、`serious`、`smile`、`wink`、`think` | ✓ | ✓ | ✓ | ✓ |
| `wave` / `salute` | 双臂挥手、左或右手敬礼 | ✓ | ✓ | ✓ | ✓ |
| `hug` | 仅限双臂范围无人时的隔空演示 | | ✓ | | ✓ |
| `get_robot_state` / `get_task_status` / `cancel_motion` | 查询机器人、任务与取消 | ✓ | ✓ | ✓ | ✓ |
| `camera` | RGB、热像或面部最高温标注图 | ✓ | | | ✓ |
| `remember` / `forget` | 按明确要求保存或删除普通偏好 | ✓ | | | ✓ |
| `move_arm` | `home` / `hands_up`，`side` 为 `left` / `right` / `both` | | ✓ | | ✓ |
| `call_caregiver` | 发出护理通知，可在操作台确认 | ✓（随包角色） | | | |
| `perform_taiji` | 单独表演太极云手 | ✓ | | | |
| `dance` | `number` 为 `01` 至 `10` 或整套顺序连演 `all` | | | | ✓ |

所有角色都能根据情境主动换表情，用户明确要求优先。Qwen 对明确屏幕指令保留本地执行，同轮相同请求复用结果。表情不授权手臂动作。语音和文字都用第一人称。动作受理时说“我向你挥挥手”，忙时说“我还在做上一个动作”，失败时说“我现在没能抬起手”。只有收到终态后才能说完成或已停止。对话中不播报函数名、调用、参数和内部步骤；操作员可在事件流查看细节。

`pipeline` 语音模式向所选角色增加 `speak`。`camera` 需要 `CAMERA_TOPIC`。凡是授权 `call_caregiver` 的角色（含随包 `nurse`）都必须配置 `CAREGIVER_WEBHOOK_URL`，缺少时启动报错。现场定制角色如已删除该权限，可不配置通知服务。`pipeline` 默认角色无需护理通知配置。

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
    M->>U: “我已发出呼叫” / “请按床头呼叫铃”
    UI->>D: caregiver_ack
    D-->>M: inject(“护理人员已收到呼叫”, respond)
    M->>U: “护理人员已确认收到呼叫”
```

通知失败不重试，呼叫保持打开，Web UI 顶部持续提示直到有人点“已响应”。

动作 Tool 只暴露预置动作、侧别、姿态或舞蹈编号。LLM 不能提交关节角、速度、末端坐标或 `speed_scale`；速度由 Profile 决定，动作参数由护理动作播放器的 ROS 参数决定。

### Tool 返回值

| 情况 | 返回 |
|---|---|
| 动作开始 | `{"status": "accepted", "task_id": "..."}` |
| 动作被拒绝 | `{"status": "rejected", "reason": "failed" \| "busy" \| "invalid_goal" \| ..., "message": "..."}` |
| 取消 | 本会话无目标时返回 `idle`。有目标时返回实际终态、`cancel_rejected` 或 `unconfirmed`。有待决动作时新动作返回 `busy` |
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
| 说话时的小幅动作 | `nurse` 的 Qwen 或 pipeline 语音 | 仅在实际音频输出及动作条件满足时短暂执行，显式任务优先 |

Reachy Mini 在头部主动作上叠加说话摆动。双臂不能这样做：叠加会破坏预置轨迹已通过的碰撞与限速检查。

## 护理动作播放器与执行接口

### 护理动作

每个护理任务启动一次 `care_motion_player`，在控制主机上直接发布双臂轨迹。App 读取子进程的进度和结果，关闭其标准输入请求受控停止。应用状态合并本地播放、关节反馈和可选的技能服务状态。进场和放行条件见[护理动作说明](../docs/CARE_MOTIONS.zh-CN.md#假硬件播放与预览)。

### 舞蹈

`01` 开门迎客、`02` 太极云手、`03` 彩蝶双飞、`04` 轻舟摇桨、`05` 秧歌摆袖、`06` 小小指挥家、`07` 湖面起浪、`08` 欢乐对鼓、`09` 月下圆舞、`10` 花开送福。`pipeline` 可按编号点选，用户明确要求全套时可选 `all`。`nurse` 只开放 `02`。所有角色均排除“以下犯上”、抓取与递物，模型不能传入轨迹路径。

使用已安装的 `openarm_care_motions/dance_player` 和它的默认 ALSA 输出。低于 0.5 的角色速度上限会拒绝舞蹈。单独点选太极云手按原配乐速度 1.0，其余选择随角色速度取 0.5 或 1.0。排程成功后才报告受理，按音乐标记更新进度，全套需十支依次结束且进程成功退出。取消只向本会话的播放器发送 SIGTERM，按终态报告结果。运行前确认活动范围无人并停用其他控制源。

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

内置 [`nurse`](profiles/nurse/profile.md)（默认）、[`demo`](profiles/demo/profile.md) 、[`basic`](profiles/basic/profile.md) 和 [`pipeline`](profiles/pipeline/profile.md)。

记住的事实在会话开始时以“## 记住的信息”一节追加在 Profile 正文之后，每条带编号，供 `forget` 使用。会话中新增的事实由工具结果告知模型，下次会话开始时进入说明。

## Web UI

加载工作区的 `setup.bash` 后，在 `conversation_app/` 运行 `uv run nurse-conversation --backend scripted --profile basic --text`，浏览器打开 `http://<机器人 IP>:7860/`。这个入口可在没有语音服务时查看整车总览。

顶部依次显示 TI2 热成像（按当前帧温度范围着色）、`CAMERA_TOPIC` 的 RGB 原图和融合节点标注人脸框及面部最高温的 RGB 图。需要 ROS 2 `sensor_msgs` 和相应话题的发布节点，热像由浏览器 Canvas 渲染。各路独立更新，帧龄达到 2 秒标为过期，收到新帧后自动恢复。总览只在本地 Web UI 展示，`basic` 或关闭 Agent 视觉时也可用。`--no-ui` 时，启用 `camera` 的角色仍订阅三路画面。

- 对话记录：用户、机器人、Tool 调用与结果。
- 双臂电源仅供操作员手动控制。点「使能双臂」或「失能双臂」后，两侧驱动均回报本次请求和目标状态才显示已确认。分别查看左右臂反馈，单侧应答、超时或拒绝均不能据此判断双臂已就绪。等待使能时仍可失能；刷新、重连不会发电源请求。动作取消只针对本会话任务。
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
| `NURSE_BACKEND` | `qwen` | `qwen` 和 `pipeline` 默认语音，加 `--text` 切换到文字。`chat` 和 `realtime` 需要 `--text`，`scripted` 自动使用文字模式 |
| `QWEN_API_KEY` / `QWEN_WORKSPACE_ID` | — | 也可使用 `DASHSCOPE_API_KEY` / `DASHSCOPE_WORKSPACE_ID`。`QWEN_WS_URL` 可指定工作空间的安全 WebSocket 地址 |
| `QWEN_MODEL` / `QWEN_REGION` | `qwen-audio-3.1-realtime-flash` / `cn-beijing` | 用于构建工作空间连接地址。显式 `QWEN_WS_URL` 中的模型优先 |
| `QWEN_VOICE` / `QWEN_VAD` | `longanlingxin_v3.1` 女声 / `server_vad` | Audio 3.1 也支持 `smart_turn_v2`。选用 `qwen3.8-omni-flash-realtime` 时两项留空默认 `Tina` / `semantic_vad_ec`。Profile 中的音色优先 |
| `QWEN_RECONNECTS` | `3` | 断线重试次数 |
| `QWEN_AUDIO_TRANSPORT` | `portaudio` | ALSA 声卡名或索引沿用 `AUDIO_INPUT_DEVICE` / `AUDIO_OUTPUT_DEVICE`。`pulse_native` 用 `parec` / `pacat`，可选择已配置回声消除的源和接收端 |
| `QWEN_ACTION_ALLOWLIST` | Profile 手臂动作 | 逗号分隔的手臂动作工具名。`QWEN_ACTIONS_ENABLED=0` 关闭手臂动作，`QWEN_EXPLICIT_COMMANDS_ENABLED=0` 要求模型同时调用匹配的手臂工具。停止与屏幕表情独立生效 |
| `QWEN_VISION_ENABLED` | `1` | 设为 `0` 时从 Qwen 会话中移除相机工具 |
| `REALTIME_WS_URL` / `REALTIME_API_KEY` / `REALTIME_MODEL` | — | 远端使用密钥时须用 `wss://`。模型变量为空时沿用 URL 查询参数 |
| `CHAT_BASE_URL` / `CHAT_API_KEY` / `CHAT_MODEL` | — | `pipeline` 和 `chat` 使用的模型服务。远端带密钥须 `https://` |
| `PIPELINE_PROFILE` | `pipeline` | `--backend pipeline` 的专用默认角色，优先于 `NURSE_PROFILE`。`--profile` 始终优先 |
| `TENCENT_APP_ID` / `TENCENT_SECRET_ID` / `TENCENT_SECRET_KEY` | — | 仅 `pipeline` 语音需要，开通实时语音识别与流式语音合成 |
| `TENCENT_ASR_ENGINE` | `16k_zh_en_2.0` | 识别引擎，可选 `16k_yue`、`16k_zh`、`16k_en` |
| `INTERRUPT_MODE` | `shadow` | `rules` 只用唤醒规则，`shadow` 额外记录意图判断，`active` 允许判断结果打断播报 |
| `CHAT_TEMPERATURE` | 服务默认 | 可选 |
| `CAMERA_TOPIC` | `/head_camera/color/image_raw/compressed` | 与 VR 共享 `openarm_head_camera` 的 JPEG；无帧或帧龄超过 1 s 时工具返回 unavailable |
| `MEMORY_PATH` | `~/.local/share/nurse_conversation/memory.json` | 长期记忆文件 |
| `DIALOGUE_LOG_DIR` | `${XDG_STATE_HOME:-~/.local/state}/nurse_conversation/dialogue` | 会话事件 JSONL 目录，可在环境或 `.env` 中覆盖 |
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
uv run --extra audio nurse-conversation --backend qwen # 实时语音及 Web UI
uv run nurse-conversation --text                       # 终端文本输入，无声卡
uv run --extra audio nurse-conversation --backend pipeline  # 腾讯云语音、DeepSeek、Web UI
uv run --extra audio nurse-conversation --backend pipeline --profile nurse  # 护理角色
uv run nurse-conversation --backend pipeline --text    # 无需腾讯云凭据或声卡
uv run nurse-conversation --backend pipeline --profile basic --text
uv run nurse-conversation --backend chat --text        # 纯文本接普通 LLM
uv run nurse-conversation --backend realtime --text    # Realtime 文本对话
uv run nurse-conversation --profile basic --backend scripted --text
```

`--backend pipeline` 使用 `CHAT_*` 连接 DeepSeek，按需取图另用 Qwen 工作空间。语音独立使用腾讯云。麦克风和扬声器通过 PortAudio 使用 24 kHz 单声道，必要时在 48 或 44.1 kHz 声卡上重采样。Silero 本地断句，识别上行 16 kHz。语音输入和 Web UI 文字输入共用对话。语音模式中，每次给用户的答复通过模型的一次有效 `speak` 播报。模型只给了文字或播报参数错误时，系统至多再向模型请求一次播报；草稿不会自动朗读。第一块音频交给输出后出现一次字幕，缓冲播放完毕才显示“播放完成”。打断或合成失败后结束这次播报。环境音、回声和应保持的沉默不会产生补播。播报时可说“护士，请停一下”或直接说“停下”，也可在界面输入新问题。停止播报与取消手臂动作分别处理。

默认 `16k_zh_en_2.0` 已用合成录音在同一会话连续识别普通话、英语和口语粤语。每次本地断句开启独立的识别流，模型保留跨轮上下文。相同的短词可能无法辨别语种，可以直接说“接下来都用粤语回答”或“改用英文男声”。后续可再切换；指定 `16k_en`、`16k_yue` 等单语引擎会限制输入语言。音色按每次播报的语言选择，默认为女声。

| 播报语言 | 女声 | 男声 |
|---|---|---|
| 普通话 | 501004 月华 | 501005 飞镜 |
| 英语 | 501009 WeWinny | 501008 WeJames |
| 粤语 | 404000 云佳妍（广） | 404001 云阿仁（广） |

服务能力与音色名见[腾讯实时语音识别](https://cloud.tencent.com/document/product/1093/48982)和[腾讯云流式语音合成](https://cloud.tencent.com/document/product/1073/92668)。

启动控制链后可用护理动作。`demo` 启动需要技能服务。`pipeline` 角色在执行姿态时检查 `/openarm/execute_skill`，服务缺失时该请求被拒绝，其余能力仍可用。

`qwen` 跟随用户的粤语、普通话或英语，明确指定语言时按要求切换。语音使用 16 kHz 单声道 PCM16 上行和 24 kHz 单声道 PCM16 下行，按 20 ms 分帧。PortAudio 可在 48 kHz 或 44.1 kHz 声卡上重采样。原生 PulseAudio 模式优先使用 `AUDIO_*_DEVICE` 指定的设备名，也可用 `QWEN_INPUT_SOURCE` / `QWEN_OUTPUT_SINK`。

PortAudio 模式需要系统库 `libportaudio2` 和 Python 的 `audio` 额外依赖。板载 ALSA 声卡可设置 `PA_ALSA_PLUGHW=1` 使用格式转换。在本机选择具体设备名或索引，避免单独选择 `sysdefault`。

## 会话日志

正常启动后，终端的 `Web UI` 行给出已经监听的地址和实际端口。控制主机可打开回环地址，其他电脑使用同一可信局域网的地址。`--ui-port 0` 自动选空闲端口，`--no-ui` 不启动网页。

默认终端只打印对话终稿及操作结果，按轮次关联。以下是本地模拟输入的实测摘录（耗时随环境变化）。

```text
第1轮 用户　你好呀
第1轮 助手　你好，今天想聊什么？
第2轮 用户　你现在是什么状态？
第2轮 机器人状态 离线 0.00s
第2轮 助手　我在这里。
```

语音排查时，先看 `腾讯 STT` 是否给出用户终稿，再看 `DeepSeek 生成` 或 `补全播报`，最后核对 `腾讯 TTS` 的播放完成、已打断或失败。助手字幕表示已开始输出，并不保证整句播完。模型生成失败时检查 `CHAT_*` 及 HTTP 状态；语音合成失败时检查腾讯合成权限、音色和播放设备。动作受理与异步完成、取消或失败共用任务编号。操作员看到的诊断不会被朗读。

所有后端、角色以及 `--no-ui` 均启用磁盘记录。每次运行创建独立的 `dialogue-<32位会话ID>-00001.jsonl`，以 UTF-8 逐行追加。下一条记录会使文件超过 16 MiB 时另开一卷，单条记录保持完整。历史文件一直保留。新建的日志目录权限为 `0700`，文件为 `0600`。文件含真实对话、偏好和照护信息，请按使用场所的授权与留存要求管理。

每行含 UTC `ts`、`session_id`、`event`。会话事件另含 `backend`、`turn`（0 为开场）。分析时按 `model_id` 关联模型请求、结果和输出，按 `call_id`、`name` 关联工具请求与结构化 `result`，按 `task_id` 关联异步动作终态。工具的提供方 ID 与本地执行 ID 不同时，Qwen 返回记录提供 `execution_id`。`duration_ms` 使用单调时钟。`transcript` 只收录对用户展示的终稿。模型的 `text` 或 `partial_text` 单独记录，发声和播放完成以 `playback_result`、`speak` 结果为准。

`model_start/result` 覆盖回复、语音识别、打断判定、补全播报、视觉观察和逐段合成。`provider_tool_start/result` 可包含适配器本地拒绝、纠错或合并的调用，`tool_start/result` 表示进入工具执行。`motion_result` 记录完成、失败、拒绝、取消或停稳未确认。`camera` 可包含 `source`、`capture_id`、`observation`。日志过滤媒体、授权头、凭据、签名 URL 和推理字段。只有开始记录、缺少 `session_end` 或状态为 `incomplete` 时，结果未知。`late_response` 保留打断后到达的提供方终态。

网页「Agent 对话」标题旁的「对话日志」显示此目录内所有会话和分卷的总文件长度（字节，含换行，按 1024 进位）。悬停可看准确字节数。后台线程启动时读取文件长度，每次成功写入后累加，每 5 秒核对其他进程的文件。符号链接、ROS、Orbbec、Codex 和长期记忆文件均排除。操作台通过现有 `/ws` 获取初始值和变化值，每秒至多刷新一次。该接口只提供汇总，不提供历史文件下载。

磁盘错误会在终端和网页提示，后台线程每秒重试。采集和控制继续运行。等待写盘的队列可容纳 4096 条，满时计数并提示丢失，恢复后写入 `storage_loss`。正常关闭会排空队列，最多等待写线程 3 秒。强制终止或持续磁盘故障可能留下未写入的记录，突然断电还可能留下不完整的最后一行。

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
├── profiles/{nurse,demo,basic,pipeline}/profile.md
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
│   ├── backends/                # 适配器：qwen.py pipeline.py realtime.py chat.py scripted.py
│   ├── audio/                   # 适配器：qwen.py stream.py vad.py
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
