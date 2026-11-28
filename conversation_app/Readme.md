# conversation_app

面向 nurse-openarm 双臂机器人的具身语音 Agent。用户用语音和机器人对话，LLM 通过 Function Calling 请求护理动作，动作交给机器人侧的 Motion Manager 执行。

> 状态：阶段 1–5 已实现，并在假硬件上验证；`chat` 后端已与真实模型（DeepSeek）完成动作闭环对话。真机验证按 [真机验证清单](docs/REAL_ROBOT_CHECKLIST.md) 在现场进行。

## 目录

- [功能](#功能)
- [架构](#架构)
- [耦合边界](#耦合边界)
- [模块](#模块)
- [运行时模型](#运行时模型)
- [Tool 调用与动作闭环](#tool-调用与动作闭环)
- [Motion Manager 与控制权](#motion-manager-与控制权)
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
| 实时语音对话、用户打断 | ✓ | 本地 VAD + 硬件 AEC，打断时清空待播音频 |
| LLM Function Calling | ✓ | Tool Registry 生成 schema，参数按 schema 校验 |
| 预置护理动作 | ✓ | `wave` / `salute`；`hug` / `handover` 仅 `demo` Profile |
| 动作查询与取消 | ✓ | 对话与动作并行，动作期间可继续说话 |
| 控制权仲裁 | ✓ | 护理动作、MoveIt 技能、VR 遥操作、启动回零互斥；RViz 中直接执行的 MoveIt 规划不经过租约 |
| MoveIt 技能 | ✓ | `move_arm` / `gripper` 经 `/openarm/execute_skill`，持 `moveit` 租约执行 |
| Web UI | ✓ | 对话记录、动作进度、取消、事件流、文本输入 |
| 无模型仿真 | ✓ | `scripted` 后端 + 假硬件 |
| 纯文本对接普通 LLM | ✓ | `chat` 后端，任意 OpenAI 兼容 chat completions |
| 本地 ASR + LLM + TTS | ✓ | `pipeline` 后端：FunASR + chat completions + OpenAI 兼容 TTS |
| 摄像头与视觉理解 | ✓ | `camera` 工具抓一帧交给模型，Web UI 显示所拍画面 |
| 长期记忆 | ✓ | `remember` / `forget`，JSON 文件，会话开始时写进说明 |
| 呼叫护理人员 | ✓ | `call_caregiver`：Webhook 通知 + Web UI 醒目提示 + 人员确认回执 |
| 说话时的伴随动作 | 否 | 见[动作类别](#动作类别) |

## 架构

![架构](docs/architecture.png)

系统分为四个相互独立的子系统：

| 子系统 | 主要职责 | 实现方式 | 位置 |
|---|---|---|---|
| Conversation App | 人机交互、会话、工具调用 | Python + asyncio | 本目录 |
| Realtime AI Backend | ASR、LLM、TTS | 本地模型或远程 API | 外部服务 |
| Motion Manager | 动作执行、调度、控制权、安全检查 | ROS 2 Action Server | `src/openarm_care_motions`、`src/openarm_command_gateway` |
| OpenArm Control System | 实时轨迹跟踪、电机控制 | 现有 C++ 控制链 | `src/openarm_mit_*` 等 |

子系统之间只有三条接口：

| 接口 | 两端 | 协议 |
|---|---|---|
| 语音会话 | Conversation App ↔ AI Backend | `ConversationBackend`（WebSocket / HTTP） |
| 动作请求 | Conversation App ↔ Motion Manager | ROS 2 Action `/openarm/execute_care_motion` + 状态话题 |
| 机器人命令 | Motion Manager / VR → 控制链 | 先向 `/openarm/control/acquire` 取得控制权，再发 JTC 与夹爪 action |

## 耦合边界

只有 Motion Manager 和控制链与机械臂的 ROS 2 环境紧耦合。Conversation App 内部再按“每个模块最多耦合一种外部事物”划分：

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
        RO[robot/*] -.ROS 2.- X3((Motion Manager))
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
| | `backends/pipeline` | FunASR WebSocket、chat completions、TTS HTTP | 用本地假服务 |
| | `backends/scripted` | 无 | ✓ |
| | `camera/v4l2` | V4L2 设备、ffmpeg | 需相机，或用 ffmpeg 测试源 |
| | `memory/json_store` | 文件系统 | ✓，临时目录 |
| | `caregiver/webhook` | HTTP | 用本地假 HTTP 服务 |
| | `audio/stream` `audio/vad` | 声卡、onnxruntime | 需声卡 |
| | `robot/ros` `robot/motion_client` `robot/state_client` | rclpy、`openarm_control_msgs` | 需假硬件 bringup |
| | `ui/server` | aiohttp | ✓ |
| 装配 | `main.py` | 全部 | — |
| 前端 | `ui/static/*` | 仅 [`ui/PROTOCOL.md`](src/nurse_conversation/ui/PROTOCOL.md) | 浏览器 |
| 机器人侧 | `openarm_care_motions.executor` 的 `plan()` / `stop_segment()` | numpy、FCL | ✓ |
| | `CareMotionExecutor` `action_server` `gateway` | rclpy、JTC、夹爪 | 需假硬件 bringup |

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
2. 下行：后端事件 → 播放、transcript、Tool 调度、发布事件。
3. 打断：本地 `UserSpeechStarted` 或后端 `SpeechStarted` 出现在助手说话期间时，清空播放并 `backend.interrupt()`。

Realtime 只调度已完成回复中状态为 `completed` 的函数项。多个工具的结果写入后共同触发一次续答。`cancel_motion` 等待停稳期间可以继续对话。

### Conversation Backend

| Backend | 实现 | 用途 |
|---|---|---|
| `RealtimeBackend` | OpenAI-compatible Realtime WebSocket | 远程 API 或兼容的本地服务 |
| `ChatBackend` | OpenAI 兼容 `/chat/completions`，流式 + tool calling | 纯文本，接任意普通 LLM（只能配合 `--text`） |
| `PipelineBackend` | FunASR 流式 ASR + 同一套 chat completions + OpenAI 兼容 `/audio/speech` | 本地语音，不依赖 Realtime 协议 |
| `ScriptedBackend` | 无模型，`/wave`、`/salute side=left` 直接转成 Tool 调用 | 仿真、UI 开发、测试 |

`inject(text, respond)` 把系统侧消息写进会话上下文，`respond=True` 时让模型据此说话；Task Manager 用它回报动作结果。`attach_image(jpeg, note)` 让模型在下一次回复中看到相机画面。`SessionConfig.audio=False`（`--text`）时后端不产生音频。

`ChatBackend` 与 `PipelineBackend` 共用 `ChatSession`：消息历史、工具轮次（一条助手消息里的全部工具结果到齐后才续写）、图片插在工具结果之后、打断时丢弃半截回复。

```mermaid
flowchart LR
    MIC[麦克风 24k] -->|16k| ASR[FunASR 2pass]
    ASR -->|online 部分结果| BI[SpeechStarted 打断]
    ASR -->|offline 整句| CS[ChatSession]
    CS -->|按句切分| TTS[/audio/speech/]
    TTS -->|PCM → 24k| SPK[扬声器]
```

### Tool Registry

每个 Tool 一个模块，文件名等于 `Tool.name`。Registry 导入 `tools/` 下所有 Tool，按 Profile 白名单过滤，生成 function schema。模型的调用参数是外部输入：未知工具或参数不符合 schema 时返回 `{"error": ...}` 给模型。

### Task Manager

管理动作 goal 的生命周期，无队列。`start_motion()` 等到动作开始或被拒绝后返回；之后在后台跟踪 feedback 与结果，发布 `Motion*` 事件，并通过 `inject` 告知模型。

### Audio Stream

会话就绪后才启动全双工 sounddevice 流。待发音频最多 500 ms。本地 VAD 独立于网络发送。队列溢出或待发帧已超过 500 ms 时清除未提交语段，等本地语音结束再恢复。关闭本地 VAD 时丢失语段，或单次上行等待超过 500 ms，需要重新连接。V1 依赖带硬件 AEC 的会议麦克风；软件 AEC 以后在 `audio/stream.py` 内接入，不改 port。本地 Silero VAD 产出用户说话起止事件。

### Robot 客户端

`RosBridge` 在独立线程中 spin 一个 rclpy 节点，回调通过 `loop.call_soon_threadsafe` 交回 asyncio。`MotionClient` 实现 `MotionPort`，`StateClient` 实现 `RobotStatePort`。

## 运行时模型

### 进程与线程

| 执行单元 | 内容 |
|---|---|
| asyncio 主循环 | Handler、Backend、Tool、Task Manager、UI Server |
| PortAudio 回调线程 | 只做帧拷贝 |
| rclpy 线程 | `SingleThreadedExecutor` spin |

远端为 Ubuntu 24.04 + ROS 2 Jazzy，系统 Python 3.12 与 `rclpy` ABI 一致，因此用 `--system-site-packages` 的 uv 虚拟环境直接导入 ROS 包，不需要单独的 ROS Bridge 进程。

1 kHz 控制链运行在 PREEMPT_RT 下的独立进程中。Conversation App、Motion Manager、Gateway 都是普通优先级进程，不设置实时调度。

### 事件

定义在 [`events.py`](src/nurse_conversation/events.py)，经 `EventBus` 分发给 Handler、UI Server 等订阅者，`to_json()` 即 Web UI 的线上格式。

| 事件 | 来源 | 触发时机 |
|---|---|---|
| `UserSpeechStarted` / `UserSpeechEnded` | Audio | 本地 VAD |
| `AssistantSpeechStarted` / `AssistantSpeechEnded` | Handler | 首帧 TTS 播放 / 播放结束或被打断 |
| `TranscriptDelta` | Handler | 用户或助手文本 |
| `BackendStatus` / `ResponseError` | Handler | 后端连接状态及原因 / 单次回复错误 |
| `ToolCallRequested` / `ToolCallFinished` | Handler | Tool 调用前后 |
| `MotionStarting` / `MotionAccepted` / `MotionRejected` | Task Manager | 提交 / 动作开始 / 被拒绝 |
| `MotionProgress` | Task Manager | Motion feedback，10 Hz |
| `MotionCompleted` / `MotionFailed` / `MotionCanceled` | Task Manager | 动作结果 |
| `SafetyTriggered` | Task Manager | 安全层介入 |
| `RobotStateChanged` | StateClient | Motion Manager 状态或控制权变化 |

### 打断

用户在助手说话时开口，Handler 清空待播音频并截断当前回复。正在执行的动作不受影响：语音打断只打断说话，取消动作必须由模型调用 `cancel_motion`，或由操作员在 Web UI 上点取消。这样咳嗽、旁人说话不会让手臂中途停下。

### 对话与动作并行

```mermaid
sequenceDiagram
    participant U as 用户
    participant H as Conversation Handler
    participant B as AI Backend
    participant T as Task Manager
    participant M as Motion Manager

    U->>H: “跟我打个招呼”
    H->>B: 音频流
    B->>H: tool_call wave()
    H->>T: start_motion("wave")
    T->>M: send_goal(wave)
    M-->>T: feedback(entering)
    T-->>H: {status: accepted, task_id}
    H->>B: tool result
    B->>H: “你好呀！”（TTS）
    M-->>T: feedback(executing, progress)
    U->>H: “停一下”
    B->>H: tool_call cancel_motion()
    T->>M: cancel_goal
    M-->>T: feedback(stopping)
    M-->>T: result(CANCELED)
    T-->>H: {status: canceled}
    H->>B: tool result
    B->>H: “好的，已经停下了。”
```

## Tool 调用与动作闭环

### Tools

| Tool | 功能 | `nurse` | `demo` | `basic` |
|---|---|---|---|---|
| `wave` | 双手挥手 | ✓ | ✓ | ✓ |
| `salute` | 敬礼，参数 `side` | ✓ | ✓ | ✓ |
| `hug` | 预置环抱动作，仅无人接触演示 | | ✓ | |
| `handover` | 提示定时松爪，用户按提示确认左／右手后提交 | | ✓ | |
| `get_robot_state` | 空闲/执行、当前动作、控制权 | ✓ | ✓ | ✓ |
| `get_task_status` | 动作任务的阶段和进度 | ✓ | ✓ | ✓ |
| `cancel_motion` | 取消本会话的待决动作，报告终态或未确认 | ✓ | ✓ | ✓ |
| `camera` | 头部相机拍一帧，连同用户的问题交给模型 | ✓ | | |
| `remember` / `forget` | 记住或删除用户明确要求的事实（不含健康信息） | ✓ | | |
| `call_caregiver` | 通知护理人员，`urgency` 为 `normal` / `urgent` | ✓ | | |
| `move_arm` | MoveIt 规划到 SRDF 姿态 `home` / `hands_up`，`side` 为 `left` / `right` / `both` | | ✓ | |
| `gripper` | MoveIt 张开或闭合夹爪，`side` 为 `left` / `right` / `both` | | ✓ | |

Profile 启用了某个工具而它依赖的服务未配置时，启动直接失败：`camera` 需要 `CAMERA_DEVICE`，`call_caregiver` 需要 `CAREGIVER_WEBHOOK_URL`，`move_arm` / `gripper` 需要 `/openarm/execute_skill`（技能服务与 MoveIt 入口）。`basic` 只含动作工具，用于没有相机和通知服务的调试与仿真。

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

动作 Tool 只暴露动作名和 `side`。LLM 不能提交关节角、速度、末端坐标或 `speed_scale`；速度由 Profile 决定，动作参数由 Motion Manager 的 ROS 参数决定。

### Tool 返回值

| 情况 | 返回 |
|---|---|
| 动作开始 | `{"status": "accepted", "task_id": "..."}` |
| 动作被拒绝 | `{"status": "rejected", "reason": "busy" \| "not_owner" \| "invalid_goal" \| "safety_check_failed" \| ..., "message": "..."}` |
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
| Functional | 递物、抓取 | 独占双臂，需要控制权 |
| Expressive | 挥手、敬礼 | 仅在空闲时执行 |
| Idle | 说话时的小幅姿态调整 | V1 不实现 |

Reachy Mini 在头部主动作上叠加说话摆动。双臂不能这样做：叠加会破坏预置轨迹已通过的碰撞与限速检查。

## Motion Manager 与控制权

### ExecuteCareMotion

[`ExecuteCareMotion.action`](../src/openarm_control_msgs/action/ExecuteCareMotion.action) 由 `care_motion_server` 提供。ROS 层面接受所有 goal，执行回调依次检查并以错误码中止：

| 顺序 | 检查 | 错误码 |
|---|---|---|
| 1 | 已有动作在执行 | `BUSY` |
| 2 | 动作名、侧别、`speed_scale ∈ (0, 1]` | `INVALID_GOAL` |
| 3 | 申请控制权 `care_motion` | `NOT_OWNER` |
| 4 | 规划与安全检查 | `SAFETY_CHECK_FAILED` |
| 5 | 两侧 JTC 与夹爪执行 | `CONTROLLER_FAILED` / `TIMEOUT` |

启动和取消请求应答限时 5 秒。取得目标句柄前的停止请求会锁存。执行期间监测动作服务及反馈，失联、查无目标或 5 秒无反馈时报告 `unconfirmed`。取消获应答后最多等 5 秒确认停稳，之后仍跟踪到达的结果。应用不会自动重发运动目标。状态以 5 Hz 发布在 `/openarm/motion_manager/state`。

### 执行器

`executor.py` 分两层：

| 层 | 内容 | 耦合 |
|---|---|---|
| `plan()`、`stop_segment()` | 复用 `motions.load`、`trajectory.generate`、`SafetyCheck`；生成受控停止段 | 纯计算 |
| `CareMotionExecutor` | 常驻的 JTC 与夹爪 action client，执行、进度、取消 | ROS |

`player.py` 改为 `CareMotionExecutor` 的命令行前端，与 Action Server 共用同一执行路径。

取消时执行器从当前采样状态生成五次多项式减速段，作为新 goal 抢占两侧 JTC，停在减速终点并保持。取消不让电机失能：失能会让手臂在重力下下落。

### ExecuteSkill（MoveIt 技能）

[`ExecuteSkill.action`](../src/openarm_control_msgs/action/ExecuteSkill.action) 由 [`openarm_skills`](../src/openarm_skills/README.md) 的 `skill_server` 提供，契约与 `ExecuteCareMotion` 相同，第 4 位错误码为 `PLANNING_FAILED`，反馈阶段为 `planning` / `executing` / `stopping`。服务持 `moveit` 租约，通过 `move_group` 的 `/move_action` 规划并执行到 SRDF 姿态；`side=both` 时两侧在同一租约内依次执行。它需要 `openarm_mit_moveit.launch.py` 提供的 `move_group`。

App 侧 Task Manager 按目标名路由：`ports.CARE_MOTIONS` 发往护理动作服务，`ports.SKILLS` 发往技能服务。两者共享 `MotionPort` 契约，取消、未确认和结果回报规则完全一致。机器人状态合并两个服务的状态话题。

OpenPI 等学习策略可以实现同一 `ExecuteSkill` 契约（或新增技能名）接入，App 与租约规则不变。

### 控制权

`openarm_command_gateway` 按租约管理双臂控制权，交接规则见 `processing/fix_r2/CONTRACT.md`（控制权交接契约 v2）：

| 接口 | 类型 |
|---|---|
| `/openarm/control/acquire` | `AcquireControl.srv`：空 token 只在空闲时授予新租约；非空 token 只能续同一有效租约 |
| `/openarm/control/release` | `ReleaseControl.srv`：owner 与 token 匹配时释放并进入停车 |
| `/openarm/control/owner` | `ControlOwner.msg`，transient local，含 `parking` |

| 参与方 | 行为 |
|---|---|
| `bringup` | 启动回零持租；回零完成前只授予 `bringup` |
| `care_motion` | 每次动作前申请，执行中每 0.3 s 续约 1 s 租约，结束释放 |
| `moveit` | 技能服务每个技能前申请，执行中续约，结束释放 |
| `vr` | `openarm_vr_ik` 接管双手前申请，被拒绝时保持空闲；活动中续约；进入空闲时释放 |

租约过期、显式释放或 Gateway 重启时，Gateway 进入停车：以实测位置保持两侧 JTC 与夹爪并取消所有 JTC 目标，停车期间拒绝任何申请（释放或过期后约 0.3 s，重启后 5 s）。护理动作与技能服务在申请被拒且 Gateway 正在停车、无持有者时，等待停车结束后再申请一次，因此连续的两个动作不会因交接间隙被拒。

仲裁是协作式的：Gateway 不拦截命令，依赖各命令方遵守；RViz 中直接执行的 MoveIt 规划不经过租约。

## Profile

每个 Profile 是 `profiles/<name>/profile.md`：`+++` 之间是 TOML 元数据，其后的 Markdown 正文是系统 Prompt。

| 键 | 必需 | 说明 |
|---|---|---|
| `schema_version` | ✓ | 固定为 1 |
| `tools` | ✓ | 工具白名单，未列出的工具不出现在 schema 中 |
| `speed_scale` | ✓ | 所有动作的速度系数，(0, 1] |
| `voice` | | 后端音色 |
| `greeting` | | 启动时让模型说出的问候 |

内置 [`nurse`](profiles/nurse/profile.md)（默认）、[`demo`](profiles/demo/profile.md) 和 [`basic`](profiles/basic/profile.md)。

记住的事实在会话开始时以“## 记住的信息”一节追加在 Profile 正文之后，每条带编号，供 `forget` 使用。会话中新增的事实由工具结果告知模型，下次会话开始时进入说明。

## Web UI

浏览器打开 `http://<机器人 IP>:7860/`。

- 对话记录：用户、机器人、Tool 调用与结果。
- 机器人状态、控制权持有者。
- 本会话的启动中、运行中任务可按 ID 取消。页面保留活动任务与最近 50 条终态记录。
- Profile、可用工具、后端连接状态。
- 护理人员呼叫：页面顶部醒目横幅（紧急呼叫闪烁），未送达时提示现场人员，点“已响应”确认。
- 相机：模型每次看的画面以缩略图显示在对话中。
- 记住的信息：当前所有事实及编号。
- 事件流。
- 文本输入：作为一轮用户输入；`scripted` 后端下用 `/wave`、`/salute side=left` 直接触发 Tool。

前端在 `ui/static/`，后端在 `ui/server.py`，二者唯一的约定是 [`ui/PROTOCOL.md`](src/nurse_conversation/ui/PROTOCOL.md)。

## 安全边界

Conversation App 只能提出动作请求，不能绕过机器人侧检查。

| 层 | 职责 |
|---|---|
| Profile | 决定模型能看到哪些动作 |
| Tool Registry | 按 schema 校验模型参数 |
| Motion Manager | 动作白名单、自碰撞与限速检查、单动作占用、受控停止 |
| Command Gateway | 护理动作与 VR 互斥 |
| 控制链与硬件 | 关节限位、力矩限制、硬件急停 |

已知限制：

- FCL 检查只覆盖机器人自身几何，不代表可以在患者附近运行。
- `hug` 只允许无人接触的演示。
- `handover` 按固定时间松爪，接取检测实现前只在 `demo` Profile 开放。
- 经技能服务的 MoveIt 执行持 `moveit` 租约；在 RViz 中直接点击执行的规划不经过租约，演示时不要同时使用。
- AI 后端断线时，正在执行的动作照常完成，不依赖 App 在线。

## 部署

```
┌──────────── Intel N250 · 机器人控制主机 ────────────┐      ┌──── AI 推理服务器 ────┐
│ Conversation App + Web UI  (普通优先级)             │      │ ASR / LLM / TTS       │
│ Motion Manager + Gateway   (普通优先级)             │◄────►│ 本地 GPU 或远程 API    │
│ 1 kHz ros2_control         (PREEMPT_RT)             │ WS   └───────────────────────┘
└──────────────────────────────────────────────────────┘
```

N250 需要保证 1 kHz 控制链，不在其上运行 ASR、LLM、TTS 模型。推理服务器断开时，机械臂控制和安全机制独立工作。

## 配置与运行

在 `conversation_app/` 复制 `.env.example` 为 `.env`。该凭据文件已被 Git 忽略。

| 变量 | 默认 | 说明 |
|---|---|---|
| `NURSE_BACKEND` | `scripted` | `realtime` / `chat` / `pipeline` / `scripted`；`chat` 只能配合 `--text` |
| `REALTIME_WS_URL` / `REALTIME_API_KEY` / `REALTIME_MODEL` | — | 远端使用密钥时须用 `wss://`。模型变量为空时沿用 URL 查询参数 |
| `CHAT_BASE_URL` / `CHAT_API_KEY` / `CHAT_MODEL` | — | `chat` 与 `pipeline` 的 LLM，例如 `https://api.deepseek.com/v1`、`http://<gpu>:8000/v1`。远端带密钥须 `https://` |
| `CHAT_TEMPERATURE` | 服务默认 | 可选 |
| `ASR_WS_URL` | — | `pipeline`：FunASR runtime WebSocket，如 `ws://<gpu>:10095` |
| `TTS_BASE_URL` / `TTS_API_KEY` / `TTS_MODEL` / `TTS_VOICE` / `TTS_SAMPLE_RATE` | — / — / — / — / `24000` | `pipeline`：OpenAI 兼容 `/audio/speech`，返回 PCM16 |
| `CAMERA_DEVICE` / `CAMERA_SIZE` | — / `1280x720` | 头部相机彩色 V4L2 节点（MJPG）。VR 相机 dataflow 运行时设备被占用，`camera` 返回 unavailable |
| `MEMORY_PATH` | `~/.local/share/nurse_conversation/memory.json` | 长期记忆文件 |
| `CAREGIVER_WEBHOOK_URL` / `CAREGIVER_WEBHOOK_TOKEN` | — | 呼叫通知 Webhook，见[呼叫护理人员](#呼叫护理人员) |
| `ROBOT_NAME` | 主机名 | 随呼叫发送，标明是哪台机器人 |
| `NURSE_PROFILE` | `nurse` | 启动 Profile |
| `AUDIO_INPUT_DEVICE` / `AUDIO_OUTPUT_DEVICE` | 系统默认 | 声卡名或索引 |
| `LOCAL_VAD_ENABLED` | `true` | 关闭后只用后端 VAD |
| `UI_HOST` / `UI_PORT` | `0.0.0.0` / `7860` | Web UI |
| `UI_ALLOWED_ORIGINS` | UI 自身来源 | 逗号分隔的操作台完整来源，含协议和非默认端口 |

```bash
cd /home/minipc/openarm && source setup.bash
cd conversation_app
uv venv --python /usr/bin/python3.12 --system-site-packages
uv sync
uv run nurse-conversation --text                       # 终端文本输入，无声卡
uv run nurse-conversation --backend chat --text        # 纯文本接普通 LLM
uv run nurse-conversation --backend realtime           # Realtime 语音
uv run nurse-conversation --backend pipeline           # ASR + LLM + TTS 语音
uv run nurse-conversation --profile basic --backend scripted --text
```

启动时 `/openarm/execute_care_motion` 不可用则直接失败，所以先启动机器人侧。

语音模式需要系统 PortAudio：`sudo apt-get install -y libportaudio2`。本机板载声卡（HDA Intel PCH ALC256，设备 0）原生不支持 24 kHz，需经 ALSA 转换：

```bash
PA_ALSA_PLUGHW=1 AUDIO_INPUT_DEVICE=0 AUDIO_OUTPUT_DEVICE=0 uv run nurse-conversation --backend realtime
```

单独选择 `sysdefault` 设备时 PortAudio 会崩溃，不要使用。

### 本机语音服务（pipeline）

`pipeline` 后端使用本机的 [`voice_server`](../voice_server/README.md)：FunASR 2pass（`ws://127.0.0.1:10095`）与 Kokoro（`http://127.0.0.1:8880/v1`，模型 `kokoro`，音色 `zf_xiaobei`，24 kHz），均以 systemd 用户服务 `openarm-stt` / `openarm-tts` 运行在 CPU 上。语音模式下 `pipeline` 要求 `LOCAL_VAD_ENABLED=true`：一轮在本地 VAD 判定停嘴、且最后一个整句之后没有新的识别文本时结束，因此 FunASR 把一句话切成几段也只算一轮。TTS 一次只有一个请求在途，回复首段在第一个逗号处切分以尽早出声。

N250 上的实测（假硬件，DeepSeek）：说完 → 识别终稿 0.1–0.8 s；说完 → 机器人首个音频约 7.5 s，主要是 CPU 合成（每个分句 2–4.5 s）。合成短句识别对相近字较敏感，例如“停下”可能识别成“听一下”；现场使用前确认常用口令的识别结果。

## 仿真测试

三个终端都先 `source setup.bash`：

```bash
# 1. 假硬件控制链（含 VR IK 与 Command Gateway）
ros2 launch openarm_mit_bringup openarm_mit.bimanual.launch.py arm_type:=v1.0 use_fake_hardware:=true
# 2. Motion Manager
ros2 launch openarm_care_motions care_motion_server.launch.py
# 3. Conversation App，scripted 后端，无相机与通知服务
cd conversation_app && uv run nurse-conversation --profile basic --backend scripted --text
```

在终端或 Web UI 输入 `/wave`、`/salute side=left`、`/cancel_motion`、`/get_robot_state`，验证：

- 动作开始后立即返回 `accepted`，进度事件持续到 `MotionCompleted`。
- 执行中再发 `/wave` 得到 `rejected: busy`。
- 执行中 `/cancel_motion` 在停稳后返回 `canceled`，关节速度归零且无跳变。
- 发布 VR 目标使 `openarm_vr_ik` 接管时，护理动作得到 `rejected: not_owner`；反之亦然。

真机上的逐项检查见 [真机验证清单](docs/REAL_ROBOT_CHECKLIST.md)。

## 目录结构

```
conversation_app/
├── Readme.md
├── pyproject.toml
├── .env.example
├── docs/architecture.png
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
│   ├── robot/                   # 适配器：ros.py motion_client.py state_client.py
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
    action/ExecuteCareMotion.action
    msg/MotionManagerState.msg  msg/ControlOwner.msg
    srv/AcquireControl.srv      srv/ReleaseControl.srv
src/openarm_care_motions/openarm_care_motions/
    executor.py        # plan / stop_segment / CareMotionExecutor
    action_server.py   # care_motion_server
    player.py          # 改为 executor 的 CLI 前端
src/openarm_command_gateway/   # 控制权仲裁
src/openarm_skills/            # MoveIt 技能服务 /openarm/execute_skill
src/openarm_control_msgs/action/ExecuteSkill.action
src/openarm_vr_ik/             # 接入控制权申请
```

## 添加 Tool

1. 在 `src/nurse_conversation/tools/` 新建 `<name>.py`，文件名与 `Tool.name` 一致。
2. 继承 `Tool`，填写 `name`、面向模型的 `description`、`parameters_schema` 和 `async __call__`。
3. 只通过 `ToolContext` 访问机器人，不在 Tool 内创建 ROS 节点。
4. 耗时的机器人操作交给 `ctx.tasks`，立即返回 `task_id`。
5. 把名字加入需要它的 Profile 的 `tools`。

新动作需要先在 Motion Manager 中实现并通过安全检查，再加对应 Tool。

## 开发路线

| 阶段 | 内容 | 完成标准 |
|---|---|---|
| 1. Motion Server | Action Server、执行器、Gateway、VR 接入控制权 | 假硬件上执行、取消、忙碌拒绝、控制权互斥通过 |
| 2. Text Agent | 核心、`scripted` / `realtime` 后端、Web UI 后端 | `--text` 与 Web UI 下动作请求、查询、取消闭环 |
| 3. Voice Agent | 声卡、VAD、打断；`chat` 与 `pipeline` 后端 | 实时语音、打断、动作期间持续对话；普通 LLM 文本对话与本地语音链路 |
| 4. Multimodal Agent | 相机、记忆、人工协助 | `camera`、`call_caregiver`、长期记忆 |
| 5. Manipulation Agent | MoveIt 技能服务、`move_arm` / `gripper` 工具 | 技能持 `moveit` 租约执行，取消与互斥在假硬件上通过；OpenPI 等学习策略可实现同一 `ExecuteSkill` 契约后接入 |

## 参考

- [Reachy Mini Conversation App](https://github.com/pollen-robotics/reachy_mini_conversation_app)：会话处理、Tool Registry、Profile 格式、后台任务的设计来源。动作系统与其 SDK 耦合，未沿用。
- [护理动作设计](../docs/CARE_MOTIONS.zh-CN.md)：四个预置动作的轨迹、时长和安全校验。
