# Web UI 协议

前端（`static/`，Claude 维护）与后端（`server.py`，codex 实现）之间的唯一约定。改动本文件即协议变更，两侧同时修改。

## 传输

- `GET /` → `static/index.html`，`/static/*` → `static/` 下文件。
- `GET /ws` → WebSocket，消息均为 JSON 文本帧。
- 同源，无鉴权（仅局域网使用）。

## 服务端 → 客户端

### `snapshot`

连接建立后立即发送一次。

```json
{
  "type": "snapshot",
  "profile": {"name": "nurse", "tools": ["wave", "salute", "..."], "speed_scale": 0.8},
  "backend": {"name": "realtime", "connected": true, "detail": ""},
  "text_mode": false,
  "robot": {"state": "idle", "motion": "", "request_id": "", "control_owner": "", "progress": 0.0},
  "tasks": [
    {"task_id": "…", "motion": "wave", "side": "", "status": "succeeded",
     "phase": "", "progress": 1.0, "message": "", "started_at": 1764260000.0, "finished_at": 1764260012.6}
  ],
  "transcript": [
    {"role": "user", "item_id": "…", "text": "跟我打个招呼", "final": true, "t": 1764260000.0}
  ]
}
```

- `tasks`：`TaskManager.snapshot()`，新的在前。
- `transcript`：本次运行中已结束（`final`）的条目，旧的在前，最多 200 条。

### `event`

```json
{"type": "event", "event": {"kind": "MotionProgress", "t": 1764260003.1, "task_id": "…", "phase": "executing", "progress": 0.42, "elapsed": 5.3}}
```

`event` 为 `events.to_json()` 的输出：`kind` 是类名，其余字段与 `events.py` 中的 dataclass 一致。

`TranscriptDelta` 约定：同一 `item_id` 的非 final 消息只带增量文本，前端拼接；`final: true` 的消息带该条目的完整文本，前端用它替换。没有流式增量的来源（如文本输入、`scripted` 后端）直接发一条 final。

`MotionRejected` 的 `task_id` 此前没有 `MotionAccepted`，前端据此直接建一条被拒绝的任务。

### `error`

```json
{"type": "error", "message": "unknown message type: foo"}
```

## 客户端 → 服务端

| 消息 | 作用 |
|---|---|
| `{"type": "text", "text": "…"}` | `ConversationHandler.send_text()`，作为一轮用户输入 |
| `{"type": "cancel_motion"}` | `TaskManager.cancel_current(announce=True)` |

服务端不回执；效果通过随后的 `event` 体现。
