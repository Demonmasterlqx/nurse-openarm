# Web UI 协议

前端（`static/`，Claude 维护）与后端（`server.py`，codex 实现）之间的唯一约定。改动本文件即协议变更，两侧同时修改。

## 传输

- `GET /` → `static/index.html`，`/static/*` → `static/` 下文件。
- `GET /ws` → WebSocket，消息均为 JSON 文本帧。
- 握手必须携带 `Origin`。`UI_ALLOWED_ORIGINS` 为空时只允许 UI 自身来源，配置时只接受列出的来源。拒绝请求返回 HTTP 403。局域网内无操作员身份鉴权。

## 服务端 → 客户端

### `snapshot`

连接建立后立即发送一次。

```json
{
  "type": "snapshot",
  "profile": {"name": "nurse", "tools": ["wave", "salute", "..."], "speed_scale": 0.8},
  "backend": {"name": "realtime", "connected": true, "detail": ""},
  "text_mode": false,
  "speech": {"user": false, "assistant": false},
  "robot": {"state": "idle", "motion": "", "request_id": "", "control_owner": "", "progress": 0.0},
  "tasks": [
    {"task_id": "…", "motion": "wave", "side": "", "status": "succeeded",
     "phase": "", "progress": 1.0, "reason": "", "message": "", "started_at": 1764260000.0, "finished_at": 1764260012.6}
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

`MotionStarting` 表示本会话已提交请求，即使尚未收到首帧反馈也可取消。`MotionRejected` 包含 `side`、`started_at`、`reason`、`message`，事件时间为完成时间。`MotionFailed.reason=unconfirmed` 表示执行或停稳未获确认。`ResponseError` 表示单次 AI 请求失败。

每个连接最多积压 256 条事件。慢连接断开后以新快照恢复，`speech` 给出双方当前说话状态。

### `error`

```json
{"type": "error", "message": "unknown message type: foo"}
```

## 客户端 → 服务端

| 消息 | 作用 |
|---|---|
| `{"type": "text", "text": "…"}` | `ConversationHandler.send_text()`，作为一轮用户输入 |
| `{"type": "cancel_motion", "task_id": "…"}` | 取消本会话中该 ID 的目标 |

文本效果通过 `event` 体现，浏览器断开期间保留未发送草稿。取消操作向发起连接返回 `{"type":"cancel_result","task_id":"…","result":{"status":"canceled","task_id":"…"}}`。`idle` 表示该目标已不在本会话执行，`cancel_rejected` 和 `unconfirmed` 带有 `message`。其余终态按 action 实际结果返回。
