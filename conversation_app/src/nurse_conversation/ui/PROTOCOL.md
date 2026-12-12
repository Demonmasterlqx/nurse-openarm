# Web UI 协议

前端 `static/` 与后端 `server.py` 的接口约定。

## 传输

- `GET /` → 整车总览，`Cache-Control: no-store`。`/static/*` 的脚本和样式 URL 携带内容版本。
- `GET /ws` → WebSocket，消息均为 JSON 文本帧。
- `GET /camera/<capture_id>.jpg` → `CaptureLog` 中的 JPEG（`image/jpeg`，`Cache-Control: no-store`）；已淘汰或不存在返回 404。只保留最近 10 张。
- 握手必须携带 `Origin`。`UI_ALLOWED_ORIGINS` 为空时只允许 UI 自身来源，配置时只接受列出的来源。拒绝请求返回 HTTP 403。局域网内无操作员身份鉴权。

### 总览画面

| 同源 GET | ROS 订阅 | 200 响应体 |
|---|---|---|
| `/sensors/thermal` | `/thermal/temperature`，`sensor_msgs/Image`，`16SC1` | `application/octet-stream`，逐行紧排小端 int16，每单位 0.1 °C。宽高见 `X-Frame-Width`、`X-Frame-Height` |
| `/sensors/rgb` | `CAMERA_TOPIC`，默认 `/head_camera/color/image_raw/compressed` | `image/jpeg`，原始压缩字节 |
| `/sensors/faces` | `/thermal_fusion/rgb_faces/compressed` | `image/jpeg`，融合节点输出的原始压缩字节 |

每路只保留最新帧。帧龄取 ROS 时间戳年龄与本地单调时钟接收时长的较大值，零时间戳按接收时长计。无帧或帧龄达到 2 秒返回 204，`X-Frame-State` 分别为 `missing`、`stale`。新鲜帧带 `ETag`、`X-Frame-Age-Ms` 和剩余有效期 `X-Frame-TTL-Ms`，`If-None-Match` 命中返回 304。所有响应均为 `no-store`。

页面可见时每路至多一个在途请求，正常间隔 200 ms，无图、过期或失败时为 750 ms。过期画面变暗并标注，恢复后自动刷新。预览不进入 `/ws`、`CaptureLog` 或模型上下文。Agent 的 `camera` 工具单独要求一秒内带时间戳的 RGB 图。

## 服务端 → 客户端

### `snapshot`

连接建立后立即发送一次。

```json
{
  "type": "snapshot",
  "profile": {"name": "nurse", "tools": ["wave", "salute", "set_face_expression", "..."], "speed_scale": 0.8},
  "backend": {"name": "qwen", "connected": true, "detail": ""},
  "text_mode": false,
  "speech": {"user": false, "assistant": false},
  "robot": {"state": "idle", "motion": "", "request_id": "", "progress": 0.0},
  "tasks": [
    {"task_id": "…", "motion": "wave", "side": "", "status": "succeeded",
     "phase": "", "progress": 1.0, "reason": "", "message": "", "started_at": 1764260000.0, "finished_at": 1764260012.6}
  ],
  "transcript": [
    {"role": "user", "item_id": "…", "text": "跟我打个招呼", "final": true, "t": 1764260000.0}
  ],
  "memory": [
    {"fact_id": "3f2a9c01", "text": "用户叫王阿姨", "created_at": 1764260000.0}
  ],
  "caregiver_calls": [
    {"call_id": "…", "reason": "说胸口疼", "urgency": "urgent", "created_at": 1764260000.0, "delivered": true}
  ]
}
```

- `tasks`：`TaskManager.snapshot()`，新的在前。
- `transcript`：本次运行中已结束（`final`）的条目，旧的在前，最多 200 条。
- `memory`：`MemoryPort.facts()`，旧的在前。
- `caregiver_calls`：`AssistanceDesk.open_calls()`，未确认的呼叫，旧的在前；未配置 `CAREGIVER_WEBHOOK_URL` 时为空列表。

### `event`

```json
{"type": "event", "event": {"kind": "MotionProgress", "t": 1764260003.1, "task_id": "…", "phase": "executing", "progress": 0.42, "elapsed": 5.3}}
```

`event` 为 `events.to_json()` 的输出：`kind` 是类名，其余字段与 `events.py` 中的 dataclass 一致。

`TranscriptDelta` 约定：同一 `item_id` 的非 final 消息默认追加文本，`replace: true` 表示用完整的临时字幕替换该条目；`final: true` 的消息带该条目的完整文本，前端用它替换。没有流式增量的来源（如文本输入、`scripted` 后端）直接发一条 final。

`MotionStarting` 表示本会话已提交请求，即使尚未收到首帧反馈也可取消。`MotionRejected` 包含 `side`、`started_at`、`reason`、`message`，事件时间为完成时间。`MotionFailed.reason=unconfirmed` 表示执行或停稳未获确认。`ResponseError` 表示单次 AI 请求失败。

`CameraCaptured` 之后可按 `capture_id` 取图。`MemoryChanged.action` 为 `added` 或 `removed`（后者 `text` 为空）。`CaregiverCalled.delivered=false` 表示通知服务未确认送达，呼叫仍保持打开，页面需醒目提示现场人员。`CaregiverAcknowledged` 关闭该呼叫。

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
| `{"type": "caregiver_ack", "call_id": "…"}` | `AssistanceDesk.acknowledge()`，护理人员确认已响应 |

确认呼叫向发起连接返回 `{"type":"caregiver_ack_result","call_id":"…","result":{"status":"acknowledged"}}`，`status` 也可能为 `unknown`。

文本效果通过 `event` 体现，浏览器断开期间保留未发送草稿。取消操作向发起连接返回 `{"type":"cancel_result","task_id":"…","result":{"status":"canceled","task_id":"…"}}`。`idle` 表示该目标已不在本会话执行，`cancel_rejected` 和 `unconfirmed` 带有 `message`。其余终态按 action 实际结果返回。
