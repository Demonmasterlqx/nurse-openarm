// Nurse Conversation Web UI. Depends only on ../PROTOCOL.md.
"use strict";

const $ = (id) => document.getElementById(id);
const MAX_EVENTS = 300;
const MAX_TASKS = 50;
const FINISHED = new Set(["succeeded", "failed", "canceled", "rejected", "unconfirmed"]);
const STATUS_TEXT = {
  starting: "启动中", running: "执行中", succeeded: "完成",
  unconfirmed: "执行及停稳未确认", failed: "失败", canceled: "已取消", rejected: "被拒绝",
};
const PHASE_TEXT = { entering: "进入休息位", planning: "规划中", executing: "执行", stopping: "停止中" };
const SIDE_TEXT = { left: "左", right: "右", both: "双侧" };
const MOTION_TEXT = {
  wave: "挥手", salute: "敬礼", hug: "环抱演示", pose_home: "回到休息姿态", pose_hands_up: "举手",
};
["开门迎客", "太极云手", "彩蝶双飞", "轻舟摇桨", "秧歌摆袖", "小小指挥家", "湖面起浪", "欢乐对鼓", "月下圆舞", "花开送福"]
  .forEach((name, index) => { MOTION_TEXT[`dance_${String(index + 1).padStart(2, "0")}`] = name; });
MOTION_TEXT.dance_all = "十支舞顺序连演";
const TOOL_TEXT = {
  ...MOTION_TEXT, dance: "舞蹈", speak: "语音播报", move_arm: "手臂定位", cancel_motion: "取消动作", set_face_expression: "切换表情",
  get_robot_state: "机器人状态", get_task_status: "任务查询", camera: "相机拍照",
  remember: "记住信息", forget: "删除记忆", call_caregiver: "呼叫护理员",
};
const EVENT_TEXT = {
  DriveStatus: "双臂请求", DriveFeedback: "双臂当前反馈",
  BackendStatus: "后端状态", RobotStateChanged: "机器人状态", ResponseError: "回复错误",
  TranscriptDelta: "对话", UserSpeechStarted: "用户开口", UserSpeechEnded: "用户停声",
  AssistantSpeechStarted: "开始播报", AssistantSpeechEnded: "停止播报",
  ToolCallRequested: "工具调用", ToolCallFinished: "工具结果", CameraCaptured: "相机拍照",
  MotionStarting: "动作启动", MotionAccepted: "动作受理", MotionProgress: "动作进度",
  MotionCompleted: "动作完成", MotionCanceled: "动作取消", MotionFailed: "动作失败",
  MotionRejected: "动作拒绝", SafetyTriggered: "安全保护", MemoryChanged: "记忆更新",
  CaregiverCalled: "呼叫护理员", CaregiverAcknowledged: "护理员已确认", UiError: "界面错误",
};
const ROBOT_TEXT = { idle: "空闲", executing: "执行中", stopping: "停止中", offline: "离线" };
const BAD_EVENTS = new Set(["MotionFailed", "MotionRejected", "SafetyTriggered"]);
const WARN_EVENTS = new Set(["MotionCanceled", "CaregiverCalled"]);

const state = {
  tasks: new Map(),       // task_id -> task, insertion order = oldest first
  items: new Map(),       // transcript item_id -> {el, text}
  memory: new Map(),      // fact_id -> fact, oldest first
  calls: new Map(),       // call_id -> open caregiver call
  robot: null,
  backend: null,
  speech: { user: false, assistant: false },
};

let ws = null;
let retry = 0;

// ---------------------------------------------------------------- connection

function connect() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  ws = new WebSocket(`${proto}://${location.host}/ws`);
  ws.onopen = () => { retry = 0; chip("chip-link", "ok", "界面已连接"); };
  ws.onmessage = (m) => handle(JSON.parse(m.data));
  ws.onclose = () => {
    chip("chip-link", "bad", "界面断开，重连中");
    $("cancel").disabled = true;
    $("enable-arms").disabled = $("disable-arms").disabled = true;
    $("drive-result").className = "warn";
    $("drive-result").textContent = "已断开，驱动状态未知";
    $("drive-left").textContent = $("drive-right").textContent = "";
    $("send").disabled = true;
    $("delivery").textContent = "连接断开，草稿已保留";
    setTimeout(connect, Math.min(5000, 500 * 2 ** retry++));
  };
}

function send(msg) {
  if (!ws || ws.readyState !== WebSocket.OPEN) return false;
  ws.send(JSON.stringify(msg));
  return true;
}

function handle(msg) {
  if (msg.type === "snapshot") return applySnapshot(msg);
  if (msg.type === "dialogue_log") return showLogSize(msg);
  if (msg.type === "event") return applyEvent(msg.event);
  if (msg.type === "cancel_result") {
    const result = msg.result;
    $("cancel-result").textContent = result.message || ({idle: "此任务已不在本会话执行", ...STATUS_TEXT}[result.status]);
    return;
  }
  if (msg.type === "caregiver_ack_result") {
    if (msg.result.status === "unknown") closeCall(msg.call_id);
    return;
  }
  if (msg.type === "error") return logLine({ kind: "UiError", t: Date.now() / 1000, message: msg.message }, "bad");
}

// ---------------------------------------------------------------- snapshot

function showLogSize(stats) {
  const label = $("dialogue-size");
  label.hidden = !stats;
  if (!stats) return;
  const units = ["B", "KiB", "MiB", "GiB", "TiB"];
  let value = stats.bytes, unit = 0;
  while (value >= 1024 && unit < units.length - 1) { value /= 1024; unit++; }
  const size = value == null ? "—" : `${value.toFixed(unit ? 2 : 0)} ${units[unit]}`;
  const warning = stats.error ? " · 写入异常" : stats.lost ? ` · 丢失 ${stats.lost} 条` : "";
  label.textContent = `对话日志 ${size}${warning}`;
  label.title = stats.bytes == null ? "" : `全部会话 · ${stats.bytes} 字节`;
}

function applySnapshot(s) {
  const profile = { basic: "基础", nurse: "护理助手", demo: "演示" }[s.profile.name];
  $("profile-name").textContent = profile ? `${profile} · ${s.profile.name}` : s.profile.name;
  $("profile-speed").textContent = `${s.profile.speed_scale}×`;
  $("backend-mode").textContent = s.backend.name + (s.text_mode ? " · 文本" : " · 语音");
  showLogSize(s.dialogue_log);
  $("chip-speech").hidden = s.text_mode;
  $("text").placeholder = s.backend.name === "scripted" ? "输入消息或指令，如 /wave" : "输入消息或操作指令";
  $("tools").replaceChildren(...s.profile.tools.map(t => el("li", { title: t }, TOOL_TEXT[t] || t)));
  setBackend(s.backend.connected, s.backend.detail);
  setRobot(s.robot);
  $("drive").hidden = !s.drive;
  if (s.drive) setDrive(s.drive);

  $("send").disabled = false;
  $("delivery").textContent = "";
  state.playback = s.speech.playback;
  setSpeech("user", s.speech.user);
  setSpeech("assistant", s.speech.assistant);
  state.tasks.clear();
  for (const t of [...s.tasks].reverse()) state.tasks.set(t.task_id, t);
  renderTasks();

  state.items.clear();
  $("transcript").replaceChildren();
  for (const item of s.transcript) upsertTranscript(item.role, item.item_id, item.text, true, item.t);
  $("events").replaceChildren();

  state.memory.clear();
  for (const f of s.memory) state.memory.set(f.fact_id, f);
  renderMemory();
  state.calls.clear();
  for (const c of s.caregiver_calls) state.calls.set(c.call_id, c);
  renderCalls();
}

// ---------------------------------------------------------------- events

function applyEvent(e) {
  switch (e.kind) {
    case "DriveStatus":
      setDrive(e);
      if (e.feedback_only) e = { kind: "DriveFeedback", t: e.t, left: e.left, right: e.right };
      break;
    case "ToolCallFinished":
      if (e.name === "speak" && e.result.status) {
        state.playback = e.result.status;
        setSpeech("assistant", false);
      }
      break;
    case "TranscriptDelta":
      upsertTranscript(e.role, e.item_id, e.text, e.final, e.t, e.replace);
      break;
    case "UserSpeechStarted": setSpeech("user", true); break;
    case "UserSpeechEnded": setSpeech("user", false); break;
    case "AssistantSpeechStarted": setSpeech("assistant", true); break;
    case "AssistantSpeechEnded":
      state.playback = e.interrupted ? "interrupted" : "spoken";
      setSpeech("assistant", false);
      if (e.interrupted) markLastAssistantInterrupted();
      break;
    case "BackendStatus": setBackend(e.connected, e.detail); break;
    case "MotionStarting":
      $("cancel-result").textContent = "";
      putTask({ task_id: e.task_id, motion: e.motion, side: e.side, status: "starting",
                phase: "", progress: 0, message: "", started_at: e.t, finished_at: null });
      break;
    case "MotionAccepted":
      patchTask(e.task_id, { status: "running" });
      break;
    case "ResponseError":
      addNote("system", "我暂时没能回答，请稍后再试。", e.t);
      break;
    case "MotionRejected":
      putTask({ task_id: e.task_id, motion: e.motion, side: e.side, status: "rejected",
                phase: "", progress: 0, message: e.message, reason: e.reason, started_at: e.started_at, finished_at: e.t });
      break;
    case "MotionProgress":
      patchTask(e.task_id, { status: "running", phase: e.phase, progress: e.progress, elapsed: e.elapsed });
      break;
    case "MotionCompleted":
      patchTask(e.task_id, { status: "succeeded", progress: 1, finished_at: e.t });
      break;
    case "MotionFailed":
      patchTask(e.task_id, { status: e.reason === "unconfirmed" ? "unconfirmed" : "failed", message: e.message, reason: e.reason, finished_at: e.t });
      break;
    case "MotionCanceled":
      patchTask(e.task_id, { status: "canceled", finished_at: e.t });
      break;
    case "SafetyTriggered":
      patchTask(e.task_id, { message: e.message });
      addNote("system", "为了安全，我现在没法继续这个动作。", e.t);
      break;
    case "RobotStateChanged":
      setRobot({ ...(state.robot || {}), state: e.state, motion: e.motion });
      break;
    case "CameraCaptured":
      addCapture(e.capture_id, e.source, e.t);
      break;
    case "MemoryChanged":
      if (e.action === "added") state.memory.set(e.fact_id, { fact_id: e.fact_id, text: e.text, created_at: e.t });
      else state.memory.delete(e.fact_id);
      renderMemory();
      break;
    case "CaregiverCalled":
      state.calls.set(e.call_id, { call_id: e.call_id, reason: e.reason, urgency: e.urgency,
                                   created_at: e.t, delivered: e.delivered, message: e.message });
      renderCalls();
      addNote("system", e.delivered ? "我已发出呼叫，正在等护理人员确认。" : "我没能联系上护理人员，请向身边的人求助。", e.t);
      break;
    case "CaregiverAcknowledged":
      closeCall(e.call_id);
      addNote("system", "护理人员已确认呼叫", e.t);
      break;
  }
  const streaming = (e.kind === "MotionProgress") || (e.kind === "TranscriptDelta" && !e.final);
  if (!streaming || $("show-progress").checked) {
    logLine(e, BAD_EVENTS.has(e.kind) || (e.kind === "BackendStatus" && !e.connected) ? "bad"
             : WARN_EVENTS.has(e.kind) ? "warn" : "");
  }
}

// ---------------------------------------------------------------- transcript

function upsertTranscript(role, itemId, text, final, t, replace = false) {
  const list = $("transcript");
  const follow = nearBottom(list);
  let item = state.items.get(itemId);
  if (!item) {
    const meta = el("span", { class: "meta" }, `${roleName(role)} · ${clock(t)}`);
    const body = el("span", { class: "body" });
    const li = el("li", { class: `msg ${role}` }, meta, body);
    item = { el: li, body, text: "" };
    state.items.set(itemId, item);
    list.append(li);
  }
  item.text = final || replace ? text : item.text + text;
  item.body.textContent = item.text;
  item.el.classList.toggle("partial", !final);
  if (follow) list.scrollTop = list.scrollHeight;
}

function addNote(kind, text, t) {
  const li = el("li", { class: `msg ${kind}` }, el("span", { class: "meta" }, clock(t)), text);
  appendScrolled($("transcript"), li);
}

function addCapture(id, source, t) {
  const note = { rgb: "彩色原图", thermal: "热成像", faces: "面部温度标注" }[source] || "照片";
  const img = el("img", { src: `/camera/${encodeURIComponent(id)}.jpg`, alt: note });
  img.addEventListener("error", () => img.replaceWith(el("span", { class: "gone" }, "图像已不在缓存中")));
  const li = el("li", { class: "msg camera" },
    el("span", { class: "meta" }, `相机 · ${clock(t)}`), note, img);
  appendScrolled($("transcript"), li);
}

// ---------------------------------------------------------------- memory

function renderMemory() {
  const rows = [...state.memory.values()].map((f) =>
    el("li", {}, el("code", {}, f.fact_id), el("span", {}, f.text)));
  $("memory").replaceChildren(...(rows.length ? rows : [el("li", {}, el("span", { class: "empty" }, "暂无"))]));
}

// ---------------------------------------------------------------- caregiver calls

function renderCalls() {
  const box = $("calls");
  const rows = [...state.calls.values()].map((c) => {
    const button = el("button", { type: "button" }, "已响应");
    button.addEventListener("click", () => {
      if (send({ type: "caregiver_ack", call_id: c.call_id })) button.disabled = true;
    });
    const status = c.delivered ? `已通知 · ${clock(c.created_at)}`
                               : `通知未送达${c.message ? "：" + c.message : ""} · 请现场人员处理`;
    return el("div", { class: `call ${c.urgency}${c.delivered ? "" : " undelivered"}`, role: "alert" },
      el("span", { class: "what" }, `${c.urgency === "urgent" ? "紧急呼叫" : "呼叫"}护理人员：${c.reason}`),
      el("span", { class: "state" }, status),
      button);
  });
  box.replaceChildren(...rows);
  box.hidden = rows.length === 0;
  if (rows.length && $("viewer").open) $("viewer").close();
}

function closeCall(id) {
  state.calls.delete(id);
  renderCalls();
}

function markLastAssistantInterrupted() {
  const all = $("transcript").querySelectorAll(".msg.assistant");
  if (all.length) all[all.length - 1].classList.add("interrupted");
}

function roleName(role) {
  return { user: "用户", assistant: "机器人", system: "系统" }[role] || role;
}

// ---------------------------------------------------------------- tasks

function putTask(task) {
  state.tasks.delete(task.task_id);
  state.tasks.set(task.task_id, task);
  renderTasks();
}

function patchTask(id, fields) {
  const task = state.tasks.get(id);
  if (!task) return;
  Object.assign(task, fields);
  renderTasks();
}

function activeTask() {
  let active = null;
  for (const t of state.tasks.values()) {
    if (t.status === "running") return t;
    if (t.status === "starting") active = t;
  }
  return active;
}

function renderTasks() {
  const finished = [...state.tasks.values()].filter(t => FINISHED.has(t.status));
  for (const t of finished.slice(0, Math.max(0, finished.length - MAX_TASKS))) state.tasks.delete(t.task_id);
  const active = activeTask();
  const cur = $("current");
  if (active) {
    const pct = Math.round((active.progress || 0) * 100);
    cur.className = `current ${active.phase === "stopping" ? "stopping" : ""}`;
    cur.replaceChildren(
      el("div", { class: "title" },
        el("span", {}, motionLabel(active)),
        el("span", {}, `${PHASE_TEXT[active.phase] || active.phase || STATUS_TEXT[active.status]} · ${pct}%`)),
      el("div", { class: "progress" }, el("i", { style: `width:${pct}%` })),
    );
  } else {
    cur.className = "current empty";
    cur.textContent = "无进行中的动作";
  }
  updateCancel();

  const rows = [];
  for (const t of state.tasks.values()) {
    if (t === active) continue;
    const left = el("span", {}, motionLabel(t), " ",
      el("span", { class: "why" }, [clock(t.started_at), t.reason, t.message].filter(Boolean).join(" · ")));
    rows.unshift(el("li", {}, left, el("span", { class: `badge ${t.status}` }, STATUS_TEXT[t.status] || t.status)));
  }
  $("tasks").replaceChildren(...rows);
}

function motionLabel(t) {
  const name = MOTION_TEXT[t.motion] || t.motion;
  return t.side ? `${name} (${SIDE_TEXT[t.side] || t.side})` : name;
}

// ---------------------------------------------------------------- status

function setBackend(connected, detail) {
  state.backend = connected;
  chip("chip-backend", connected ? "ok" : "bad", connected ? "后端已连接" : `后端断开${detail ? "：" + detail : ""}`);
}

function setRobot(r) {
  state.robot = r;
  $("robot-state").textContent = ROBOT_TEXT[r.state] || r.state;
  $("robot-motion").textContent = MOTION_TEXT[r.motion] || r.motion || "—";
  const cls = r.state === "offline" ? "bad" : r.state === "idle" ? "ok" : r.state === "stopping" ? "warn" : "live";
  chip("chip-robot", cls, `机器人 ${ROBOT_TEXT[r.state] || r.state}`);
  updateCancel();
}

function setSpeech(who, on) {
  state.speech[who] = on;
  const { user, assistant } = state.speech;
  if (user) chip("chip-speech", "live", "用户说话");
  else if (assistant) chip("chip-speech", "ok", "机器人说话");
  else if (state.playback === "failed") chip("chip-speech", "bad", "播放失败");
  else if (state.playback === "interrupted") chip("chip-speech", "warn", "播放已打断");
  else if (state.playback === "spoken") chip("chip-speech", "ok", "播放完成");
  else chip("chip-speech", "", "安静");
}

function setDrive(drive) {
  state.drive = drive;
  const sides = { enabled: "已使能", disabled: "已失能", unknown: "未知", enabling: "使能中",
                  rejected: "已拒绝", unconfirmed: "未确认" };
  const results = { pending: "等待反馈", confirmed: "已确认", rejected: "已拒绝",
                    unconfirmed: "未确认", superseded: "已被失能请求替代", failed: "发送失败" };
  $("drive-left").textContent = `左臂 · ${sides[drive.left]}`;
  $("drive-right").textContent = `右臂 · ${sides[drive.right]}`;
  $("enable-arms").disabled = drive.status === "pending";
  $("disable-arms").disabled = drive.status === "pending" && !drive.enable;
  const result = $("drive-result");
  const matched = drive.matched.length === 1 ? ` · 仅${SIDE_TEXT[drive.matched[0]]}臂反馈` : "";
  const target = drive.enable ? "enabled" : "disabled";
  const confirmed = drive.status === "confirmed";
  const current = drive.left === target && drive.right === target;
  result.className = confirmed && current ? "ok" : "warn";
  const changed = drive.left === "unknown" || drive.right === "unknown" ? "当前反馈不全" : "当前反馈已变化";
  result.textContent = drive.status === "idle" ? "" :
    `上次${drive.enable ? "使能" : "失能"}请求${results[drive.status]}${matched}` +
    (confirmed && !current ? ` · ${changed}` : "");
}

function updateCancel() {
  const moving = activeTask();
  if (!moving) {
    const elsewhere = state.robot && ["executing", "stopping"].includes(state.robot.state);
    $("current").textContent = elsewhere ? "机器人有动作，本会话无可取消的目标" : "无进行中的动作";
  }
  $("cancel").disabled = !moving || !ws || ws.readyState !== WebSocket.OPEN;
}

function chip(id, cls, text) {
  const c = $(id);
  c.className = `chip ${cls}`;
  c.lastElementChild.textContent = text;
}

// ---------------------------------------------------------------- event log

function logLine(e, cls) {
  const { kind, t, ...rest } = e;
  if (kind === "ToolCallRequested") delete rest.arguments;
  if (kind === "ToolCallFinished") rest.result = rest.result.status || (rest.result.error ? "参数或权限错误" : "已返回");
  const detail = kind === "TranscriptDelta" ? `${roleName(e.role)} · ${e.text}` : compact(rest);
  const li = el("li", { class: cls }, el("time", {}, clock(t)),
    el("span", {}, el("span", { class: "k", title: kind }, EVENT_TEXT[kind] || kind), " ", detail));
  const log = $("events");
  appendScrolled(log, li);
  while (log.children.length > MAX_EVENTS) log.firstElementChild.remove();
}

// ---------------------------------------------------------------- helpers

function el(tag, attrs, ...children) {
  const node = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) node.setAttribute(k, v);
  for (const c of children) node.append(c);
  return node;
}

function nearBottom(list) {
  return list.scrollHeight - list.scrollTop - list.clientHeight < 40;
}

function appendScrolled(list, child) {
  const atBottom = nearBottom(list);
  list.append(child);
  if (atBottom) list.scrollTop = list.scrollHeight;
}

function clock(t) {
  return t ? new Date(t * 1000).toLocaleTimeString("zh-CN", { hour12: false }) : "";
}

function compact(obj) {
  const s = JSON.stringify(obj);
  return s === "{}" ? "" : s.length > 240 ? s.slice(0, 237) + "…" : s;
}

// ---------------------------------------------------------------- input

for (const tab of $("tabs").children) {
  tab.addEventListener("click", () => {
    for (const button of $("tabs").children) {
      button.setAttribute("aria-pressed", button === tab);
      $(button.getAttribute("aria-controls")).hidden = button !== tab;
    }
    $("events").scrollTop = $("events").scrollHeight;
  });
}

$("composer").addEventListener("submit", (ev) => {
  ev.preventDefault();
  const text = $("text").value.trim();
  if (!text) return;
  if (send({ type: "text", text })) {
    $("text").value = "";
  } else {
    $("delivery").textContent = "未发送，草稿已保留";
  }
});

$("cancel").addEventListener("click", () => send({ type: "cancel_motion", task_id: activeTask().task_id }));

for (const [id, enable] of [["enable-arms", true], ["disable-arms", false]]) {
  $(id).addEventListener("click", () => {
    if (send({ type: "drive_power", enable, previous: state.drive.request_id })) {
      $("enable-arms").disabled = true;
      $("drive-result").className = "warn";
      $("drive-result").textContent = "等待请求受理";
    }
  });
}

chip("chip-speech", "", "安静");
connect();
