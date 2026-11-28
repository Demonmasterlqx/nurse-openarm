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
const PHASE_TEXT = { entering: "进入休息位", executing: "执行", stopping: "停止中" };
const ROBOT_TEXT = { idle: "空闲", executing: "执行中", stopping: "停止中", offline: "离线" };
const BAD_EVENTS = new Set(["MotionFailed", "MotionRejected", "SafetyTriggered"]);
const WARN_EVENTS = new Set(["MotionCanceled"]);

const state = {
  tasks: new Map(),       // task_id -> task, insertion order = oldest first
  items: new Map(),       // transcript item_id -> {el, text}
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
  ws.onopen = () => { retry = 0; chip("chip-link", "ok", "UI 已连接"); };
  ws.onmessage = (m) => handle(JSON.parse(m.data));
  ws.onclose = () => {
    chip("chip-link", "bad", "UI 断开，重连中");
    $("cancel").disabled = true;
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
  if (msg.type === "event") return applyEvent(msg.event);
  if (msg.type === "cancel_result") {
    const result = msg.result;
    $("cancel-result").textContent = result.message || ({idle: "此任务已不在本会话执行", ...STATUS_TEXT}[result.status]);
    return;
  }
  if (msg.type === "error") return logLine({ kind: "UiError", t: Date.now() / 1000, message: msg.message }, "bad");
}

// ---------------------------------------------------------------- snapshot

function applySnapshot(s) {
  $("profile-name").textContent = s.profile.name;
  $("profile-speed").textContent = s.profile.speed_scale;
  $("backend-name").textContent = s.backend.name + (s.text_mode ? " · 文本模式" : "");
  $("tools").replaceChildren(...s.profile.tools.map((t) => el("li", {}, t)));
  setBackend(s.backend.connected, s.backend.detail);
  setRobot(s.robot);

  $("send").disabled = false;
  $("delivery").textContent = "";
  setSpeech("user", s.speech.user);
  setSpeech("assistant", s.speech.assistant);
  state.tasks.clear();
  for (const t of [...s.tasks].reverse()) state.tasks.set(t.task_id, t);
  renderTasks();

  state.items.clear();
  $("transcript").replaceChildren();
  for (const item of s.transcript) upsertTranscript(item.role, item.item_id, item.text, true, item.t);
  $("events").replaceChildren();
}

// ---------------------------------------------------------------- events

function applyEvent(e) {
  switch (e.kind) {
    case "TranscriptDelta":
      upsertTranscript(e.role, e.item_id, e.text, e.final, e.t);
      break;
    case "UserSpeechStarted": setSpeech("user", true); break;
    case "UserSpeechEnded": setSpeech("user", false); break;
    case "AssistantSpeechStarted": setSpeech("assistant", true); break;
    case "AssistantSpeechEnded":
      setSpeech("assistant", false);
      if (e.interrupted) markLastAssistantInterrupted();
      break;
    case "BackendStatus": setBackend(e.connected, e.detail); break;
    case "ToolCallRequested":
      addNote("tool", `→ ${e.name}(${compact(e.arguments)})`, e.t);
      break;
    case "ToolCallFinished":
      addNote("tool", `← ${e.name}: ${compact(e.result)}`, e.t);
      break;
    case "MotionStarting":
      putTask({ task_id: e.task_id, motion: e.motion, side: e.side, status: "starting",
                phase: "", progress: 0, message: "", started_at: e.t, finished_at: null });
      break;
    case "MotionAccepted":
      patchTask(e.task_id, { status: "running" });
      break;
    case "ResponseError":
      addNote("system", e.message, e.t);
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
      addNote("system", `安全层介入：${e.message}`, e.t);
      break;
    case "RobotStateChanged":
      setRobot({ ...(state.robot || {}), state: e.state, motion: e.motion, control_owner: e.control_owner });
      break;
  }
  const streaming = (e.kind === "MotionProgress") || (e.kind === "TranscriptDelta" && !e.final);
  if (!streaming || $("show-progress").checked) {
    logLine(e, BAD_EVENTS.has(e.kind) || (e.kind === "BackendStatus" && !e.connected) ? "bad"
             : WARN_EVENTS.has(e.kind) ? "warn" : "");
  }
}

// ---------------------------------------------------------------- transcript

function upsertTranscript(role, itemId, text, final, t) {
  let item = state.items.get(itemId);
  if (!item) {
    const meta = el("span", { class: "meta" }, `${roleName(role)} · ${clock(t)}`);
    const body = el("span", { class: "body" });
    const li = el("li", { class: `msg ${role}` }, meta, body);
    item = { el: li, body, text: "" };
    state.items.set(itemId, item);
    appendScrolled($("transcript"), li);
  }
  // Non-final deltas append; the final message carries the complete text.
  item.text = final ? text : item.text + text;
  item.body.textContent = item.text;
  item.el.classList.toggle("partial", !final);
}

function addNote(kind, text, t) {
  const li = el("li", { class: `msg ${kind}` }, el("span", { class: "meta" }, clock(t)), text);
  appendScrolled($("transcript"), li);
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
  return t.side ? `${t.motion} (${t.side === "left" ? "左" : "右"})` : t.motion;
}

// ---------------------------------------------------------------- status

function setBackend(connected, detail) {
  state.backend = connected;
  chip("chip-backend", connected ? "ok" : "bad", connected ? "后端已连接" : `后端断开${detail ? "：" + detail : ""}`);
}

function setRobot(r) {
  state.robot = r;
  $("robot-state").textContent = ROBOT_TEXT[r.state] || r.state;
  $("robot-owner").textContent = r.control_owner || "空闲";
  $("robot-motion").textContent = r.motion || "—";
  const cls = r.state === "offline" ? "bad" : r.state === "idle" ? "ok" : r.state === "stopping" ? "warn" : "live";
  chip("chip-robot", cls, `机器人 ${ROBOT_TEXT[r.state] || r.state}`);
  updateCancel();
}

function setSpeech(who, on) {
  state.speech[who] = on;
  const { user, assistant } = state.speech;
  if (user) chip("chip-speech", "live", "用户说话");
  else if (assistant) chip("chip-speech", "ok", "机器人说话");
  else chip("chip-speech", "", "安静");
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
  const li = el("li", { class: cls }, el("time", {}, clock(t)),
    el("span", {}, el("span", { class: "k" }, kind), " ", compact(rest)));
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

function appendScrolled(list, child) {
  const atBottom = list.scrollHeight - list.scrollTop - list.clientHeight < 40;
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

chip("chip-speech", "", "安静");
connect();
