"use strict";

// The legend and the pixel lookup table share the same color stops.
const colors = ["#170c40", "#531b92", "#aa2d83", "#ef5045", "#ffab32", "#fff5b1"];
const gradient = `linear-gradient(to right, ${colors.join(",")})`;
function thermalPalette() {
  const context = document.createElement("canvas").getContext("2d");
  const ramp = context.createLinearGradient(0.5, 0, 255.5, 0);
  colors.forEach((color, i) => ramp.addColorStop(i / (colors.length - 1), color));
  context.fillStyle = ramp;
  context.fillRect(0, 0, 256, 1);
  return new Uint32Array(context.getImageData(0, 0, 256, 1).data.buffer);
}
const palette = thermalPalette();
const captureTime = new Intl.DateTimeFormat("zh-CN", { timeStyle: "medium", hour12: false });

function resize(canvas, width, height) {
  if (canvas.width !== width) canvas.width = width;
  if (canvas.height !== height) canvas.height = height;
}

function frameText(element, text) {
  if (element.textContent !== text) element.textContent = text;
}

function drawThermal(canvas, { width, height }, data) {
  const samples = new DataView(data);
  if (!width || !height || samples.byteLength !== width * height * 2) throw Error("热像尺寸异常");
  let low = 32767, high = -32768;
  for (let i = 0; i < samples.byteLength; i += 2) {
    const value = samples.getInt16(i, true);
    if (value < low) low = value;
    if (value > high) high = value;
  }
  resize(canvas, width, height);
  const context = canvas.getContext("2d");
  const image = context.createImageData(width, height);
  const pixels = new Uint32Array(image.data.buffer);
  const span = high - low;
  for (let i = 0; i < pixels.length; i++) {
    const value = samples.getInt16(i * 2, true);
    pixels[i] = palette[span ? Math.round((value - low) * 255 / span) : 0];
  }
  context.putImageData(image, 0, 0);
  frameText(document.getElementById("low"), `${(low / 10).toFixed(1)} °C`);
  frameText(document.getElementById("high"), `${(high / 10).toFixed(1)} °C`);
  document.querySelector(".scale i").style.background = span ? gradient : colors[0];
}

function drawJpeg(canvas, frame, panel, capturedAt) {
  resize(canvas, frame.width, frame.height);
  canvas.getContext("2d", { alpha: false }).drawImage(frame, 0, 0);
  frameText(panel.querySelector(".frame-meta span"), `${canvas.width} × ${canvas.height}`);
  frameText(panel.querySelector("time"), `${captureTime.format(capturedAt)} 更新`);
}

function monitor(panel) {
  const canvas = panel.querySelector("canvas");
  const overlay = panel.querySelector(".viewport span");
  const messages = { missing: overlay.textContent, stale: "画面已过期", error: "画面获取失败，重试中" };
  const labels = { missing: "无画面", stale: "已过期", live: "实时", error: "异常" };
  const proto = location.protocol === "https:" ? "wss" : "ws";
  let socket, reconnect, expiry, deadline = 0, retry = 0;

  function show(state) {
    if (state === panel.dataset.state) return;
    panel.dataset.state = state;
    panel.querySelector(".frame-status").textContent = labels[state];
    overlay.textContent = messages[state] || "";
  }

  function connectStream() {
    if (document.hidden || socket) return;
    if (panel.dataset.state === "live" && performance.now() >= deadline) show("stale");
    const stream = new WebSocket(`${proto}://${location.host}/media/${panel.id}`);
    socket = stream;
    if (panel.id === "thermal") stream.binaryType = "arraybuffer";
    let meta;
    stream.onmessage = async ({ data }) => {
      if (stream !== socket) return;
      if (typeof data === "string") {
        retry = 0;
        meta = JSON.parse(data);
        if (meta.state) {
          clearTimeout(expiry);
          show(meta.state);
        } else {
          meta.deadline = performance.now() + meta.ttl_ms;
          meta.capturedAt = Number(meta.stamp_ns) / 1e6 || Date.now() - meta.age_ms;
        }
        return;
      }
      let frame;
      try {
        if (panel.id === "thermal") {
          drawThermal(canvas, meta, data);
        } else {
          frame = await createImageBitmap(data);
          if (stream !== socket) return;
          drawJpeg(canvas, frame, panel, meta.capturedAt);
        }
        deadline = meta.deadline;
        const remaining = deadline - performance.now();
        clearTimeout(expiry);
        show(remaining > 0 ? "live" : "stale");
        if (remaining > 0) expiry = setTimeout(() => show("stale"), remaining);
      } catch {
        if (stream !== socket) return;
        clearTimeout(expiry);
        show("error");
      } finally {
        frame?.close();
        if (stream.readyState === WebSocket.OPEN) stream.send("ack");
      }
    };
    stream.onclose = () => {
      if (stream !== socket) return;
      socket = null;
      clearTimeout(expiry);
      show("error");
      reconnect = setTimeout(connectStream, Math.min(5000, 500 * 2 ** retry++));
    };
  }

  function stopStream() {
    clearTimeout(reconnect);
    socket?.close();
    socket = null;
  }

  document.addEventListener("visibilitychange", () => document.hidden ? stopStream() : connectStream());
  window.addEventListener("pagehide", stopStream);
  window.addEventListener("pageshow", connectStream);
  connectStream();
}

// Move the live panel into the dialog so zooming needs no second stream or canvas.
const viewer = document.getElementById("viewer");
function enlarge(panel, button) {
  const slot = document.createElement("div");
  slot.style.height = `${panel.offsetHeight}px`;
  panel.replaceWith(slot);
  viewer.append(panel);
  const label = button.getAttribute("aria-label");
  button.textContent = "收起";
  button.setAttribute("aria-label", "收起画面");
  viewer.addEventListener("close", () => {
    slot.replaceWith(panel);
    button.textContent = "放大";
    button.setAttribute("aria-label", label);
    button.focus({ preventScroll: true });
  }, { once: true });
  viewer.showModal();
}

for (const panel of document.querySelectorAll(".sensor")) {
  monitor(panel);
  const button = panel.querySelector(".zoom");
  button.addEventListener("click", () => {
    if (viewer.open) viewer.close();
    else enlarge(panel, button);
  });
}
