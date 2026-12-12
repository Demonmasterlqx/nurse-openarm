"use strict";

// The legend and the pixel lookup table share the same color stops.
const colors = ["#170c40", "#531b92", "#aa2d83", "#ef5045", "#ffab32", "#fff5b1"];
const gradient = `linear-gradient(to right, ${colors.join(",")})`;
function thermalPalette() {
  const context = document.createElement("canvas").getContext("2d");
  const ramp = context.createLinearGradient(0, 0, 256, 0);
  colors.forEach((color, i) => ramp.addColorStop(i / (colors.length - 1), color));
  context.fillStyle = ramp;
  context.fillRect(0, 0, 256, 1);
  return new Uint32Array(context.getImageData(0, 0, 256, 1).data.buffer);
}
const palette = thermalPalette();

function resize(canvas, width, height) {
  if (canvas.width !== width) canvas.width = width;
  if (canvas.height !== height) canvas.height = height;
}

async function drawThermal(canvas, response) {
  const width = Number(response.headers.get("X-Frame-Width"));
  const height = Number(response.headers.get("X-Frame-Height"));
  const samples = new DataView(await response.arrayBuffer());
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
  document.getElementById("low").textContent = `${(low / 10).toFixed(1)} °C`;
  document.getElementById("high").textContent = `${(high / 10).toFixed(1)} °C`;
  document.querySelector(".scale i").style.background = span ? gradient : colors[0];
}

async function drawJpeg(canvas, response, panel, capturedAt) {
  const frame = await createImageBitmap(await response.blob());
  resize(canvas, frame.width, frame.height);
  canvas.getContext("2d").drawImage(frame, 0, 0);
  frame.close();
  panel.querySelector(".frame-meta span").textContent = `${canvas.width} × ${canvas.height}`;
  const time = new Date(capturedAt).toLocaleTimeString("zh-CN", { hour12: false });
  panel.querySelector("time").textContent = `${time} 更新`;
}

function monitor(panel) {
  const canvas = panel.querySelector("canvas");
  const overlay = panel.querySelector(".viewport span");
  const messages = { missing: overlay.textContent, stale: "画面已过期", error: "画面获取失败，重试中" };
  const labels = { missing: "无画面", stale: "已过期", live: "实时", error: "异常" };
  let etag, nextPoll, expiry, deadline = 0;
  let busy = false;

  function show(state) {
    if (state === panel.dataset.state) return;
    panel.dataset.state = state;
    panel.querySelector(".frame-status").textContent = labels[state];
    overlay.textContent = messages[state] || "";
  }

  async function poll() {
    if (busy || document.hidden) return;
    busy = true;
    const started = performance.now();
    const requestedAt = Date.now();
    try {
      const response = await fetch(`/sensors/${panel.id}`, {
        cache: "no-store", signal: AbortSignal.timeout(2000),
        headers: etag ? { "If-None-Match": etag } : {},
      });
      if (response.status === 204) {
        clearTimeout(expiry);
        show(response.headers.get("X-Frame-State"));
        return;
      }
      if (response.status === 200) {
        if (panel.id === "thermal") await drawThermal(canvas, response);
        else await drawJpeg(canvas, response, panel, requestedAt - Number(response.headers.get("X-Frame-Age-Ms")));
        etag = response.headers.get("ETag");
      } else if (response.status !== 304) {
        throw Error(`HTTP ${response.status}`);
      }
      // Count transfer and decoding against the remaining lifetime, even on a slow connection.
      deadline = started + Number(response.headers.get("X-Frame-TTL-Ms"));
      const remaining = deadline - performance.now();
      clearTimeout(expiry);
      show(remaining > 0 ? "live" : "stale");
      if (remaining > 0) expiry = setTimeout(() => show("stale"), remaining);
    } catch {
      clearTimeout(expiry);
      show("error");
    } finally {
      busy = false;
      if (!document.hidden) nextPoll = setTimeout(poll, panel.dataset.state === "live" ? 200 : 750);
    }
  }

  document.addEventListener("visibilitychange", () => {
    clearTimeout(nextPoll);
    if (panel.dataset.state === "live" && performance.now() >= deadline) show("stale");
    if (!document.hidden) poll();
  });
  poll();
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
