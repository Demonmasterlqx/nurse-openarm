// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

// The badge shows the IK state reported on /vr/enable and /vr/active.

import { CanvasPanel } from "./canvas-panel.js";

const UNKNOWN = { text: "IK 未连接", color: "#a0a8b2" };
const PAUSED = { text: "已暂停 · 按 B 开始", color: "#e3e8ee" };
const WAITING = { text: "等待接管…", color: "#ffd45c" };
const ACTIVE = { text: "VR 操控中", color: "#78e59b" };

class StatusPanel extends CanvasPanel {
  #state = UNKNOWN;

  constructor() {
    super(512, 96, { distance: 1.2, width: 0.36, center: 0.3 });
  }

  setState({ enabled, active }) {
    const state = active ? ACTIVE : enabled ? WAITING : PAUSED;
    if (state !== this.#state) {
      this.#state = state;
      this.dirty = true;
    }
  }

  draw(context) {
    const { width, height } = context.canvas;
    context.fillStyle = "rgba(15, 20, 26, 0.82)";
    context.beginPath();
    context.roundRect(0, 0, width, height, height / 2);
    context.fill();

    context.fillStyle = this.#state.color;
    context.beginPath();
    context.arc(45, height / 2, 12, 0, Math.PI * 2);
    context.fill();
    context.font = "600 46px sans-serif";
    context.textBaseline = "middle";
    context.fillText(this.#state.text, 78, height / 2);
  }
}

export function createStatusPanel() {
  return new StatusPanel();
}
