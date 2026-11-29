// Copyright 2026 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// During neck pivot calibration, the operator reads the instructions and
// result inside the headset. The canvas panel sits below the center of
// the view and follows the head, so the text stays readable through the
// requested head turns and leaves the center of the camera image clear.

import { CanvasPanel } from "./canvas-panel.js";

// The canvas the text is drawn on, in pixels. Wider than the panel needs
// so the text stays sharp when the operator leans in to read it.
const CANVAS = { width: 1024, height: 512 };

// Where the panel hangs, in meters, in the operator's own view: below
// the middle of it, so the camera panel above stays visible.
const PANEL = { distance: 1.2, width: 0.8, center: -0.32 };

// How many characters a line of the node's reason may run to before it
// is wrapped. The reasons are sentences written for a terminal.
const WRAP_COLUMNS = 44;

const IDLE = {
  title: "Neck pivot calibration",
  lines: [
    "Hold the Y button on the left controller",
    "to measure it. The hands stop while it",
    "is held, and follow again on release.",
  ],
};

const RUNNING = {
  title: "Measuring — keep the body still",
  lines: [
    "Turn the head side to side, twice over,",
    "then up and down, twice over.",
    "Release Y when you are done.",
  ],
};

function wrap(text, columns) {
  const lines = [];
  let line = "";
  for (const word of text.split(/\s+/)) {
    if (line && line.length + 1 + word.length > columns) {
      lines.push(line);
      line = word;
    } else {
      line = line ? `${line} ${word}` : word;
    }
  }
  if (line) {
    lines.push(line);
  }
  return lines;
}

// What the node said about a finished run, as something to read.
function describe(result) {
  if (!result.accepted) {
    return {
      title: "Calibration refused",
      lines: wrap(result.reason, WRAP_COLUMNS).concat([
        "Hold Y again to try once more.",
      ]),
    };
  }
  const offset = result.offset
    .map((component) => component.toFixed(3))
    .join(", ");
  return {
    title: "Calibration applied",
    lines: [
      `neck pivot [${offset}] m, ${result.samples} poses`,
      `held to ${result.residual_mm.toFixed(1)} mm,` +
        ` headset moved ${result.headset_mm.toFixed(1)} mm`,
      result.saved_to
        ? `written to ${result.saved_to}`
        : "kept for this session only",
    ],
  };
}

class InstructionPanel extends CanvasPanel {
  #pressed = false;
  #result = null;

  constructor() {
    super(CANVAS.width, CANVAS.height, PANEL);
  }

  // Whether the Y button is down, which is the run under way. Read from
  // the controller here rather than waited for from the node, so the
  // panel answers the press at once.
  setPressed(pressed) {
    if (pressed !== this.#pressed) {
      this.#pressed = pressed;
      // A new run replaces the last one's result, so the operator is
      // never reading an old number while making a new one.
      if (pressed) {
        this.#result = null;
      }
      this.dirty = true;
    }
  }

  // What the node made of a finished run.
  setResult(result) {
    this.#result = result;
    this.dirty = true;
  }

  #text() {
    if (this.#pressed) {
      return RUNNING;
    }
    if (this.#result) {
      return describe(this.#result);
    }
    return IDLE;
  }

  draw(context) {
    const { width, height } = CANVAS;
    const { title, lines } = this.#text();

    // Dark enough to read white text over the passthrough behind it.
    context.fillStyle = "rgba(0, 0, 0, 0.72)";
    context.fillRect(0, 0, width, height);

    context.textAlign = "center";
    context.textBaseline = "middle";
    // Green while a run is under way, so the operator can tell the
    // hands stopped for this and not for a fault.
    context.fillStyle = this.#pressed ? "#7ee787" : "#ffffff";
    context.font = "bold 58px sans-serif";
    context.fillText(title, width / 2, 96);

    context.fillStyle = "#ffffff";
    context.font = "44px sans-serif";
    lines.forEach((line, index) => {
      context.fillText(line, width / 2, 200 + index * 64);
    });
  }
}

export function createInstructionPanel() {
  return new InstructionPanel();
}
