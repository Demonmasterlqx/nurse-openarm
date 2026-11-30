// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

import assert from "node:assert/strict";
import test from "node:test";
import { connect } from "../src/dora_openarm_webxr/static/connection.js";

test("frame samples use the latest host clock and retain their age", async (t) => {
  let now = 1000;
  t.mock.method(performance, "now", () => now);
  const control = new EventTarget();
  function receive(payload) {
    control.dispatchEvent(
      new MessageEvent("message", { data: JSON.stringify(payload) }),
    );
  }
  class Peer extends EventTarget {
    iceGatheringState = "complete";
    localDescription = { sdp: "offer" };
    createDataChannel() {
      return new EventTarget();
    }
    addTransceiver() {}
    createOffer() {
      return this.localDescription;
    }
    setLocalDescription() {}
    setRemoteDescription() {
      control.label = "control";
      this.dispatchEvent(
        Object.assign(new Event("datachannel"), { channel: control }),
      );
      receive({ type: "configuration", eyes: [] });
    }
  }
  globalThis.RTCPeerConnection = Peer;
  try {
    const connection = await connect({ signal: async () => "answer" });
    assert.equal(connection.sampleTimeUs(now), undefined);
    const unixUs = 1_790_000_000_000_000;
    receive({ type: "clock", unix_us: unixUs });
    now += 250;
    assert.equal(connection.sampleTimeUs(now - 200), unixUs + 50_000);
    assert.equal(connection.sampleTimeUs(now + 10), unixUs + 250_000);
    now += 3000;
    assert.equal(connection.sampleTimeUs(now), undefined);
    receive({ type: "clock", unix_us: unixUs + 3_245_000 });
    assert.equal(connection.sampleTimeUs(now), unixUs + 3_245_000);
  } finally {
    delete globalThis.RTCPeerConnection;
  }
});
