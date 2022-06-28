import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { stripTypeScriptTypes } from "node:module";
import { test } from "node:test";
import { SourceTextModule, SyntheticModule } from "node:vm";

async function render(frames, selected, width = 4) {
  const module = new SourceTextModule(
    stripTypeScriptTypes(readFileSync(new URL("./ui/replay_studio.ts", import.meta.url), "utf8")),
  );
  await module.link(() => new SyntheticModule(["ReviewFrame"], function () {
    this.setExport("ReviewFrame", undefined);
  }));
  await module.evaluate();
  const bars = [], markers = [];
  const ctx = {
    fillStyle: "",
    fillRect(x, y, w, h) { bars.push({x, y, w, h, color: this.fillStyle}); },
    beginPath() {},
    moveTo(x) { markers.push(x); },
    lineTo() {},
    stroke() {},
    fillText() {},
  };
  module.namespace.renderReviewMinimap({ width, height: 32, getContext: () => ctx }, frames, selected);
  return { bars: bars.slice(1), markers };
}

function frame(tick, clearance = 2, alive = true) {
  return { tick, min_obstacle_clearance_m: clearance, alive, applied_action: "coast" };
}

test("dense histories include a late crash and a near miss without overflowing the canvas", async () => {
  const frames = Array.from({length: 10}, (_, i) => frame(i));
  frames[5] = frame(5, 0.1);
  frames[6] = frame(6, 1.25, false);
  frames[9] = frame(9, 0.2);
  const { bars, markers } = await render(frames, 9);
  assert.equal(bars.length, 4);
  assert.ok(bars.every(bar => bar.x >= 0 && bar.x + bar.w <= 4));
  assert.deepEqual(bars.map(bar => bar.color), ["#34d399", "#34d399", "#ef4444", "#f59e0b"]);
  assert.ok(bars[2].h < bars[0].h);
  assert.deepEqual(markers, [3.5]);
});

test("sparse frames retain separate bars and select the same bin center", async () => {
  const { bars, markers } = await render([frame(0), frame(1, 0.1)], 1, 12);
  assert.deepEqual(bars.map(b => [b.x, b.color]), [[0, "#34d399"], [6, "#f59e0b"]]);
  assert.deepEqual(markers, [9]);
});
