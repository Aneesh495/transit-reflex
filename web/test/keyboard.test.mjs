import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { stripTypeScriptTypes } from "node:module";
import { test } from "node:test";
import { createContext, SourceTextModule, SyntheticModule } from "node:vm";

async function startGame() {
  const commands = [];
  class Element extends EventTarget {}
  class Input extends Element {}
  class Select extends Element {}
  class Sound {
    ensureStarted() {}
  }
  class Client {
    connect() {}
    sendCommand(cmd) { commands.push(cmd.type); }
  }
  const agentButton = new Element();
  const window = new Element();
  const context = createContext({
    document: {
      getElementById: (id) => id === "btn-agent-toggle" ? agentButton : new Element(),
      querySelectorAll: () => [],
    },
    HTMLInputElement: Input,
    HTMLSelectElement: Select,
    performance: { now: () => 0 },
    requestAnimationFrame: () => {},
    window,
  });
  const exports = {
    "./audio/synth.js": { SoundEngine: Sound },
    "./net/client.js": { TransitClient: Client },
    "./types.js": { BroadcastFrame: undefined },
    "./ui/adapter_panel.js": { DiagnosticsInspector: Element },
    "./ui/camera_telemetry.js": { CameraControlsUi: Element },
    "./ui/charts.js": { TelemetryChartPanel: Element },
    "./ui/hud.js": { HudController: Element },
    "./ui/panels.js": { InspectorPanels: Element },
    "./webgl/renderer.js": { TransitRenderer: Element },
  };
  const main = new SourceTextModule(
    stripTypeScriptTypes(readFileSync(new URL("../src/main.ts", import.meta.url), "utf8")),
    { context },
  );
  await main.link((specifier) => {
    const definitions = exports[specifier];
    assert.ok(definitions, `Unexpected entry-point import: ${specifier}`);
    return new SyntheticModule(Object.keys(definitions), function () {
      for (const [name, value] of Object.entries(definitions)) this.setExport(name, value);
    }, { context });
  });
  await main.evaluate();
  return {
    commands,
    agentButton,
    press(key, extra = {}) {
      const event = new Event("keydown", { cancelable: true });
      Object.assign(event, { key, ...extra });
      window.dispatchEvent(event);
      return event.defaultPrevented;
    },
  };
}

test("Tab and Shift+Tab leave native focus movement available without toggling the agent", async () => {
  const game = await startGame();
  assert.equal(game.press("Tab"), false);
  assert.equal(game.press("Tab", { shiftKey: true }), false);
  assert.deepEqual(game.commands, []);
});

test("the new shortcut and the on-screen button both toggle the agent", async () => {
  const game = await startGame();
  assert.equal(game.press("g", { repeat: true }), false);
  assert.equal(game.press("g", { ctrlKey: true }), false);
  assert.equal(game.press("g"), true);
  game.agentButton.dispatchEvent(new Event("click"));
  assert.deepEqual(game.commands, ["toggle_agent", "toggle_agent"]);
});
