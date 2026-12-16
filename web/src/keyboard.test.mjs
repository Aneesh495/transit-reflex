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
  class Button extends Element {}
  class Sound {
    ensureStarted() {}
  }
  class Client {
    connect() {}
    sendCommand(cmd) { commands.push(cmd.type); }
  }
  const agentButton = new Button();
  const window = new Element();
  const context = createContext({
    document: {
      getElementById: (id) => id === "btn-agent-toggle" ? agentButton : new Element(),
      querySelectorAll: () => [],
    },
    HTMLInputElement: Input,
    HTMLSelectElement: Select,
    HTMLButtonElement: Button,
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
    stripTypeScriptTypes(readFileSync(new URL("./main.ts", import.meta.url), "utf8")),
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
      const { target, ...options } = extra;
      Object.assign(event, { key, ...options });
      if (target) Object.defineProperty(event, "target", { value: target });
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

test("Space activates the focused button rather than sending a game jump", async () => {
  const game = await startGame();
  assert.equal(game.press(" ", { code: "Space", target: game.agentButton }), false);
  assert.deepEqual(game.commands, []);
  game.agentButton.dispatchEvent(new Event("click"));
  assert.deepEqual(game.commands, ["toggle_agent"]);
  assert.equal(game.press(" ", { code: "Space" }), true);
  assert.deepEqual(game.commands, ["toggle_agent", "input"]);
});

test("modified shortcuts leave browser and system commands available", async () => {
  const game = await startGame();
  for (const modifier of ["ctrlKey", "metaKey", "altKey"]) {
    for (const key of ["r", "p", "c", "ArrowLeft", "g"]) {
      assert.equal(game.press(key, { [modifier]: true }), false, `${modifier}+${key}`);
    }
  }
  assert.deepEqual(game.commands, []);
  assert.equal(game.press("r"), true);
  assert.deepEqual(game.commands, ["restart"]);
});
