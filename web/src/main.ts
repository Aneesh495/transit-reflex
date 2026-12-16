import { SoundEngine } from "./audio/synth.js";
import { TransitClient } from "./net/client.js";
import { BroadcastFrame } from "./types.js";
import { DiagnosticsInspector } from "./ui/adapter_panel.js";
import { CameraControlsUi } from "./ui/camera_telemetry.js";
import { TelemetryChartPanel } from "./ui/charts.js";
import { HudController } from "./ui/hud.js";
import { InspectorPanels } from "./ui/panels.js";
import { TransitRenderer } from "./webgl/renderer.js";

function boot(): void {
  const canvas = document.getElementById("gl-canvas") as HTMLCanvasElement;
  const errorBanner = document.getElementById("error-banner")!;
  const renderer = new TransitRenderer(canvas);
  const hud = new HudController();
  const sound = new SoundEngine();
  const chartEl = document.getElementById("telemetry-chart") as HTMLCanvasElement | null;
  const telemetryChart = chartEl ? new TelemetryChartPanel(chartEl) : null;
  const diagInspector = new DiagnosticsInspector("diagnostics-output");
  const cameraUi = new CameraControlsUi("btn-camera-toggle", "decision-summary");

  let latestFrame: BroadcastFrame | null = null;
  let prevCoins = 0;
  let prevNearMisses = 0;
  let prevAlive = true;
  let prevApplied = "none";
  let overlaysOn = true;
  let renderFps = 60.0;
  let lastRenderMs = performance.now();

  const showError = (msg: string | null) => {
    if (msg) {
      errorBanner.textContent = msg;
      errorBanner.classList.remove("hidden");
    } else {
      errorBanner.classList.add("hidden");
    }
  };

  const client = new TransitClient((frame) => {
    // Trigger procedural audio transitions on state deltas
    if (frame.coins_collected > prevCoins) sound.playCoin();
    if (frame.near_misses > prevNearMisses) sound.playNearMiss();
    if (prevAlive && !frame.alive) sound.playCrash();
    if (frame.applied_action !== prevApplied) {
      if (frame.applied_action === "lane-left" || frame.applied_action === "lane-right") {
        sound.playLaneShift();
      } else if (frame.applied_action === "jump") {
        sound.playJump();
      } else if (frame.applied_action === "roll") {
        sound.playRoll();
      }
    }

    prevCoins = frame.coins_collected;
    prevNearMisses = frame.near_misses;
    prevAlive = frame.alive;
    prevApplied = frame.applied_action;
    latestFrame = frame;

    sound.updateRailHum(frame.player_vel.z, frame.alive && !frame.paused);
    sound.updateSpatialFoley(frame);
    hud.update(frame, renderFps);
    telemetryChart?.pushFrame(frame, renderFps);
    cameraUi.updateDecisionSummary(frame);
  }, showError);

  new InspectorPanels(client, () => latestFrame);
  document.getElementById("btn-safety-audit")?.addEventListener("click", () => {
    void diagInspector.runSafetyAudit();
  });
  document.getElementById("btn-target-status")?.addEventListener("click", () => {
    void diagInspector.loadTargetAdapterStatus();
  });
  document.getElementById("btn-composite-suite")?.addEventListener("click", () => {
    void diagInspector.runCompositeSuite();
  });
  client.connect();

  const sendInput = (action: string) => {
    sound.ensureStarted();
    void client.sendCommand({ type: "input", action });
  };

  // Keyboard controls
  window.addEventListener("keydown", (ev) => {
    if (ev.altKey || ev.ctrlKey || ev.metaKey) return;
    if (ev.target instanceof HTMLInputElement || ev.target instanceof HTMLSelectElement ||
        (ev.code === "Space" && ev.target instanceof HTMLButtonElement)) {
      return;
    }
    const k = ev.key.toLowerCase();
    if (k === "a" || ev.key === "ArrowLeft") {
      ev.preventDefault();
      sendInput("lane-left");
    } else if (k === "d" || ev.key === "ArrowRight") {
      ev.preventDefault();
      sendInput("lane-right");
    } else if (k === "w" || ev.key === "ArrowUp" || ev.code === "Space") {
      ev.preventDefault();
      sendInput("jump");
    } else if (k === "s" || ev.key === "ArrowDown") {
      ev.preventDefault();
      sendInput("roll");
    } else if (k === "p") {
      ev.preventDefault();
      const cmdType = latestFrame?.paused ? "resume" : "pause";
      void client.sendCommand({ type: cmdType });
    } else if (k === "r") {
      ev.preventDefault();
      void client.sendCommand({ type: "restart" });
    } else if (k === "g" && !ev.repeat) {
      ev.preventDefault();
      void client.sendCommand({ type: "toggle_agent", enabled: null });
    } else if (k === "c") {
      ev.preventDefault();
      cameraUi.syncCameraLabel(renderer.cycleCameraMode());
    }
  });

  // On-screen button bindings
  document.querySelectorAll<HTMLButtonElement>("[data-act]").forEach((btn) => {
    btn.addEventListener("click", () => sendInput(btn.dataset.act!));
  });

  document.getElementById("btn-agent-toggle")?.addEventListener("click", () => {
    sound.ensureStarted();
    void client.sendCommand({ type: "toggle_agent", enabled: null });
  });
  document.getElementById("sel-policy")?.addEventListener("change", (ev) => {
    const policy = (ev.target as HTMLSelectElement).value;
    void client.sendCommand({ type: "set_policy", policy });
  });
  document.getElementById("btn-pause")?.addEventListener("click", () => {
    const cmdType = latestFrame?.paused ? "resume" : "pause";
    void client.sendCommand({ type: cmdType });
  });
  const doRestart = () => void client.sendCommand({ type: "restart" });
  document.getElementById("btn-restart")?.addEventListener("click", doRestart);
  document.getElementById("btn-crash-restart")?.addEventListener("click", doRestart);

  const overlayBtn = document.getElementById("btn-overlay-toggle")!;
  overlayBtn.addEventListener("click", () => {
    overlaysOn = !overlaysOn;
    renderer.setShowOverlays(overlaysOn);
    overlayBtn.textContent = overlaysOn ? "Overlays: ON" : "Overlays: OFF";
  });

  document.getElementById("btn-camera-toggle")?.addEventListener("click", () => {
    cameraUi.syncCameraLabel(renderer.cycleCameraMode());
  });

  const audioBtn = document.getElementById("btn-audio-toggle")!;
  audioBtn.addEventListener("click", () => {
    sound.ensureStarted();
    sound.setMuted(!sound.isMuted());
    audioBtn.textContent = sound.isMuted() ? "Audio: OFF" : "Audio: ON";
  });

  document.getElementById("btn-apply-seed")?.addEventListener("click", () => {
    const seed = Number((document.getElementById("inp-seed") as HTMLInputElement).value) || 20261206;
    const stratum = (document.getElementById("sel-stratum") as HTMLSelectElement).value;
    const theme = (document.getElementById("sel-theme") as HTMLSelectElement).value;
    void client.sendCommand({ type: "set_seed", seed, stratum, theme });
  });

  window.addEventListener("resize", () => {
    renderer.resize(canvas.clientWidth, canvas.clientHeight);
  });

  const renderLoop = (nowMs: number) => {
    const dt = nowMs - lastRenderMs;
    lastRenderMs = nowMs;
    if (dt > 0.5 && dt < 500) {
      const inst = 1000.0 / dt;
      renderFps = renderFps * 0.92 + inst * 0.08;
    }
    renderer.render(latestFrame, nowMs * 0.001);
    requestAnimationFrame(renderLoop);
  };
  requestAnimationFrame(renderLoop);
}

boot();
