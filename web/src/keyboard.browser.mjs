import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";
import { chromium } from "playwright-core";

test("Space activates the focused Pause button and still jumps on the playfield", { timeout: 25_000 }, async (t) => {
  const browser = await chromium.launch({
    executablePath: process.env.CHROME_BIN,
    args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"],
  });
  t.after(() => browser.close());
  const page = await browser.newPage();
  const origin = "http://127.0.0.1:8787";
  const assets = new Map([
    ["/", ["index.html", "text/html"]],
    ["/app.js", ["app.js", "text/javascript"]],
    ["/styles.css", ["styles.css", "text/css"]],
  ]);
  const inputs = [];
  let gameConnected;
  let receiveInput;
  const nextInput = new Promise(resolve => { receiveInput = resolve; });
  const connection = new Promise(resolve => { gameConnected = resolve; });
  await page.routeWebSocket("ws://127.0.0.1:8787/ws", socket => {
    socket.onMessage(data => {
      const command = JSON.parse(String(data));
      inputs.push(command);
      receiveInput(command);
    });
    gameConnected();
  });
  await page.route(origin + "/**", async route => {
    const pathname = new URL(route.request().url()).pathname;
    if (pathname === "/api/command") {
      await route.fulfill({ json: {} });
      return;
    }
    const asset = assets.get(pathname);
    if (!asset) {
      await route.fulfill({ status: 404 });
      return;
    }
    await route.fulfill({
      body: readFileSync(new URL("../dist/" + asset[0], import.meta.url)),
      contentType: asset[1],
    });
  });
  await page.goto(origin + "/");
  await connection;
  const modifiedRestartAllowed = await page.evaluate(() => {
    const event = new KeyboardEvent("keydown", {
      key: "r", code: "KeyR", ctrlKey: true, cancelable: true,
    });
    return window.dispatchEvent(event);
  });
  assert.equal(modifiedRestartAllowed, true, "Ctrl+R must remain a browser shortcut");
  const pause = page.getByRole("button", { name: "Pause (P)", exact: true });
  await pause.focus();
  const pauseRequest = page.waitForRequest(req => req.url() === origin + "/api/command" &&
    req.postDataJSON()?.type === "pause", { timeout: 5000 });
  await page.keyboard.press("Space");
  await pauseRequest;
  assert.deepEqual(inputs, []);
  await pause.evaluate(el => el.blur());
  await page.keyboard.press("Space");
  assert.deepEqual(await nextInput, { type: "input", action: "jump" });
});
