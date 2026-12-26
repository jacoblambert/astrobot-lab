// Headless Ops console capture over the Chrome DevTools Protocol (no display).
// Keeps one page open (live WebSocket) and saves a screenshot every PERIOD ms, named by wall time.
//   node research/tools/media/console_capture.mjs <out dir> [url] [period ms]
import { spawn } from "node:child_process";
import { mkdirSync, writeFileSync } from "node:fs";
import { setTimeout as sleep } from "node:timers/promises";

const [out, url = "http://127.0.0.1:5173/?view=follow", period = "2000"] = process.argv.slice(2);
mkdirSync(out, { recursive: true });
const port = 9333;
const chrome = spawn("google-chrome", ["--headless=new", "--disable-gpu", "--hide-scrollbars",
  `--remote-debugging-port=${port}`, "--window-size=1920,1200", "--user-data-dir=/tmp/astrobot-console-capture",
  "about:blank"], { stdio: "ignore" });
process.on("SIGINT", () => { chrome.kill(); process.exit(0); });
process.on("SIGTERM", () => { chrome.kill(); process.exit(0); });

let targets;
for (let i = 0; i < 50; i++) {
  try { targets = await (await fetch(`http://127.0.0.1:${port}/json`)).json(); break; } catch { await sleep(200); }
}
const page = targets.find((t) => t.type === "page");
const ws = new WebSocket(page.webSocketDebuggerUrl);
await new Promise((r) => ws.addEventListener("open", r));
let id = 0;
const pending = new Map();
ws.addEventListener("message", (ev) => {
  const msg = JSON.parse(ev.data);
  if (msg.id && pending.has(msg.id)) { pending.get(msg.id)(msg.result ?? { error: msg.error }); pending.delete(msg.id); }
});
const send = (method, params = {}) => new Promise((r) => { const n = ++id; pending.set(n, r); ws.send(JSON.stringify({ id: n, method, params })); });
await send("Emulation.setDeviceMetricsOverride", { width: 1920, height: 1200, deviceScaleFactor: 1, mobile: false });
await send("Page.navigate", { url });
await sleep(4000);
// A failed screenshot (renderer busy or crashed) is logged and retried; after 5 in a row the page is reloaded.
let failures = 0;
for (;;) {
  const res = await Promise.race([send("Page.captureScreenshot", { format: "jpeg", quality: 88 }), sleep(15000).then(() => null)]);
  if (res && res.data) {
    writeFileSync(`${out}/${Date.now()}.jpg`, Buffer.from(res.data, "base64"));
    failures = 0;
  } else {
    failures += 1;
    console.error(`[console_capture] screenshot failed (${failures}): ${JSON.stringify(res && res.error)}`);
    if (failures % 5 === 0) { await send("Page.navigate", { url }); await sleep(4000); }
  }
  await sleep(Number(period));
}
