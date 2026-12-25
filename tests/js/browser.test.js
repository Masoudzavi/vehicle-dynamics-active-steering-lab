// Every page in a real browser: three widths, both themes, keyboard, reduced motion and control limits.
// Drives an installed Chrome, Chromium or Edge over the DevTools protocol; nothing is downloaded.
// These are automated checks, not an accessibility certification.
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { createServer } from "node:http";
import { tmpdir } from "node:os";
import { extname, join, normalize } from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";
import { audit } from "./audit.js";

const SITE = fileURLToPath(new URL("../../site", import.meta.url));
const TYPES = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json",
  ".svg": "image/svg+xml", ".csv": "text/csv" };
const PAGES = ["index.html", "drive.html", "handling.html", "control.html", "actuator.html", "estimation.html",
  "robustness.html", "research.html", "academy.html",
  ...Array.from({ length: 12 }, (_, k) => `academy.html#l${k + 1}`)];
const SIZES = [[390, 844], [768, 1024], [1440, 900]];

function findBrowser() {
  const windows = ["PROGRAMFILES", "PROGRAMFILES(X86)", "LOCALAPPDATA"].flatMap((name) => (process.env[name]
    ? ["Google/Chrome/Application/chrome.exe", "Microsoft/Edge/Application/msedge.exe"]
      .map((tail) => join(process.env[name], tail)) : []));
  return [process.env.BROWSER_PATH, ...windows, "/usr/bin/google-chrome", "/usr/bin/chromium",
    "/usr/bin/chromium-browser", "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"]
    .find((path) => path && existsSync(path));
}

const wait = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

async function until(check, label, ms = 30000) {
  const end = Date.now() + ms;
  for (;;) {
    const value = await check();
    if (value) return value;
    if (Date.now() > end) throw new Error(`timed out: ${label}`);
    await wait(50);
  }
}

async function open(executable) {
  const server = createServer((request, response) => {
    const path = decodeURIComponent(new URL(request.url, "http://x").pathname);
    const file = join(SITE, normalize(path === "/" ? "/index.html" : path));
    if (!file.startsWith(SITE) || !existsSync(file)) { response.writeHead(404).end(); return; }
    response.writeHead(200, { "content-type": TYPES[extname(file)] ?? "application/octet-stream" });
    response.end(readFileSync(file));
  });
  await new Promise((resolve) => server.listen(0, "127.0.0.1", resolve));
  const origin = `http://127.0.0.1:${server.address().port}`;
  const profile = mkdtempSync(join(tmpdir(), "vdlab-browser-"));
  const child = spawn(executable, ["--headless=new", "--remote-debugging-port=0", `--user-data-dir=${profile}`,
    "--no-first-run", "--disable-gpu", "--disable-extensions", ...(process.env.CI ? ["--no-sandbox"] : []),
    "about:blank"], { stdio: "ignore" });
  const marker = join(profile, "DevToolsActivePort");
  const port = await until(() => existsSync(marker) && readFileSync(marker, "utf8").split("\n")[0], "browser start");
  const targets = await (await fetch(`http://127.0.0.1:${port}/json/list`)).json();
  const socket = new WebSocket(targets.find((t) => t.type === "page").webSocketDebuggerUrl);
  await new Promise((resolve, reject) => { socket.onopen = resolve; socket.onerror = reject; });
  let id = 0;
  const pending = new Map();
  const problems = [];
  socket.onmessage = ({ data }) => {
    const message = JSON.parse(data);
    if (message.id) { pending.get(message.id)(message); pending.delete(message.id); return; }
    const p = message.params;
    if (message.method === "Runtime.exceptionThrown") problems.push(p.exceptionDetails.exception?.description);
    if (message.method === "Runtime.consoleAPICalled" && p.type === "error") problems.push("console.error");
    if (message.method === "Log.entryAdded" && p.entry.level === "error") problems.push(`${p.entry.text} ${p.entry.url}`);
    if (message.method === "Network.requestWillBeSent" && !p.request.url.startsWith(origin)
      && !p.request.url.startsWith("data:") && p.request.url !== "about:blank") problems.push(`remote ${p.request.url}`);
  };
  const send = (method, params = {}) => new Promise((resolve, reject) => {
    id += 1;
    pending.set(id, (m) => (m.error ? reject(new Error(`${method}: ${m.error.message}`)) : resolve(m.result)));
    socket.send(JSON.stringify({ id, method, params }));
  });
  for (const domain of ["Page", "Runtime", "Log", "Network"]) await send(`${domain}.enable`);
  const run = async (expression) => {
    const out = await send("Runtime.evaluate", { expression, awaitPromise: true, returnByValue: true });
    if (out.exceptionDetails) throw new Error(out.exceptionDetails.exception.description);
    return out.result.value;
  };
  const view = async (page, [width, height], theme, motion = "no-preference") => {
    await send("Emulation.setDeviceMetricsOverride", { width, height, deviceScaleFactor: 1, mobile: width < 768 });
    await send("Emulation.setEmulatedMedia", { features: [{ name: "prefers-color-scheme", value: theme },
      { name: "prefers-reduced-motion", value: motion }] });
    await send("Page.navigate", { url: "about:blank" });
    await send("Page.navigate", { url: `${origin}/${page}` });
    // ready: the page module has filled the page, and a lesson has also loaded its example
    await until(() => run(`document.readyState === "complete" && !!document.querySelector("header.top nav")
      && !/Loading/.test(document.getElementById("main").innerText)
      && (/#l\\d/.test(location.hash) ? !!document.querySelector("#example")?.textContent
        : !!document.querySelector("#main svg, #main table, #main .lessons, #main img, #main .cards"))`), `${page} ready`);
    await wait(150);
  };
  const close = () => {
    socket.close();
    child.kill();
    server.close();
    try { rmSync(profile, { recursive: true, force: true, maxRetries: 10, retryDelay: 200 }); } catch { /* still held */ }
  };
  // SHOTS=<folder> keeps a full-page picture of every view, for looking at by eye
  const shot = async (name) => {
    mkdirSync(process.env.SHOTS, { recursive: true });
    // lazy figures are not painted outside the window, so a picture of the whole page has to load them first
    await run(`Promise.all([...document.images].map((i) => { i.loading = "eager"; return i.decode().catch(() => {}); }))`);
    const { data } = await send("Page.captureScreenshot", { captureBeyondViewport: true });
    writeFileSync(join(process.env.SHOTS, `${name}.png`), Buffer.from(data, "base64"));
  };
  return { send, run, view, shot, close, problems };
}

const executable = findBrowser();
const skip = executable ? false : "UNAVAILABLE: no Chrome, Chromium or Edge found; this is not a pass";

test("pages in a real browser", { skip, timeout: 900000 }, async (t) => {
  const browser = await open(executable);
  const check = `(${audit.toString()})()`;
  try {
    await t.test("the audit can fail", async () => {
      await browser.view("index.html", SIZES[0], "light");
      await browser.run(`document.getElementById("main").insertAdjacentHTML("beforeend",
        '<p style="color:#ccc;background:#fff">faint</p><div style="width:2000px;height:2px"></div>'
        + '<button style="height:20px;min-height:0"></button><h4 id="x">NaN</h4><i id="x"></i>')`);
      const found = (await browser.run(check)).join("\n");
      for (const kind of ["overflow", "contrast", "unnamed", "target", "duplicate id", "not a number"]) {
        assert.match(found, new RegExp(kind), `the audit missed: ${kind}`);
      }
    });

    await t.test("layout, contrast, names, targets and errors at three widths in both themes", async () => {
      const found = [];
      for (const size of SIZES) {
        for (const theme of ["dark", "light"]) {
          for (const page of PAGES) {
            browser.problems.length = 0;
            await browser.view(page, size, theme);
            if (process.env.SHOTS) await browser.shot(`${page.replace(/\.html|#/g, "")}-${size[0]}-${theme}`);
            for (const issue of [...await browser.run(check), ...browser.problems]) {
              found.push(`${page} ${size[0]} ${theme}: ${issue}`);
            }
          }
        }
      }
      assert.deepEqual(found, []);
    });

    await t.test("every slider and choice at its limits", async () => {
      const found = [];
      for (const page of PAGES) {
        browser.problems.length = 0;
        await browser.view(page, SIZES[2], "dark");
        const bad = await browser.run(`(async () => {
          const bad = [];
          const settle = () => new Promise((done) => setTimeout(done, 30));
          const look = async (label) => {
            await settle();
            const text = document.getElementById("main").innerText;
            const paths = [...document.querySelectorAll("#main path")].some((p) => /NaN|Infinity/.test(p.getAttribute("d")));
            if (paths || /\\bNaN\\b|\\bundefined\\b/.test(text)) bad.push(label);
          };
          const set = (el, value) => { el.value = value; el.dispatchEvent(new Event("input", { bubbles: true })); };
          for (const el of document.querySelectorAll("#main input[type=range]")) {
            const before = el.value;
            for (const end of [el.min, el.max]) { set(el, end); await look(el.id + "=" + end); }
            set(el, before);
          }
          for (const el of document.querySelectorAll("#main select")) {
            const before = el.value;
            for (const option of el.options) { set(el, option.value); await look(el.id + "=" + option.value); }
            set(el, before);
          }
          for (const el of document.querySelectorAll("#main input[type=checkbox]")) { el.click(); await look(el.id); el.click(); }
          return bad;
        })()`);
        for (const issue of [...bad, ...browser.problems]) found.push(`${page}: ${issue}`);
      }
      assert.deepEqual(found, []);
    });

    await t.test("keyboard: skip link first, visible focus, sliders answer the arrows", async () => {
      const press = async (key, code) => {
        for (const type of ["keyDown", "keyUp"]) {
          await browser.send("Input.dispatchKeyEvent", { type, key, code: key, windowsVirtualKeyCode: code });
        }
      };
      for (const page of PAGES.slice(0, 9)) {
        await browser.view(page, SIZES[2], "dark");
        for (let k = 0; k < 25; k += 1) {
          await press("Tab", 9);
          const state = await browser.run(`(() => { const e = document.activeElement;
            return { name: e.tagName + "." + e.className, style: getComputedStyle(e).outlineStyle }; })()`);
          if (k === 0) assert.match(state.name, /^A\.skip/, `${page}: first stop is ${state.name}`);
          if (!state.name.startsWith("BODY")) assert.notEqual(state.style, "none", `${page}: no focus ring on ${state.name}`);
        }
      }
      await browser.view("drive.html", SIZES[2], "dark");
      const before = await browser.run(`document.getElementById("v").focus(); document.getElementById("v-out").textContent`);
      await press("ArrowRight", 39);
      assert.notEqual(await browser.run(`document.getElementById("v-out").textContent`), before);
    });

    await t.test("each lab exports the run on screen", async () => {
      for (const page of ["drive.html", "control.html", "actuator.html", "estimation.html", "robustness.html"]) {
        browser.problems.length = 0;
        await browser.view(page, SIZES[2], "dark");
        const files = await browser.run(`(async () => { const blobs = []; const names = [];
          const real = URL.createObjectURL; URL.createObjectURL = (b) => { blobs.push(b); return real(b); };
          HTMLAnchorElement.prototype.click = function () { names.push(this.download); };
          document.getElementById("export-json").click(); document.getElementById("export-csv").click();
          return { names, texts: await Promise.all(blobs.map((b) => b.text())) }; })()`);
        assert.equal(files.names.length, 2, page);
        const run = JSON.parse(files.texts[0]);
        for (const key of ["version", "lab", "settings", "model", "law", "validity", "metrics", "signals"]) {
          assert.ok(run[key] !== undefined, `${page}: ${key} missing`);
        }
        const samples = run.signals.t_s.length;
        assert.ok(samples > 10 && Object.values(run.signals).every((v) => v.length === samples), page);
        assert.equal(files.texts[1].split("\n").filter((l) => l && !l.startsWith("#")).length, samples + 1, page);
        assert.deepEqual(browser.problems, [], page);
      }
    });

    await t.test("review regressions: actuator status, estimation validity, unstable export", async () => {
      const apply = (settings) => browser.run(`(() => { for (const [id, value] of ${JSON.stringify(Object.entries(settings))}) {
        const e = document.getElementById(id); e.value = value; e.dispatchEvent(new Event("input", { bubbles: true })); }
        return document.querySelector("#status strong").textContent; })()`);
      browser.problems.length = 0;
      await browser.view("actuator.html", SIZES[2], "dark");
      assert.equal(await apply({ name: "observer_integral", angle: 0.35, rate: 5, torque: 0 }), "Reference not reached");
      assert.equal(await apply({ angle: 0.5, torque: 1000 }), "Reference reached only after the outside moment");
      await browser.view("estimation.html", SIZES[2], "dark");
      assert.equal(await apply({ torque: 0, mu: 1, initialVy: 1 }), "The simulated car is outside the model's range");
      await browser.view("control.html", SIZES[2], "dark");
      assert.equal(await apply({ a: "state_feedback", b: "state_feedback", c: "", v: 60 }), "Unstable");
      const text = await browser.run(`(async () => { const blobs = []; const real = URL.createObjectURL;
        URL.createObjectURL = (b) => { blobs.push(b); return real(b); }; HTMLAnchorElement.prototype.click = () => {};
        document.getElementById("export-json").click(); return blobs.length ? blobs[0].text() : ""; })()`);
      const run = JSON.parse(text);
      assert.equal(run.validity.state_feedback, "unstable");
      assert.deepEqual(run.signals, {});
      assert.ok(run.experiment.horizon > 0);
      assert.deepEqual(browser.problems, []);
    });

    await t.test("reduced motion draws the end of the run without animating", async () => {
      const frames = async (motion) => {
        await browser.view("drive.html", SIZES[2], "dark", motion);
        return browser.run(`(async () => { let n = 0; const real = window.requestAnimationFrame;
          window.requestAnimationFrame = (f) => { n += 1; return real(f); };
          document.getElementById("play").click(); await new Promise((done) => setTimeout(done, 400)); return n; })()`);
      };
      assert.ok(await frames("no-preference") > 0, "the animation never ran, so this check proves nothing");
      assert.equal(await frames("reduce"), 0);
    });
  } finally {
    browser.close();
  }
});
