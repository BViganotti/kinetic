#!/usr/bin/env node
/* Playwright end-to-end check for the Kinetic Studio.
 *
 * Requires the `playwright` Node package and a Chromium build. The runner
 * script (`scripts/e2e.sh`) locates both from the local Playwright cache; no
 * network access or package downloads happen at test time.
 */
"use strict";

const { spawn } = require("child_process");
const fs = require("fs");
const os = require("os");
const path = require("path");
const { chromium } = require("playwright");

function findChromium() {
  if (process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE) {
    return process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE;
  }
  const cache = path.join(os.homedir(), "Library", "Caches", "ms-playwright");
  const candidates = [];
  for (const name of fs.existsSync(cache) ? fs.readdirSync(cache) : []) {
    if (!name.startsWith("chromium_headless_shell-")) continue;
    const revision = Number(name.split("-").pop());
    const executable = path.join(cache, name, "chrome-headless-shell-mac-arm64", "chrome-headless-shell");
    if (Number.isFinite(revision) && fs.existsSync(executable)) {
      candidates.push({ revision, executable });
    }
  }
  candidates.sort((a, b) => b.revision - a.revision);
  if (!candidates.length) {
    throw new Error("no cached Playwright Chromium headless shell found");
  }
  return candidates[0].executable;
}

function findServerBinary() {
  if (process.env.KINETIC_BIN) return process.env.KINETIC_BIN;
  for (const candidate of ["target/release/kinetic", "target/debug/kinetic"]) {
    if (fs.existsSync(candidate)) return candidate;
  }
  throw new Error("build the launcher first: cargo build --release");
}

function startServer(binary) {
  const child = spawn(binary, ["--no-open", "--port", "0"], {
    cwd: process.cwd(),
    env: { ...process.env },
    stdio: ["ignore", "pipe", "pipe"],
  });
  let output = "";
  let errors = "";
  child.stderr.on("data", (chunk) => { errors += chunk.toString(); });
  child.stdout.on("data", (chunk) => { output += chunk.toString(); });
  return new Promise((resolve, reject) => {
    const deadline = Date.now() + 30_000;
    const timer = setInterval(() => {
      const match = output.match(/KINETIC_URL=(\S+)/);
      if (match) {
        clearInterval(timer);
        resolve({ child, url: match[1] });
        return;
      }
      if (child.exitCode !== null) {
        clearInterval(timer);
        reject(new Error(`server exited early: ${errors || output}`));
        return;
      }
      if (Date.now() > deadline) {
        clearInterval(timer);
        child.kill("SIGTERM");
        reject(new Error(`server did not start: ${errors || output}`));
      }
    }, 100);
  });
}

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

async function main() {
  const binary = findServerBinary();
  const executablePath = findChromium();
  const { child, url } = await startServer(binary);
  const artifacts = path.join("e2e", "artifacts");
  fs.mkdirSync(artifacts, { recursive: true });
  const browser = await chromium.launch({ headless: true, executablePath });
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } });
  const consoleErrors = [];
  page.on("console", (message) => {
    if (message.type() === "error") consoleErrors.push(`console: ${message.text()}`);
  });
  page.on("pageerror", (error) => consoleErrors.push(`pageerror: ${error.message}`));
  try {
    await page.goto(url, { waitUntil: "domcontentloaded", timeout: 30_000 });
    await page.waitForFunction(() => {
      const s = window.__kinetic;
      return s && s.robot && document.querySelectorAll("#joint-list input[type=range]").length === 6;
    }, null, { timeout: 20_000 });
    assert((await page.locator("#connection-status").textContent()).includes("online"), "SSE did not connect");
    assert((await page.locator("#obstacle-list .obstacle").count()) === 2, "demo obstacles missing");
    assert((await page.locator("#goal-joint-list input[type=range]").count()) >= 5, "goal controls missing");

    // Move a joint and verify the clearance query round-trips.
    await page.locator("#joint-list input[type=range]").nth(2).evaluate((element) => {
      element.value = String(Number(element.value) + 0.05);
      element.dispatchEvent(new Event("input", { bubbles: true }));
    });
    await page.waitForTimeout(350);
    assert((await page.locator("#clearance-readout").textContent()).startsWith("clearance"), "clearance did not update");

    // First plan.
    await page.click("#plan-button");
    await page.waitForFunction(() => window.__kinetic && window.__kinetic.result && !window.__kinetic.busy, null, { timeout: 30_000 });
    let result = await page.evaluate(() => window.__kinetic.result);
    assert(result.success === true, `first plan failed: ${result.message}`);
    assert(result.path_valid === true, "first path is not collision-free");
    assert(result.validation && result.validation.valid === true, "trajectory validation failed");
    assert(result.trajectory && result.trajectory.samples.length > 2, "trajectory missing");
    const duration = result.trajectory.duration;
    assert(duration > 0, "trajectory has no duration");

    // Playback advances the clock.
    await page.click("#play-button");
    await page.waitForTimeout(400);
    const played = await page.locator("#time-readout").textContent();
    assert(played !== "0.00s", "playback did not advance");

    // Render preview.
    await page.click("#snapshot");
    await page.waitForFunction(() => {
      const image = document.querySelector("#render-preview");
      return image && image.naturalWidth >= 64;
    }, null, { timeout: 20_000 });
    await page.screenshot({ path: path.join(artifacts, "studio-plan.png") });

    // Edit obstacles: remove one, add one, replan and validate again.
    await page.locator("#obstacle-list .obstacle .remove").nth(0).click();
    await page.click("#add-box");
    assert((await page.locator("#obstacle-list .obstacle").count()) === 2, "obstacle edit did not apply");
    await page.click("#plan-button");
    await page.waitForFunction(() => window.__kinetic && window.__kinetic.result && !window.__kinetic.busy, null, { timeout: 30_000 });
    result = await page.evaluate(() => window.__kinetic.result);
    assert(result.success === true, `replan failed: ${result.message}`);
    assert(result.path_valid === true, "replanned path is not collision-free");
    assert(result.validation && result.validation.valid === true, "replanned trajectory invalid");

    // Exercise pose-goal IK through the UI.
    await page.click("#goal-pose-tab");
    await page.fill("#goal-x", "0.35");
    await page.fill("#goal-y", "0.15");
    await page.fill("#goal-z", "1.15");
    await page.click("#solve-goal");
    await page.waitForFunction(() => {
      const s = window.__kinetic;
      return s && s.goalMode === "joints" && s.goalQ && s.goalQ.length === 6;
    }, null, { timeout: 20_000 });
    // Reach task through the task API/UI.
    await page.click("#goal-pose-tab");
    await page.fill("#goal-x", "0.35");
    await page.fill("#goal-y", "0.15");
    await page.fill("#goal-z", "1.15");
    await page.click("#task-reach");
    await page.waitForFunction(() => {
      const s = window.__kinetic;
      return s && s.result && s.result.kind === "reach" && !s.busy;
    }, null, { timeout: 30_000 });
    const taskResult = await page.evaluate(() => window.__kinetic.result);
    assert(taskResult.success === true, `reach task failed: ${taskResult.message}`);
    assert(taskResult.stages && taskResult.stages.every((stage) => stage.reached), "task stage failed");
    assert(taskResult.validation && taskResult.validation.valid === true, "task trajectory invalid");
    await page.screenshot({ path: path.join(artifacts, "studio-task.png") });

    // Switch to the mobile scene and plan it.
    await page.selectOption("#robot-select", "mobile");
    await page.waitForFunction(() => window.__kinetic && window.__kinetic.robot && window.__kinetic.robot.name === "mobile", null, { timeout: 20_000 });
    await page.waitForFunction(() => !window.__kinetic.busy, null, { timeout: 20_000 });
    await page.click("#plan-button");
    await page.waitForFunction(() => window.__kinetic && window.__kinetic.result && !window.__kinetic.busy, null, { timeout: 45_000 });
    const mobileResult = await page.evaluate(() => window.__kinetic.result);
    assert(mobileResult.success === true, `mobile plan failed: ${mobileResult.message}`);
    assert(mobileResult.path_valid === true, "mobile path is not collision-free");
    assert(mobileResult.validation && mobileResult.validation.valid === true, "mobile trajectory invalid");
    await page.screenshot({ path: path.join(artifacts, "studio-mobile.png") });

    assert(consoleErrors.length === 0, `console errors: ${consoleErrors.join("; ")}`);
    await page.screenshot({ path: path.join(artifacts, "studio-final.png") });
    console.log("Playwright Studio flow passed");
    console.log(`screenshots: ${artifacts}/studio-plan.png, ${artifacts}/studio-final.png`);
  } finally {
    await browser.close();
    child.kill("SIGTERM");
  }
}

main().catch((error) => {
  console.error(error.stack || error.message);
  process.exit(1);
});
