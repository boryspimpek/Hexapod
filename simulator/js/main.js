// Entry point: layout, mode switching and the simulation loop.
import {$, app, hooks, loadStored, store} from "./app.js";
import {initLayout, setChip, showAlert} from "./ui.js";
import {showRobotLink} from "./robot-link.js";
import {drawRobot, renderScene, sceneChanged, setLite} from "./scene.js";
import {drawTopView} from "./topview.js";
import {noteFrame, updateTelemetry} from "./telemetry.js";
import {recordMargin, updateStabilityStats, drawMarginChart} from "./stability.js";
import {clearKeys} from "./input.js";
import {updateHud} from "./hud.js";
import {updatePadPanel} from "./pad-panel.js";
import {stepPadButtons} from "./pad-buttons.js";
import {loadParameters, walkTick, leaveDriveMode, showJointAngles} from "./drive.js";
import {loadServos, servoTick, enterServoMode, leaveServoMode} from "./servos.js";
import {loadPoses, setLibraryMode} from "./library.js";

const status = $("status");
initLayout();
setLibraryMode(app.mode);
// Lite view, remembered on each device: no shadows, fewer pixels, 30 frames a second.
const liteInput = $("lite-view");
liteInput.checked = loadStored("lite", false) === true;
setLite(liteInput.checked);
liteInput.addEventListener("change", () => { setLite(liteInput.checked); store("lite", liteInput.checked); });

let serverOk = null;
function showServerState(ok, message = "") {
  if (ok === serverOk && ok) return;
  serverOk = ok;
  setChip("chip-server", ok ? "ok" : "error", ok ? "Connected" : "Error", message || "Simulator server");
}
function showError(message) {
  status.className = "warning"; status.hidden = false;
  status.textContent = message;
  showServerState(false, message);
}

// Every frame moves the model and adds to the chart; drawViews() draws the newest one.
let latest = null;
function drawFrame(frame) {
  drawRobot(frame);  // also sets frame.support.level for the views below
  recordMargin(frame);
  noteFrame();
  latest = frame;
  status.hidden = true;  // shown only for connection / simulation errors
  showServerState(true);
}

// With the screen: the 3D and 2D views once per new frame (or camera move), in the Lite view
// at most 30 times a second; the numbers, the chart and the joint angles 5 times a second,
// and only those that can be seen.
const LITE_INTERVAL = 1000 / 30, STATS_INTERVAL = 200;  // ms
const visible = id => $(id).checkVisibility?.() ?? true;
let drawn = null, viewsAt = -Infinity, statsAt = -Infinity;
function drawViews(now) {
  const fresh = latest !== drawn;
  if ((fresh || sceneChanged()) && !(app.lite && now - viewsAt < LITE_INTERVAL - 2)) {
    renderScene();
    if (fresh) drawTopView(latest);
    drawn = latest;
    viewsAt = now;
  }
  if (!latest || now - statsAt < STATS_INTERVAL) return;
  statsAt = now;
  updateTelemetry(latest);
  if (visible("tbl")) showJointAngles(latest);
  if (visible("stability-stats")) updateStabilityStats();
  drawMarginChart();  // nothing when the card is closed
}

// "walk" is Drive in the UI, "servos" is Pose.
function setMode(next) {
  if (next === app.mode) return;
  app.mode = next;
  document.querySelectorAll('input[name="app-mode"]').forEach(input => { input.checked = input.value === next; });
  document.querySelectorAll(".walk-only").forEach(el => { el.hidden = next !== "walk"; });
  document.querySelectorAll(".servo-only").forEach(el => { el.hidden = next !== "servos"; });
  clearKeys();
  showAlert("");
  setLibraryMode(next);
  // Switching the mode always ends LIVE: the robot never starts doing something else.
  if (next === "servos") { leaveDriveMode(); enterServoMode(); }
  else leaveServoMode();
  showRobotLink(false);
}
hooks.setMode = setMode;
document.querySelectorAll('input[name="app-mode"]').forEach(input =>
  input.addEventListener("change", () => { setMode(input.value); input.blur(); }));
document.querySelectorAll(".view-toolbar input").forEach(input =>
  input.addEventListener("change", () => input.blur()));  // keep WASD for driving

// One request at a time, every 20 ms when the computer keeps up (drive.js walkTick).
async function tick() {
  const started = performance.now();
  const mode = app.mode;
  try {
    stepPadButtons();
    const frame = mode === "servos" ? await servoTick() : await walkTick();
    if (frame) drawFrame(frame);
  } catch (error) {
    if (mode === "walk") clearKeys();
    showError(`Simulation error: ${error.message}`);
  } finally {
    setTimeout(tick, Math.max(0, 20 - (performance.now() - started)));
  }
}

function animate(now) {
  drawViews(now);
  updateHud();
  updatePadPanel();
  requestAnimationFrame(animate);
}
loadParameters().then(loadServos).then(loadPoses).then(() => showRobotLink(false)).then(tick).catch(error => {
  showError(`Simulation error: ${error.message}. Reload to retry.`);
});
requestAnimationFrame(animate);
