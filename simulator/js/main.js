// Entry point: layout, mode switching and the simulation loop.
import {$, app, hooks} from "./app.js";
import {initLayout, setChip, showAlert} from "./ui.js";
import {showRobotLink} from "./robot-link.js";
import {drawRobot, renderScene} from "./scene.js";
import {drawTopView} from "./topview.js";
import {updateTelemetry} from "./telemetry.js";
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

function drawFrame(frame) {
  drawRobot(frame);  // also sets frame.support.level for the views below
  showJointAngles(frame);
  drawTopView(frame);
  updateTelemetry(frame);
  recordMargin(frame);
  updateStabilityStats();
  drawMarginChart();
  status.hidden = true;  // shown only for connection / simulation errors
  showServerState(true);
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

// One request at a time; fixed 20 ms robot timestep.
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

function animate() {
  renderScene();
  updateHud();
  updatePadPanel();
  requestAnimationFrame(animate);
}
loadParameters().then(loadServos).then(loadPoses).then(() => showRobotLink(false)).then(tick).catch(error => {
  showError(`Simulation error: ${error.message}. Reload to retry.`);
});
animate();
