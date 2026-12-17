// Drive mode (internally "walk"): gait parameters, the walking simulation step and
// the joint-angle table. In the preview each browser tab owns its motion state. With
// the robot switch on (LIVE) the server runs the same motion and sends it to the robot;
// this tab then only supplies the sticks and settings and draws the returned frames.
import {$, app, JOINTS, LEG_NAMES, postJSON} from "./app.js";
import {controls} from "./input.js";
import {gaitButton, onDriveMotion, showMotion} from "./pad-buttons.js";
import {followSequence} from "./library.js";
import {resetFollow} from "./scene.js";
import {clearTopView} from "./topview.js";
import {resetMarginChart} from "./stability.js";
import {onRobotSwitch, showRobotLink} from "./robot-link.js";
import {hideAlert, showAlert} from "./ui.js";

const TIMESTEP = .02;  // s, fixed robot timestep of one walkTick
export const parameters = {};
const parameterRows = {};  // name -> {spec, input, output}
let stanceSeconds = 1;  // Start pose transition, replaced by the value from robot/config.py
const gaitSelect = $("gait-select");
const PARAMETER_LABELS = {  // name -> [label, what the tooltip adds to the name in robot/config.py]
  trot_gait_speed: ["Trot rate", "gait cycles per second"],
  crawl_gait_speed: ["Crawl rate", "gait cycles per second"],
  step_length: ["Step length", "the longest step; the one in use is shown under the view"],
  step_height: ["Step height", "how high a foot is lifted"],
  z_height: ["Foot height z", "feet relative to the body: lower = higher body"],
  x_offset_front: ["Foot offset X", "mirrored for the rear legs"],
  y_offset_front: ["Foot offset Y", "the same for the rear legs"],
};

export async function loadParameters() {
  const gaitResponse = await fetch("/api/gaits", {signal: AbortSignal.timeout(3000)});
  if (!gaitResponse.ok) throw new Error(`HTTP ${gaitResponse.status}`);
  const gaits = await gaitResponse.json();
  for (const name of gaits.names) gaitSelect.add(new Option(name, name));
  gaitSelect.value = gaits.default;
  app.walk.gait = app.walk.requested_gait = gaits.default;
  gaitSelect.addEventListener("change", () => {
    app.walk.requested_gait = gaitSelect.value;
    gaitSelect.blur();  // the arrow keys drive the robot again
  });
  const driveResponse = await fetch("/api/drive", {signal: AbortSignal.timeout(3000)});
  if (!driveResponse.ok) throw new Error(`HTTP ${driveResponse.status}`);
  stanceSeconds = (await driveResponse.json()).transition;
  const response = await fetch("/api/parameters", {signal: AbortSignal.timeout(3000)});
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  const specs = await response.json();
  for (const [name, spec] of Object.entries(specs)) {
    if (name === "x_offset_rear" || name === "y_offset_rear") continue;
    const row = document.createElement("div");
    row.className = "parameter-row";
    const label = document.createElement("label");
    label.htmlFor = name;
    const [text, hint] = PARAMETER_LABELS[name] || [name, ""];
    label.textContent = text;
    label.title = `${name}: ${hint}`;
    const output = document.createElement("output");
    output.htmlFor = name;
    const input = document.createElement("input");
    input.type = "range";
    input.id = name;
    input.min = spec.min;
    input.max = spec.max;
    input.step = spec.step;
    input.value = spec.default;
    parameterRows[name] = {spec, input, output};
    input.addEventListener("input", () => {
      const goingBack = app.stopped && STANCE.includes(name);  // the robot moves first
      if (goingBack) poseChange = {leave_pose: true};
      if (goingBack || app.locked) setParameter(name, parameters[name]);  // dragged into a lock
      else changeParameter(name, Number(input.value));
    });
    setParameter(name, spec.default);
    row.append(label, input, output);
    $("gait-parameters").appendChild(row);
  }
  $("walk-start-pose").addEventListener("click", event => {
    moveToStartPose();
    poseChange = {leave_pose: true};
    event.currentTarget.blur();  // the keyboard drives the robot again
  });
  // The other half of the sliders: everything that Start pose leaves alone.
  $("walk-reset-gait").addEventListener("click", event => {
    for (const [name, {spec}] of Object.entries(parameterRows))
      if (!STANCE.includes(name)) setParameter(name, spec.default);
    event.currentTarget.blur();
  });
}

function changeParameter(name, value) {
  if (stanceMove) delete stanceMove.from[name];  // a manual change wins over Start pose
  if (STANCE.includes(name)) poseChange = {leave_pose: true};
  setParameter(name, value);
}
function setParameter(name, value) {
  const {spec, input, output} = parameterRows[name];
  parameters[name] = value;
  input.value = value;
  output.textContent = `${Number(input.value)} ${spec.unit}`;  // rounded to the slider step
}

// Start pose: the sliders move smoothly to the height and foot offsets from robot/config.py
// (and the robot with them), the same stance as Start pose in Pose mode; gait, speeds and
// step sizes stay as set.
const STANCE = ["z_height", "x_offset_front", "y_offset_front"];
let stanceMove = null;  // {from: {name: value}, started [ms]} while moving
function moveToStartPose() {
  stanceMove = {from: Object.fromEntries(STANCE.map(name => [name, parameters[name]])),
                started: performance.now()};
}
function stepStance() {
  if (!stanceMove) return;
  const elapsed = (performance.now() - stanceMove.started) / 1000;
  const t = stanceSeconds > 0 ? Math.min(1, elapsed / stanceSeconds) : 1;
  const s = t * t * (3 - 2 * t);
  for (const [name, from] of Object.entries(stanceMove.from)) {
    const end = parameterRows[name].spec.default;
    setParameter(name, t === 1 ? end : from + (end - from) * s);
  }
  if (t === 1) stanceMove = null;
}

// Saved poses and sequences from the pad buttons: the server moves the robot and holds the
// (last) pose (robot/pose_hold.py). Then a stick or a change of the stance gives it back to
// walking. The latest wish goes with the next step: pose_request, leave_pose or stop_pose.
let poseChange = {};
onDriveMotion(change => { poseChange = change; });
$("motion-stop").addEventListener("click", event => {
  if (app.mode !== "walk") return;
  poseChange = {stop_pose: true};
  event.currentTarget.blur();  // the keyboard drives the robot again
});
function showPose(pose) {
  const stopped = pose?.kind === "stopped";
  const action = pose?.to && !stopped ? `${pose.kind}:${pose.name}` : null;
  const finished = Boolean(action) && !pose.steps.length && pose.elapsed >= pose.duration;
  showMotion(action, Boolean(action) && !finished, stopped);
  followSequence(action && pose.kind === "sequence" && !finished
    ? {name: pose.name, step: pose.count - pose.steps.length, count: pose.count, pose: pose.pose}
    : null, finished);
}

// Joint angles: requested -> after the limit, with the adjustment.
const angleRows = {};
for (const name of LEG_NAMES) {
  const row = document.createElement("tr");
  row.innerHTML = `<td>${name.toUpperCase()}</td>${Array.from({length: 3}, () =>
    '<td class="angle-cell"><span class="angle-before"></span><span class="angle-after"></span><span class="angle-delta"></span></td>'
  ).join("")}`;
  document.querySelector("#tbl tbody").appendChild(row);
  angleRows[name] = row;
}
export function showJointAngles(frame) {
  for (const [name, result] of Object.entries(frame.legs)) {
    JOINTS.forEach((joint, i) => {
      const cell = angleRows[name].children[i + 1];
      const requested = result.requested_angles[joint];
      const limitedAngle = result.geometric_angles[joint];
      const delta = limitedAngle - requested;
      cell.querySelector(".angle-before").textContent = requested.toFixed(1);
      cell.querySelector(".angle-after").textContent = `→ ${limitedAngle.toFixed(1)}`;
      cell.querySelector(".angle-delta").textContent = `Δ ${delta > 0 ? "+" : ""}${delta.toFixed(1)}`;
      cell.classList.toggle("limited", result.limited[i]);
    });
  }
}

// Reset position: the robot's world position and heading back to the start.
$("reset-position").addEventListener("click", event => {
  app.resetVersion++;
  delete app.walk.odometry;
  resetFollow();
  clearTopView();
  resetMarginChart();
  event.currentTarget.blur();  // the keyboard drives the robot again
});

// --- LIVE: the robot switch in Drive. ---
const owner = `${Date.now().toString(36)}-${Math.random().toString(36).slice(2)}`;  // this tab
let switchRequest = null;  // true / false: LIVE change to send with the next step
let liveError = "";
onRobotSwitch("walk", enabled => { switchRequest = enabled; });

function showLive(live) {
  app.live = live.active;
  if (switchRequest === null) showRobotLink(live.active, live.starting);
  if (!live.active && live.reason) showAlert(live.reason);
  else if (live.error && live.error !== liveError) showAlert(live.error);
  else if (!live.error && liveError) {
    const solved = liveError;  // long enough to read: a refused slider snaps back at once
    setTimeout(() => hideAlert(solved), 4000);
  }
  liveError = live.active ? live.error : "";
}
// Without waiting for the next step; if it fails, the server's watchdog stops the robot.
const stopLive = () => postJSON("/api/drive/stop", {owner}).catch(() => {});
export function leaveDriveMode() {
  if (app.live) stopLive();
  app.live = false; switchRequest = null; liveError = "";
  // A sequence in progress does not go on by itself after coming back to Drive.
  poseChange = app.locked ? {stop_pose: true} : {};
  showPose(null);
}
addEventListener("pagehide", () => {
  if (app.live) navigator.sendBeacon("/api/drive/stop", JSON.stringify({owner}));
});

// One walking step (fixed 20 ms robot timestep); returns the frame to draw, or null.
export async function walkTick() {
  stepStance();
  const requestVersion = app.resetVersion;
  const requestedGait = app.walk.requested_gait;
  const height = parameters.z_height;
  const starting = switchRequest === true;
  const path = starting ? "/api/drive/start" : switchRequest === false ? "/api/drive/stop"
    : app.live ? "/api/drive/frame" : "/api/frame";
  let change = {};
  if (switchRequest === null) [change, poseChange] = [poseChange, {}];
  switchRequest = null;
  let frame;
  try {
    const response = await postJSON(path,
      {...app.walk, ...controls(), gait_button: gaitButton(), ...parameters, ...change,
       elapsed: TIMESTEP, owner});
    frame = await response.json();
    if (!response.ok) throw new Error(frame.error || `HTTP ${response.status}`);
  } catch (error) {
    if (!starting && !change.pose_request) throw error;
    if (starting) showRobotLink(false);
    showAlert(error.message);
    return null;
  }
  if (app.mode !== "walk") {
    if (starting) stopLive();  // the mode was switched while LIVE was starting
    return null;
  }
  if (frame.live) {
    showLive(frame.live);
    if (!frame.legs) return null;  // LIVE is already over: go on with the preview
  }
  if (requestVersion !== app.resetVersion) return null;
  app.lastWalkFrame = frame;
  const latestRequestedGait = app.walk.requested_gait;
  app.walk = {odometry: frame.odometry,
              gait: frame.gait,
              requested_gait: latestRequestedGait !== requestedGait ? latestRequestedGait : frame.requested_gait,
              previous_gait_button: frame.previous_gait_button,
              phase: frame.phase, ramp: frame.ramp, direction: frame.direction, turn: frame.turn,
              reverse: frame.reverse, stride: frame.stride, turn_stride: frame.turn_stride,
              body_pose: frame.body_pose, contacts: frame.contacts, pose: frame.pose,
              previous_dpad: frame.previous_dpad};
  showPose(frame.pose);
  gaitSelect.value = app.walk.requested_gait;
  // Keep the slider and its label in sync with D-pad/keyboard height changes,
  // unless the slider itself has been moved since the request.
  if (frame.z_height !== height && parameters.z_height === height) {
    if (app.locked) setParameter("z_height", frame.z_height);
    else changeParameter("z_height", frame.z_height);
  }
  return frame;
}
