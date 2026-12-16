// Pose mode (internally "servos"): one slider per servo or foot, the "All legs"
// offset. The server owns the slider state (shared by all tabs) and, when the robot
// switch is on, streams it to the ESP.
import {$, app, clamp, LEG_NAMES, postJSON} from "./app.js";
import {servoOps, pending, discardPendingEdits, flushPendingTargets, flushPendingOffset,
        nextServoOp} from "./servo-queue.js";
import {applyLibraryFrame, isLibraryOp, playback, showLibraryError} from "./library.js";
import {showMotion} from "./pad-buttons.js";
import {onRobotSwitch, showRobotLink} from "./robot-link.js";
import {showAlert} from "./ui.js";

const servoRows = {};          // id -> {spec, row, range, number, logical}
const servoPose = $("servo-pose");
// "All legs": one offset [dx, dy, dz] added to every foot (leg axes, like XYZ),
// from the pose at the first move; the server resets it after any other change.
const OFFSET_AXES = [
  {label: "x", hint: "all feet forward + (body back) / back −", min: -100, max: 100},
  {label: "y", hint: "wider + / narrower −", min: -100, max: 100},
  {label: "z", hint: "feet up + (body down) / down −", min: -150, max: 150},
];
const offsetInputs = [];       // [{range, number}] per axis
let shownOffset = [0, 0, 0];
// XYZ mode: foot position in the leg's IK axes (from the coxa joint, axes parallel
// to the body, +y outward), as stored in poses.json "feet". The server solves IK.
const FOOT_AXES = [
  {label: "x", hint: "forward + / back −", min: -200, max: 200},
  {label: "y", hint: "outward + / inward −", min: -60, max: 250},
  {label: "z", hint: "up + / down −", min: -220, max: 150},
];
const footRows = {};           // leg -> {inputs: [{range, number}], angles, error}
let feetErrors = {};           // leg -> message from the server (unreachable / limits)
let feetTarget = null;         // last server foot targets, base for a new slider move
const specsByLeg = {};         // leg -> servo specs (for the small angle readout)
const LEGENDS = {
  xyz: "x / y / z = foot position in mm from the coxa joint, in the leg's own axes: the same on every leg (y is always outward). Small print: logical angle and the command sent to ESP.",
  angles: "Slider = logical angle (no trim, no inversion; same on every leg, as in the Drive table). Small print: command sent to ESP.",
};

function setSliderMode(next) {
  $("feet-sliders").hidden = next !== "xyz";
  $("servo-sliders").hidden = next !== "angles";
  $("servo-legend").textContent = LEGENDS[next];
  $("servo-unit").textContent = next === "xyz" ? "foot position mm" : "logical angle °";
}
document.querySelectorAll('input[name="slider-mode"]').forEach(input =>
  input.addEventListener("change", () => { setSliderMode(input.value); input.blur(); }));
setSliderMode("xyz");

// Sliders show logical angles (no trim, no inversion: same on every leg);
// the server and the ESP still work in servo commands.
const logicalAngle = (spec, command) =>
  spec.inverted ? 180 - (command - spec.trim) : command - spec.trim;
const commandAngle = (spec, logical) =>
  spec.inverted ? 180 - logical + spec.trim : logical + spec.trim;
const logicalRange = spec => {
  const [a, b] = [logicalAngle(spec, spec.min), logicalAngle(spec, spec.max)];
  return [Math.min(a, b), Math.max(a, b)];
};

export async function loadServos() {
  const response = await fetch("/api/servos", {signal: AbortSignal.timeout(3000)});
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  const config = await response.json();
  $("servo-esp").textContent = `ESP ${config.esp}`;
  $("servo-speed").textContent = config.max_speed;
  buildFootSliders(config.servos);
  const container = $("servo-sliders");
  for (const leg of LEG_NAMES) {
    const group = document.createElement("div");
    group.className = "servo-leg";
    group.innerHTML = `<h3>${leg.toUpperCase()}</h3>`;
    for (const spec of config.servos.filter(s => s.leg === leg)) {
      const row = document.createElement("div");
      row.className = "servo-row" + (spec.active ? "" : " inactive");
      const id = `servo-${spec.id}`;
      const [lo, hi] = logicalRange(spec);
      row.innerHTML = `<label for="${id}">${spec.joint} <small>#${spec.id} · ${lo}–${hi}°${
        spec.inverted ? " · inv" : ""}${spec.trim ? ` · trim ${spec.trim > 0 ? "+" : ""}${spec.trim}` : ""}${
        spec.active ? "" : " · inactive"}</small></label>
        <input type="number" min="${lo}" max="${hi}" step="0.1" aria-label="${leg} ${spec.joint} logical angle">
        <input type="range" id="${id}" min="${lo}" max="${hi}" step="0.1">
        <span class="servo-logical"></span>`;
      const [number, range] = [row.querySelector('input[type="number"]'), row.querySelector('input[type="range"]')];
      const entry = servoRows[spec.id] = {spec, row, range, number, logical: row.querySelector(".servo-logical")};
      const apply = logical => {
        if (!Number.isFinite(logical) || app.locked) return;
        const value = clamp(commandAngle(spec, clamp(logical, lo, hi)), spec.min, spec.max);
        if (Object.keys(pending.feet).length) flushPendingTargets();  // XYZ moves made before go first
        flushPendingOffset();
        pending.targets[spec.id] = value;
        showServoValue(entry, value);
      };
      range.addEventListener("input", () => apply(Number(range.value)));
      number.addEventListener("change", () => apply(Number(number.value)));
      showServoValue(entry, config.start[spec.id]);
      group.appendChild(row);
    }
    container.appendChild(group);
  }
}
function buildFootSliders(servos) {
  const container = $("feet-sliders");
  for (const leg of LEG_NAMES) {
    specsByLeg[leg] = servos.filter(s => s.leg === leg);
    const group = document.createElement("div");
    group.className = "servo-leg";
    group.innerHTML = `<h3>${leg.toUpperCase()}</h3>`;
    const inputs = FOOT_AXES.map((axis, index) => {
      const row = document.createElement("div");
      row.className = "servo-row";
      const id = `foot-${leg}-${axis.label}`;
      row.innerHTML = `<label for="${id}">${axis.label} <small>${axis.hint} · mm</small></label>
        <input type="number" min="${axis.min}" max="${axis.max}" step="0.1" aria-label="${leg} foot ${axis.label} in mm">
        <input type="range" id="${id}" min="${axis.min}" max="${axis.max}" step="0.5">`;
      const [number, range] = [row.querySelector('input[type="number"]'), row.querySelector('input[type="range"]')];
      const apply = value => {
        const base = pending.feet[leg] || feetTarget?.[leg];
        if (!Number.isFinite(value) || !base || app.locked) return;
        flushPendingTargets();  // angle moves made before this one go first
        flushPendingOffset();
        const point = [...base];
        point[index] = clamp(value, axis.min, axis.max);
        pending.feet[leg] = point;
        showFoot(leg, point);
        // Linked legs copy this axis, mirrored: left/right share x, y, z (y is
        // outward on both sides); front/rear flip the sign of x.
        for (const other of linkedLegs(leg)) {
          const otherBase = pending.feet[other] || feetTarget?.[other];
          if (!otherBase) continue;
          const mirrored = [...otherBase];
          mirrored[index] = index === 0 && other[1] !== leg[1] ? -point[0] : point[index];
          pending.feet[other] = mirrored;
          showFoot(other, mirrored);
        }
      };
      range.addEventListener("input", () => apply(Number(range.value)));
      number.addEventListener("change", () => apply(Number(number.value)));
      group.appendChild(row);
      return {range, number};
    });
    const angles = document.createElement("p");
    angles.className = "foot-angles";
    const error = document.createElement("p");
    error.className = "foot-error"; error.setAttribute("role", "status"); error.hidden = true;
    group.append(angles, error);
    footRows[leg] = {inputs, angles, error};
    container.appendChild(group);
  }
}
let linkMode = "none";
document.querySelectorAll('input[name="link-mode"]').forEach(input =>
  input.addEventListener("change", () => { linkMode = input.value; input.blur(); }));
function linkedLegs(leg) {
  const [side, end] = leg;  // "lf" -> "l", "f"
  if (linkMode === "lr") return [(side === "l" ? "r" : "l") + end];
  if (linkMode === "fr") return [side + (end === "f" ? "r" : "f")];
  if (linkMode === "all") return LEG_NAMES.filter(other => other !== leg);
  return [];
}
function showFoot(leg, point) {
  footRows[leg].inputs.forEach(({range, number}, i) => {
    if (document.activeElement !== number) number.value = point[i].toFixed(1);
    if (document.activeElement !== range || !(leg in pending.feet)) range.value = point[i];
  });
}
// Small print under XYZ sliders: logical angle and servo command per joint (debugging).
function showFootAngles(leg, frame) {
  footRows[leg].angles.innerHTML = specsByLeg[leg].map(spec => {
    const command = frame.servo_target[spec.id], current = frame.servo_current[spec.id];
    const limited = command <= spec.min + 1e-6 || command >= spec.max - 1e-6;
    const moving = Math.abs(current - command) > 0.05 ? "…" : "";
    const text = `${spec.joint} ${logicalAngle(spec, command).toFixed(1)}° (cmd ${command.toFixed(1)})${moving}`;
    return limited ? `<span class="limit">${text}</span>` : text;
  }).join(" · ");
  const message = feetErrors[leg] || "";
  footRows[leg].error.textContent = message;
  footRows[leg].error.hidden = !message;
}
function showServoValue(entry, command, current = command) {
  const {spec} = entry;
  const logical = logicalAngle(spec, command);
  if (document.activeElement !== entry.number) entry.number.value = logical.toFixed(1);
  if (document.activeElement !== entry.range || !(spec.id in pending.targets)) entry.range.value = logical;
  const moving = Math.abs(current - command) > 0.05
    ? ` · now ${logicalAngle(spec, current).toFixed(1)}°` : "";
  entry.logical.textContent = `command ${command.toFixed(1)}°${moving}`;
  entry.row.classList.toggle("limited", command <= spec.min + 1e-6 || command >= spec.max - 1e-6);
}
function updateServoPanel(frame) {
  for (const [id, entry] of Object.entries(servoRows)) {
    if (id in pending.targets) continue;  // the user's newer value wins
    showServoValue(entry, frame.servo_target[id], frame.servo_current[id]);
  }
  feetTarget = frame.feet_target;
  for (const leg of Object.keys(footRows)) {
    if (!(leg in pending.feet)) showFoot(leg, frame.feet_target[leg]);  // the user's newer value wins
    showFootAngles(leg, frame);
  }
  if (!servoOps.some(op => op.path === "/api/servos/sending")) showRobotLink(frame.sending);
  if (pending.offset === null && !servoOps.some(op => op.path === "/api/servos/offset"))
    showOffset(frame.feet_offset ?? [0, 0, 0]);
  // Body tilt from the feet: where a rigid robot would come to rest on flat ground.
  const [roll, pitch] = frame.body_rotation;
  const feet = [...frame.support.feet.map(name => name.toUpperCase()),
                ...(frame.support.body?.length ? ["body"] : [])].join(" ");
  servoPose.textContent = frame.tipping
    ? "Would tip over: CoM is outside every support triangle."
    : `Resting on ${feet} · roll ${roll.toFixed(1)}° · pitch ${pitch.toFixed(1)}°`;
  servoPose.classList.toggle("warning", frame.tipping);
}
onRobotSwitch("servos", enabled =>
  servoOps.push({path: "/api/servos/sending", body: {enabled}}));

export function enterServoMode() {
  servoOps.length = 0;
  pending.offset = null;
  // Sliders start from the pose the Drive mode is showing right now.
  if (app.lastWalkFrame) {
    const legs = Object.fromEntries(Object.entries(app.lastWalkFrame.legs)
      .map(([name, leg]) => [name, leg.geometric_angles]));
    servoOps.push({path: "/api/servos/load-pose", body: {legs}});
  }
}
export function leaveServoMode() {
  postJSON("/api/servos/sending", {enabled: false}).catch(() => {});
  showMotion(null, false);
}

// All legs: every foot moves by the same offset (server-side FK -> IK, all or nothing).
function showOffset(offset) {
  shownOffset = [...offset];
  offsetInputs.forEach(({range, number}, i) => {
    if (document.activeElement !== range) range.value = offset[i];
    if (document.activeElement !== number) number.value = Math.round(offset[i]);
  });
}
OFFSET_AXES.forEach((axis, index) => {
  const row = document.createElement("div");
  row.className = "servo-row";
  const id = `all-legs-${axis.label}`;
  row.innerHTML = `<label for="${id}">${axis.label} <small>${axis.hint}</small></label>
    <input type="number" min="${axis.min}" max="${axis.max}" step="1" value="0" aria-label="All legs ${axis.label} offset in mm">
    <input type="range" id="${id}" min="${axis.min}" max="${axis.max}" step="1" value="0">`;
  const [number, range] = [row.querySelector('input[type="number"]'), row.querySelector('input[type="range"]')];
  const apply = value => {
    if (!Number.isFinite(value) || app.locked) return;
    flushPendingTargets();  // single-leg moves made before this one go first
    const offset = [...(pending.offset || shownOffset)];
    offset[index] = clamp(Math.round(value), axis.min, axis.max);
    pending.offset = offset;
    showOffset(offset);
  };
  range.addEventListener("input", () => apply(Number(range.value)));
  number.addEventListener("change", () => apply(Number(number.value)));
  offsetInputs.push({range, number});
  $("all-legs").appendChild(row);
});
$("servo-start-pose").addEventListener("click", () => {
  discardPendingEdits();
  servoOps.push({path: "/api/servos/start-pose", body: {}});
});

// One Pose-mode request; returns the frame to draw, or null.
export async function servoTick() {
  const op = nextServoOp();
  const response = await postJSON(op.path,
    {...op.body, odometry: app.walk.odometry, gait: app.walk.gait});
  const frame = await response.json();
  if (!response.ok) {
    if (op.path === "/api/servos/sending") showRobotLink(false);
    // Show the problem where it was caused and keep the preview running.
    const message = frame.error || `HTTP ${response.status}`;
    if (isLibraryOp(op.path)) showLibraryError(message);
    else showAlert(message);
    return null;
  }
  if (op.path === "/api/servos/feet") {
    for (const leg of Object.keys(op.body.feet)) feetErrors[leg] = frame.feet_errors?.[leg] || "";
  } else if (op.path !== "/api/servos/frame") {
    feetErrors = {};  // any other change of the targets starts from a valid pose
  }
  if (frame.notice) showAlert("");
  applyLibraryFrame(op, frame);
  if (app.mode !== "servos") return null;
  showMotion(...playback(frame));
  updateServoPanel(frame);
  return frame;
}
