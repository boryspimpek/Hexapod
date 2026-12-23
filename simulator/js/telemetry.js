// Telemetry: the line of numbers under the 3D view, the same in both modes.
import {$, JOINTS, LEG_NAMES} from "./app.js";
import {stabilityReading} from "./stability.js";

const NONE = "—";
const cell = name => $(`tm-${name}`);
function show(element, text, state = "") {
  if (element.textContent !== text) element.textContent = text;
  if (element.className !== state) element.className = state;
}
// Always with a sign and the same width, so the digits do not jump.
function signed(value, digits, width, unit) {
  const rounded = Number(value.toFixed(digits));
  return `${rounded < 0 ? "−" : "+"}${Math.abs(rounded).toFixed(digits)}`.padStart(width) + unit;
}

const contacts = Object.fromEntries(LEG_NAMES.map(name => {
  const box = document.createElement("span");
  box.textContent = name.toUpperCase();
  cell("contact").append(box);
  return [name, box];
}));

let lastFrameAt = null, period = 20;  // ms between frames, averaged
// Called with every frame; the numbers are shown less often (updateTelemetry).
export function noteFrame() {
  const now = performance.now();
  if (lastFrameAt !== null) period += (Math.min(now - lastFrameAt, 1000) - period) * 0.05;
  lastFrameAt = now;
}
export function updateTelemetry(frame) {
  const walking = frame.ramp > 0, support = frame.support;
  show(cell("gait"), frame.mode === "servos" ? NONE : frame.gait);
  show(cell("phase"), walking ? frame.phase.toFixed(2) : NONE);
  // Shorter than the slider with the stick part way or where a leg cannot reach. Standing:
  // the step straight ahead with these sliders.
  show(cell("step"), (frame.step == null ? NONE : `${Math.round(frame.step)} mm`).padEnd(6));
  const {label, value} = stabilityReading(support);
  show(cell("margin-label"), value === null ? "CoM margin" : label);
  show(cell("margin"), value === null ? NONE.padEnd(8) : `${value.toFixed(1)} mm`.padStart(8), value === null ? "" : support.level);
  for (const name of LEG_NAMES) contacts[name].classList.toggle("on", support.feet.includes(name));
  const limited = LEG_NAMES.flatMap(name => JOINTS.filter((_, i) => frame.legs[name].limited[i])
    .map(joint => `${name.toUpperCase()} ${joint}`));
  show(cell("limits"), limited.length > 1 ? `${limited.length} joints` : limited[0] || "none", limited.length ? "limit" : "");
  cell("limits").title = limited.join(", ");
  show(cell("height"), `${(support.com[2] - support.com_ground[2]).toFixed(0)} mm`.padStart(6));
  const [roll, pitch] = frame.body_rotation, {position, yaw} = frame.odometry;
  show(cell("roll"), signed(roll, 1, 5, "°"));
  show(cell("pitch"), signed(pitch, 1, 5, "°"));
  show(cell("heading"), signed(Math.atan2(Math.sin(yaw), Math.cos(yaw)) * 180 / Math.PI, 1, 6, "°"));
  show(cell("x"), signed(position[0], 0, 5, " mm"));
  show(cell("y"), signed(position[1], 0, 5, " mm"));
  show(cell("frame"), `${period.toFixed(0)} ms`.padStart(6));
}
