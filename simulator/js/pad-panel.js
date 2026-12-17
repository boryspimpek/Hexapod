// Controls panel, dropped from the pad chip in the top bar: a drawing of the pad with a
// callout for everything the simulator uses. It follows the real input (pad or keyboard),
// and the actions of □ ✕ ○ △ are chosen right in their callouts (pad-buttons.js).
import {$, app} from "./app.js";
import {inputSnapshot} from "./input.js";
import {shortName, statusText} from "./hud.js";
import {stopButtons} from "./pad-buttons.js";
import {ANCHORS, VIEW, bodySvg, liveSvg} from "./pad-drawing.js";

const panel = $("pad-panel");
const stage = $("pad-stage");
const toggle = $("chip-pad");
const drawing = $("pad-drawing");
drawing.innerHTML = bodySvg + liveSvg;
const keys = [...drawing.querySelectorAll("[data-key]")];
const sticks = [...drawing.querySelectorAll("[data-stick]")];
const STICK_TRAVEL = 13;  // drawing units
// What the sticks do: [action, details], normally and while R1 is held.
const STICK_TEXT = {
  left: {walk: ["Walk", "forward, back and sideways"], body: ["Tilt the body", "while R1 is held"]},
  right: {walk: ["Turn", "left and right"], body: ["Shift the body", "while R1 is held"]},
};

// --- Leader lines: from the pad straight out to its side, then to the callout. ---
const SVG = "http://www.w3.org/2000/svg";
const callout = name => stage.querySelector(`[data-callout="${name}"]`);
const lines = Object.fromEntries(Object.keys(ANCHORS).map(name => {
  const group = document.createElementNS(SVG, "g");
  group.append(document.createElementNS(SVG, "path"), document.createElementNS(SVG, "circle"));
  if (callout(name).hasAttribute("data-drive")) group.setAttribute("data-drive", "");
  $("pad-lines").append(group);
  return [name, group];
}));
function drawLines() {
  const origin = stage.getBoundingClientRect(), pad = drawing.getBoundingClientRect();
  const scale = pad.width / VIEW.width;
  const place = ([x, y]) => [pad.left - origin.left + (x - VIEW.x) * scale,
                             pad.top - origin.top + (y - VIEW.y) * scale];
  for (const [name, points] of Object.entries(ANCHORS)) {
    const box = callout(name).getBoundingClientRect();
    const right = box.left > pad.left;
    const leave = [right ? VIEW.x + VIEW.width - 4 : VIEW.x + 4, points.at(-1)[1]];
    const end = [(right ? box.left : box.right) - origin.left, box.top + box.height / 2 - origin.top];
    const [path, dot] = lines[name].children;
    path.setAttribute("d", `M${[...points, leave].map(place).concat([end])
      .map(point => point.map(v => v.toFixed(1)).join(" ")).join(" L")}`);
    const [cx, cy] = place(points[0]);
    dot.setAttribute("cx", cx); dot.setAttribute("cy", cy); dot.setAttribute("r", 3);
  }
}
new ResizeObserver(drawLines).observe(stage);

// --- Opening and closing. ---
let open = false;
function setOpen(next) {
  open = next;
  panel.classList.toggle("open", open);
  toggle.setAttribute("aria-expanded", String(open));
  // The keyboard drives the robot again.
  if (document.activeElement === toggle || panel.contains(document.activeElement))
    document.activeElement.blur();
  if (open) { drawLines(); updatePadPanel(); }
}
toggle.addEventListener("click", () => setOpen(!open));
$("pad-panel-close").addEventListener("click", () => setOpen(false));
addEventListener("keydown", event => {
  if (event.code !== "Escape" || !open) return;
  if (panel.contains(document.activeElement)) document.activeElement.blur();
  else setOpen(false);
});

// --- Live state, called with every screen frame. ---
let shown = "";
export function updatePadPanel() {
  if (!open) return;
  const input = inputSnapshot();
  const c = input.controls;
  // Without R1 only the horizontal axis of the right stick does something; on the keyboard
  // the up and down arrows are then the D-pad.
  const vertical = c.r1 || input.source === "pad" ? c.right_y : 0;
  const deflection = {left: [c.y, c.x], right: [c.right_x, vertical]};
  for (const stick of sticks) {
    const [x, y] = deflection[stick.dataset.stick];
    const reach = STICK_TRAVEL / Math.max(1, Math.hypot(x, y));  // keyboard diagonals
    stick.style.transform = `translate(${x * reach}px, ${-y * reach}px)`;
  }
  const pressed = {...input.buttons, dpad: ["up", "down", "prev", "next"].some(key => input.buttons[key]),
                   left: deflection.left.some(Boolean), right: Boolean(c.right_x || (c.r1 && c.right_y))};
  const stopping = stopButtons();
  const mark = (element, name) => {
    element.classList.toggle("on", Boolean(pressed[name]));
    element.classList.toggle("stop", stopping.includes(name));
  };
  keys.forEach(key => mark(key, key.dataset.key));
  sticks.forEach(stick => mark(stick, stick.dataset.stick));
  for (const [name, line] of Object.entries(lines)) {
    const box = callout(name);
    mark(line, name);
    mark(box, name);
    line.classList.toggle("active", box.classList.contains("active"));
  }
  const status = statusText(input), body = c.r1 && app.mode === "walk";
  const state = [input.source, input.name, app.mode, app.locked, app.stopped, body, status].join("|");
  if (state === shown) return;
  shown = state;
  panel.classList.toggle("locked", app.locked);
  panel.classList.toggle("pose", app.mode !== "walk");
  panel.dataset.light = app.locked || app.stopped ? "warning" : input.source === "pad" ? "pad" : "";
  $("pad-panel-name").textContent = input.source === "pad" ? shortName(input.name)
    : "No pad connected: press any of its buttons to wake it up, or use the keys shown here";
  $("pad-panel-status").textContent = app.locked || app.stopped || app.mode !== "walk" ? status : "";
  for (const [name, text] of Object.entries(STICK_TEXT)) {
    const [action, details] = text[body ? "body" : "walk"];
    callout(name).querySelector("b").textContent = action;
    callout(name).querySelector("small").textContent = details;
  }
}
