// Controller HUD in the 3D view and the pad chip in the top bar.
import {$, app} from "./app.js";
import {BUTTON_TEXT, inputSnapshot} from "./input.js";
import {buttonLabel, lockHint} from "./pad-buttons.js";

const hud = $("hud");
const sticks = {left: $("hud-left"), right: $("hud-right")};
const keyLabels = [...hud.querySelectorAll("kbd[data-key]")];
const actionLabels = [...hud.querySelectorAll("[data-action]")];
const source = $("hud-source");
const padChip = $("chip-pad");
const TRAVEL = 21;  // px from the center of a stick ring to its edge
let shown = null;   // last source / mode / actions drawn, to skip unchanged text updates

function placeStick(stick, right, forward) {
  stick.querySelector("i").style.transform = `translate(${right * TRAVEL}px, ${-forward * TRAVEL}px)`;
}
// "Wireless Controller (STANDARD GAMEPAD Vendor: 054c ...)" -> "Wireless Controller"
export const shortName = id => id.replace(/\s*\(.*$/, "").trim() || "Gamepad";

export const statusText = input => lockHint(input.source) || (
  app.mode !== "walk" ? "Pose mode: the buttons play their poses, the sticks do nothing"
    : input.source === "pad" ? `Pad: ${shortName(input.name)}`
    : "Keyboard: WASD walk · ←→ turn · ↑↓ height · Shift body · V view");

export function updateHud() {
  const input = inputSnapshot();
  const c = input.controls;
  placeStick(sticks.left, c.y, c.x);
  placeStick(sticks.right, c.right_x, c.right_y);
  sticks.left.querySelector("b").textContent = c.r1 ? "tilt" : "walk";
  sticks.right.querySelector("b").textContent = c.r1 ? "shift" : "turn";
  keyLabels.forEach(kbd => kbd.classList.toggle("on", input.buttons[kbd.dataset.key]));
  const actions = actionLabels.map(label => buttonLabel(label.dataset.action));
  const hint = lockHint(input.source);
  const state = [input.source, input.name, app.mode, hint, ...actions].join("|");
  if (state === shown) return;
  shown = state;
  const idle = app.mode !== "walk";
  hud.classList.toggle("idle", idle && !hint);
  hud.classList.toggle("locked", Boolean(hint));
  keyLabels.forEach(kbd => { kbd.textContent = BUTTON_TEXT[input.source][kbd.dataset.key]; });
  actionLabels.forEach((label, i) => { label.textContent = label.title = actions[i]; });
  source.textContent = statusText(input);
  padChip.classList.toggle("ok", input.source === "pad");
  padChip.querySelector("span").textContent = input.source === "pad" ? shortName(input.name) : "No pad";
  padChip.title = `Show what the controls do. ${input.source === "pad" ? input.name
    : "No pad: connect one and press any of its buttons (the browser shows a pad only after input)"}`;
}
