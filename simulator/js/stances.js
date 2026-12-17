// Stance card in Drive: Low, Normal and High set the height and the foot offsets together.
// The server moves the robot there leg by leg (robot/stances.py) and locks the controls on
// the way. D-pad left / right (keys Z / C) go to the next lower / higher stance.
import {$, app, postJSON} from "./app.js";
import {stanceStep} from "./input.js";
import {showAlert} from "./ui.js";

export const STANCE = ["z_height", "x_offset_front", "y_offset_front"];  // the sliders of a stance
let stances = {};         // name -> {slider: value}, from the lowest; shared by all browsers
let current = "normal";   // chosen last; the page always opens with it
let parameters = {};      // slider values (drive.js)
let move = () => {};      // set by drive.js; called with pose_request / leave_pose

const presets = $("stance-presets");
const saveButton = $("stance-save");
export const stanceLabel = name => name[0].toUpperCase() + name.slice(1);
const isSet = name => STANCE.every(key => parameters[key] === stances[name][key]);

export async function loadStances(sliders, onMove) {
  parameters = sliders; move = onMove;
  const response = await fetch("/api/stances", {signal: AbortSignal.timeout(3000)});
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  stances = await response.json();
  presets.replaceChildren(...Object.keys(stances).map(name => {
    const button = document.createElement("button");
    button.type = "button"; button.dataset.stance = name; button.textContent = stanceLabel(name);
    button.addEventListener("click", () => { choose(name); button.blur(); });
    return button;
  }));
  stanceChanged();
}

// Called after every change of the sliders.
export function stanceChanged() {
  if (!stances[current]) return;
  for (const button of presets.children)
    button.setAttribute("aria-pressed", String(button.dataset.stance === current));
  saveButton.textContent = `Save to ${stanceLabel(current)}`;
  saveButton.disabled = isSet(current);
}
export function showStance(name) {
  current = name;
  stanceChanged();
}

function choose(name) {
  if (app.locked) return;
  if (app.stopped) move({leave_pose: true});  // after a stop: back to the start pose first
  else if (isSet(name) && !app.walk.pose) showStance(name);  // the robot already stands like that
  else move({pose_request: {stance: name}});
}

// Called with every walking step; acts once per press. Nothing beyond the last stance.
let held = 0;
export function stepStanceButtons() {
  const step = stanceStep();
  if (step && step !== held) {
    const names = Object.keys(stances);
    const next = names[names.indexOf(current) + step];
    if (next) choose(next);
    else if (app.stopped) choose(current);
  }
  held = step;
}

saveButton.addEventListener("click", async event => {
  event.currentTarget.blur();  // the keyboard drives the robot again
  const name = current;
  try {
    const response = await postJSON("/api/stances",
      {name, ...Object.fromEntries(STANCE.map(key => [key, parameters[key]]))});
    const saved = await response.json();
    if (!response.ok) throw new Error(saved.error || `HTTP ${response.status}`);
    stances = saved;
    showAlert("");
  } catch (error) {
    showAlert(error.message);
  }
  stanceChanged();
});
