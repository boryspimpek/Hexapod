// Pad buttons □ ✕ ○ △ (keyboard E X Q T): each goes to a saved pose, plays a saved
// sequence or changes the gait. In Drive the robot finishes its step, moves and holds the
// (last) pose until a stick or a stance change takes over (robot/pose_hold.py). In Pose a
// button works like ▶ in the library. While the robot moves, the other controls are locked
// and the same button stops it. Whatever is pressed next only brings the robot back to the
// start pose. The choice of actions is a preference of this browser (localStorage), like
// Quick poses.
import {$, app, loadStored, store} from "./app.js";
import {BUTTON_TEXT, faceButtons} from "./input.js";
import {makeButton, onLibraryChange, playPose, playSequence, playStart,
        stopPlaying, transition} from "./library.js";
import {stanceLabel} from "./stances.js";
import {lockMotion, showAlert} from "./ui.js";

// Values: "" = nothing, "gait" = next gait, "pose:<name>", "sequence:<name>".
const DEFAULTS = {square: "pose:home", cross: "gait", circle: "pose:zero", triangle: ""};
const BUTTONS = ["square", "triangle", "circle", "cross"];  // order of their callouts
const stored = loadStored("pad-buttons", {});
const actions = Object.fromEntries(BUTTONS.map(button =>
  [button, typeof stored?.[button] === "string" ? stored[button] : DEFAULTS[button]]));
// What to play: {kind: "pose" / "sequence", name}, or null for a gait change and nothing.
function motionOf(button) {
  const [, kind, name] = /^(pose|sequence):(.*)$/.exec(actions[button]) ?? [];
  return kind ? {kind, name} : null;
}

const list = $("pad-buttons");
let saved = null;       // {pose: [names], sequence: [names]}, null until the library is loaded
let current = null;     // action in progress (or, in Drive, its pose being held), as in `actions`
let moveInDrive = () => {};  // set by drive.js; called with pose_request / leave_pose / stop_pose
export const onDriveMotion = handler => { moveInDrive = handler; };

const isSaved = motion => Boolean(saved?.[motion.kind].includes(motion.name));
export function buttonLabel(button) {
  if (actions[button] === "gait") return "gait";
  const motion = motionOf(button);
  return motion === null ? "—" : saved && !isSaved(motion) ? "(missing)" : motion.name;
}

function play(motion) {
  const {kind, name} = motion;
  if (app.stopped) backToStart();
  else if (!isSaved(motion)) {
    showAlert(`The ${kind} "${name}" is not in the library. Choose another action in Controls (the pad in the top bar).`);
  } else if (app.mode === "walk") {
    moveInDrive({pose_request: kind === "pose" ? {name, duration: transition()} : {sequence: name}});
  } else if (kind === "pose") playPose(name);
  else playSequence(name);
}

const stop = () => app.mode === "walk" ? moveInDrive({stop_pose: true}) : stopPlaying();
// After a stop; in Drive the server turns any change into the way back to the start pose.
const backToStart = () => app.mode === "walk" ? moveInDrive({leave_pose: true}) : playStart();
// The way back to the start pose and a change of the stance: any of the buttons stops them.
const noButton = () => /^(start|stance):/.test(current ?? "");

function optionGroup(label, kind, assigned) {
  const group = document.createElement("optgroup");
  group.label = label;
  const option = (name, text = name) => new Option(text, `${kind}:${name}`);
  if (assigned?.kind === kind && !isSaved(assigned))
    group.append(option(assigned.name, saved ? `${assigned.name} (missing)` : assigned.name));
  group.append(...(saved?.[kind] ?? []).map(name => option(name)));
  return group;
}
function render() {
  list.replaceChildren(...BUTTONS.map(button => {
    const motion = motionOf(button);
    const row = document.createElement("li");
    row.className = "slot pad-slot";
    row.dataset.callout = button;
    row.classList.toggle("missing", saved !== null && motion !== null && !isSaved(motion));
    const active = motion !== null && actions[button] === current;
    row.classList.toggle("active", active);
    const symbol = document.createElement("span");
    symbol.className = `pad-symbol ${button}`; symbol.textContent = BUTTON_TEXT.pad[button];
    const key = document.createElement("kbd");
    key.textContent = BUTTON_TEXT.keyboard[button]; key.title = "Keyboard";
    const select = document.createElement("select");
    select.setAttribute("aria-label", `Button ${button}`);
    select.append(new Option("— nothing —", ""), new Option("Change gait (Drive)", "gait"),
                  optionGroup("Sequences", "sequence", motion), optionGroup("Poses", "pose", motion));
    select.value = actions[button];
    select.disabled = app.locked;
    select.addEventListener("change", () => {
      actions[button] = select.value;
      store("pad-buttons", actions);
      render();  // also drops the focus: the keyboard drives the robot again
    });
    const title = motion === null ? "No pose or sequence assigned"
      : `${motion.kind === "pose" ? "Go to" : "Play"} "${motion.name}"`;
    const start = app.locked && active
      ? makeButton("■", `Stop "${motion.name}"`, false, stop, "play-button")
      : makeButton("▶", title, app.locked || motion === null || !isSaved(motion),
                   event => { play(motion); event.currentTarget.blur(); }, "play-button");
    row.append(symbol, key, select, start);
    return row;
  }));
}
onLibraryChange(library => { saved = library; render(); });

// Called with every frame in both modes: the action to highlight (or null) and whether the
// robot is still on its way, which locks the other controls, or was stopped there.
let drawn = "null|false";
export function showMotion(action, moving, stopped = false) {
  lockMotion(moving);
  app.stopped = stopped;
  current = action;
  if (`${action}|${moving}` === drawn) return;
  drawn = `${action}|${moving}`;
  render();
}
// The buttons that stop the robot now.
export const stopButtons = () => !app.locked ? []
  : noButton() ? BUTTONS : BUTTONS.filter(button => actions[button] === current);
// HUD text while the controls are locked or after a stop, otherwise "".
export function lockHint(source) {
  if (app.stopped) return `Stopped · ${app.mode === "walk" ? "any button or stick"
    : `any of ${BUTTONS.map(b => BUTTON_TEXT[source][b]).join(" ")}`} goes back to the start pose first`;
  if (!app.locked) return "";
  if (noButton()) return `${current.startsWith("start:") ? "Going to the start pose"
    : `Changing the stance to ${stanceLabel(current.slice("stance:".length))}`}, controls are locked · stop: any of ${
    BUTTONS.map(b => BUTTON_TEXT[source][b]).join(" ")} or the Stop button`;
  const [button] = stopButtons();
  return `Playing ${current?.replace(/^\w+:/, "") || "a pose"}, controls are locked · stop: ${
    button ? `${BUTTON_TEXT[source][button]} again or ` : ""}the Stop button`;
}

// Called in every step of the simulation loop, in both modes; acts once per press.
let held = faceButtons();
export function stepPadButtons() {
  const pressed = faceButtons();
  const buttons = BUTTONS.filter(b => pressed[b] && !held[b]);
  held = pressed;
  if (!buttons.length) return;
  if (app.locked) {
    if (buttons.some(b => stopButtons().includes(b))) stop();
  } else if (app.stopped) backToStart();
  else {
    const button = buttons.find(motionOf);
    if (button) play(motionOf(button));
  }
}
// Drive: is a button that changes the gait held down? (the server reacts to a new press)
export const gaitButton = () => BUTTONS.some(button => held[button] && actions[button] === "gait");

render();
