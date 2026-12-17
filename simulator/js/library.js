// Library (left panel): quick pose slots, saved sequences, the sequence editor and
// the pose library (poses.json on the server, logical angles).
import {$, app, clamp, hooks, loadStored, postJSON, store} from "./app.js";
import {servoOps, discardPendingEdits, flushPendingTargets, flushPendingOffset} from "./servo-queue.js";
import {lockMotion, openCard} from "./ui.js";

const LIBRARY_PATHS = new Set(["save-pose", "delete-pose", "play-pose", "play-start", "save-sequence",
  "delete-sequence", "play-sequence", "stop"].map(name => `/api/servos/${name}`));
export const isLibraryOp = path => LIBRARY_PATHS.has(path);
const isPlayOp = op => op.path.startsWith("/api/servos/play-");

const notice = $("library-notice");
const progress = $("library-progress");
function showNotice(text, warning = false) {
  notice.textContent = text;
  notice.classList.toggle("warning", warning);
}
export function showLibraryError(message) {
  showNotice(message, true);
  setActiveSlot(null);
}

// Playing needs the Pose mode (the server's servo driver moves the robot), so from
// Drive it switches first, as if Pose was chosen by hand. Library edits (save,
// delete) work in both modes: in Drive they are sent right away.
let playing = null;  // Pose mode: what was played last, "pose:<name>", "sequence:<name>", "start:…"
function libraryRequest(path, body, {play = false, discard = play} = {}) {
  if (play && app.mode !== "servos") hooks.setMode("servos");
  if (discard && app.mode === "servos") discardPendingEdits();
  if (app.mode === "servos") {
    servoOps.push({path, body});
    if (play) {
      playing = `${path.replace("/api/servos/play-", "")}:${body.name}`;
      lockMotion(true);  // at once, so a slider being dragged cannot interrupt it
    }
    return;
  }
  postJSON(path, body).then(async response => {
    const frame = await response.json();
    if (!response.ok) throw new Error(frame.error || `HTTP ${response.status}`);
    applyLibraryFrame({path, body}, frame);
  }).catch(error => showLibraryError(error.message));
}

export function makeButton(label, title, disabled, action, className = "button") {
  const button = document.createElement("button");
  button.type = "button"; button.className = className;
  button.textContent = label; button.title = title; button.disabled = disabled;
  button.setAttribute("aria-label", title);
  button.addEventListener("click", action);
  return button;
}

// ▶ of a slot or a sequence: locked while something plays, also when drawn meanwhile.
function playButton(title, disabled, action) {
  const button = makeButton("▶", title, disabled, action, "play-button");
  button.dataset.movesRobot = "";
  button.inert = app.locked;
  return button;
}
// Pose mode: the arguments for showMotion() (pad-buttons.js): what is playing or null,
// whether anything is, whether it was stopped on the way.
export function playback(frame) {
  const moving = frame.playing || servoOps.some(isPlayOp);
  if (!moving) playing = null;
  return [playing, moving, frame.stopped && !moving];
}
export const playStart = () =>
  libraryRequest("/api/servos/play-start", {name: "start pose"}, {play: true});
export const stopPlaying = () => libraryRequest("/api/servos/stop", {}, {discard: true});

// --- Transition time for poses (also the default for a new sequence step). ---
const durationInput = $("pose-duration");
const storedDuration = loadStored("transition", 1);
if (Number.isFinite(storedDuration)) durationInput.value = storedDuration;
durationInput.addEventListener("change", () => {
  const value = Number(durationInput.value);
  if (Number.isFinite(value)) store("transition", value);
});
export const transition = () => {
  const value = Number(durationInput.value);
  return Number.isFinite(value) ? Math.max(0, value) : 1;
};

// --- Pose library. ---
const poseName = $("pose-name");
const poseSelect = $("pose-select");
let poseNames = [];
let posesLoaded = false;
// handler({pose: [names], sequence: [names]}), after every change of the library
const libraryListeners = [];
export const onLibraryChange = handler => { libraryListeners.push(handler); };
const announceLibrary = () => libraryListeners.forEach(handler =>
  handler({pose: poseNames, sequence: Object.keys(sequences).sort()}));
export const playPose = name =>
  libraryRequest("/api/servos/play-pose", {name, duration: transition()}, {play: true});
function showPoses(names) {
  const selected = poseSelect.value;
  poseNames = names;
  posesLoaded = true;
  poseSelect.replaceChildren(...(names.length ? names.map(name => new Option(name, name))
                                              : [new Option("(no saved poses)", "")]));
  if (names.includes(selected)) poseSelect.value = selected;
  for (const id of ["pose-delete", "pose-play"]) $(id).disabled = !names.length;
  $("pose-count").textContent = `${names.length} saved`;
  renderSlots();
  renderSteps();  // pose dropdowns in the sequence editor follow the library
  announceLibrary();
}
export async function loadPoses() {
  const response = await fetch("/api/poses", {signal: AbortSignal.timeout(3000)});
  const data = await response.json();
  if (!response.ok) { showLibraryError(data.error || `HTTP ${response.status}`); showPoses([]); return; }
  showPoses(data.poses);
  showSequences(data.sequences || {});
}
// Saving takes the server's slider pose, which only the Pose mode keeps up to date.
export function setLibraryMode(mode) {
  $("pose-save").disabled = mode !== "servos";
  $("pose-save-hint").hidden = mode === "servos";
}
$("pose-save").addEventListener("click", () => {
  if (app.mode !== "servos") return;
  const name = poseName.value.trim();
  if (!name) { poseName.focus(); return; }
  if (poseNames.includes(name) && !confirm(`Overwrite pose "${name}"?`)) return;
  flushPendingTargets();
  flushPendingOffset();
  servoOps.push({path: "/api/servos/save-pose", body: {name}});
  poseSelect.value = name;
});
$("pose-delete").addEventListener("click", () => {
  const name = poseSelect.value;
  if (name && confirm(`Delete pose "${name}"?`)) libraryRequest("/api/servos/delete-pose", {name});
});
$("pose-play").addEventListener("click", () => {
  const name = poseSelect.value;
  if (name) playPose(name);
});

// --- Quick poses: slots, each showing a pose chosen from the whole library. ---
// The choice is a preference of this browser (localStorage), not part of poses.json.
const slotList = $("slots");
let slots = loadStored("slots", null);
if (!Array.isArray(slots) || !slots.every(name => typeof name === "string")) slots = Array(6).fill("");
let activeSlot = null;  // slot whose pose transition is running

function setActiveSlot(index) {
  activeSlot = index;
  [...slotList.children].forEach((row, i) => row.classList.toggle("active", i === index));
}
function renderSlots(focusIndex = null) {
  slotList.replaceChildren(...slots.map((name, i) => {
    const row = document.createElement("li");
    row.className = "slot";
    const missing = posesLoaded && Boolean(name) && !poseNames.includes(name);
    row.classList.toggle("missing", missing);
    row.classList.toggle("active", activeSlot === i);
    const index = document.createElement("span");
    index.className = "slot-index"; index.textContent = i + 1;
    const select = document.createElement("select");
    select.setAttribute("aria-label", `Slot ${i + 1} pose`);
    select.append(new Option("— choose a pose —", ""),
                  ...(name && !poseNames.includes(name) ? [new Option(`${name} (missing)`, name)] : []),
                  ...poseNames.map(pose => new Option(pose, pose)));
    select.value = name;
    select.addEventListener("change", () => {
      slots[i] = select.value;
      store("slots", slots);
      renderSlots(i);
    });
    const play = playButton(name ? `Go to "${name}"` : "Choose a pose first",
                            !name || !posesLoaded || missing, () => playSlot(i));
    const remove = makeButton("✕", `Remove slot ${i + 1}`, false, () => removeSlot(i), "icon-button remove");
    row.append(index, select, play, remove);
    return row;
  }));
  if (focusIndex !== null) slotList.children[focusIndex]?.querySelector("select").focus();
}
function playSlot(i) {
  const name = slots[i];
  if (!name || !poseNames.includes(name)) return;
  setActiveSlot(i);
  playPose(name);
}
function removeSlot(i) {
  slots.splice(i, 1);
  if (activeSlot === i) activeSlot = null;
  else if (activeSlot !== null && activeSlot > i) activeSlot--;
  store("slots", slots);
  renderSlots();
}
$("slot-add").addEventListener("click", () => {
  slots.push("");
  store("slots", slots);
  renderSlots(slots.length - 1);
});

// --- Saved sequences: one row each, played from the list or opened in the editor. ---
const seqList = $("seq-list");
const seqSelect = $("seq-select");
const seqName = $("seq-name");
const seqSteps = $("seq-steps");
let sequences = {};
let steps = [];           // editor: [{pose, duration}]
let activeStep = null;    // 1-based step being played, from the server frame
let lastSequence = null;  // last progress seen, to tell "finished" from "interrupted"

function showSequences(saved) {
  const selected = seqSelect.value;
  sequences = saved;
  const names = Object.keys(saved).sort();
  seqSelect.replaceChildren(new Option("(new sequence)", ""), ...names.map(name => new Option(name, name)));
  seqSelect.value = names.includes(selected) ? selected : "";
  $("seq-delete").disabled = !seqSelect.value;
  renderSequenceList();
  announceLibrary();
}
export const playSequence = name => libraryRequest("/api/servos/play-sequence",
  {name, steps: sequences[name].steps}, {play: true});
function renderSequenceList() {
  const names = Object.keys(sequences).sort();
  if (!names.length) {
    const empty = document.createElement("li");
    empty.className = "empty"; empty.textContent = "No saved sequences yet.";
    seqList.replaceChildren(empty);
    return;
  }
  seqList.replaceChildren(...names.map(name => {
    const saved = sequences[name].steps;
    const total = saved.reduce((sum, step) => sum + step.duration, 0);
    const row = document.createElement("li");
    row.className = "seq-item"; row.dataset.name = name;
    const play = playButton(`Play "${name}"`, !saved.length, () => playSequence(name));
    const label = document.createElement("span");
    label.className = "seq-item-name"; label.title = name;
    const title = document.createElement("span");
    title.textContent = name;
    const meta = document.createElement("small");
    meta.textContent = `${saved.length} ${saved.length === 1 ? "step" : "steps"} · ${total.toFixed(1)} s`;
    label.append(title, meta);
    const state = document.createElement("span");
    state.className = "seq-item-progress";
    const edit = makeButton("Edit", `Edit "${name}"`, false, () => editSequence(name), "icon-button");
    row.append(play, label, state, edit);
    return row;
  }));
  showSequenceProgress(lastSequence);
}
function editSequence(name) {
  seqSelect.value = name;
  loadEditor();
  openCard("card-editor");
}
$("seq-new").addEventListener("click", () => {
  seqSelect.value = "";
  loadEditor();
  openCard("card-editor");
});

// --- Sequence editor: saved poses by name, played once in order (server-side timing). ---
function loadEditor() {
  const saved = sequences[seqSelect.value];
  steps = saved ? saved.steps.map(step => ({...step})) : [];
  seqName.value = seqSelect.value;
  $("seq-delete").disabled = !seqSelect.value;
  renderSteps();
}
seqSelect.addEventListener("change", loadEditor);
function renderSteps() {
  if (!steps.length) {
    const empty = document.createElement("li");
    empty.className = "empty"; empty.textContent = "No steps: pick a pose in the Pose library and press + Step.";
    seqSteps.replaceChildren(empty);
  } else {
    seqSteps.replaceChildren(...steps.map((step, i) => {
      const row = document.createElement("li");
      const missing = !poseNames.includes(step.pose);
      row.classList.toggle("missing", missing);
      row.classList.toggle("active", activeStep === i + 1);
      const index = document.createElement("span");
      index.className = "seq-index"; index.textContent = i + 1;
      const pose = document.createElement("select");
      pose.setAttribute("aria-label", `Step ${i + 1} pose`);
      pose.append(...(missing ? [new Option(`${step.pose} (missing)`, step.pose)] : []),
                  ...poseNames.map(name => new Option(name, name)));
      pose.value = step.pose;
      pose.addEventListener("change", () => { step.pose = pose.value; renderSteps(); });
      const duration = document.createElement("input");
      Object.assign(duration, {type: "number", min: 0, max: 60, step: 0.1, value: step.duration});
      duration.setAttribute("aria-label", `Step ${i + 1} transition in seconds`);
      duration.addEventListener("change", () => {
        const value = Number(duration.value);
        step.duration = Number.isFinite(value) ? clamp(value, 0, 60) : 1;
        duration.value = step.duration;
      });
      const unit = document.createElement("span");
      unit.className = "unit"; unit.textContent = "s";
      const move = to => { steps.splice(to, 0, ...steps.splice(i, 1)); renderSteps(); };
      row.append(index, pose, duration, unit,
        makeButton("↑", "Move up", i === 0, () => move(i - 1), "icon-button"),
        makeButton("↓", "Move down", i === steps.length - 1, () => move(i + 1), "icon-button"),
        makeButton("✕", "Remove step", false, () => { steps.splice(i, 1); renderSteps(); }, "icon-button"));
      return row;
    }));
  }
  $("seq-play").disabled = !steps.length;
  $("seq-save").disabled = !steps.length;
}
$("seq-add").addEventListener("click", () => {
  const pose = poseSelect.value || poseNames[0];
  if (!pose) { showNotice("Save a pose first."); return; }
  const duration = Number(durationInput.value);
  steps.push({pose, duration: Number.isFinite(duration) ? clamp(duration, 0, 60) : 1});
  renderSteps();
});
$("seq-save").addEventListener("click", () => {
  const name = seqName.value.trim();
  if (!name) { seqName.focus(); return; }
  if (name in sequences && name !== seqSelect.value && !confirm(`Overwrite sequence "${name}"?`)) return;
  libraryRequest("/api/servos/save-sequence", {name, steps});
});
$("seq-delete").addEventListener("click", () => {
  const name = seqSelect.value;
  if (name && confirm(`Delete sequence "${name}"?`)) libraryRequest("/api/servos/delete-sequence", {name});
});
$("seq-play").addEventListener("click", () => {
  libraryRequest("/api/servos/play-sequence",
                 {name: seqName.value.trim() || seqSelect.value, steps}, {play: true});
});
$("motion-stop").addEventListener("click", () => {
  if (app.mode === "servos") stopPlaying();  // Drive: drive.js
});

function showSequenceProgress(sequence) {
  const step = sequence ? sequence.step : null;
  if (step !== activeStep) {
    activeStep = step;
    [...seqSteps.children].forEach((row, i) => row.classList.toggle("active", step === i + 1));
  }
  progress.hidden = !sequence;
  if (sequence) progress.textContent =
    `Playing ${JSON.stringify(sequence.name)}: step ${sequence.step}/${sequence.count} · ${sequence.pose}`;
  for (const row of seqList.querySelectorAll(".seq-item")) {
    const playing = sequence?.name === row.dataset.name;
    row.classList.toggle("active", playing);
    row.querySelector(".seq-item-progress").textContent = playing ? `${sequence.step}/${sequence.count}` : "";
  }
}

// The sequence being played: {name, step, count, pose} or null. `finished`: its last step
// has ended (earlier ones end only if interrupted). `noticed`: another notice explains it.
export function followSequence(sequence, finished, noticed = false) {
  if (!sequence && !lastSequence) return;
  if (!sequence && !noticed) {
    const {name, step, count} = lastSequence;
    showNotice(step === count && finished
      ? `Finished ${JSON.stringify(name)}.` : `Interrupted ${JSON.stringify(name)} at step ${step}/${count}.`);
  }
  lastSequence = sequence;
  showSequenceProgress(sequence);
}

// Library part of a server answer (Pose mode frames and Drive-mode library edits).
export function applyLibraryFrame(op, frame) {
  if (frame.poses) {
    showPoses(frame.poses);
    if (op.path === "/api/servos/save-pose") poseSelect.value = op.body.name.trim();
  }
  if (frame.sequences) {
    showSequences(frame.sequences);
    if (op.path === "/api/servos/save-sequence") {
      seqSelect.value = op.body.name.trim();
      $("seq-delete").disabled = false;
    }
    if (op.path === "/api/servos/delete-sequence") { steps = []; seqName.value = ""; renderSteps(); }
  }
  if (frame.notice) showNotice(frame.notice);
  // In Drive only the pad buttons play sequences (drive.js follows them).
  if (app.mode === "servos") followSequence(frame.sequence, !frame.playing, Boolean(frame.notice));
  // A slot stays highlighted while its pose transition runs.
  if (activeSlot !== null && !servoOps.some(isPlayOp) && (!frame.playing || frame.sequence))
    setActiveSlot(null);
}

renderSlots();
renderSteps();
renderSequenceList();
