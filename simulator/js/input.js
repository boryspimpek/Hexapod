// Pad (Gamepad API) and keyboard input, mapped like PS4Controller and main.py.

const keys = new Set();
const KEY_CODES = ["KeyX", "KeyQ", "KeyE", "KeyT", "KeyZ", "KeyC", "KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowDown",
                   "ArrowLeft", "ArrowRight", "ShiftLeft", "ShiftRight"];
// A focused form control keeps its keys. A slider needs only the arrows (fine
// adjustment), so the letters and Shift still drive the robot right after a drag.
export const keyTakenByControl = e => e.target.matches('input[type="range"]')
  ? e.code.startsWith("Arrow") : e.target.matches("input,button,select");
addEventListener("keydown", e => {
  if (KEY_CODES.includes(e.code) && !keyTakenByControl(e) && !e.ctrlKey && !e.metaKey) {  // Ctrl+C copies
    keys.add(e.code); e.preventDefault();
  }
});
addEventListener("keyup", e => keys.delete(e.code));
// A click in the 3D or 2D view gives the arrows back to the robot. The views cancel the
// default pointerdown action (they drag the camera), so the focus would stay on a slider.
document.querySelectorAll("#viewport canvas").forEach(view =>
  view.addEventListener("pointerdown", () => document.activeElement?.blur()));
addEventListener("blur", () => keys.clear());
document.addEventListener("visibilitychange", () => keys.clear());

export const clearKeys = () => keys.clear();

// Browsers expose a pad only after one of its buttons was pressed on this page.
export const connectedPad = () =>
  [...(navigator.getGamepads?.() || [])].find(p => p && p.connected) || null;

export function controls() {
  if (document.hidden) return {x: 0, y: 0, right_x: 0, right_y: 0, r1: false, dpad: 0};
  const pad = connectedPad();
  // Same per-axis deadzone/rescaling as PS4Controller, then the main.py axis swap.
  const axis = v => Math.abs(v) < .15 ? 0 : Math.sign(v) * (Math.abs(v) - .15) / .85;
  return pad ? {x: axis(-(pad.axes[1] ?? 0)), y: axis(pad.axes[0] ?? 0),
                right_x: axis(pad.axes[2] ?? 0), right_y: axis(-(pad.axes[3] ?? 0)),
                r1: !!pad.buttons[5]?.pressed,
                dpad: Number(!!pad.buttons[12]?.pressed) - Number(!!pad.buttons[13]?.pressed)} :
    {x: Number(keys.has("KeyW")) - Number(keys.has("KeyS")),
     y: Number(keys.has("KeyD")) - Number(keys.has("KeyA")),
     right_x: Number(keys.has("ArrowRight")) - Number(keys.has("ArrowLeft")),
     right_y: Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown")),
     r1: keys.has("ShiftLeft") || keys.has("ShiftRight"),
     dpad: keys.has("ShiftLeft") || keys.has("ShiftRight") ? 0 :
       Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown"))};
}

// D-pad left / right or Z / C: -1 = the next lower stance, 1 = the next higher one (stances.js).
export function stanceStep() {
  if (document.hidden) return 0;
  const pad = connectedPad();
  return pad ? Number(!!pad.buttons[15]?.pressed) - Number(!!pad.buttons[14]?.pressed)
             : Number(keys.has("KeyC")) - Number(keys.has("KeyZ"));
}

// Button names as shown on the pad and their keys; prev / next are the D-pad left / right.
export const BUTTON_TEXT = {
  pad: {r1: "R1", square: "□", cross: "✕", circle: "○", triangle: "△", up: "↑", down: "↓", prev: "←", next: "→"},
  keyboard: {r1: "Shift", square: "E", cross: "X", circle: "Q", triangle: "T", up: "↑", down: "↓", prev: "Z", next: "C"}};
// The four buttons with an action chosen in the Controls panel (pad-buttons.js).
const FACE_INDEX = {cross: 0, circle: 1, square: 2, triangle: 3};  // standard gamepad mapping
export function faceButtons() {
  const pad = connectedPad();
  return Object.fromEntries(Object.entries(FACE_INDEX).map(([name, index]) =>
    [name, !document.hidden && (pad ? !!pad.buttons[index]?.pressed
                                    : keys.has(`Key${BUTTON_TEXT.keyboard[name]}`))]));
}

// Everything the HUD shows: the input source, the mapped controls and the buttons.
export function inputSnapshot() {
  const pad = connectedPad();
  const input = controls(), step = stanceStep();
  return {source: pad ? "pad" : "keyboard", name: pad?.id ?? "", controls: input,
          buttons: {r1: input.r1, ...faceButtons(), up: input.dpad > 0, down: input.dpad < 0,
                    prev: step < 0, next: step > 0}};
}
