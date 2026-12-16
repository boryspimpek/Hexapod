// Shared state and small helpers for all simulator modules.

export const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
export const $ = id => document.getElementById(id);
export const LEG_NAMES = ["lf", "rf", "lr", "rr"];
export const JOINTS = ["coxa", "femur", "tibia"];

// Stability colors, shared by the 3D overlay, the 2D view and the chart.
export const SUPPORT_COLORS = {ok: 0x35d0ba, near: 0xffb347, out: 0xff6b57};
export const COM_PLAN_COLOR = "#c7a6ff";  // planner region and target (2D view)
export const cssColor = hex => `#${hex.toString(16).padStart(6, "0")}`;

// Mutable state shared between modules (an importer cannot reassign an export).
export const app = {
  mode: "walk",  // "walk" (Drive in the UI) or "servos" (Pose in the UI)
  // Motion state echoed back to /api/frame; each browser tab owns its own.
  walk: {phase: 0, ramp: 0, direction: [0, 0], turn: 0, previous_dpad: 0},
  lastWalkFrame: null,
  resetVersion: 0,
  live: false,  // Drive: the server walks the robot (robot/live_drive.py)
  locked: false,  // a pose or sequence is playing: the controls are off (ui.js lockMotion)
  stopped: false,  // it was stopped on the way: the next press goes back to the start pose
};

// Filled in by main.js, so other modules can switch modes without importing it.
export const hooks = {setMode: () => {}};

export function postJSON(path, body) {
  return fetch(path, {method: "POST", headers: {"Content-Type": "application/json"},
    body: JSON.stringify(body), signal: AbortSignal.timeout(3000)});
}

// UI preferences kept between visits (localStorage; silently skipped if unavailable).
const STORE_PREFIX = "s9-404-sim.";
export function loadStored(key, fallback) {
  try {
    const raw = localStorage.getItem(STORE_PREFIX + key);
    return raw === null ? fallback : JSON.parse(raw);
  } catch {
    return fallback;
  }
}
export function store(key, value) {
  try {
    localStorage.setItem(STORE_PREFIX + key, JSON.stringify(value));
  } catch {
    // Storage disabled: preferences last until reload.
  }
}
