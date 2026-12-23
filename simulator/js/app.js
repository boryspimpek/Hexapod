// Shared state and small helpers for all simulator modules.

export const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
export const $ = id => document.getElementById(id);
export const LEG_NAMES = ["lf", "rf", "lr", "rr"];
export const JOINTS = ["coxa", "femur", "tibia"];

// Colors and fonts of the canvases: the same variables as in style.css.
const css = getComputedStyle(document.documentElement);
export const THEME = Object.fromEntries(["background", "panel", "line", "line-strong", "text", "muted",
  "accent", "plan", "scene", "grid", "grid-major", "sans", "mono"]
  .map(name => [name.replace(/-(\w)/, (_, c) => c.toUpperCase()), css.getPropertyValue(`--${name}`).trim()]));
// Stability colors, shared by the 3D overlay, the 2D view and the chart.
export const SUPPORT_COLORS = Object.fromEntries(Object.entries({ok: "--ok", near: "--near", out: "--warning"})
  .map(([level, name]) => [level, css.getPropertyValue(name).trim()]));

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
  lite: false,  // Lite view: no shadows, fewer pixels, 30 frames a second (main.js)
};
// Canvas pixels per CSS pixel: the screen's (up to 2), in the Lite view 1.
export const pixelRatio = () => app.lite ? 1 : Math.min(devicePixelRatio, 2);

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
