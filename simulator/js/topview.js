// 2D top view, +X up and +Y (left) to the left. Inset: robot axes, nose up.
// Full view: world axes from the odometry, so the robot walks and turns as in 3D.
import {$, clamp, pixelRatio, SUPPORT_COLORS, THEME} from "./app.js";
import {canvas, drawComSymbol, pinch} from "./scene.js";
import {bodyOutline} from "./robot-model.js";
import {keyTakenByControl} from "./input.js";
import {stabilityReading, formatReading} from "./stability.js";

const topCanvas = $("topview");
const top2d = topCanvas.getContext("2d");
const followCamera = $("follow-camera");
const VIEW_MODES = ["3d", "inset", "2d"];
let viewMode = "inset";
let insetRange = 280;   // half-size of the inset [mm], eased to fit the feet
let fullRange = 450;    // half of the shorter visible side in the full view [mm]
let viewCenter = null;  // world [x, y] at the center of the full view
let viewScale = 1;      // px per mm of the last full-view draw
let previousViewPosition = null;
let lastFrame = null;
let trailFrame = null;
const comTrail = [];    // world CoM ground projections

export function clearTopView() {
  comTrail.length = 0;
  viewCenter = previousViewPosition = null;
}
followCamera.addEventListener("change", () => {
  if (followCamera.checked) viewCenter = null;
});
function setViewMode(mode) {
  viewMode = mode;
  document.querySelectorAll('input[name="view-mode"]').forEach(input => {
    input.checked = input.value === mode;
  });
  canvas.hidden = mode === "2d";
  topCanvas.hidden = mode === "3d";
  topCanvas.classList.toggle("full", mode === "2d");
  if (lastFrame) drawTopView(lastFrame);
}
document.querySelectorAll('input[name="view-mode"]').forEach(input =>
  input.addEventListener("change", () => { setViewMode(input.value); input.blur(); }));
addEventListener("keydown", event => {
  if (event.code !== "KeyV" || event.repeat || keyTakenByControl(event)) return;
  setViewMode(VIEW_MODES[(VIEW_MODES.indexOf(viewMode) + 1) % VIEW_MODES.length]);
});
const zoom = factor => { fullRange = clamp(fullRange * factor, 150, 5000); };
topCanvas.addEventListener("wheel", event => {
  zoom(1 + event.deltaY * 0.001);
  event.preventDefault();
  if (lastFrame) drawTopView(lastFrame);
}, {passive: false});
// Full view: dragging pans, two fingers pinch to zoom.
const pointers = new Map();  // pointerId -> [x, y]
topCanvas.addEventListener("pointerdown", event => {
  if (event.button !== 0 && event.button !== 1) return;
  event.preventDefault();
  pointers.set(event.pointerId, [event.clientX, event.clientY]);
  topCanvas.setPointerCapture(event.pointerId);
});
topCanvas.addEventListener("pointermove", event => {
  const before = pointers.get(event.pointerId);
  if (!before || !viewCenter) return;
  const after = [event.clientX, event.clientY];
  let {dx, dy} = {dx: after[0] - before[0], dy: after[1] - before[1]};
  if (pointers.size >= 2) {
    const move = pinch(pointers, before, after);
    zoom(1 / move.scale);
    ({dx, dy} = move);
  }
  // Screen right is world -Y, screen down is world -X.
  viewCenter[1] += dx / viewScale;
  viewCenter[0] += dy / viewScale;
  pointers.set(event.pointerId, after);
  if (lastFrame) drawTopView(lastFrame);
});
["pointerup", "pointercancel", "lostpointercapture"].forEach(type =>
  topCanvas.addEventListener(type, event => { pointers.delete(event.pointerId); }));

function updateTrails(frame, toWorld) {
  const com = toWorld(frame.support.com_ground);
  const last = comTrail[comTrail.length - 1];
  if (!last || Math.hypot(com[0] - last[0], com[1] - last[1]) > 2) comTrail.push(com);
  if (comTrail.length > 1500) comTrail.shift();
}

export function drawTopView(frame) {
  lastFrame = frame;
  const [cx, cy] = frame.reference_center;
  const {position, yaw} = frame.odometry;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const toWorld = p => [position[0] + c * (p[0] - cx) - s * (p[1] - cy),
                        position[1] + s * (p[0] - cx) + c * (p[1] - cy)];
  if (frame !== trailFrame) { updateTrails(frame, toWorld); trailFrame = frame; }
  if (viewMode === "3d") return;
  const full = viewMode === "2d";
  const ratio = pixelRatio();
  const width = topCanvas.clientWidth, height = topCanvas.clientHeight;
  if (!width || !height) return;
  if (topCanvas.width !== Math.round(width * ratio) || topCanvas.height !== Math.round(height * ratio)) {
    topCanvas.width = Math.round(width * ratio);
    topCanvas.height = Math.round(height * ratio);
  }
  const g = top2d;
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, width, height);
  const support = frame.support;
  // Robot points -> view coordinates (world in the full view, robot-relative in the inset).
  const toView = full ? toWorld : p => [p[0] - cx, p[1] - cy];
  let center, scale, screenX, screenY;
  if (full) {
    if (!viewCenter) viewCenter = [...position];
    else if (followCamera.checked && previousViewPosition) {
      viewCenter[0] += position[0] - previousViewPosition[0];
      viewCenter[1] += position[1] - previousViewPosition[1];
    }
    previousViewPosition = [...position];
    center = viewCenter;
    scale = viewScale = Math.min(width, height) / 2 / fullRange;
    screenX = width / 2; screenY = height / 2;
  } else {
    previousViewPosition = null;
    const extent = Math.max(...Object.values(frame.legs).flatMap(leg =>
      leg.points.map(p => Math.max(Math.abs(p[0] - cx), Math.abs(p[1] - cy)))));
    insetRange += (Math.max(200, extent * 1.4 + 30) - insetRange) * 0.05;
    center = [0, 0];
    scale = Math.min(width, height) / 2 / insetRange;
    screenX = width / 2; screenY = height / 2 + 18;  // room for the header
  }
  const sx = q => screenX - (q[1] - center[1]) * scale;
  const sy = q => screenY - (q[0] - center[0]) * scale;
  const path = (points, close, map = toView) => {
    g.beginPath();
    points.forEach((p, i) => { const q = map(p); (i ? g.lineTo : g.moveTo).call(g, sx(q), sy(q)); });
    if (close) g.closePath();
  };
  const view = q => q;
  // Grid in view axes; the spacing grows when zoomed out.
  const spacing = [50, 100, 250, 500, 1000].find(mm => mm * scale >= 18) || 1000;
  const reach = Math.max(width, height) / scale;
  g.lineWidth = 1;
  for (let axis = 0; axis < 2; axis++) {
    const from = Math.floor((center[axis] - reach) / spacing) * spacing;
    for (let mm = from; mm <= center[axis] + reach; mm += spacing) {
      g.strokeStyle = Math.abs(mm) < 1e-6 ? THEME.lineStrong : THEME.line;
      const a = [0, 0], b = [0, 0];
      a[axis] = b[axis] = mm;
      a[1 - axis] = center[1 - axis] - reach; b[1 - axis] = center[1 - axis] + reach;
      path([a, b], false, view); g.stroke();
    }
  }
  // Body (roll/pitch ignored in plan view) and an arrowhead at its front.
  const [bx, by] = frame.body.center;
  g.fillStyle = THEME.line; g.strokeStyle = THEME.muted; g.lineWidth = 1;
  if (bodyOutline.length) {  // loaded
    path(bodyOutline.map(([x, y]) => [bx + x, by + y]), true);
    g.fill(); g.stroke();
  }
  const nose = bx + frame.body.size[0] / 2;
  g.fillStyle = THEME.accent;
  path([[nose + 22, by], [nose + 6, by + 8], [nose + 6, by - 8]], true); g.fill();
  // Legs: segments, then feet (filled = contact, ring = swing, red = servo limit).
  const middle = toView([cx, cy]);
  const labelSize = full ? 12 : 10;
  Object.entries(frame.legs).forEach(([name, leg]) => {
    g.strokeStyle = THEME.muted; g.lineWidth = full ? 4 : 3;
    const [hipX, hipY] = leg.points[0];  // the holder of the coxa servo joins the leg to the body
    path([[hipX - (hipX - bx) * 0.3, hipY - (hipY - by) * 0.3], ...leg.points]); g.stroke();
    const foot = toView(leg.points[3]);
    const contact = support.feet.includes(name);
    const color = leg.limited.some(Boolean) ? SUPPORT_COLORS.out : THEME.text;
    g.beginPath(); g.arc(sx(foot), sy(foot), full ? 6 : 5, 0, 2 * Math.PI);
    g.lineWidth = 2; g.strokeStyle = color; g.fillStyle = color;
    contact ? g.fill() : g.stroke();
    // Label outward from the body center, in screen space (works when rotated).
    const outX = Math.sign(sx(foot) - sx(middle)) || 1, outY = Math.sign(sy(foot) - sy(middle)) || 1;
    g.fillStyle = THEME.muted; g.font = `${labelSize}px ${THEME.sans}`;
    g.textAlign = outX > 0 ? "left" : "right";
    g.fillText(name.toUpperCase(), sx(foot) + outX * 9, sy(foot) + outY * 9 + labelSize / 3);
    g.textAlign = "left";
  });
  // Support polygon / line above the body.
  const color = SUPPORT_COLORS[support.level];
  if (support.polygon.length >= 2) {
    path(support.polygon, support.polygon.length >= 3);
    if (support.polygon.length >= 3) {
      g.globalAlpha = 0.22; g.fillStyle = color; g.fill(); g.globalAlpha = 1;
    }
    g.lineWidth = support.polygon.length === 2 ? 4 : 2; g.strokeStyle = color; g.stroke();
  }
  // CoM planner: allowed region of the current (or next) swing, dashed, and its target.
  const plan = frame.com_plan;
  if (plan) {
    g.setLineDash([5, 4]); g.strokeStyle = THEME.plan; g.lineWidth = 1.5;
    path(plan.region, plan.region.length >= 3); g.stroke(); g.setLineDash([]);
    const target = toView(plan.target);
    g.fillStyle = THEME.plan;
    g.beginPath(); g.arc(sx(target), sy(target), full ? 5 : 4, 0, 2 * Math.PI); g.fill();
  }
  // Path of the CoM projection, above the body.
  if (full && comTrail.length > 1) {
    g.strokeStyle = THEME.accent; g.lineWidth = 1.5;
    path(comTrail, false, view); g.stroke();
  }
  // CoM projection: its drawing symbol inside a ring in the stability color.
  const com = toView(support.com_ground);
  const comX = sx(com), comY = sy(com), mark = full ? 1.3 : 1;
  g.strokeStyle = color; g.lineWidth = 2;
  g.beginPath(); g.arc(comX, comY, 10 * mark, 0, 2 * Math.PI); g.stroke();
  drawComSymbol(g, comX, comY, 6 * mark);
  if (full) {  // world coordinates along the left and bottom edges
    g.fillStyle = THEME.panel; g.fillRect(0, 0, 52, height); g.fillRect(0, height - 22, width, 22);
    g.font = `11px ${THEME.mono}`; g.fillStyle = THEME.muted;
    for (let mm = Math.ceil((center[0] - reach) / spacing) * spacing; mm <= center[0] + reach; mm += spacing) {
      const y = sy([mm, 0]);
      g.textAlign = "right";
      if (y > 12 && y < height - 28) g.fillText(String(mm), 46, y + 4);
    }
    for (let mm = Math.ceil((center[1] - reach) / spacing) * spacing; mm <= center[1] + reach; mm += spacing) {
      const x = sx([0, mm]);
      g.textAlign = "center";
      if (x > 72 && x < width - 20) g.fillText(String(mm), x, height - 7);
    }
    g.textAlign = "left"; g.fillText("mm", 8, height - 7);
  } else {  // header of the inset
    g.fillStyle = THEME.panel; g.fillRect(0, 0, width, 42);
    g.fillStyle = THEME.line; g.fillRect(0, 42, width, 1);
  }
  // Readout.
  const left = full ? 68 : 10, top = full ? 28 : 18;
  g.font = `600 ${full ? 16 : 13}px ${THEME.sans}`; g.fillStyle = color;
  g.fillText(formatReading(stabilityReading(support)), left, top);
  g.font = `12px ${THEME.sans}`; g.fillStyle = THEME.muted;
  g.fillText(`${support.feet.length} legs${support.body?.length ? " + body" : ""}, ${support.kind}, grid ${spacing} mm`,
             left, top + 17);
  if (full) g.fillText("Wheel: zoom, drag: pan, V: switch view", left, height - 34);
}
