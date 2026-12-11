const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const LEGS = Object.fromEntries(["lf","rf","lr","rr"].map(n => [n, {n}]));
// Scena Three.js.
const canvas = document.getElementById("c");
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0e1116);
scene.fog = new THREE.Fog(0x0e1116, 700, 1400);

const camera = new THREE.PerspectiveCamera(45, 1, 1, 3000);
camera.up.set(0, 0, 1);
scene.add(new THREE.AmbientLight(0xffffff, 0.55));

const sun = new THREE.DirectionalLight(0xffffff, 0.8);
sun.position.set(200, -300, 500);
scene.add(sun);

const robotRoot = new THREE.Group();
const robotModel = new THREE.Group();
robotRoot.add(robotModel);
scene.add(robotRoot);
const grid = new THREE.GridHelper(4000, 80, 0x262d38, 0x262d38);
grid.rotation.x = Math.PI / 2;
scene.add(grid);
const originMarker = new THREE.AxesHelper(100);
scene.add(originMarker);

const bodyMaterial = new THREE.MeshStandardMaterial({
  color: 0x2b3441,
  roughness: 0.5,
  metalness: 0.3,
});
const body = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), bodyMaterial);
const nose = new THREE.Mesh(
  new THREE.BoxGeometry(1, 1, 1),
  new THREE.MeshStandardMaterial({ color: 0x35d0ba }),
);
robotModel.add(body, nose);

const limbMaterials = [0x8fa3bd, 0x5f7794, 0xb9c6d8].map(
  (color) =>
    new THREE.MeshStandardMaterial({
      color,
      roughness: 0.4,
      metalness: 0.4,
    }),
);
const jointGeometry = new THREE.SphereGeometry(1, 16, 12);
const segmentGeometry = new THREE.CylinderGeometry(1, 1, 1, 12);
const jointMaterial = new THREE.MeshStandardMaterial({ color: 0xe4e8ee });
const footMaterial = new THREE.MeshStandardMaterial({ color: 0x35d0ba });
const unreachableFootMaterial = new THREE.MeshStandardMaterial({
  color: 0xff6b57,
});

Object.values(LEGS).forEach((leg) => {
  leg.segments = limbMaterials.map((material) => {
    const segment = new THREE.Mesh(segmentGeometry, material);
    robotModel.add(segment);
    return segment;
  });
  leg.joints = [0, 1, 2].map(() => {
    const joint = new THREE.Mesh(jointGeometry, jointMaterial);
    joint.scale.setScalar(7);
    robotModel.add(joint);
    return joint;
  });
  leg.footMesh = new THREE.Mesh(jointGeometry, footMaterial);
  leg.footMesh.scale.setScalar(9);
  robotModel.add(leg.footMesh);
});

// Support polygon and CoM projection (drawn in robot frame, on the ground plane).
const SUPPORT_COLORS = {ok: 0x35d0ba, near: 0xffb347, out: 0xff6b57};
const COM_PLAN_COLOR = "#c7a6ff";  // planner region and target (2D view)
const supportGroup = new THREE.Group();
robotModel.add(supportGroup);
const overlay = {transparent: true, depthWrite: false};
const supportFillGeometry = new THREE.BufferGeometry();
supportFillGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(12), 3));
supportFillGeometry.setIndex([0, 1, 2, 0, 2, 3]);
const supportFill = new THREE.Mesh(supportFillGeometry,
  new THREE.MeshBasicMaterial({...overlay, opacity: 0.18, side: THREE.DoubleSide}));
const supportOutlineGeometry = new THREE.BufferGeometry();
supportOutlineGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(12), 3));
const supportOutline = new THREE.LineLoop(supportOutlineGeometry,
  new THREE.LineBasicMaterial({...overlay, opacity: 0.9}));
const supportLine = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 8),
  new THREE.MeshBasicMaterial({...overlay, opacity: 0.8}));
const comMarker = new THREE.Mesh(new THREE.SphereGeometry(7, 16, 12),
  new THREE.MeshBasicMaterial({color: 0xffffff, depthTest: false, transparent: true}));
const plumbGeometry = new THREE.BufferGeometry();
plumbGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6), 3));
const plumbLine = new THREE.Line(plumbGeometry,
  new THREE.LineDashedMaterial({...overlay, color: 0xffffff, opacity: 0.6, dashSize: 6, gapSize: 4}));
const comGroundMarker = new THREE.Mesh(new THREE.RingGeometry(6, 10, 24),
  new THREE.MeshBasicMaterial({...overlay, opacity: 0.95, side: THREE.DoubleSide}));
[supportFill, supportOutline, supportLine, comGroundMarker, plumbLine, comMarker]
  .forEach((object, index) => { object.renderOrder = 10 + index; supportGroup.add(object); });

const worldUp = new THREE.Vector3(0, 1, 0);

function positionSegment(mesh, start, end, radius) {
  const direction = end.clone().sub(start);
  const length = direction.length();
  mesh.position.copy(start).addScaledVector(direction, 0.5);
  mesh.quaternion.setFromUnitVectors(worldUp, direction.normalize());
  mesh.scale.set(radius, length, radius);
}

// Obracanie i przybliżanie kamery.
let azimuth = -0.9;
let elevation = 0.45;
let cameraDistance = 560;
const cameraTarget = new THREE.Vector3(40, 0, -40);
const panRight = new THREE.Vector3();
const panUp = new THREE.Vector3();
let dragMode = null;
let activePointerId = null;
let previousPointerX = 0;
let previousPointerY = 0;

canvas.addEventListener("pointerdown", (event) => {
  if (activePointerId !== null || (event.button !== 0 && event.button !== 1)) return;
  event.preventDefault();
  dragMode = event.button === 1 ? "pan" : "rotate";
  activePointerId = event.pointerId;
  previousPointerX = event.clientX;
  previousPointerY = event.clientY;
  canvas.setPointerCapture(event.pointerId);
});
function stopDragging(event) {
  if (event.pointerId !== activePointerId) return;
  dragMode = null;
  activePointerId = null;
  if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
}
canvas.addEventListener("pointerup", stopDragging);
canvas.addEventListener("pointercancel", stopDragging);
canvas.addEventListener("lostpointercapture", stopDragging);
canvas.addEventListener("auxclick", (event) => {
  if (event.button === 1) event.preventDefault();
});
canvas.addEventListener("pointermove", (event) => {
  if (event.pointerId !== activePointerId) return;

  const deltaX = event.clientX - previousPointerX;
  const deltaY = event.clientY - previousPointerY;
  if (dragMode === "pan") {
    const unitsPerPixel = 2 * cameraDistance * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2))
      / canvas.clientHeight;
    panRight.setFromMatrixColumn(camera.matrixWorld, 0);
    panUp.setFromMatrixColumn(camera.matrixWorld, 1);
    cameraTarget.addScaledVector(panRight, -deltaX * unitsPerPixel);
    cameraTarget.addScaledVector(panUp, deltaY * unitsPerPixel);
  } else {
    azimuth -= deltaX * 0.008;
    elevation = clamp(
      elevation + deltaY * 0.008,
      0.05,
      1.5,
    );
  }
  previousPointerX = event.clientX;
  previousPointerY = event.clientY;
});
canvas.addEventListener(
  "wheel",
  (event) => {
    cameraDistance = clamp(cameraDistance * (1 + event.deltaY * 0.001), 200, 1400);
    event.preventDefault();
  },
  { passive: false },
);

function resize() {
  renderer.setSize(innerWidth, innerHeight, false);
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
}

addEventListener("resize", resize);
resize();


const status = document.getElementById("status");
const keys = new Set();
const parameters = {};
async function loadParameters() {
  const gaitResponse = await fetch("/api/gaits", {signal: AbortSignal.timeout(3000)});
  if (!gaitResponse.ok) throw new Error(`HTTP ${gaitResponse.status}`);
  const gaits = await gaitResponse.json();
  const selector = document.getElementById("gait-select");
  for (const name of gaits.names) selector.add(new Option(name, name));
  selector.value = gaits.default;
  state.gait = state.requested_gait = gaits.default;
  selector.addEventListener("change", () => { state.requested_gait = selector.value; });
  const response = await fetch("/api/parameters", {signal: AbortSignal.timeout(3000)});
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  const specs = await response.json();
  for (const [name, spec] of Object.entries(specs)) {
    if (name === "x_offset_rear" || name === "y_offset_rear") continue;
    parameters[name] = spec.default;
    const row = document.createElement("div");
    row.className = "parameter-row";
    const label = document.createElement("label");
    label.htmlFor = name;
    label.textContent = ({
      x_offset_front: "X offset (front/rear mirrored)",
      y_offset_front: "Y offset (front/rear equal)",
    })[name] || name;
    const output = document.createElement("output");
    output.htmlFor = name;
    const input = document.createElement("input");
    input.type = "range";
    input.id = name;
    input.min = spec.min;
    input.max = spec.max;
    input.step = spec.step;
    input.value = spec.default;
    const update = () => {
      parameters[name] = Number(input.value);
      output.textContent = `${parameters[name]} ${spec.unit}`;
    };
    input.addEventListener("input", update);
    update();
    row.append(label, output, input);
    document.getElementById("gait-parameters").appendChild(row);
  }
}
let state = {phase: 0, ramp: 0, direction: [0, 0], turn: 0, previous_dpad: 0};
let resetVersion = 0;
let previousWorldPosition = null;
const followCamera = document.getElementById("follow-camera");
const showSupport = document.getElementById("show-support");
document.getElementById("reset-position").addEventListener("click", () => {
  resetVersion++;
  delete state.odometry;
  previousWorldPosition = null;
  clearTopView();
  resetMarginChart();
});
followCamera.addEventListener("change", () => {
  if (followCamera.checked && previousWorldPosition) {
    cameraTarget.set(...previousWorldPosition, -40);
  }
  if (followCamera.checked) viewCenter = null;
});
Object.values(LEGS).forEach(leg => {
  const row = document.createElement("tr");
  row.innerHTML = `<td>${leg.n.toUpperCase()}</td>${Array.from({length: 3}, () =>
    '<td class="angle-cell"><span class="angle-before"></span><span class="angle-after"></span><span class="angle-delta"></span></td>'
  ).join("")}`;
  document.querySelector("#tbl tbody").appendChild(row);
  leg.tableRow = row;
  leg.target = new THREE.Mesh(new THREE.SphereGeometry(11, 12, 8),
    new THREE.MeshBasicMaterial({color: 0x35d0ba, wireframe: true}));
  robotModel.add(leg.target);
});
addEventListener("keydown", e => {
  if (["KeyX", "KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "ShiftLeft", "ShiftRight"]
      .includes(e.code) && !e.target.matches("input,button,select")) {
    keys.add(e.code); e.preventDefault();
  }
});
addEventListener("keyup", e => keys.delete(e.code));
addEventListener("blur", () => keys.clear());
document.addEventListener("visibilitychange", () => keys.clear());
function controls() {
  if (document.hidden) return {x: 0, y: 0, right_x: 0, right_y: 0, r1: false, dpad: 0, gait_button: false};
  const pad = [...(navigator.getGamepads?.() || [])].find(p => p && p.connected);
  // Same per-axis deadzone/rescaling as PS4Controller, then the main.py axis swap.
  const axis = v => Math.abs(v) < .15 ? 0 : Math.sign(v) * (Math.abs(v) - .15) / .85;
  return pad ? {x: axis(-(pad.axes[1] ?? 0)), y: axis(pad.axes[0] ?? 0),
                right_x: axis(pad.axes[2] ?? 0), right_y: axis(-(pad.axes[3] ?? 0)),
                r1: !!pad.buttons[5]?.pressed,
                gait_button: !!pad.buttons[0]?.pressed,
                dpad: Number(!!pad.buttons[12]?.pressed) - Number(!!pad.buttons[13]?.pressed)} :
    {x: Number(keys.has("KeyW")) - Number(keys.has("KeyS")),
     y: Number(keys.has("KeyD")) - Number(keys.has("KeyA")),
     right_x: Number(keys.has("ArrowRight")) - Number(keys.has("ArrowLeft")),
     right_y: Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown")),
     r1: keys.has("ShiftLeft") || keys.has("ShiftRight"),
     gait_button: keys.has("KeyX"),
     dpad: keys.has("ShiftLeft") || keys.has("ShiftRight") ? 0 :
       Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown"))};
}
function drawFrame(frame) {
  const {position, yaw} = frame.odometry;
  const [cx, cy, cz] = frame.reference_center;
  robotModel.position.set(-cx, -cy, -cz);
  robotRoot.position.set(...position, cz);
  robotRoot.rotation.z = yaw;
  if (followCamera.checked) {
    if (previousWorldPosition) {
      cameraTarget.x += position[0] - previousWorldPosition[0];
      cameraTarget.y += position[1] - previousWorldPosition[1];
    } else {
      cameraTarget.set(...position, -40);
    }
  }
  previousWorldPosition = [...position];
  // Snap by whole cells: the lattice stays fixed as the visible patch follows.
  grid.position.x = Math.round(position[0] / 50) * 50;
  grid.position.y = Math.round(position[1] / 50) * 50;
  originMarker.position.z = frame.ground;
  body.scale.set(...frame.body.size);
  body.position.set(...frame.body.center);
  // Ry(pitch) Rx(roll), matching the shared Python pose calculation.
  const [roll, pitch] = frame.body_rotation.map(THREE.MathUtils.degToRad);
  body.rotation.set(roll, pitch, 0, "YXZ");
  nose.rotation.copy(body.rotation);
  nose.scale.set(12, 30, 18); nose.position.set(...frame.body.nose);
  grid.position.z = frame.ground;
  Object.entries(frame.legs).forEach(([name, result]) => {
    const leg = LEGS[name];
    const points = result.points.map(p => new THREE.Vector3(...p));
    for (let i = 0; i < 3; i++) {
      positionSegment(leg.segments[i], points[i], points[i + 1], [6, 5.5, 4.5][i]);
      leg.joints[i].position.copy(points[i]);
      const cell = leg.tableRow.children[i + 1];
      const jointName = ["coxa", "femur", "tibia"][i];
      const requested = result.requested_angles[jointName];
      const limitedAngle = result.geometric_angles[jointName];
      const delta = limitedAngle - requested;
      cell.querySelector(".angle-before").textContent = requested.toFixed(1);
      cell.querySelector(".angle-after").textContent = `→ ${limitedAngle.toFixed(1)}`;
      cell.querySelector(".angle-delta").textContent = `Δ ${delta > 0 ? "+" : ""}${delta.toFixed(1)}°`;
      cell.classList.toggle("limited", result.limited[i]);
    }
    const limited = result.limited.some(Boolean);
    leg.footMesh.position.copy(points[3]);
    leg.footMesh.material = limited ? unreachableFootMaterial : footMaterial;
    leg.target.position.set(...result.target_world);
    leg.target.visible = frame.mode !== "servos";  // no IK target in the Servos mode
  });
  const support = frame.support;
  drawSupport(support);
  drawTopView(frame);
  recordMargin(frame);
  updateStabilityStats();
  drawMarginChart();
  status.hidden = true;  // shown only for connection / simulation errors
}
function drawSupport(support) {
  // Lines and points have no area: always statically unstable (trot is dynamic).
  support.level = support.kind !== "polygon" ? "near"
    : support.margin <= 0 ? "out"
    : support.margin < support.warning_margin ? "near" : "ok";
  supportGroup.visible = showSupport.checked;
  if (!supportGroup.visible) return;
  const color = SUPPORT_COLORS[support.level];
  const ground = support.com_ground[2] + 0.5;
  const vertices = support.polygon;
  const isArea = vertices.length >= 3;
  supportFill.visible = supportOutline.visible = isArea;
  supportLine.visible = vertices.length === 2;
  if (isArea) {
    const fill = supportFillGeometry.attributes.position;
    const outline = supportOutlineGeometry.attributes.position;
    vertices.forEach(([x, y], i) => { fill.setXYZ(i, x, y, ground); outline.setXYZ(i, x, y, ground); });
    fill.needsUpdate = outline.needsUpdate = true;
    supportFillGeometry.setDrawRange(0, vertices.length === 3 ? 3 : 6);
    supportOutlineGeometry.setDrawRange(0, vertices.length);
    supportFillGeometry.computeBoundingSphere();
    supportOutlineGeometry.computeBoundingSphere();
  } else if (supportLine.visible) {
    positionSegment(supportLine, new THREE.Vector3(...vertices[0], ground),
                    new THREE.Vector3(...vertices[1], ground), 2.5);
  }
  supportFill.material.color.setHex(color);
  supportOutline.material.color.setHex(color);
  supportLine.material.color.setHex(color);
  comGroundMarker.material.color.setHex(color);
  comMarker.position.set(...support.com);
  comGroundMarker.position.set(support.com_ground[0], support.com_ground[1], ground + 0.1);
  plumbGeometry.attributes.position.setXYZ(0, ...support.com);
  plumbGeometry.attributes.position.setXYZ(1, support.com_ground[0], support.com_ground[1], ground);
  plumbGeometry.attributes.position.needsUpdate = true;
  plumbGeometry.computeBoundingSphere();
  plumbLine.computeLineDistances();
}

// 2D top view, +X up and +Y (left) to the left. Inset: robot axes, nose up.
// Full screen: world axes from the odometry, so the robot walks and turns as in 3D.
const topCanvas = document.getElementById("topview");
const top2d = topCanvas.getContext("2d");
const panel = document.getElementById("panel");
const cssColor = hex => `#${hex.toString(16).padStart(6, "0")}`;
const VIEW_MODES = ["3d", "inset", "2d"];
let viewMode = "inset";
let insetRange = 280;   // half-size of the inset [mm], eased to fit the feet
let fullRange = 450;    // half of the shorter visible side in full screen [mm]
let viewCenter = null;  // world [x, y] at the center of the full-screen view
let viewScale = 1;      // px per mm of the last full-screen draw
let previousViewPosition = null;
let lastFrame = null;
let trailFrame = null;
const comTrail = [];    // world CoM ground projections

function clearTopView() {
  comTrail.length = 0;
  viewCenter = previousViewPosition = null;
}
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
  if (event.code !== "KeyV" || event.repeat || event.target.matches("input,button,select")) return;
  setViewMode(VIEW_MODES[(VIEW_MODES.indexOf(viewMode) + 1) % VIEW_MODES.length]);
});
topCanvas.addEventListener("wheel", event => {
  fullRange = clamp(fullRange * (1 + event.deltaY * 0.001), 150, 5000);
  event.preventDefault();
  if (lastFrame) drawTopView(lastFrame);
}, {passive: false});
let topDrag = null;
topCanvas.addEventListener("pointerdown", event => {
  if (event.button !== 0 && event.button !== 1) return;
  event.preventDefault();
  topDrag = {id: event.pointerId, x: event.clientX, y: event.clientY};
  topCanvas.setPointerCapture(event.pointerId);
});
topCanvas.addEventListener("pointermove", event => {
  if (!topDrag || event.pointerId !== topDrag.id || !viewCenter) return;
  // Screen right is world -Y, screen down is world -X.
  viewCenter[1] += (event.clientX - topDrag.x) / viewScale;
  viewCenter[0] += (event.clientY - topDrag.y) / viewScale;
  topDrag.x = event.clientX; topDrag.y = event.clientY;
  if (lastFrame) drawTopView(lastFrame);
});
["pointerup", "pointercancel", "lostpointercapture"].forEach(type =>
  topCanvas.addEventListener(type, event => {
    if (topDrag && event.pointerId === topDrag.id) topDrag = null;
  }));

function updateTrails(frame, toWorld) {
  const com = toWorld(frame.support.com_ground);
  const last = comTrail[comTrail.length - 1];
  if (!last || Math.hypot(com[0] - last[0], com[1] - last[1]) > 2) comTrail.push(com);
  if (comTrail.length > 1500) comTrail.shift();
}

function drawTopView(frame) {
  lastFrame = frame;
  const [cx, cy] = frame.reference_center;
  const {position, yaw} = frame.odometry;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const toWorld = p => [position[0] + c * (p[0] - cx) - s * (p[1] - cy),
                        position[1] + s * (p[0] - cx) + c * (p[1] - cy)];
  if (frame !== trailFrame) { updateTrails(frame, toWorld); trailFrame = frame; }
  if (viewMode === "3d") return;
  const full = viewMode === "2d";
  const ratio = Math.min(devicePixelRatio, 2);
  const width = topCanvas.clientWidth, height = topCanvas.clientHeight;
  if (topCanvas.width !== Math.round(width * ratio) || topCanvas.height !== Math.round(height * ratio)) {
    topCanvas.width = Math.round(width * ratio);
    topCanvas.height = Math.round(height * ratio);
  }
  const g = top2d;
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, width, height);
  const support = frame.support;
  // Robot points -> view coordinates (world in full screen, robot-relative in the inset).
  const toView = full ? toWorld : p => [p[0] - cx, p[1] - cy];
  let center, scale, screenX, screenY;
  if (full) {
    if (!viewCenter) viewCenter = [...position];
    else if (followCamera.checked && previousViewPosition) {
      viewCenter[0] += position[0] - previousViewPosition[0];
      viewCenter[1] += position[1] - previousViewPosition[1];
    }
    previousViewPosition = [...position];
    // Keep the robot centered in the area left of the panel.
    const visibleWidth = Math.max(200, width - panel.offsetWidth - 24);
    center = viewCenter;
    scale = viewScale = Math.min(visibleWidth, height) / 2 / fullRange;
    screenX = visibleWidth / 2; screenY = height / 2;
  } else {
    previousViewPosition = null;
    const extent = Math.max(...Object.values(frame.legs).flatMap(leg =>
      leg.points.map(p => Math.max(Math.abs(p[0] - cx), Math.abs(p[1] - cy)))));
    insetRange += (Math.max(200, extent * 1.4 + 30) - insetRange) * 0.05;
    center = [0, 0];
    scale = Math.min(width, height) / 2 / insetRange;
    screenX = width / 2; screenY = height / 2 + 10;  // room for the header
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
      g.strokeStyle = Math.abs(mm) < 1e-6 ? "#3a4452" : "#232a34";
      const a = [0, 0], b = [0, 0];
      a[axis] = b[axis] = mm;
      a[1 - axis] = center[1 - axis] - reach; b[1 - axis] = center[1 - axis] + reach;
      path([a, b], false, view); g.stroke();
    }
  }
  // Body (roll/pitch ignored in plan view) and nose.
  const [bx, by] = frame.body.center;
  const [lx, ly] = frame.body.size;
  g.fillStyle = "#2b3441"; g.strokeStyle = "#5f7794"; g.lineWidth = 1;
  path([[bx + lx / 2, by + ly / 2], [bx + lx / 2, by - ly / 2],
        [bx - lx / 2, by - ly / 2], [bx - lx / 2, by + ly / 2]], true);
  g.fill(); g.stroke();
  g.fillStyle = cssColor(SUPPORT_COLORS.ok);
  const [nx, ny] = frame.body.nose;
  path([[nx + 6, ny + 9], [nx + 6, ny - 9], [nx - 6, ny - 9], [nx - 6, ny + 9]], true); g.fill();
  // Legs: segments, then feet (filled = contact, ring = swing, red = servo limit).
  const middle = toView([cx, cy]);
  const labelSize = full ? 12 : 10;
  Object.entries(frame.legs).forEach(([name, leg]) => {
    g.strokeStyle = "#8fa3bd"; g.lineWidth = full ? 4 : 3;
    path(leg.points); g.stroke();
    const foot = toView(leg.points[3]);
    const contact = support.feet.includes(name);
    const color = leg.limited.some(Boolean) ? cssColor(SUPPORT_COLORS.out) : "#e4e8ee";
    g.beginPath(); g.arc(sx(foot), sy(foot), full ? 6 : 5, 0, 2 * Math.PI);
    g.lineWidth = 2; g.strokeStyle = color; g.fillStyle = color;
    contact ? g.fill() : g.stroke();
    // Label outward from the body center, in screen space (works when rotated).
    const outX = Math.sign(sx(foot) - sx(middle)) || 1, outY = Math.sign(sy(foot) - sy(middle)) || 1;
    g.fillStyle = "#8a94a3"; g.font = `${labelSize}px Segoe UI, system-ui, sans-serif`;
    g.textAlign = outX > 0 ? "left" : "right";
    g.fillText(name.toUpperCase(), sx(foot) + outX * 9, sy(foot) + outY * 9 + labelSize / 3);
    g.textAlign = "left";
  });
  // Support polygon / line above the body.
  const color = cssColor(SUPPORT_COLORS[support.level]);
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
    g.setLineDash([5, 4]); g.strokeStyle = COM_PLAN_COLOR; g.lineWidth = 1.5;
    path(plan.region, plan.region.length >= 3); g.stroke(); g.setLineDash([]);
    const target = toView(plan.target);
    g.fillStyle = COM_PLAN_COLOR;
    g.beginPath(); g.arc(sx(target), sy(target), full ? 5 : 4, 0, 2 * Math.PI); g.fill();
  }
  // Path of the CoM projection, above the body.
  if (full && comTrail.length > 1) {
    g.strokeStyle = "rgba(53, 208, 186, 0.6)"; g.lineWidth = 1.5;
    path(comTrail, false, view); g.stroke();
  }
  // CoM projection: crosshair with a ring in the stability color.
  const com = toView(support.com_ground);
  const comX = sx(com), comY = sy(com), mark = full ? 1.3 : 1;
  g.strokeStyle = color; g.lineWidth = 2.5;
  g.beginPath(); g.arc(comX, comY, 8 * mark, 0, 2 * Math.PI); g.stroke();
  g.strokeStyle = "#ffffff"; g.lineWidth = 1.5;
  g.beginPath(); g.moveTo(comX - 12 * mark, comY); g.lineTo(comX + 12 * mark, comY);
  g.moveTo(comX, comY - 12 * mark); g.lineTo(comX, comY + 12 * mark); g.stroke();
  // Readout.
  const big = full ? 18 : 12, small = full ? 13 : 11, left = full ? 24 : 12, top = full ? 34 : 20;
  g.font = `600 ${big}px Segoe UI, system-ui, sans-serif`; g.fillStyle = color;
  g.fillText(formatReading(stabilityReading(support)), left, top);
  g.font = `${small}px Segoe UI, system-ui, sans-serif`; g.fillStyle = "#8a94a3";
  g.fillText(`${support.feet.length} legs · ${support.kind} · ${frame.gait} · grid ${spacing} mm`,
             left, top + small + 6);
  if (full) g.fillText("Wheel: zoom · drag: pan · V: switch view", left, height - 20);
}
// One number per moment. Gaits with two legs swinging together (trot): distance
// of the CoM from the support line on 2 legs. Others (crawl): signed margin
// inside the triangle on 3 legs. On 4 legs the robot is comfortably supported: "—".
function stabilityReading(support) {
  if (support.feet.length >= 4) return {label: "4 legs, CoM", value: null};
  if (support.kind === "line") return {label: "CoM to line", value: Math.abs(support.margin)};
  if (support.kind === "polygon") return {label: "CoM margin", value: support.margin};
  return {label: "CoM", value: null};
}
const formatReading = reading =>
  `${reading.label} ${reading.value === null ? "—" : `${reading.value.toFixed(1)} mm`}`;

// Chart over one gait cycle (x = gait phase, so leg exchanges line up).
const marginChart = document.getElementById("margin-chart");
const chart2d = marginChart.getContext("2d");
const CHART_MODES = {
  line: {title: "CoM distance from line vs gait phase", range: [0, 40], ticks: [0, 10, 20, 30, 40],
         keep: s => s.kind === "line",
         // On 4 legs nothing is at risk: plot 0 so the curve stays continuous.
         plotValue: s => (s.kind === "line" ? s.value : s.legs >= 4 ? 0 : null)},
  polygon: {title: "CoM margin (3 legs) vs gait phase", range: [-20, 80], ticks: [-20, 0, 20, 40, 60, 80],
            keep: s => s.kind === "polygon" && s.legs === 3,
            plotValue: s => (s.kind === "polygon" && s.legs === 3 ? s.value : null)},
};
let cycleSamples = [], previousCycle = [], lastSamplePhase = null, chartGait = null;
let chartMode = "polygon";
let chartHover = null;  // hovered phase, or null

function resetMarginChart() {
  cycleSamples = []; previousCycle = []; lastSamplePhase = null;
}
function recordMargin(frame) {
  const support = frame.support;
  if (frame.gait !== chartGait) { resetMarginChart(); chartGait = frame.gait; }
  chartMode = support.metric;
  if (!(frame.ramp > 0)) return;  // standing: nothing to plot
  const phase = frame.sample_phase;
  if (lastSamplePhase !== null && phase < lastSamplePhase - 0.5) {
    // Wrapped into a new cycle; keep it as "previous" only if it was (almost) complete.
    const span = cycleSamples.length ? cycleSamples.at(-1).phase - cycleSamples[0].phase : 0;
    if (span >= 0.9) previousCycle = cycleSamples;
    cycleSamples = [];
  }
  lastSamplePhase = phase;
  cycleSamples.push({phase, value: stabilityReading(support).value, kind: support.kind,
                     legs: support.feet.length, warning: support.warning_margin});
}
function updateStabilityStats() {
  const complete = previousCycle.length > 0;
  const samples = complete ? previousCycle : cycleSamples;
  const set = (id, text) => { document.getElementById(id).textContent = text; };
  set("chart-title", CHART_MODES[chartMode].title);
  set("stats-caption", complete ? "Last full cycle"
    : samples.length ? "Current cycle (in progress)" : "Walk to collect data");
  const share = count => samples.length ? `${(100 * count / samples.length).toFixed(0)} %` : "—";
  const kept = samples.filter(CHART_MODES[chartMode].keep);
  const pick = better => kept.reduce((best, s) => (!best || better(s, best) ? s : best), null);
  const cell = document.getElementById("stat-a");
  if (chartMode === "line") {
    const worst = pick((s, best) => s.value > best.value);
    set("stat-a-label", "Max CoM distance from line");
    set("stat-a", worst ? `${worst.value.toFixed(1)} mm` : "—");
    set("stat-c-label", "Cycle on 2 legs");
    set("stat-c", share(kept.length));
    cell.className = "";
  } else {
    const worst = pick((s, best) => s.value < best.value);
    set("stat-a-label", "Min CoM margin (3 legs)");
    set("stat-a", worst ? `${worst.value.toFixed(1)} mm` : "—");
    set("stat-c-label", "Cycle with margin < 10 mm");
    set("stat-c", share(kept.filter(s => s.value < s.warning).length));
    cell.className = !worst ? "" : worst.value <= 0 ? "out" : worst.value < worst.warning ? "near" : "ok";
  }
}
function drawMarginChart() {
  const ratio = Math.min(devicePixelRatio, 2);
  const width = marginChart.clientWidth, height = marginChart.clientHeight;
  if (!width) return;
  if (marginChart.width !== Math.round(width * ratio) || marginChart.height !== Math.round(height * ratio)) {
    marginChart.width = Math.round(width * ratio);
    marginChart.height = Math.round(height * ratio);
  }
  const g = chart2d;
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, width, height);
  const mode = CHART_MODES[chartMode];
  const left = 30, right = 8, top = 8, bottom = 20;
  const plotW = width - left - right, plotH = height - top - bottom;
  const [lo, hi] = mode.range;
  const px = phase => left + phase * plotW;
  const py = mm => top + (hi - clamp(mm, lo, hi)) / (hi - lo) * plotH;
  g.font = "10px Segoe UI, system-ui, sans-serif";
  if (chartMode === "polygon") {
    // Area below zero = CoM outside the support triangle.
    g.fillStyle = "rgba(255, 107, 87, 0.08)";
    g.fillRect(left, py(0), plotW, py(lo) - py(0));
  }
  // Recessive grid and axis labels.
  g.lineWidth = 1; g.fillStyle = "#8a94a3";
  g.textAlign = "right"; g.textBaseline = "middle";
  for (const mm of mode.ticks) {
    g.strokeStyle = "#232a34";
    g.beginPath(); g.moveTo(left, py(mm)); g.lineTo(left + plotW, py(mm)); g.stroke();
    g.fillText(String(mm), left - 5, py(mm));
  }
  g.textAlign = "center"; g.textBaseline = "top";
  for (const phase of [0, 0.25, 0.5, 0.75, 1]) {
    g.strokeStyle = "#232a34";
    g.beginPath(); g.moveTo(px(phase), top); g.lineTo(px(phase), top + plotH); g.stroke();
    g.fillText(String(phase), px(phase), top + plotH + 5);
  }
  const warning = (cycleSamples[0] || previousCycle[0])?.warning ?? 10;
  if (chartMode === "line") {
    // Gray bands: phases on 4 legs, where the plotted 0 means "supported".
    g.fillStyle = "rgba(143, 163, 189, 0.10)";
    let run = null;
    for (const s of [...cycleSamples, null]) {
      if (s && s.legs >= 4) { run = run ? [run[0], s.phase] : [s.phase, s.phase]; continue; }
      if (run) g.fillRect(px(run[0]), top, Math.max(2, px(run[1]) - px(run[0])), plotH);
      run = null;
    }
  }
  if (chartMode === "polygon") {
    // Reference lines: 0 (edge of the triangle) and the warning margin.
    g.strokeStyle = cssColor(SUPPORT_COLORS.out);
    g.beginPath(); g.moveTo(left, py(0)); g.lineTo(left + plotW, py(0)); g.stroke();
    g.strokeStyle = cssColor(SUPPORT_COLORS.near); g.setLineDash([4, 3]);
    g.beginPath(); g.moveTo(left, py(warning)); g.lineTo(left + plotW, py(warning)); g.stroke();
    g.setLineDash([]);
    g.textAlign = "right"; g.textBaseline = "bottom"; g.fillStyle = "#8a94a3";
    g.fillText(`${warning} mm`, left + plotW - 2, py(warning) - 1);
  }
  // Only the moments the metric describes; gaps where it has no value.
  const visible = s => mode.plotValue(s) !== null;
  const plot = (samples, color, lineWidth) => {
    g.strokeStyle = color; g.lineWidth = lineWidth; g.lineJoin = "round";
    g.beginPath();
    let previous = null;
    for (const s of samples) {
      if (!visible(s)) { previous = null; continue; }
      if (previous && s.phase - previous.phase < 0.05) g.lineTo(px(s.phase), py(mode.plotValue(s)));
      else g.moveTo(px(s.phase), py(mode.plotValue(s)));
      previous = s;
    }
    g.stroke();
  };
  plot(cycleSamples, cssColor(SUPPORT_COLORS.ok), 2);
  const latest = cycleSamples.at(-1);
  if (latest && visible(latest)) {
    g.fillStyle = cssColor(SUPPORT_COLORS.ok); g.strokeStyle = "#161b23"; g.lineWidth = 2;
    g.beginPath(); g.arc(px(latest.phase), py(mode.plotValue(latest)), 4, 0, 2 * Math.PI); g.fill(); g.stroke();
  }
  // Hover: crosshair + readout of the nearest sample of the current cycle.
  if (chartHover !== null) {
    const nearest = samples => samples.filter(s => visible(s) && Math.abs(s.phase - chartHover) < 0.02)
      .reduce((best, s) => (!best || Math.abs(s.phase - chartHover) < Math.abs(best.phase - chartHover)
                            ? s : best), null);
    const sample = nearest(cycleSamples);
    const x = px(chartHover);
    g.strokeStyle = "#8a94a3"; g.lineWidth = 1;
    g.beginPath(); g.moveTo(x, top); g.lineTo(x, top + plotH); g.stroke();
    let text = `phase ${chartHover.toFixed(2)} · 4 legs or no data`;
    if (sample) {
      g.fillStyle = "#e4e8ee"; g.strokeStyle = "#161b23"; g.lineWidth = 2;
      g.beginPath(); g.arc(px(sample.phase), py(mode.plotValue(sample)), 4, 0, 2 * Math.PI); g.fill(); g.stroke();
      text = sample.legs >= 4 ? `phase ${sample.phase.toFixed(2)} · 4 legs, supported`
        : `phase ${sample.phase.toFixed(2)} · ${sample.value.toFixed(1)} mm · ${sample.legs} legs`;
    }
    g.font = "11px Segoe UI, system-ui, sans-serif";
    const boxW = g.measureText(text).width + 12;
    const boxX = clamp(x - boxW / 2, left, left + plotW - boxW);
    g.fillStyle = "rgba(14, 17, 22, 0.92)"; g.fillRect(boxX, top, boxW, 18);
    g.fillStyle = "#e4e8ee"; g.textAlign = "left"; g.textBaseline = "middle";
    g.fillText(text, boxX + 6, top + 9);
  }
  g.textAlign = "left"; g.textBaseline = "alphabetic";
}
marginChart.addEventListener("pointermove", event => {
  const rect = marginChart.getBoundingClientRect();
  chartHover = clamp((event.clientX - rect.left - 30) / (rect.width - 38), 0, 1);
  drawMarginChart();
});
marginChart.addEventListener("pointerleave", () => { chartHover = null; drawMarginChart(); });

// --- Servos mode: one slider per servo, values are ESP commands. ---
// The server owns the slider state (shared by all tabs) and, when "Send to
// robot" is on, streams it to the ESP. Walk mode never sends anything.
let mode = "walk";
let lastWalkFrame = null;
const servoRows = {};          // id -> {spec, row, range, number, logical}
const pendingTargets = {};     // slider changes not yet sent
const servoOps = [];           // queued POSTs: [{path, body}]
const servoSend = document.getElementById("servo-send");
const servoStatus = document.getElementById("servo-status");
const servoPose = document.getElementById("servo-pose");
// "All legs": one offset [dx, dy, dz] added to every foot (leg axes, like XYZ),
// from the pose at the first move; the server resets it after any other change.
const OFFSET_AXES = [
  {label: "x", hint: "all feet forward + (body back) / back −", min: -100, max: 100},
  {label: "y", hint: "wider + / narrower −", min: -100, max: 100},
  {label: "z", hint: "feet up + (body down) / down −", min: -150, max: 150},
];
const offsetInputs = [];       // [{range, number}] per axis
let pendingOffset = null;      // [dx, dy, dz] not yet sent [mm]
let shownOffset = [0, 0, 0];
// XYZ mode: foot position in the leg's IK axes (from the coxa joint, axes parallel
// to the body, +y outward), as stored in poses.json "feet". The server solves IK.
const FOOT_AXES = [
  {label: "x", hint: "forward + / back −", min: -200, max: 200},
  {label: "y", hint: "outward + / inward −", min: -60, max: 250},
  {label: "z", hint: "up + / down −", min: -220, max: 150},
];
const footRows = {};           // leg -> {inputs: [{range, number}], angles, error}
const pendingFeet = {};        // leg -> [x, y, z] not yet sent
let feetErrors = {};           // leg -> message from the server (unreachable / limits)
let feetTarget = null;         // last server foot targets, base for a new slider move
const specsByLeg = {};         // leg -> servo specs (for the small angle readout)
let sliderMode = "xyz";
const LEGENDS = {
  xyz: "x / y / z = foot position in mm from the coxa joint, in the leg's own axes: the same on every leg (y is always outward). Small print: logical angle and the command sent to ESP.",
  angles: "Slider = logical angle (no trim, no inversion; same on every leg, as in the Walk table). Small print: command sent to ESP.",
};
function clearPendingSliders() {
  for (const id of Object.keys(pendingTargets)) delete pendingTargets[id];
  for (const leg of Object.keys(pendingFeet)) delete pendingFeet[leg];
}
function setSliderMode(next) {
  sliderMode = next;
  document.getElementById("feet-sliders").hidden = next !== "xyz";
  document.getElementById("servo-sliders").hidden = next !== "angles";
  document.getElementById("servo-legend").textContent = LEGENDS[next];
  document.getElementById("servo-unit").textContent = next === "xyz" ? "foot position mm" : "logical angle °";
}
document.querySelectorAll('input[name="slider-mode"]').forEach(input =>
  input.addEventListener("change", () => { setSliderMode(input.value); input.blur(); }));
setSliderMode("xyz");
// Sliders show logical angles (no trim, no inversion: same on every leg);
// the server and the ESP still work in servo commands.
const logicalAngle = (spec, command) =>
  spec.inverted ? 180 - (command - spec.trim) : command - spec.trim;
const commandAngle = (spec, logical) =>
  spec.inverted ? 180 - logical + spec.trim : logical + spec.trim;
const logicalRange = spec => {
  const [a, b] = [logicalAngle(spec, spec.min), logicalAngle(spec, spec.max)];
  return [Math.min(a, b), Math.max(a, b)];
};

async function loadServos() {
  const response = await fetch("/api/servos", {signal: AbortSignal.timeout(3000)});
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  const config = await response.json();
  document.getElementById("servo-esp").textContent = `ESP ${config.esp}`;
  document.getElementById("servo-speed").textContent = config.max_speed;
  buildFootSliders(config.servos);
  const container = document.getElementById("servo-sliders");
  for (const leg of Object.keys(LEGS)) {
    const group = document.createElement("div");
    group.className = "servo-leg";
    group.innerHTML = `<h3>${leg.toUpperCase()}</h3>`;
    for (const spec of config.servos.filter(s => s.leg === leg)) {
      const row = document.createElement("div");
      row.className = "servo-row" + (spec.active ? "" : " inactive");
      const id = `servo-${spec.id}`;
      const [lo, hi] = logicalRange(spec);
      row.innerHTML = `<label for="${id}">${spec.joint} <small>#${spec.id} · ${lo}–${hi}°${
        spec.inverted ? " · inv" : ""}${spec.trim ? ` · trim ${spec.trim > 0 ? "+" : ""}${spec.trim}` : ""}${
        spec.active ? "" : " · inactive"}</small></label>
        <input type="number" min="${lo}" max="${hi}" step="0.1" aria-label="${leg} ${spec.joint} logical angle">
        <input type="range" id="${id}" min="${lo}" max="${hi}" step="0.1">
        <span class="servo-logical"></span>`;
      const [number, range] = [row.querySelector('input[type="number"]'), row.querySelector('input[type="range"]')];
      const entry = servoRows[spec.id] = {spec, row, range, number, logical: row.querySelector(".servo-logical")};
      const apply = logical => {
        if (!Number.isFinite(logical)) return;
        const value = clamp(commandAngle(spec, clamp(logical, lo, hi)), spec.min, spec.max);
        if (Object.keys(pendingFeet).length) flushPendingTargets();  // XYZ moves made before go first
        flushPendingOffset();
        pendingTargets[spec.id] = value;
        showServoValue(entry, value);
      };
      range.addEventListener("input", () => apply(Number(range.value)));
      number.addEventListener("change", () => apply(Number(number.value)));
      showServoValue(entry, config.start[spec.id]);
      group.appendChild(row);
    }
    container.appendChild(group);
  }
}
function buildFootSliders(servos) {
  const container = document.getElementById("feet-sliders");
  for (const leg of Object.keys(LEGS)) {
    specsByLeg[leg] = servos.filter(s => s.leg === leg);
    const group = document.createElement("div");
    group.className = "servo-leg";
    group.innerHTML = `<h3>${leg.toUpperCase()}</h3>`;
    const inputs = FOOT_AXES.map((axis, index) => {
      const row = document.createElement("div");
      row.className = "servo-row";
      const id = `foot-${leg}-${axis.label}`;
      row.innerHTML = `<label for="${id}">${axis.label} <small>${axis.hint} · mm</small></label>
        <input type="number" min="${axis.min}" max="${axis.max}" step="0.1" aria-label="${leg} foot ${axis.label} in mm">
        <input type="range" id="${id}" min="${axis.min}" max="${axis.max}" step="0.5">`;
      const [number, range] = [row.querySelector('input[type="number"]'), row.querySelector('input[type="range"]')];
      const apply = value => {
        const base = pendingFeet[leg] || feetTarget?.[leg];
        if (!Number.isFinite(value) || !base) return;
        flushPendingTargets();  // angle moves made before this one go first
        flushPendingOffset();
        const point = [...base];
        point[index] = clamp(value, axis.min, axis.max);
        pendingFeet[leg] = point;
        showFoot(leg, point);
        // Linked legs copy this axis, mirrored: left/right share x, y, z (y is
        // outward on both sides); front/rear flip the sign of x.
        for (const other of linkedLegs(leg)) {
          const otherBase = pendingFeet[other] || feetTarget?.[other];
          if (!otherBase) continue;
          const mirrored = [...otherBase];
          mirrored[index] = index === 0 && other[1] !== leg[1] ? -point[0] : point[index];
          pendingFeet[other] = mirrored;
          showFoot(other, mirrored);
        }
      };
      range.addEventListener("input", () => apply(Number(range.value)));
      number.addEventListener("change", () => apply(Number(number.value)));
      group.appendChild(row);
      return {range, number};
    });
    const angles = document.createElement("p");
    angles.className = "foot-angles";
    const error = document.createElement("p");
    error.className = "foot-error"; error.setAttribute("role", "status"); error.hidden = true;
    group.append(angles, error);
    footRows[leg] = {inputs, angles, error};
    container.appendChild(group);
  }
}
let linkMode = "none";
document.querySelectorAll('input[name="link-mode"]').forEach(input =>
  input.addEventListener("change", () => { linkMode = input.value; input.blur(); }));
function linkedLegs(leg) {
  const [side, end] = leg;  // "lf" -> "l", "f"
  if (linkMode === "lr") return [(side === "l" ? "r" : "l") + end];
  if (linkMode === "fr") return [side + (end === "f" ? "r" : "f")];
  if (linkMode === "all") return Object.keys(LEGS).filter(other => other !== leg);
  return [];
}
function showFoot(leg, point) {
  footRows[leg].inputs.forEach(({range, number}, i) => {
    if (document.activeElement !== number) number.value = point[i].toFixed(1);
    if (document.activeElement !== range || !(leg in pendingFeet)) range.value = point[i];
  });
}
// Small print under XYZ sliders: logical angle and servo command per joint (debugging).
function showFootAngles(leg, frame) {
  footRows[leg].angles.innerHTML = specsByLeg[leg].map(spec => {
    const command = frame.servo_target[spec.id], current = frame.servo_current[spec.id];
    const limited = command <= spec.min + 1e-6 || command >= spec.max - 1e-6;
    const moving = Math.abs(current - command) > 0.05 ? "…" : "";
    const text = `${spec.joint} ${logicalAngle(spec, command).toFixed(1)}° (cmd ${command.toFixed(1)})${moving}`;
    return limited ? `<span class="limit">${text}</span>` : text;
  }).join(" · ");
  const message = feetErrors[leg] || "";
  footRows[leg].error.textContent = message;
  footRows[leg].error.hidden = !message;
}
function showServoValue(entry, command, current = command) {
  const {spec} = entry;
  const logical = logicalAngle(spec, command);
  if (document.activeElement !== entry.number) entry.number.value = logical.toFixed(1);
  if (document.activeElement !== entry.range || !(spec.id in pendingTargets)) entry.range.value = logical;
  const moving = Math.abs(current - command) > 0.05
    ? ` · now ${logicalAngle(spec, current).toFixed(1)}°` : "";
  entry.logical.textContent = `command ${command.toFixed(1)}°${moving}`;
  entry.row.classList.toggle("limited", command <= spec.min + 1e-6 || command >= spec.max - 1e-6);
}
function updateServoPanel(frame) {
  for (const [id, entry] of Object.entries(servoRows)) {
    if (id in pendingTargets) continue;  // the user's newer value wins
    showServoValue(entry, frame.servo_target[id], frame.servo_current[id]);
  }
  feetTarget = frame.feet_target;
  for (const leg of Object.keys(footRows)) {
    if (!(leg in pendingFeet)) showFoot(leg, frame.feet_target[leg]);  // the user's newer value wins
    showFootAngles(leg, frame);
  }
  if (!servoOps.some(op => op.path === "/api/servos/sending")) servoSend.checked = frame.sending;
  if (pendingOffset === null && !servoOps.some(op => op.path === "/api/servos/offset"))
    showOffset(frame.feet_offset ?? [0, 0, 0]);
  // Body tilt from the feet: where a rigid robot would come to rest on flat ground.
  const [roll, pitch] = frame.body_rotation;
  const feet = [...frame.support.feet.map(name => name.toUpperCase()),
                ...(frame.support.body?.length ? ["body"] : [])].join(" ");
  servoPose.textContent = frame.tipping
    ? "Would tip over: CoM is outside every support triangle."
    : `Resting on ${feet} · roll ${roll.toFixed(1)}° · pitch ${pitch.toFixed(1)}°`;
  servoPose.classList.toggle("warning", frame.tipping);
}
function showServoError(message) {
  servoStatus.textContent = message;
  servoStatus.hidden = !message;
}
function setMode(next) {
  if (next === mode) return;
  mode = next;
  document.querySelectorAll('input[name="app-mode"]').forEach(input => { input.checked = input.value === mode; });
  document.querySelectorAll(".walk-only").forEach(el => { el.hidden = mode !== "walk"; });
  document.querySelectorAll(".servo-only").forEach(el => { el.hidden = mode !== "servos"; });
  keys.clear();
  showServoError("");
  if (mode === "servos") {
    servoOps.length = 0;
    pendingOffset = null;
    // Sliders start from the pose the Walk mode is showing right now.
    if (lastWalkFrame) {
      const legs = Object.fromEntries(Object.entries(lastWalkFrame.legs)
        .map(([name, leg]) => [name, leg.geometric_angles]));
      servoOps.push({path: "/api/servos/load-pose", body: {legs}});
    }
  } else {
    // Walk never drives the robot: stop sending right away.
    servoSend.checked = false;
    fetch("/api/servos/sending", {method: "POST", headers: {"Content-Type": "application/json"},
      body: JSON.stringify({enabled: false})}).catch(() => {});
  }
}
document.querySelectorAll('input[name="app-mode"]').forEach(input =>
  input.addEventListener("change", () => { setMode(input.value); input.blur(); }));
servoSend.addEventListener("change", () => {
  showServoError("");
  servoOps.push({path: "/api/servos/sending", body: {enabled: servoSend.checked}});
});
// All legs: every foot moves by the same offset (server-side FK -> IK, all or nothing).
function showOffset(offset) {
  shownOffset = [...offset];
  offsetInputs.forEach(({range, number}, i) => {
    if (document.activeElement !== range) range.value = offset[i];
    if (document.activeElement !== number) number.value = Math.round(offset[i]);
  });
}
function flushPendingOffset() {
  if (pendingOffset === null) return;
  servoOps.push({path: "/api/servos/offset", body: {offset: pendingOffset}});
  pendingOffset = null;
}
OFFSET_AXES.forEach((axis, index) => {
  const row = document.createElement("div");
  row.className = "servo-row";
  const id = `all-legs-${axis.label}`;
  row.innerHTML = `<label for="${id}">${axis.label} <small>${axis.hint}</small></label>
    <input type="number" min="${axis.min}" max="${axis.max}" step="1" value="0" aria-label="All legs ${axis.label} offset in mm">
    <input type="range" id="${id}" min="${axis.min}" max="${axis.max}" step="1" value="0">`;
  const [number, range] = [row.querySelector('input[type="number"]'), row.querySelector('input[type="range"]')];
  const apply = value => {
    if (!Number.isFinite(value)) return;
    flushPendingTargets();  // single-leg moves made before this one go first
    const offset = [...(pendingOffset || shownOffset)];
    offset[index] = clamp(Math.round(value), axis.min, axis.max);
    pendingOffset = offset;
    showOffset(offset);
  };
  range.addEventListener("input", () => apply(Number(range.value)));
  number.addEventListener("change", () => apply(Number(number.value)));
  offsetInputs.push({range, number});
  document.getElementById("all-legs").appendChild(row);
});
document.getElementById("servo-start-pose").addEventListener("click", () => {
  clearPendingSliders();
  pendingOffset = null;
  servoOps.push({path: "/api/servos/start-pose", body: {}});
});

// --- Saved poses (poses.json on the server, logical angles). ---
const poseName = document.getElementById("pose-name");
const poseSelect = document.getElementById("pose-select");
const poseNotice = document.getElementById("pose-notice");
let poseNames = [];
function showPoses(names) {
  const selected = poseSelect.value;
  poseNames = names;
  poseSelect.innerHTML = names.length
    ? names.map(() => "<option></option>").join("")
    : `<option value="">(no saved poses)</option>`;
  names.forEach((name, i) => { poseSelect.options[i].value = name; poseSelect.options[i].textContent = name; });
  if (names.includes(selected)) poseSelect.value = selected;
  for (const id of ["pose-delete", "pose-play"]) document.getElementById(id).disabled = !names.length;
  renderSteps();  // pose dropdowns in the sequence editor follow the library
}
async function loadPoses() {
  const response = await fetch("/api/poses", {signal: AbortSignal.timeout(3000)});
  const data = await response.json();
  if (!response.ok) { showServoError(data.error || `HTTP ${response.status}`); showPoses([]); return; }
  showPoses(data.poses);
  showSequences(data.sequences || {});
}
// Slider moves not yet sent must reach the server before the pose is saved.
function flushPendingTargets() {
  if (Object.keys(pendingTargets).length) {
    const angles = {...pendingTargets};
    for (const id of Object.keys(angles)) delete pendingTargets[id];
    servoOps.push({path: "/api/servos/targets", body: {angles}});
  }
  if (Object.keys(pendingFeet).length) {
    const feet = {...pendingFeet};
    for (const leg of Object.keys(feet)) delete pendingFeet[leg];
    servoOps.push({path: "/api/servos/feet", body: {feet}});
  }
}
document.getElementById("pose-save").addEventListener("click", () => {
  const name = poseName.value.trim();
  if (!name) { poseName.focus(); return; }
  if (poseNames.includes(name) && !confirm(`Overwrite pose "${name}"?`)) return;
  flushPendingTargets();
  flushPendingOffset();
  servoOps.push({path: "/api/servos/save-pose", body: {name}});
  poseSelect.value = name;
});
document.getElementById("pose-delete").addEventListener("click", () => {
  const name = poseSelect.value;
  if (name && confirm(`Delete pose "${name}"?`)) servoOps.push({path: "/api/servos/delete-pose", body: {name}});
});
document.getElementById("pose-play").addEventListener("click", () => {
  const name = poseSelect.value;
  if (!name) return;
  clearPendingSliders();
  pendingOffset = null;
  const duration = Number(document.getElementById("pose-duration").value);
  servoOps.push({path: "/api/servos/play-pose",
                 body: {name, duration: Number.isFinite(duration) ? Math.max(0, duration) : 1}});
});

// --- Sequence: saved poses by name, played once in order (server-side timing). ---
const seqSelect = document.getElementById("seq-select");
const seqName = document.getElementById("seq-name");
const seqSteps = document.getElementById("seq-steps");
const seqNotice = document.getElementById("seq-notice");
let sequences = {};
let steps = [];  // editor: [{pose, duration}]
let activeStep = null;  // 1-based step being played, from the server frame
let lastSequence = null;  // last progress seen, to tell "finished" from "interrupted"
function showSequences(saved) {
  const selected = seqSelect.value;
  sequences = saved;
  const names = Object.keys(saved).sort();
  seqSelect.replaceChildren(new Option("(new sequence)", ""), ...names.map(name => new Option(name, name)));
  seqSelect.value = names.includes(selected) ? selected : "";
  document.getElementById("seq-delete").disabled = !seqSelect.value;
}
function stepButton(label, title, disabled, action) {
  const button = document.createElement("button");
  button.type = "button"; button.className = "panel-button";
  button.textContent = label; button.title = title; button.disabled = disabled;
  button.addEventListener("click", action);
  return button;
}
function renderSteps() {
  if (!steps.length) {
    const empty = document.createElement("li");
    empty.className = "empty"; empty.textContent = "No steps: pick a pose and press + Step.";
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
      const move = (to) => { steps.splice(to, 0, ...steps.splice(i, 1)); renderSteps(); };
      row.append(index, pose, duration, unit,
        stepButton("↑", "Move up", i === 0, () => move(i - 1)),
        stepButton("↓", "Move down", i === steps.length - 1, () => move(i + 1)),
        stepButton("✕", "Remove step", false, () => { steps.splice(i, 1); renderSteps(); }));
      return row;
    }));
  }
  document.getElementById("seq-play").disabled = !steps.length;
  document.getElementById("seq-save").disabled = !steps.length;
}
seqSelect.addEventListener("change", () => {
  const saved = sequences[seqSelect.value];
  steps = saved ? saved.steps.map(step => ({...step})) : [];
  seqName.value = seqSelect.value;
  seqNotice.textContent = "";
  document.getElementById("seq-delete").disabled = !seqSelect.value;
  renderSteps();
});
document.getElementById("seq-add").addEventListener("click", () => {
  const pose = poseSelect.value || poseNames[0];
  if (!pose) { seqNotice.textContent = "Save a pose first."; return; }
  const duration = Number(document.getElementById("pose-duration").value);
  steps.push({pose, duration: Number.isFinite(duration) ? clamp(duration, 0, 60) : 1});
  renderSteps();
});
document.getElementById("seq-save").addEventListener("click", () => {
  const name = seqName.value.trim();
  if (!name) { seqName.focus(); return; }
  if (name in sequences && name !== seqSelect.value && !confirm(`Overwrite sequence "${name}"?`)) return;
  servoOps.push({path: "/api/servos/save-sequence", body: {name, steps}});
});
document.getElementById("seq-delete").addEventListener("click", () => {
  const name = seqSelect.value;
  if (name && confirm(`Delete sequence "${name}"?`))
    servoOps.push({path: "/api/servos/delete-sequence", body: {name}});
});
document.getElementById("seq-play").addEventListener("click", () => {
  clearPendingSliders();
  pendingOffset = null;
  servoOps.push({path: "/api/servos/play-sequence",
                 body: {name: seqName.value.trim() || seqSelect.value, steps}});
});
document.getElementById("seq-stop").addEventListener("click", () => {
  clearPendingSliders();
  pendingOffset = null;
  servoOps.push({path: "/api/servos/stop", body: {}});
});
function showSequenceProgress(sequence) {
  const step = sequence ? sequence.step : null;
  if (step !== activeStep) {
    activeStep = step;
    [...seqSteps.children].forEach((row, i) => row.classList.toggle("active", step === i + 1));
  }
  if (sequence) seqNotice.textContent =
    `Playing ${JSON.stringify(sequence.name)}: step ${sequence.step}/${sequence.count} · ${sequence.pose}`;
}

async function servoTick() {
  let op = servoOps.shift();
  if (!op && pendingOffset !== null) {
    op = {path: "/api/servos/offset", body: {offset: pendingOffset}};
    pendingOffset = null;
  }
  if (!op && Object.keys(pendingTargets).length) {
    const angles = {...pendingTargets};
    for (const id of Object.keys(angles)) delete pendingTargets[id];
    op = {path: "/api/servos/targets", body: {angles}};
  }
  if (!op && Object.keys(pendingFeet).length) {
    const feet = {...pendingFeet};
    for (const leg of Object.keys(feet)) delete pendingFeet[leg];
    op = {path: "/api/servos/feet", body: {feet}};
  }
  op = op || {path: "/api/servos/frame", body: {}};
  const response = await fetch(op.path, {method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify({...op.body, odometry: state.odometry, gait: state.gait}),
    signal: AbortSignal.timeout(3000)});
  const frame = await response.json();
  if (!response.ok) {
    if (op.path === "/api/servos/sending") servoSend.checked = false;
    // Show the problem in the Servos panel and keep the preview running.
    showServoError(frame.error || `HTTP ${response.status}`);
    return;
  }
  if (op.path === "/api/servos/feet") {
    for (const leg of Object.keys(op.body.feet)) feetErrors[leg] = frame.feet_errors?.[leg] || "";
  } else if (op.path !== "/api/servos/frame") {
    feetErrors = {};  // any other change of the targets starts from a valid pose
  }
  if (frame.poses) {
    showPoses(frame.poses);
    if (op.path === "/api/servos/save-pose") poseSelect.value = op.body.name.trim();
  }
  if (frame.sequences) {
    showSequences(frame.sequences);
    if (op.path === "/api/servos/save-sequence") {
      seqSelect.value = op.body.name.trim();
      document.getElementById("seq-delete").disabled = false;
    }
    if (op.path === "/api/servos/delete-sequence") { steps = []; seqName.value = ""; renderSteps(); }
  }
  if (frame.notice) {
    showServoError("");
    const sequenceOp = op.path.includes("sequence") || op.path === "/api/servos/stop";
    (sequenceOp ? seqNotice : poseNotice).textContent = frame.notice;
  }
  if (lastSequence && !frame.sequence && !frame.notice) {
    const {name, step, count} = lastSequence;
    // The last step ends when its transition does; earlier ones end only if interrupted.
    seqNotice.textContent = step === count && !frame.playing
      ? `Finished ${JSON.stringify(name)}.` : `Interrupted ${JSON.stringify(name)} at step ${step}/${count}.`;
  }
  lastSequence = frame.sequence;
  showSequenceProgress(frame.sequence);
  if (mode !== "servos") return;
  updateServoPanel(frame);
  drawFrame(frame);
}

// One request at a time; each tab owns its motion state. Fixed 20 ms robot timestep.
async function tick() {
  const started = performance.now();
  if (mode === "servos") {
    try {
      await servoTick();
    } catch (error) {
      status.className = "warning"; status.hidden = false;
      status.textContent = `Simulation error: ${error.message}`;
    } finally {
      setTimeout(tick, Math.max(0, 20 - (performance.now() - started)));
    }
    return;
  }
  const requestVersion = resetVersion;
  const requestedGait = state.requested_gait;
  try {
    const response = await fetch("/api/frame", {method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({...state, ...controls(), ...parameters, elapsed: .02}),
      signal: AbortSignal.timeout(3000)});
    const frame = await response.json();
    if (!response.ok) throw new Error(frame.error || `HTTP ${response.status}`);
    if (requestVersion !== resetVersion || mode !== "walk") return;
    lastWalkFrame = frame;
    const latestRequestedGait = state.requested_gait;
    state = {odometry: frame.odometry,
             gait: frame.gait,
             requested_gait: latestRequestedGait !== requestedGait ? latestRequestedGait : frame.requested_gait,
             previous_gait_button: frame.previous_gait_button,
             phase: frame.phase, ramp: frame.ramp, direction: frame.direction, turn: frame.turn,
             reverse: frame.reverse, stride: frame.stride, turn_stride: frame.turn_stride,
             previous_dpad: frame.previous_dpad};
    document.getElementById("gait-select").value = state.requested_gait;
    // Keep the slider and its label in sync with D-pad/keyboard height changes.
    if (frame.z_height !== parameters.z_height) {
      const input = document.getElementById("z_height");
      input.value = frame.z_height;
      input.dispatchEvent(new Event("input"));
    }
    drawFrame(frame);
  } catch (error) {
    keys.clear(); status.className = "warning"; status.hidden = false;
    status.textContent = `Simulation error: ${error.message}`;
  } finally {
    setTimeout(tick, Math.max(0, 20 - (performance.now() - started)));
  }
}
function animate() {
  camera.position.set(cameraTarget.x + cameraDistance * Math.cos(elevation) * Math.cos(azimuth),
    cameraTarget.y + cameraDistance * Math.cos(elevation) * Math.sin(azimuth),
    cameraTarget.z + cameraDistance * Math.sin(elevation));
  camera.lookAt(cameraTarget);
  if (!canvas.hidden) renderer.render(scene, camera);
  requestAnimationFrame(animate);
}
loadParameters().then(loadServos).then(loadPoses).then(tick).catch(error => {
  status.className = "warning"; status.hidden = false;
  status.textContent = `Simulation error: ${error.message}. Reload to retry.`;
});
animate();
