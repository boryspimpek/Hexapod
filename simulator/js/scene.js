// Three.js scene: ground, robot, support polygon / CoM overlay and the orbit camera.
import {$, app, clamp, LEG_NAMES, pixelRatio, SUPPORT_COLORS, THEME} from "./app.js";
import {createRobotModel} from "./robot-model.js";

export const canvas = $("c");
const viewport = $("viewport");
const followCamera = $("follow-camera");
const showSupport = $("show-support");
// The view is drawn only after a change: a new frame (drawRobot), the camera or the size.
let changed = true;
export const sceneChanged = () => changed;

const renderer = new THREE.WebGLRenderer({canvas, antialias: true});
renderer.setPixelRatio(pixelRatio());
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.autoClear = false;  // the axes in the corner are drawn over the scene

const scene = new THREE.Scene();
scene.background = new THREE.Color(THEME.scene);
scene.fog = new THREE.Fog(THEME.scene, 700, 1400);  // range follows the zoom (renderScene)

const camera = new THREE.PerspectiveCamera(32, 1, 5, 6000);
camera.up.set(0, 0, 1);
const sky = new THREE.HemisphereLight(0xffffff, 0x6a6d70, 0.6);
sky.position.set(0, 0, 1);
scene.add(sky);
const sun = new THREE.DirectionalLight(0xffffff, 0.48);
const SUN_OFFSET = [180, -260, 620];
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
sun.shadow.bias = -0.0005;
sun.shadow.normalBias = 0.6;
Object.assign(sun.shadow.camera, {left: -360, right: 360, top: 360, bottom: -360, near: 100, far: 1300});
scene.add(sun, sun.target);

const robotRoot = new THREE.Group();
const robotModel = new THREE.Group();
robotRoot.add(robotModel);
scene.add(robotRoot);
// Ground: lines every 50 mm, stronger every 250 mm, and the shadow of the robot (it shows
// how high a lifted foot is).
const MAJOR = 250;
const ground = new THREE.Group();
const lattice = (step, color, z) => {
  const lines = new THREE.GridHelper(MAJOR * 16, MAJOR * 16 / step, color, color);
  lines.rotation.x = Math.PI / 2;
  lines.position.z = z;
  return lines;
};
const shadow = new THREE.Mesh(new THREE.PlaneGeometry(MAJOR * 16, MAJOR * 16),
  new THREE.ShadowMaterial({opacity: 0.26, depthWrite: false}));
shadow.position.z = -0.4;
shadow.receiveShadow = true;
ground.add(shadow, lattice(50, THEME.grid, -0.2), lattice(MAJOR, THEME.gridMajor, 0));
scene.add(ground);
// Where the robot started: a cross on the ground.
const lineSegments = (points, color) => new THREE.LineSegments(
  new THREE.BufferGeometry().setFromPoints(points.map(p => new THREE.Vector3(...p))),
  new THREE.LineBasicMaterial({color}));
const originMarker = lineSegments([[-40, 0, 0.3], [40, 0, 0.3], [0, -40, 0.3], [0, 40, 0.3]], THEME.muted);
scene.add(originMarker);

const updateRobot = createRobotModel(robotModel);
// Requested foot positions (IK targets): small crosses, apart from the foot when a servo
// limit stops it. On the ground an arrowhead shows the way the robot faces.
const targets = Object.fromEntries(LEG_NAMES.map(name => {
  const target = lineSegments([[-9, 0, 0], [9, 0, 0], [0, -9, 0], [0, 9, 0], [0, 0, -9], [0, 0, 9]], THEME.accent);
  robotModel.add(target);
  return [name, target];
}));
const heading = new THREE.Mesh(new THREE.ShapeGeometry(new THREE.Shape(
  [[14, 0], [-8, 11], [-3, 0], [-8, -11]].map(p => new THREE.Vector2(...p)))),
  new THREE.MeshBasicMaterial({color: THEME.accent, side: THREE.DoubleSide}));
robotModel.add(heading);

// Support polygon and CoM projection (drawn in robot frame, on the ground plane).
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
// The usual drawing symbol of a center of mass: a circle with two black quarters.
export function drawComSymbol(g, x, y, radius) {
  g.beginPath(); g.arc(x, y, radius, 0, 2 * Math.PI); g.fillStyle = "#fff"; g.fill();
  g.fillStyle = "#000";
  for (const start of [0, Math.PI]) {
    g.beginPath(); g.moveTo(x, y); g.arc(x, y, radius, start, start + Math.PI / 2); g.fill();
  }
  g.beginPath(); g.arc(x, y, radius, 0, 2 * Math.PI);
  g.lineWidth = radius / 6; g.strokeStyle = "#000"; g.stroke();
}
const comTexture = document.createElement("canvas");
comTexture.width = comTexture.height = 64;
drawComSymbol(comTexture.getContext("2d"), 32, 32, 28);
const comMarker = new THREE.Sprite(
  new THREE.SpriteMaterial({map: new THREE.CanvasTexture(comTexture), depthTest: false, fog: false}));
comMarker.scale.setScalar(17);
const plumbGeometry = new THREE.BufferGeometry();
plumbGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6), 3));
const plumbLine = new THREE.Line(plumbGeometry,
  new THREE.LineDashedMaterial({...overlay, color: 0xffffff, opacity: 0.6, dashSize: 6, gapSize: 4}));
const comGroundMarker = new THREE.Mesh(new THREE.RingGeometry(6, 10, 24),
  new THREE.MeshBasicMaterial({...overlay, opacity: 0.95, side: THREE.DoubleSide}));
[supportFill, supportOutline, supportLine, comGroundMarker, plumbLine, comMarker]
  .forEach((object, index) => { object.renderOrder = 10 + index; supportGroup.add(object); });

const worldUp = new THREE.Vector3(0, 1, 0);

// Axes of the world in the top-left corner: x forward at the start, y left, z up.
const AXES_SIZE = 84;  // px
const axesScene = new THREE.Scene();
const axesCamera = new THREE.OrthographicCamera(-1.45, 1.45, 1.45, -1.45, 0, 10);
axesCamera.up.set(0, 0, 1);
[["X", "#e0705f", [1, 0, 0]], ["Y", "#78c07c", [0, 1, 0]], ["Z", "#7fa9e0", [0, 0, 1]]].forEach(([name, color, end]) => {
  const text = document.createElement("canvas");
  text.width = text.height = 64;
  const g = text.getContext("2d");
  g.font = "600 44px Segoe UI, sans-serif"; g.textAlign = "center"; g.textBaseline = "middle"; g.fillStyle = color;
  g.fillText(name, 32, 34);
  const label = new THREE.Sprite(new THREE.SpriteMaterial({map: new THREE.CanvasTexture(text)}));
  label.position.set(...end).multiplyScalar(1.2);
  label.scale.setScalar(0.55);
  axesScene.add(lineSegments([[0, 0, 0], end], color), label);
});

function positionSegment(mesh, start, end, radius) {
  const direction = end.clone().sub(start);
  const length = direction.length();
  mesh.position.copy(start).addScaledVector(direction, 0.5);
  mesh.quaternion.setFromUnitVectors(worldUp, direction.normalize());
  mesh.scale.set(radius, length, radius);
}

// Camera: left drag (one finger) rotates, middle drag pans, the wheel zooms. Two fingers:
// pinching zooms, moving both pans.
// The start: from behind and a bit from the right, so W drives the robot away from the viewer.
let azimuth = Math.PI + 0.35;
let elevation = 0.5;
let cameraDistance = 960;  // the view sits between the side panels: start a bit farther
const cameraTarget = new THREE.Vector3(40, 0, -40);
const panRight = new THREE.Vector3();
const panUp = new THREE.Vector3();
let dragMode = null;  // with one pointer: "rotate" or "pan"
const pointers = new Map();  // pointerId -> [x, y] of the pointers pressed on the view

const zoom = factor => { cameraDistance = clamp(cameraDistance * factor, 280, 2000); };
function pan(deltaX, deltaY) {
  const unitsPerPixel = 2 * cameraDistance * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2))
    / canvas.clientHeight;
  panRight.setFromMatrixColumn(camera.matrixWorld, 0);
  panUp.setFromMatrixColumn(camera.matrixWorld, 1);
  cameraTarget.addScaledVector(panRight, -deltaX * unitsPerPixel);
  cameraTarget.addScaledVector(panUp, deltaY * unitsPerPixel);
}
// Two pointers, one of them moved from `before` to `after`: the change of their distance
// and of the point between them.
export function pinch(pointers, before, after) {
  const other = [...pointers.values()].find(point => point !== before);
  const middle = point => [(point[0] + other[0]) / 2, (point[1] + other[1]) / 2];
  const distance = point => Math.max(1, Math.hypot(point[0] - other[0], point[1] - other[1]));
  const [from, to] = [middle(before), middle(after)];
  return {scale: distance(after) / distance(before), dx: to[0] - from[0], dy: to[1] - from[1]};
}

canvas.addEventListener("pointerdown", event => {
  if (event.button !== 0 && event.button !== 1) return;
  event.preventDefault();
  if (!pointers.size) dragMode = event.button === 1 ? "pan" : "rotate";
  pointers.set(event.pointerId, [event.clientX, event.clientY]);
  canvas.setPointerCapture(event.pointerId);
});
function stopDragging(event) {
  pointers.delete(event.pointerId);
  if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
}
canvas.addEventListener("pointerup", stopDragging);
canvas.addEventListener("pointercancel", stopDragging);
canvas.addEventListener("lostpointercapture", stopDragging);
canvas.addEventListener("auxclick", event => {
  if (event.button === 1) event.preventDefault();
});
canvas.addEventListener("pointermove", event => {
  const before = pointers.get(event.pointerId);
  if (!before) return;
  const after = [event.clientX, event.clientY];
  if (pointers.size >= 2) {
    const {scale, dx, dy} = pinch(pointers, before, after);
    zoom(1 / scale);
    pan(dx, dy);
  } else if (dragMode === "pan") {
    pan(after[0] - before[0], after[1] - before[1]);
  } else {
    azimuth -= (after[0] - before[0]) * 0.008;
    elevation = clamp(elevation + (after[1] - before[1]) * 0.008, 0.05, 1.5);
  }
  pointers.set(event.pointerId, after);
  changed = true;
});
canvas.addEventListener("wheel", event => {
  zoom(1 + event.deltaY * 0.001);
  changed = true;
  event.preventDefault();
}, {passive: false});

// The canvas fills the center column, which changes when side panels are hidden.
function resize() {
  const width = viewport.clientWidth, height = viewport.clientHeight;
  if (!width || !height) return;
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  // Everything a bit higher: the 2D view and the controls cover the bottom corners.
  camera.setViewOffset(width, height, 0, 0.09 * height, width, height);
  changed = true;
}
new ResizeObserver(resize).observe(viewport);
resize();

// Lite view: no shadows (the robot's shadow on the floor is gone too) and one canvas pixel
// per CSS pixel. main.js also draws it at most 30 times a second.
export function setLite(lite) {
  app.lite = lite;
  sun.castShadow = !lite;
  renderer.setPixelRatio(pixelRatio());
  resize();
}

// Follow robot: the camera target moves with the robot, keeping rotation, zoom and pan.
let previousWorldPosition = null;
export function resetFollow() { previousWorldPosition = null; }
followCamera.addEventListener("change", () => {
  if (followCamera.checked && previousWorldPosition) {
    cameraTarget.set(...previousWorldPosition, -40);
  }
  changed = true;
});

export function drawRobot(frame) {
  changed = true;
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
  ground.position.set(...position.map(v => Math.round(v / MAJOR) * MAJOR), frame.ground);
  originMarker.position.z = frame.ground;
  sun.target.position.set(...position, frame.ground);
  sun.position.set(...SUN_OFFSET).add(sun.target.position);
  updateRobot(frame);
  heading.position.set(cx + frame.body.size[0] / 2 + 45, cy, frame.ground + 0.4);
  for (const [name, leg] of Object.entries(frame.legs)) {
    targets[name].position.set(...leg.target_world);
    targets[name].visible = frame.mode !== "servos";  // no IK target in the Pose mode
  }
  drawSupport(frame.support);
}

// Also sets support.level, which the 2D view and the readouts use afterwards.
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
                    new THREE.Vector3(...vertices[1], ground), 1.6);
  }
  supportFill.material.color.set(color);
  supportOutline.material.color.set(color);
  supportLine.material.color.set(color);
  comGroundMarker.material.color.set(color);
  comMarker.position.set(...support.com);
  comGroundMarker.position.set(support.com_ground[0], support.com_ground[1], ground + 0.1);
  plumbGeometry.attributes.position.setXYZ(0, ...support.com);
  plumbGeometry.attributes.position.setXYZ(1, support.com_ground[0], support.com_ground[1], ground);
  plumbGeometry.attributes.position.needsUpdate = true;
  plumbGeometry.computeBoundingSphere();
  plumbLine.computeLineDistances();
}

export function renderScene() {
  camera.position.set(cameraTarget.x + cameraDistance * Math.cos(elevation) * Math.cos(azimuth),
    cameraTarget.y + cameraDistance * Math.cos(elevation) * Math.sin(azimuth),
    cameraTarget.z + cameraDistance * Math.sin(elevation));
  camera.lookAt(cameraTarget);
  changed = false;
  if (canvas.hidden) return;
  scene.fog.near = cameraDistance * 1.2;
  scene.fog.far = cameraDistance * 2.8;
  renderer.setViewport(0, 0, canvas.clientWidth, canvas.clientHeight);
  renderer.clear();
  renderer.render(scene, camera);
  axesCamera.position.copy(camera.position).sub(cameraTarget).setLength(5);
  axesCamera.lookAt(0, 0, 0);
  renderer.setViewport(8, canvas.clientHeight - AXES_SIZE - 8, AXES_SIZE, AXES_SIZE);
  renderer.clearDepth();
  renderer.render(axesScene, axesCamera);
}
