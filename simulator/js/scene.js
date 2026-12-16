// Three.js scene: robot model, support polygon / CoM overlay and the orbit camera.
import {$, clamp, LEG_NAMES, SUPPORT_COLORS} from "./app.js";

export const canvas = $("c");
const viewport = $("viewport");
const followCamera = $("follow-camera");
const showSupport = $("show-support");

const renderer = new THREE.WebGLRenderer({canvas, antialias: true});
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

const bodyMaterial = new THREE.MeshStandardMaterial({color: 0x2b3441, roughness: 0.5, metalness: 0.3});
const body = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), bodyMaterial);
const nose = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1),
  new THREE.MeshStandardMaterial({color: 0x35d0ba}));
robotModel.add(body, nose);

const limbMaterials = [0x8fa3bd, 0x5f7794, 0xb9c6d8].map(color =>
  new THREE.MeshStandardMaterial({color, roughness: 0.4, metalness: 0.4}));
const jointGeometry = new THREE.SphereGeometry(1, 16, 12);
const segmentGeometry = new THREE.CylinderGeometry(1, 1, 1, 12);
const jointMaterial = new THREE.MeshStandardMaterial({color: 0xe4e8ee});
const footMaterial = new THREE.MeshStandardMaterial({color: 0x35d0ba});
const unreachableFootMaterial = new THREE.MeshStandardMaterial({color: 0xff6b57});

const legs = Object.fromEntries(LEG_NAMES.map(name => [name, {name}]));
Object.values(legs).forEach(leg => {
  leg.segments = limbMaterials.map(material => {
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
  // Requested foot position (IK target), as a wireframe ring around the foot.
  leg.target = new THREE.Mesh(new THREE.SphereGeometry(11, 12, 8),
    new THREE.MeshBasicMaterial({color: 0x35d0ba, wireframe: true}));
  robotModel.add(leg.target);
});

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

// Camera: left drag rotates, middle drag pans, the wheel zooms.
let azimuth = -0.9;
let elevation = 0.45;
let cameraDistance = 720;  // the view sits between the side panels: start a bit farther
const cameraTarget = new THREE.Vector3(40, 0, -40);
const panRight = new THREE.Vector3();
const panUp = new THREE.Vector3();
let dragMode = null;
let activePointerId = null;
let previousPointerX = 0;
let previousPointerY = 0;

canvas.addEventListener("pointerdown", event => {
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
canvas.addEventListener("auxclick", event => {
  if (event.button === 1) event.preventDefault();
});
canvas.addEventListener("pointermove", event => {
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
    elevation = clamp(elevation + deltaY * 0.008, 0.05, 1.5);
  }
  previousPointerX = event.clientX;
  previousPointerY = event.clientY;
});
canvas.addEventListener("wheel", event => {
  cameraDistance = clamp(cameraDistance * (1 + event.deltaY * 0.001), 200, 1400);
  event.preventDefault();
}, {passive: false});

// The canvas fills the center column, which changes when side panels are hidden.
function resize() {
  const width = viewport.clientWidth, height = viewport.clientHeight;
  if (!width || !height) return;
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(viewport);
resize();

// Follow robot: the camera target moves with the robot, keeping rotation, zoom and pan.
let previousWorldPosition = null;
export function resetFollow() { previousWorldPosition = null; }
followCamera.addEventListener("change", () => {
  if (followCamera.checked && previousWorldPosition) {
    cameraTarget.set(...previousWorldPosition, -40);
  }
});

export function drawRobot(frame) {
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
    const leg = legs[name];
    const points = result.points.map(p => new THREE.Vector3(...p));
    for (let i = 0; i < 3; i++) {
      positionSegment(leg.segments[i], points[i], points[i + 1], [6, 5.5, 4.5][i]);
      leg.joints[i].position.copy(points[i]);
    }
    const limited = result.limited.some(Boolean);
    leg.footMesh.position.copy(points[3]);
    leg.footMesh.material = limited ? unreachableFootMaterial : footMaterial;
    leg.target.position.set(...result.target_world);
    leg.target.visible = frame.mode !== "servos";  // no IK target in the Pose mode
  });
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

export function renderScene() {
  camera.position.set(cameraTarget.x + cameraDistance * Math.cos(elevation) * Math.cos(azimuth),
    cameraTarget.y + cameraDistance * Math.cos(elevation) * Math.sin(azimuth),
    cameraTarget.z + cameraDistance * Math.sin(elevation));
  camera.lookAt(cameraTarget);
  if (!canvas.hidden) renderer.render(scene, camera);
}
