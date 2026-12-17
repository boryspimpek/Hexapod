// The robot as designed in Fusion 360: simulator/model/robot.json, written by
// tools/fusion_export.py. The file holds the body and the right front leg; the other legs
// are the same parts, mirrored for lf and rr.
// Axes of a link: x from its joint to the next one, y up (outward on a hanging tibia),
// z along the axis of the femur and tibia joints.

export let bodyOutline = [];  // from above, [x, y] from the middle of the body

const LINKS = ["coxa", "femur", "tibia"];
const MIRRORED = ["lf", "rr"];
const limitedPart = new THREE.MeshStandardMaterial({color: 0xec6d5b, roughness: 0.85});
const edgeLine = new THREE.LineBasicMaterial({color: 0x1c1e20});

function readPart({points, triangles, color, servo}, unit) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(points.map(v => v * unit), 3));
  geometry.setIndex(triangles);
  geometry.computeVertexNormals();  // faces have their own points, so their edges stay sharp
  return {servo, geometry, edges: new THREE.EdgesGeometry(geometry, 35),
          material: new THREE.MeshStandardMaterial({color, roughness: servo ? 0.6 : 0.85})};
}

// Warning stripes on the flat outer walls of the body. Painted here and not in robot.json,
// so they stay after a new export from Fusion.
const STRIPED_COLOR = "#a8abae";  // only the light shell, without the dark frame and bottom
const STRIPES = 22;  // mm along the wall, a yellow and a black one together
function stripesMaterial() {
  const image = document.createElement("canvas");
  const size = image.width = image.height = 128;
  const g = image.getContext("2d");
  g.fillStyle = "#e8ad23";  // like the legs
  g.fillRect(0, 0, size, size);
  g.fillStyle = "#17181a";
  for (const x of [-size, 0]) {  // the slanted stripe, continued from tile to tile
    g.beginPath();
    g.moveTo(x, size); g.lineTo(x + size / 2, size); g.lineTo(x + size * 1.5, 0); g.lineTo(x + size, 0);
    g.fill();
  }
  const map = new THREE.CanvasTexture(image);
  map.wrapS = map.wrapT = THREE.RepeatWrapping;
  map.anisotropy = 8;
  return new THREE.MeshStandardMaterial({map, roughness: 0.85});
}
function paintStripes(part, outline) {
  const {geometry} = part, points = geometry.attributes.position.array, index = geometry.index.array;
  const [front, side] = [0, 1].map(axis => Math.max(...outline.map(point => point[axis])));
  const uv = new Float32Array(points.length / 3 * 2);
  const plain = [], striped = [];
  for (let i = 0; i < index.length; i += 3) {
    const triangle = [...index.slice(i, i + 3)];
    const liesAt = (axis, edge) => triangle.every(p => Math.abs(points[3 * p + axis] - edge) < 0.1);
    const along = liesAt(0, front) || liesAt(0, -front) ? 1 : liesAt(1, side) || liesAt(1, -side) ? 0 : null;
    (along === null ? plain : striped).push(...triangle);
    if (along !== null) for (const p of triangle)
      uv.set([points[3 * p + along] / STRIPES, points[3 * p + 2] / STRIPES], 2 * p);
  }
  geometry.setAttribute("uv", new THREE.BufferAttribute(uv, 2));
  geometry.setIndex([...plain, ...striped]);
  geometry.addGroup(0, plain.length, 0);
  geometry.addGroup(plain.length, striped.length, 1);
  part.material = [part.material, stripesMaterial()];
}

function makeLink(parts) {
  const link = new THREE.Group();
  for (const {geometry, edges, material} of parts) {
    const mesh = new THREE.Mesh(geometry, material);
    mesh.castShadow = mesh.receiveShadow = true;
    link.add(mesh, new THREE.LineSegments(edges, edgeLine));
  }
  // Printed parts, which turn red at a servo limit.
  const shell = link.children.filter(child => child.isMesh)
    .filter((_, i) => !parts[i].servo).map(mesh => ({mesh, material: mesh.material}));
  return {link, shell};
}

const axes = new THREE.Matrix4(), yAxis = new THREE.Vector3();
function placeLink(link, start, end, jointAxis) {
  const along = end.clone().sub(start).normalize();
  link.position.copy(start);
  link.quaternion.setFromRotationMatrix(axes.makeBasis(along, yAxis.crossVectors(jointAxis, along), jointAxis));
}

export function createRobotModel(parent) {
  let parts = null, body = null, legs = null;
  fetch("/model/robot.json").then(response => response.json()).then(model => {
    parts = Object.fromEntries(["body", ...LINKS].map(name =>
      [name, model[name].map(part => readPart(part, model.unit))]));
    bodyOutline = model.outline;
    parts.body.forEach((part, i) => {
      if (model.body[i].color === STRIPED_COLOR) paintStripes(part, bodyOutline);
    });
  });
  function build(names) {
    body = makeLink(parts.body).link;
    parent.add(body);
    legs = Object.fromEntries(names.map(name => [name, LINKS.map(part => {
      const made = makeLink(parts[part]);
      if (MIRRORED.includes(name)) made.link.scale.z = -1;
      parent.add(made.link);
      return made;
    })]));
  }
  return function update(frame) {
    if (!parts) return;  // still loading
    if (!body) build(Object.keys(frame.legs));
    const points = Object.fromEntries(Object.entries(frame.legs).map(([name, leg]) =>
      [name, leg.points.map(p => new THREE.Vector3(...p))]));
    // The middle between the coxa axes is the origin of the body.
    body.position.set(0, 0, 0);
    for (const [hip] of Object.values(points)) body.position.addScaledVector(hip, 0.25);
    // Ry(pitch) Rx(roll), matching the shared Python pose calculation.
    const [roll, pitch] = frame.body_rotation.map(THREE.MathUtils.degToRad);
    body.rotation.set(roll, pitch, 0, "YXZ");
    const up = new THREE.Vector3(0, 0, 1).applyQuaternion(body.quaternion);
    for (const [name, links] of Object.entries(legs)) {
      const p = points[name];
      const jointAxis = p[1].clone().sub(p[0]).cross(up).normalize();
      p[3].addScaledVector(up, frame.foot_height);  // end of the tibia, above the rubber foot
      links.forEach(({link, shell}, i) => {
        placeLink(link, p[i], p[i + 1], jointAxis);
        const limited = frame.legs[name].limited[i];
        shell.forEach(({mesh, material}) => { mesh.material = limited ? limitedPart : material; });
      });
    }
  };
}
