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
