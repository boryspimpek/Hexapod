// Pose mode: slider edits not yet sent and the queue of POSTs to /api/servos/*.
// One request at a time; queued operations go first, then pending slider moves.

export const servoOps = [];  // queued POSTs: [{path, body}]
export const pending = {
  targets: {},   // servo id -> command, from the angle sliders
  feet: {},      // leg -> [x, y, z], from the XYZ sliders
  offset: null,  // [dx, dy, dz] from the "All legs" sliders, or null
};

export function clearPendingSliders() {
  for (const id of Object.keys(pending.targets)) delete pending.targets[id];
  for (const leg of Object.keys(pending.feet)) delete pending.feet[leg];
}
export function discardPendingEdits() {
  clearPendingSliders();
  pending.offset = null;
}
// Slider moves not yet sent must reach the server before what comes next.
export function flushPendingTargets() {
  if (Object.keys(pending.targets).length) {
    const angles = {...pending.targets};
    for (const id of Object.keys(angles)) delete pending.targets[id];
    servoOps.push({path: "/api/servos/targets", body: {angles}});
  }
  if (Object.keys(pending.feet).length) {
    const feet = {...pending.feet};
    for (const leg of Object.keys(feet)) delete pending.feet[leg];
    servoOps.push({path: "/api/servos/feet", body: {feet}});
  }
}
export function flushPendingOffset() {
  if (pending.offset === null) return;
  servoOps.push({path: "/api/servos/offset", body: {offset: pending.offset}});
  pending.offset = null;
}

export function nextServoOp() {
  let op = servoOps.shift();
  if (!op && pending.offset !== null) {
    op = {path: "/api/servos/offset", body: {offset: pending.offset}};
    pending.offset = null;
  }
  if (!op && Object.keys(pending.targets).length) {
    const angles = {...pending.targets};
    for (const id of Object.keys(angles)) delete pending.targets[id];
    op = {path: "/api/servos/targets", body: {angles}};
  }
  if (!op && Object.keys(pending.feet).length) {
    const feet = {...pending.feet};
    for (const leg of Object.keys(feet)) delete pending.feet[leg];
    op = {path: "/api/servos/feet", body: {feet}};
  }
  return op || {path: "/api/servos/frame", body: {}};
}
