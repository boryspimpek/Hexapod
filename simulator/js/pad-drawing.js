// Line drawing of a PS4-style pad for the Controls panel (pad-panel.js): two SVG layers in
// the same coordinates. The body never changes; the sticks and buttons on top of it react to
// the input. Colors are in style.css.
// Origin: middle of the top edge, 4 units per millimetre of a real pad.

export const VIEW = {x: -356, y: -52, width: 712, height: 490};
const STICK = {x: 104, y: 200}, CLUSTER = {x: 212, y: 124};  // right side; the left is mirrored
const OFFSET = 43;  // face buttons and D-pad arrows from the middle of their cluster

// Where a leader line starts and through which points it leaves the pad.
export const ANCHORS = {
  r1: [[232, -11]],
  square: [[CLUSTER.x - OFFSET, CLUSTER.y - 22], [CLUSTER.x - OFFSET, 44]],
  triangle: [[CLUSTER.x + 22, CLUSTER.y - OFFSET]],
  circle: [[CLUSTER.x + OFFSET + 22, CLUSTER.y]],
  cross: [[CLUSTER.x + 22, CLUSTER.y + OFFSET]],
  right: [[STICK.x + 37, STICK.y + 16]],
  dpad: [[-CLUSTER.x - 17, CLUSTER.y - OFFSET + 4]],
  left: [[-STICK.x - 37, STICK.y + 16]],
};

// Right half of the outline from the top middle to the bottom middle (cubic segments).
const HALF = [
  [60, 4, 96, 4, 120, 8], [146, -6, 222, -12, 262, 6], [298, 22, 306, 62, 315, 112],
  [327, 180, 346, 262, 342, 330], [339, 376, 312, 400, 284, 395],
  [252, 388, 241, 352, 229, 318], [218, 288, 206, 262, 176, 258],
  [152, 266, 128, 268, 104, 266], [72, 264, 58, 246, 0, 244]];
function outline() {
  const right = HALF.map(points => `C${points.join(" ")}`).join(" ");
  const starts = [[0, 6], ...HALF.map(points => points.slice(4))];
  const left = HALF.map(([ax, ay, bx, by], i) =>
    `C${-bx} ${by} ${-ax} ${ay} ${-starts[i][0]} ${starts[i][1]}`).reverse().join(" ");
  return `M0 6 ${right} ${left} Z`;
}
const BODY = outline();
const mirrored = draw => draw(1) + draw(-1);
// Shoulder buttons: their lower edge is hidden behind the body.
const shoulder = side => `M${side * 140} 4 C${side * 144} -16 ${side * 156} -23 ${side * 184} -25
  C${side * 226} -27 ${side * 268} -20 ${side * 280} 18 Z`;
const trigger = side => `M${side * 162} -16 C${side * 164} -37 ${side * 176} -44 ${side * 204} -44
  C${side * 238} -44 ${side * 256} -34 ${side * 260} -10 Z`;

const box = `viewBox="${VIEW.x} ${VIEW.y} ${VIEW.width} ${VIEW.height}" aria-hidden="true"`;

const TOUCHPAD = "M-104 18 H104 Q109 18 108.5 24 L104 116 Q103 132 88 132 H-88 Q-103 132 -104 116 L-108.5 24 Q-109 18 -104 18 Z";
export const bodySvg = `<svg class="pad-body" ${box}>
  ${mirrored(side => `<path class="part" d="${trigger(side)}"/><path class="part" d="${shoulder(side)}"/>`)}
  <path class="shell" d="${BODY}"/>
  <path class="part" d="${TOUCHPAD}"/>
  <rect class="pad-lightbar" x="-92" y="24" width="184" height="4"/>
  ${mirrored(side => `<circle class="part" cx="${side * CLUSTER.x}" cy="${CLUSTER.y}" r="75"/>
    <rect class="part" x="${side * 133 - 5}" y="30" width="10" height="27" rx="5"/>
    <circle class="well" cx="${side * STICK.x}" cy="${STICK.y}" r="54"/>`)}
  <circle class="part" cx="0" cy="${STICK.y + 2}" r="14"/>
</svg>`;

const FACE = {
  triangle: [0, -1, '<path d="M0 -9.5 L9 6.5 H-9 Z"/>'],
  circle: [1, 0, '<circle r="8.5"/>'],
  cross: [0, 1, '<path d="M-7.5 -7.5 L7.5 7.5 M7.5 -7.5 L-7.5 7.5"/>'],
  square: [-1, 0, '<path d="M-7.8 -7.8 H7.8 V7.8 H-7.8 Z"/>'],
};
const ARROWS = {up: 0, right: 90, down: 180, left: 270};  // only up and down have a data-key

export const liveSvg = `<svg class="pad-live" ${box}>
  <path class="pad-key" data-key="r1" d="${shoulder(1)}"/>
  <g transform="translate(${-CLUSTER.x} ${CLUSTER.y})">
    ${Object.entries(ARROWS).map(([name, angle]) => `<g transform="rotate(${angle})">
      <g class="pad-key arrow ${angle % 180 ? "unused" : ""}" ${angle % 180 ? "" : `data-key="${name}"`}>
        <path class="cap" d="M-14 -56 Q-14 -59 -11 -59 H11 Q14 -59 14 -56 V-28 L0 -12 L-14 -28 Z"/>
        <path class="mark" d="M0 -50 L5.5 -41 H-5.5 Z"/>
      </g></g>`).join("")}
  </g>
  <g transform="translate(${CLUSTER.x} ${CLUSTER.y})">
    ${Object.entries(FACE).map(([name, [x, y, mark]]) => `<g transform="translate(${x * OFFSET} ${y * OFFSET})">
      <g class="pad-key face" data-key="${name}"><circle class="cap" r="20"/><g class="mark">${mark}</g></g></g>`).join("")}
  </g>
  ${["left", "right"].map((name, i) => `<g transform="translate(${(i ? 1 : -1) * STICK.x} ${STICK.y})">
    <g class="pad-key stick" data-stick="${name}"><circle class="cap" r="38"/><circle class="cap" r="27"/></g></g>`).join("")}
</svg>`;
