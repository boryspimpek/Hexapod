// Drawing of a PS4-style pad for the Controls panel (pad-panel.js): two SVG layers in the
// same coordinates. The body never changes, so its light and shadow filters are computed
// once; the sticks and buttons on top of it react to the input.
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

export const bodySvg = `<svg class="pad-body" ${box}>
  <defs>
    <linearGradient id="pad-shell" x1="0" y1="0" x2="0" y2="1">
      <stop offset="0" stop-color="#4b5563"/><stop offset=".45" stop-color="#333b47"/><stop offset="1" stop-color="#1d232b"/>
    </linearGradient>
    <linearGradient id="pad-shoulder" x1="0" y1="0" x2="0" y2="1">
      <stop offset="0" stop-color="#596473"/><stop offset=".5" stop-color="#2c333d"/><stop offset="1" stop-color="#12161b"/>
    </linearGradient>
    <linearGradient id="pad-touch" x1="0" y1="0" x2=".25" y2="1">
      <stop offset="0" stop-color="#3a424e"/><stop offset=".5" stop-color="#272d36"/><stop offset="1" stop-color="#1f242c"/>
    </linearGradient>
    <linearGradient id="pad-rim" x1="0" y1="0" x2="0" y2="1">
      <stop offset="0" stop-color="#fff" stop-opacity=".5"/><stop offset=".25" stop-color="#fff" stop-opacity=".1"/>
      <stop offset=".8" stop-color="#fff" stop-opacity="0"/><stop offset="1" stop-color="#9fb4cc" stop-opacity=".25"/>
    </linearGradient>
    <radialGradient id="pad-dish" cx=".5" cy=".38" r=".62">
      <stop offset="0" stop-color="#1c2129"/><stop offset=".8" stop-color="#2b323c"/><stop offset="1" stop-color="#414a57"/>
    </radialGradient>
    <radialGradient id="pad-well" cx=".5" cy=".4" r=".6">
      <stop offset="0" stop-color="#05070a"/><stop offset=".75" stop-color="#0d1116"/><stop offset="1" stop-color="#262d36"/>
    </radialGradient>
    <pattern id="pad-dots" width="7" height="7" patternUnits="userSpaceOnUse">
      <circle cx="2" cy="2" r=".8" fill="#fff" fill-opacity=".07"/><circle cx="5.5" cy="5.5" r=".8" fill="#fff" fill-opacity=".07"/>
    </pattern>
    <filter id="pad-volume" x="-6%" y="-6%" width="112%" height="112%" color-interpolation-filters="sRGB">
      <feGaussianBlur in="SourceAlpha" stdDeviation="17" result="height"/>
      <feDiffuseLighting in="height" surfaceScale="22" diffuseConstant="1.25" lighting-color="#fff">
        <feDistantLight azimuth="252" elevation="54"/></feDiffuseLighting>
      <feGaussianBlur stdDeviation="4" result="diffuse"/>
      <feComposite in="SourceGraphic" in2="diffuse" operator="arithmetic" k1=".84" k2=".2" result="shaded"/>
      <feSpecularLighting in="height" surfaceScale="15" specularConstant=".6" specularExponent="26" lighting-color="#cfe0f2">
        <feDistantLight azimuth="250" elevation="42"/></feSpecularLighting>
      <feGaussianBlur stdDeviation="4" result="shine"/>
      <feComposite in="shaded" in2="shine" operator="arithmetic" k2="1" k3=".8" result="lit"/>
      <feComposite in="lit" in2="SourceAlpha" operator="in"/>
    </filter>
    <filter id="pad-soft" x="-10%" y="-10%" width="120%" height="125%"><feGaussianBlur stdDeviation="10"/></filter>
    <filter id="pad-glow" x="-20%" y="-400%" width="140%" height="900%"><feGaussianBlur stdDeviation="5"/></filter>
  </defs>
  <path d="${BODY}" transform="translate(0 13) scale(.98 1)" fill="#000" fill-opacity=".65" filter="url(#pad-soft)"/>
  ${mirrored(side => `<path d="${trigger(side)}" fill="url(#pad-shoulder)" stroke="#000" stroke-opacity=".5"/>
    <path d="${shoulder(side)}" fill="url(#pad-shoulder)" stroke="#0a0d11"/>
    <path d="M${side * 154} -15 C${side * 164} -21 ${side * 176} -22 ${side * 192} -22.5 C${side * 224} -24 ${side * 250} -20 ${side * 264} -5"
      fill="none" stroke="#fff" stroke-opacity=".28" stroke-width="1.5"/>`)}
  <path d="${BODY}" fill="url(#pad-shell)" filter="url(#pad-volume)"/>
  <path d="${BODY}" fill="none" stroke="url(#pad-rim)" stroke-width="1.6"/>
  ${mirrored(side => `<path d="M${side * 122} 12 C${side * 130} 70 ${side * 132} 108 ${side * 158} 138" fill="none" stroke="#000" stroke-opacity=".28" stroke-width="1.5"/>
    <circle cx="${side * CLUSTER.x}" cy="${CLUSTER.y}" r="75" fill="url(#pad-dish)" stroke="#000" stroke-opacity=".45"/>
    <path d="M${side * CLUSTER.x - 66} ${CLUSTER.y + 37} A75 75 0 0 0 ${side * CLUSTER.x + 66} ${CLUSTER.y + 37}" fill="none" stroke="#fff" stroke-opacity=".13" stroke-width="1.5"/>
    <rect x="${side * 133 - 5}" y="30" width="10" height="27" rx="5" fill="#11151a" stroke="#000" stroke-opacity=".6"/>
    <path d="M${side * 133 - 2.5} 34 v19" stroke="#fff" stroke-opacity=".16" stroke-width="1.5" stroke-linecap="round"/>
    <circle cx="${side * STICK.x}" cy="${STICK.y}" r="56" fill="#222831" stroke="#000" stroke-opacity=".5"/>
    <circle cx="${side * STICK.x}" cy="${STICK.y}" r="49" fill="url(#pad-well)" stroke="#4b5563" stroke-opacity=".7"/>`)}
  <g class="pad-lightbar">
    <path d="M-92 13 H92" stroke-width="7" stroke-linecap="round" filter="url(#pad-glow)" opacity=".9"/>
    <path d="M-96 13 H96" stroke-width="3.5" stroke-linecap="round"/>
  </g>
  <path id="pad-touchpad" d="M-104 18 H104 Q109 18 108.5 24 L104 116 Q103 132 88 132 H-88 Q-103 132 -104 116 L-108.5 24 Q-109 18 -104 18 Z"
    fill="url(#pad-touch)" stroke="#0a0d11" stroke-width="1.5"/>
  <path d="M-104 18 H104 Q109 18 108.5 24 L104 116 Q103 132 88 132 H-88 Q-103 132 -104 116 L-108.5 24 Q-109 18 -104 18 Z" fill="url(#pad-dots)"/>
  <path d="M-103 20 H103" stroke="#fff" stroke-opacity=".22"/>
  ${[0, 1, 2].map(row => Array.from({length: 7 - row % 2}, (_, i) =>
    `<circle cx="${(i - (6 - row % 2) / 2) * 9}" cy="${146 + row * 8}" r="1.7" fill="#0b0e12"/>`).join("")).join("")}
  <circle cx="0" cy="${STICK.y + 2}" r="16" fill="#15191f" stroke="#59636f" stroke-opacity=".7"/>
  <circle cx="0" cy="${STICK.y + 2}" r="7" fill="none" stroke="#7b8796" stroke-opacity=".6" stroke-width="1.5"/>
</svg>`;

const FACE = {
  triangle: [0, -1, '<path d="M0 -9.5 L9 6.5 H-9 Z"/>'],
  circle: [1, 0, '<circle r="8.5"/>'],
  cross: [0, 1, '<path d="M-7.5 -7.5 L7.5 7.5 M7.5 -7.5 L-7.5 7.5"/>'],
  square: [-1, 0, '<path d="M-7.8 -7.8 H7.8 V7.8 H-7.8 Z"/>'],
};
const ARROWS = {up: 0, right: 90, down: 180, left: 270};  // only up and down have a data-key

export const liveSvg = `<svg class="pad-live" ${box}>
  <defs>
    <radialGradient id="pad-cap" cx=".42" cy=".3" r=".8">
      <stop offset="0" stop-color="#4a535f"/><stop offset=".55" stop-color="#20262e"/><stop offset="1" stop-color="#0c0f13"/>
    </radialGradient>
    <linearGradient id="pad-arrow" x1="0" y1="0" x2="0" y2="1">
      <stop offset="0" stop-color="#4d5764"/><stop offset="1" stop-color="#161a20"/>
    </linearGradient>
    <radialGradient id="pad-stick" cx=".4" cy=".28" r=".85">
      <stop offset="0" stop-color="#5a6472"/><stop offset=".5" stop-color="#2b323b"/><stop offset="1" stop-color="#101419"/>
    </radialGradient>
    <radialGradient id="pad-thumb" cx=".56" cy=".66" r=".7">
      <stop offset="0" stop-color="#3b434e"/><stop offset="1" stop-color="#171b21"/>
    </radialGradient>
  </defs>
  <path class="pad-key" data-key="r1" d="${shoulder(1)}" fill="transparent"/>
  <g transform="translate(${-CLUSTER.x} ${CLUSTER.y})">
    ${Object.entries(ARROWS).map(([name, angle]) => `<g transform="rotate(${angle})">
      <g class="pad-key arrow ${angle % 180 ? "unused" : ""}" ${angle % 180 ? "" : `data-key="${name}"`}>
        <path class="cap" d="M-14 -54 Q-14 -59 -9 -59 H9 Q14 -59 14 -54 V-28 L0 -12 L-14 -28 Z" fill="url(#pad-arrow)"/>
        <path class="mark" d="M0 -50 L5.5 -41 H-5.5 Z"/>
      </g></g>`).join("")}
  </g>
  <g transform="translate(${CLUSTER.x} ${CLUSTER.y})">
    ${Object.entries(FACE).map(([name, [x, y, mark]]) => `<g transform="translate(${x * OFFSET} ${y * OFFSET})">
      <circle r="21.5" cy="2" fill="#06080a" fill-opacity=".75"/>
      <g class="pad-key face ${name}" data-key="${name}"><circle class="cap" r="19.5" fill="url(#pad-cap)"/>
        <path d="M-13 -11 A17 17 0 0 1 13 -11" fill="none" stroke="#fff" stroke-opacity=".3" stroke-width="1.5" stroke-linecap="round"/>
        <g class="mark">${mark}</g></g></g>`).join("")}
  </g>
  ${["left", "right"].map((name, i) => `<g transform="translate(${(i ? 1 : -1) * STICK.x} ${STICK.y})">
    <g class="pad-key stick" data-stick="${name}">
      <circle r="41" cy="5" fill="#000" fill-opacity=".55"/>
      <circle class="cap" r="38" fill="url(#pad-stick)"/>
      <circle r="37.2" fill="none" stroke="#fff" stroke-opacity=".16"/>
      <circle r="37" fill="none" stroke="#000" stroke-opacity=".5" stroke-width="3.5" stroke-dasharray="1.6 2.270"/>
      <circle r="27" fill="url(#pad-thumb)" stroke="#000" stroke-opacity=".55" stroke-width="1.5"/>
      <path d="M-19 19 A27 27 0 0 0 19 19" fill="none" stroke="#fff" stroke-opacity=".16" stroke-width="1.5"/>
    </g></g>`).join("")}
</svg>`;
