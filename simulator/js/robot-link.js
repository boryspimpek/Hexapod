// Robot link switch in the top bar, shared by both modes: LIVE sends what is on the
// screen to the robot, in Drive the walking (and pad), in Pose the sliders.
import {$, app} from "./app.js";
import {showAlert} from "./ui.js";

const input = $("servo-send");
const chip = $("chip-robot");
const label = $("robot-state");
const WHAT = {walk: "the robot walks with the pad / keyboard",
              servos: "the robot follows the sliders, poses and sequences"};
const handlers = {};  // mode -> called with true / false when the user flips the switch

export function onRobotSwitch(mode, handler) { handlers[mode] = handler; }

export function showRobotLink(live, starting = false) {
  input.disabled = false;  // until the first call the simulator is still loading
  input.checked = live;
  chip.classList.remove("disabled");
  chip.classList.toggle("live", live);
  label.textContent = live ? (starting ? "Starting…" : "LIVE") : "Preview";
  chip.title = live ? `LIVE: ${WHAT[app.mode]}. Click to stop.`
    : `Preview only. Click to go LIVE: ${WHAT[app.mode]}.`;
}
input.addEventListener("change", () => {
  showAlert("");
  showRobotLink(input.checked, input.checked && app.mode === "walk");
  handlers[app.mode](input.checked);
  input.blur();  // the keyboard drives the robot again
});
