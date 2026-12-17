// Layout: collapsible cards, hideable side panels and the status chips.
import {$, app, loadStored, store} from "./app.js";

export function initLayout() {
  // Cards remember whether they were open.
  const cards = loadStored("cards", {});
  document.querySelectorAll("details.card[id]").forEach(card => {
    if (typeof cards?.[card.id] === "boolean") card.open = cards[card.id];
    card.addEventListener("toggle", () => {
      store("cards", {...loadStored("cards", {}), [card.id]: card.open});
    });
  });
  // Side panels can be hidden for a larger 3D view.
  const panels = loadStored("panels", {});
  for (const side of ["left", "right"]) {
    const button = $(`toggle-${side}`);
    const show = visible => {
      document.body.classList.toggle(`hide-${side}`, !visible);
      button.setAttribute("aria-pressed", String(visible));
    };
    show(panels?.[side] !== false);
    button.addEventListener("click", () => {
      const visible = document.body.classList.contains(`hide-${side}`);
      show(visible);
      store("panels", {...loadStored("panels", {}), [side]: visible});
    });
  }
}

export function openCard(id) {
  const card = $(id);
  card.open = true;
  card.scrollIntoView({block: "nearest", behavior: "smooth"});
}

// While a pose or sequence plays, all the other controls that move the robot are off.
// Stop, the robot switch, the mode switch, the views and editing the library stay on.
export function lockMotion(locked) {
  if (locked === app.locked) return;
  app.locked = locked;  // first: a field that loses the focus may still report its value
  document.querySelectorAll("[data-moves-robot]").forEach(control => { control.inert = locked; });
  $("motion-stop").classList.toggle("moving", locked);
}

// Message over the 3D view (robot link, sliders); click it to dismiss.
const alertBox = $("alert");
export function showAlert(message) {
  alertBox.textContent = message;
  alertBox.hidden = !message;
}
// Hides the message only if it has not been replaced by another one.
export function hideAlert(message) {
  if (alertBox.textContent === message) showAlert("");
}
alertBox.addEventListener("click", () => showAlert(""));

// state: "ok", "error" or "" (neutral).
export function setChip(id, state, text, title = "") {
  const chip = $(id);
  chip.classList.toggle("ok", state === "ok");
  chip.classList.toggle("error", state === "error");
  chip.querySelector("span").textContent = text;
  chip.title = title;
}
