"""Zapisane pozycje, sekwencje i zmiana postawy w trybie Drive (przyciski pada).

Naciśnięcie przycisku kończy krok, potem robot płynnie przechodzi do pozycji (albo
przez kolejne pozycje sekwencji) i ostatnią trzyma. Do tego czasu sterowanie jest
zablokowane (is_busy): ruch przerywa tylko stop, który zatrzymuje robota w miejscu.
Potem drążek (puszczony choć raz od końca ruchu) albo zmiana postawy suwakiem lub
D-padem oddaje robota chodzeniu: najpierw płynny powrót do postawy z suwaków, potem krok.

Po stop robot stoi w przypadkowej pozie, więc cokolwiek naciśnięte jako następne tylko
sprowadza go do pozycji startowej (też z blokadą); dopiero kolejne robi swoje.

Zmiana postawy (Low / Normal / High, robot/stances.py) to ruch z tą samą blokadą i stopem,
ale po nim robot od razu jest z powrotem w chodzie. Stojący robot przestawia nogi po kolei;
z trzymanej pozycji przechodzi do nowej postawy wszystkimi nogami naraz.

Stan to zwykły słownik przenoszony z klatki do klatki razem ze stanem chodu:
"from" i "to" to kąty logiczne {noga: {staw: kąt}} albo None = bieżąca postawa chodu,
"steps" to kroki, które zostały po bieżącym, "count" to liczba wszystkich.
"stance" to None albo zmiana postawy {"from", "to"}; "from" jest znane, gdy nogi idą po kolei.
"""
import math

from . import config as cfg
from .motion import smoothstep
from .poses import check_legs
from .servo_driver import start_legs
from .stances import change_at, change_seconds, check_stance

KINDS = ("pose", "sequence", "stance", "stopped", "start")
MAX_STEPS = 100  # stan wraca do przeglądarki i z powrotem w każdej klatce podglądu


def _seconds(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError("pose: oczekiwano czasu >= 0")
    return float(value)


def read_hold(value):
    """Sprawdzony stan z przeglądarki albo None."""
    if value is None:
        return None
    if (not isinstance(value, dict) or value.get("kind") not in KINDS
            or not all(isinstance(value.get(key), str) for key in ("name", "pose"))):
        raise ValueError("pose: nieprawidłowy stan")
    steps, count = value.get("steps"), value.get("count")
    if (not isinstance(steps, list) or type(count) is not int
            or not len(steps) < count <= MAX_STEPS
            or not all(isinstance(s, dict) and isinstance(s.get("pose"), str) for s in steps)):
        raise ValueError("pose: nieprawidłowe kroki")
    stance = value.get("stance")
    if (stance is not None) != (value["kind"] == "stance") or not isinstance(stance, (dict, type(None))):
        raise ValueError("pose: nieprawidłowa zmiana postawy")
    return {**{key: value[key] for key in ("kind", "name", "pose", "count")},
            **{key: None if value.get(key) is None else check_legs(value[key])
               for key in ("from", "to")},
            "elapsed": _seconds(value.get("elapsed")), "duration": _seconds(value.get("duration")),
            "armed": value.get("armed") is True,
            "stance": None if stance is None else {
                "from": None if stance.get("from") is None else check_stance(stance["from"]),
                "to": check_stance(stance.get("to"))},
            "steps": [{"pose": s["pose"], "legs": check_legs(s.get("legs")),
                       "duration": _seconds(s.get("duration"))} for s in steps]}


def _ends(hold, walk):
    return hold["from"] or walk, hold["to"] or walk


def _stepping(hold):
    """Chwila zmiany postawy noga po nodze (change_at) albo None."""
    if hold is None or not hold["stance"] or not hold["stance"]["from"]:
        return None
    return change_at(hold["stance"]["from"], hold["stance"]["to"],
                     min(1.0, hold["elapsed"] / hold["duration"]))


def body_shift(hold):
    """Przesunięcie korpusu (x, y) [mm] względem stojących stóp w trakcie zmiany postawy."""
    change = _stepping(hold)
    return change[1] if change else (0.0, 0.0)


def stance_target(hold):
    """Nowa postawa, odkąd robot się do niej rusza (dla suwaków); wcześniej i poza tym None."""
    if hold is None or not hold["stance"] or not (hold["stance"]["from"] or hold["from"]):
        return None
    return hold["stance"]["to"]


def hold_angles(hold, walk):
    """Kąty logiczne w tej chwili przejścia; walk: kąty bieżącej postawy chodu."""
    change = _stepping(hold)
    if change:
        return change[0]
    start, end = _ends(hold, walk)
    s = smoothstep(hold["elapsed"] / hold["duration"]) if hold["duration"] > 0 else 1.0
    return {leg: {joint: angle + (end[leg][joint] - angle) * s
                  for joint, angle in joints.items()} for leg, joints in start.items()}


def _begin(hold, start, steps):
    """Przejście od kątów `start` do pierwszego z kroków; reszta czeka w "steps"."""
    return {**hold, "pose": steps[0]["pose"], "from": start, "to": steps[0]["legs"],
            "elapsed": 0.0, "duration": max(cfg.LOOP_INTERVAL, steps[0]["duration"]),
            "steps": steps[1:]}


def _finished(hold):
    return hold["elapsed"] >= hold["duration"] and not hold["steps"]


def is_busy(hold):
    """Czy robot jest w drodze do (ostatniej) pozycji, czyli sterowanie jest zablokowane."""
    return (hold is not None and hold["to"] is not None and hold["kind"] != "stopped"
            and not _finished(hold))


def is_stopped(hold):
    """Czy ruch przerwano: następne naciśnięcie tylko wraca do pozycji startowej."""
    return hold is not None and hold["kind"] == "stopped"


def _largest(start, end):
    return max(abs(end[leg][joint] - angle)
               for leg, joints in start.items() for joint, angle in joints.items())


def advance_hold(hold, walk, elapsed, *, stance, request=None, sticks=False, leave=False,
                 stop=False, standing=True):
    """Następna chwila: (stan albo None, kąty logiczne albo None = zwykły chód).

    stance: bieżąca postawa chodu; request: {"kind", "name", "steps": [{"pose", "legs",
    "duration"}]} po naciśnięciu przycisku, przy zmianie postawy też "stance"; sticks: drążek
    wychylony; leave: zmiana postawy suwakiem lub D-padem; stop: zatrzymaj ruch tam, gdzie
    jest; standing: krok jest już wygaszony.
    """
    if is_stopped(hold) and not stop and (
            request is not None or leave or (sticks and hold["armed"])):
        leave, request = False, {"kind": "start", "name": "start pose", "steps": [
            {"pose": "start pose", "legs": start_legs(), "duration": cfg.POSE_TRANSITION_SECONDS}]}
    if request is not None:
        hold = _begin({"kind": request["kind"], "name": request["name"],
                       "count": len(request["steps"]), "armed": False,
                       "stance": request.get("stance") and {"from": None, "to": request["stance"]}},
                      None if hold is None else hold_angles(hold, walk), request["steps"])
    if hold is None or not standing:
        return (None if stop else hold), None
    if stop and not _finished(hold):
        hold = {**hold, "kind": "stopped", "from": None, "to": hold_angles(hold, walk),
                "stance": None, "elapsed": 1.0, "duration": 1.0, "steps": [], "armed": False}
    if is_busy(hold):
        hold = {**hold, "armed": not sticks}
    elif hold["to"] is not None:
        if leave or (sticks and hold["armed"]):
            if _largest(hold_angles(hold, walk), walk) < 0.1:
                return None, None  # już stoi w tej postawie: nie ma na co czekać
            hold = {**hold, "from": hold_angles(hold, walk), "to": None, "steps": [],
                    "elapsed": 0.0, "duration": cfg.POSE_TRANSITION_SECONDS}
        elif not sticks:
            hold = {**hold, "armed": True}
    if hold["stance"] and not hold["from"] and not hold["stance"]["from"]:
        try:
            duration = change_seconds(stance, hold["stance"]["to"])
        except ValueError:  # sprawdzone przy naciśnięciu, ale suwaki jeszcze dojeżdżały
            return None, None
        hold = {**hold, "stance": {**hold["stance"], "from": stance}, "duration": duration}
    elif hold["elapsed"] == 0:
        # Jak w trybie Servos: żadne serwo nie przekracza SERVO_PANEL_MAX_SPEED.
        hold = {**hold, "duration": max(hold["duration"], 1.5 * _largest(*_ends(hold, walk))
                                        / cfg.SERVO_PANEL_MAX_SPEED)}
    hold = {**hold, "elapsed": min(hold["duration"], hold["elapsed"] + elapsed)}
    if (hold["to"] is None or hold["stance"]) and _finished(hold):
        return None, None
    angles = hold_angles(hold, walk)
    if hold["steps"] and hold["elapsed"] >= hold["duration"]:
        hold = _begin(hold, hold["to"], hold["steps"])
    return hold, angles
