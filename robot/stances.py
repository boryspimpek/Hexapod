"""Postawy Low / Normal / High i przejście między nimi noga po nodze.

Postawa to {"x_offset_front", "y_offset_front", "z_height"} [mm], czyli te same wartości co
suwaki w symulatorze; tylne nogi stoją lustrzanie. Domyślne są w config.py (STANCES),
zapisane z symulatora w stances.json.

Zmiana postawy zaczyna się i kończy w staniu. Korpus odsuwa się od nogi tak, żeby robot
stał na trzech pozostałych, noga przestawia się w powietrzu, potem następna. Wysokość
zmienia się płynnie przez cały czas. Gdy zmienia się tylko wysokość, nie ma kroków.
"""
import json
import math
import os
from pathlib import Path

from . import config as cfg
from .body import body_center
from .kinematics import inverse_kinematics
from .motion import JOINT_NAMES, smoothstep
from .servos import apply_offsets, limit_angle

STANCES_FILE = Path(__file__).resolve().parent.parent / "stances.json"
KEYS = ("x_offset_front", "y_offset_front", "z_height")

ORDER = ("lr", "lf", "rf", "rr")  # korpus zatacza małe kółko
OPPOSITE = {"lf": "rr", "rr": "lf", "rf": "lr", "lr": "rf"}
SHIFT, STEP, END = 1.0, 1.2, 0.8  # względny czas: korpus między krokami, krok, korpus na początku i końcu
SAMPLES = 100  # tyle chwil przejścia sprawdzamy przed ruchem


# --- Zapisane postawy ---
def check_stance(value):
    """Sprawdzona postawa z liczbami float; inne pola są pomijane."""
    if not isinstance(value, dict) or not all(
            type(value.get(key)) in (int, float) and math.isfinite(value[key]) for key in KEYS):
        raise ValueError(f"Postawa: oczekiwano liczb {', '.join(KEYS)}")
    return {key: float(value[key]) for key in KEYS}


def load_stances(path=None):
    """{nazwa: postawa} w kolejności od najniższej: config.py, a na tym zapisane w pliku."""
    path = STANCES_FILE if path is None else path
    try:
        saved = json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        saved = {}
    except ValueError as error:
        raise ValueError(f"{Path(path).name}: to nie jest poprawny JSON ({error})") from None
    if not isinstance(saved, dict):
        raise ValueError(f"{Path(path).name}: oczekiwano obiektu {{nazwa: postawa}}")
    return {name: check_stance(saved.get(name, stance)) for name, stance in cfg.STANCES.items()}


def save_stance(name, stance, path=None):
    """Zapisz postawę, w której robot może stać; zwraca wszystkie postawy."""
    stances = load_stances(path)
    if name not in stances:
        raise ValueError(f"Brak postawy {name!r}")
    stances[name] = check_stance(stance)
    change_seconds(stances[name], stances[name])
    path = Path(STANCES_FILE if path is None else path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(stances, indent=2) + "\n", encoding="utf-8")
    os.replace(temporary, path)  # bez połowicznie zapisanego pliku
    return stances


# --- Przejście ---
def _foot(leg, stance):
    """Stopa w osiach robota: (x do przodu, y w lewo)."""
    x, y = stance["x_offset_front"], stance["y_offset_front"]
    origin = cfg.LEG_ORIGINS[leg]
    return (origin[0] + (x if leg.endswith("f") else -x),
            origin[1] + (y if leg.startswith("l") else -y))


def _between(start, end, part):
    return tuple(a + (b - a) * part for a, b in zip(start, end))


def _shift_away(leg, feet):
    """Przesunięcie korpusu, przy którym CoM jest STANCE_CHANGE_MARGIN w głąb trójkąta bez nogi `leg`."""
    a, b = (feet[name] for name in feet if name not in (leg, OPPOSITE[leg]))
    normal = (a[1] - b[1], b[0] - a[0])
    length = math.hypot(*normal)
    inside = feet[OPPOSITE[leg]]
    if (inside[0] - a[0]) * normal[0] + (inside[1] - a[1]) * normal[1] < 0:
        length = -length
    normal = (normal[0] / length, normal[1] / length)
    center = body_center()
    depth = (center[0] - a[0]) * normal[0] + (center[1] - a[1]) * normal[1]
    missing = max(0.0, cfg.STANCE_CHANGE_MARGIN - depth)
    return normal[0] * missing, normal[1] * missing


def _moves(start, end):
    """Kolejne ruchy: [(noga albo None, korpus od, korpus do, początek, koniec)], czas 0..1."""
    feet = {leg: _foot(leg, start) for leg in cfg.LEGS}
    if all(feet[leg] == _foot(leg, end) for leg in feet):
        return []
    moves, body, time = [], (0.0, 0.0), 0.0
    for leg in ORDER:
        shift = _shift_away(leg, feet)
        for mover, target, weight in ((None, shift, SHIFT if moves else END), (leg, shift, STEP)):
            moves.append((mover, body, target, time, time + weight))
            body, time = target, time + weight
        feet[leg] = _foot(leg, end)
    moves.append((None, body, (0.0, 0.0), time, time + END))
    total = time + END
    return [(leg, a, b, begin / total, finish / total) for leg, a, b, begin, finish in moves]


def change_at(start, end, part):
    """Chwila przejścia, part 0..1: (kąty logiczne {noga: {staw: kąt}}, przesunięcie korpusu (x, y))."""
    feet = {leg: _foot(leg, start) for leg in cfg.LEGS}
    lift = dict.fromkeys(feet, 0.0)
    body = (0.0, 0.0)
    for leg, body_from, body_to, begin, finish in _moves(start, end):
        if part < begin:
            break
        done = smoothstep((part - begin) / (finish - begin))
        body = _between(body_from, body_to, done)
        if leg:
            feet[leg] = _between(feet[leg], _foot(leg, end), done)
            lift[leg] = cfg.STANCE_CHANGE_LIFT * math.sin(math.pi * done)
    height = start["z_height"] + (end["z_height"] - start["z_height"]) * smoothstep(part)
    angles = {}
    for leg, (x, y) in feet.items():
        origin, side = cfg.LEG_ORIGINS[leg], 1 if leg.startswith("l") else -1
        try:
            raw = inverse_kinematics(x - origin[0] - body[0], side * (y - origin[1] - body[1]),
                                     height + lift[leg], cfg.l_coxa, cfg.l_femur, cfg.l_tibia,
                                     mount_angle=cfg.COXA_MOUNT_ANGLES[leg])
        except ValueError:
            raise ValueError(f"Zmiana postawy: noga {leg.upper()} nie sięga") from None
        angles[leg] = dict(zip(JOINT_NAMES, raw))
    return angles, body


def stance_legs(stance):
    """Kąty logiczne robota stojącego w postawie."""
    return change_at(stance, stance, 0.0)[0]


def start_legs():
    """Pozycja startowa w symulatorze, czyli postawa Normal: kąty logiczne {noga: {staw: kąt}}."""
    return stance_legs(load_stances()["normal"])


def change_seconds(start, end):
    """Czas przejścia [s]; ValueError, gdy po drodze noga nie sięga albo serwo ma za mały zakres."""
    previous, fastest = None, 0.0  # [° na całe przejście]
    for i in range(SAMPLES + 1):
        commands = {}
        for leg, joints in change_at(start, end, i / SAMPLES)[0].items():
            for joint, angle in joints.items():
                sid = cfg.LEGS[leg][joint][cfg.SERVO_ID]
                commands[sid] = apply_offsets(sid, angle)
                if abs(limit_angle(sid, commands[sid]) - commands[sid]) > 1e-6:
                    raise ValueError(f"Zmiana postawy: {leg.upper()}/{joint} poza limitem serwa")
        if previous:
            fastest = max(fastest, SAMPLES * max(abs(commands[sid] - previous[sid]) for sid in commands))
        previous = commands
    usual = cfg.STANCE_CHANGE_SECONDS if _moves(start, end) else cfg.POSE_TRANSITION_SECONDS
    return max(usual, fastest / cfg.STANCE_CHANGE_SERVO_SPEED)
