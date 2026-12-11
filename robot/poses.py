"""Biblioteka zapamiętanych pozycji i sekwencji robota (poses.json).

Pozycja to położenie STÓP: pole "feet" {noga: [x, y, z]} [mm] w osiach celu IK
danej nogi (od stawu coxa, osie równoległe do korpusu, +Y na zewnątrz nogi).
Przy odtwarzaniu kąty liczy IK, więc pozycje przeżywają zmianę wymiarów nóg
(l_coxa, l_femur, l_tibia, offsety) i ponowną kalibrację serw. Pole "legs"
(kąty LOGICZNE z chwili zapisu: bez trimu i inwersji) zostaje jako podgląd;
pozycja bez "feet" (starszy plik) jest odtwarzana z "legs". Zapis odrzuca
pozycję, której IK nie odtworzy (kolano w drugiej konfiguracji niż wybiera IK);
odtwarzanie odrzuca stopę poza zasięgiem nogi albo wymagającą kąta poza limitem.

Sekwencja to lista kroków {"pose": nazwa, "duration": s}, odtwarzanych po
kolei. Kroki wskazują pozycje PO NAZWIE: poprawiona pozycja zmienia każdą
sekwencję, która jej używa, a pozycji użytej w sekwencji nie da się usunąć.
"""
import json
import math
import os
import re
from pathlib import Path

from . import config as cfg
from .kinematics import forward_kinematics, inverse_kinematics
from .motion import JOINT_NAMES
from .servos import apply_offsets

POSES_FILE = Path(__file__).resolve().parent.parent / "poses.json"
FORMAT_VERSION = 2  # 2: sekcja "sequences"; plik w wersji 1 czytany bez zmian
READABLE_VERSIONS = (1, 2)
MAX_STEP_DURATION = 60.0
NAME_PATTERN = re.compile(r"^[\w\- ]{1,40}$")
FEET_DECIMALS = 2  # [mm]; 0.01 mm to setne części stopnia po IK
IK_TOLERANCE = 0.05  # [°] zapis: IK ze stóp musi odtworzyć kąty z suwaków
LIMIT_TOLERANCE = 0.5  # [°] zaokrąglenie stóp przy pozycji leżącej na samym limicie


def check_name(name, kind="pozycji"):
    if not isinstance(name, str) or not NAME_PATTERN.match(name.strip()):
        raise ValueError(f"Nazwa {kind}: 1–40 znaków (litery, cyfry, spacja, _ lub -)")
    return name.strip()


def check_legs(legs):
    """Sprawdź {noga: {staw: kąt}} dla wszystkich nóg; zwróć kopię z float."""
    if not isinstance(legs, dict):
        raise ValueError("legs: oczekiwano obiektu {noga: {staw: kąt}}")
    checked = {}
    for leg in cfg.LEGS:
        angles = legs.get(leg)
        if not isinstance(angles, dict):
            raise ValueError(f"Brak nogi {leg!r} w pozycji")
        checked[leg] = {}
        for joint in JOINT_NAMES:
            value = angles.get(joint)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"{leg}/{joint}: kąt musi być skończoną liczbą")
            checked[leg][joint] = float(value)
    return checked


def foot_positions(legs):
    """Stopa każdej nogi w osiach celu IK (mm), z FK."""
    feet = {}
    for leg, angles in legs.items():
        point = forward_kinematics([angles[j] for j in JOINT_NAMES],
                                   cfg.l_coxa, cfg.l_femur, cfg.l_tibia,
                                   mount_angle=cfg.COXA_MOUNT_ANGLES[leg])[3]
        feet[leg] = [round(v, FEET_DECIMALS) for v in point]
    return feet


def leg_from_foot(leg, point):
    """Stopa [x, y, z] jednej nogi -> kąty logiczne z IK.

    ValueError (bez nazwy pozycji), gdy punkt jest poza zasięgiem nogi albo
    wymaga komendy serwa poza limitem.
    """
    if (not isinstance(point, (list, tuple)) or len(point) != 3
            or not all(type(v) in (int, float) and math.isfinite(v) for v in point)):
        raise ValueError(f"stopa {leg.upper()}: oczekiwano [x, y, z]")
    try:
        angles = inverse_kinematics(*point, cfg.l_coxa, cfg.l_femur, cfg.l_tibia,
                                    mount_angle=cfg.COXA_MOUNT_ANGLES[leg])
    except ValueError:
        shown = ", ".join(f"{v:.1f}" for v in point)
        raise ValueError(f"stopa {leg.upper()} [{shown}] poza zasięgiem nogi") from None
    angles = dict(zip(JOINT_NAMES, (float(a) for a in angles)))
    outside = []
    for joint, value in angles.items():
        lo, hi = cfg.LEGS[leg][joint][cfg.LIMITS]
        command = apply_offsets(cfg.LEGS[leg][joint][cfg.SERVO_ID], value)
        if not lo - LIMIT_TOLERANCE <= command <= hi + LIMIT_TOLERANCE:
            outside.append(f"{leg.upper()}/{joint} {command:.1f}° (limit {lo}–{hi})")
    if outside:
        raise ValueError(f"poza limitami serw: {', '.join(outside)}")
    return angles


def legs_from_feet(feet, pose="pozycja"):
    """{noga: [x, y, z]} -> kąty logiczne z IK; ValueError poza zasięgiem lub limitami."""
    if not isinstance(feet, dict):
        raise ValueError(f"{pose!r}: feet: oczekiwano obiektu {{noga: [x, y, z]}}")
    legs = {}
    for leg in cfg.LEGS:
        try:
            legs[leg] = leg_from_foot(leg, feet.get(leg))
        except ValueError as error:
            raise ValueError(f"{pose!r}: {error}") from None
    return legs


def pose_angles(entry, pose="pozycja"):
    """Kąty logiczne zapisanej pozycji: ze stóp (IK), a w starszym pliku z "legs"."""
    if "feet" in entry:
        return legs_from_feet(entry["feet"], pose)
    return check_legs(entry.get("legs"))


def _load(path):
    """Cały plik: {"poses": {...}, "sequences": {...}}; brak pliku = pusta biblioteka."""
    path = Path(POSES_FILE if path is None else path)
    if not path.exists():
        return {"poses": {}, "sequences": {}}
    data = json.loads(path.read_text(encoding="utf-8"))
    if (data.get("version") not in READABLE_VERSIONS or not isinstance(data.get("poses"), dict)
            or not isinstance(data.get("sequences", {}), dict)):
        raise ValueError(f"{path.name}: nieobsługiwany format "
                         f"(oczekiwano version {' lub '.join(map(str, READABLE_VERSIONS))})")
    return {"poses": data["poses"], "sequences": data.get("sequences", {})}


def load_poses(path=None):
    """{nazwa: pozycja}; brak pliku = pusta biblioteka."""
    return _load(path)["poses"]


def load_sequences(path=None):
    """{nazwa: {"steps": [{"pose", "duration"}]}}; brak pliku = pusta biblioteka."""
    return _load(path)["sequences"]


def _write(data, path):
    path = Path(POSES_FILE if path is None else path)
    content = json.dumps({"version": FORMAT_VERSION,
                          "poses": dict(sorted(data["poses"].items())),
                          "sequences": dict(sorted(data["sequences"].items()))},
                         indent=2, ensure_ascii=False)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(content + "\n", encoding="utf-8")
    os.replace(temporary, path)  # bez połowicznie zapisanego pliku


def save_pose(name, legs, path=None):
    """Zapisz (lub nadpisz) pozycję z kątów logicznych."""
    name = check_name(name)
    legs = check_legs(legs)
    feet = foot_positions(legs)
    try:
        replayed = legs_from_feet(feet, name)
    except ValueError as error:
        raise ValueError(f"Nie zapisano: {error}") from None
    flipped = sorted({leg.upper() for leg in legs for j in JOINT_NAMES
                      if abs(replayed[leg][j] - legs[leg][j]) > IK_TOLERANCE})
    if flipped:
        raise ValueError(f"Nie zapisano {name!r}: kolano {', '.join(flipped)} w drugiej konfiguracji; "
                         "IK odtworzyłoby tę pozycję inaczej")
    data = _load(path)
    data["poses"][name] = {
        "legs": {leg: {j: round(a, 2) for j, a in angles.items()} for leg, angles in legs.items()},
        "feet": feet,
    }
    _write(data, path)
    return data["poses"]


def delete_pose(name, path=None):
    """Usuń pozycję; ValueError, gdy używa jej któraś sekwencja."""
    data = _load(path)
    if not isinstance(name, str) or name not in data["poses"]:
        raise ValueError(f"Brak pozycji {name!r}")
    users = sorted(seq for seq, body in data["sequences"].items()
                   if any(step.get("pose") == name for step in body.get("steps", [])))
    if users:
        raise ValueError(f"Pozycja {name!r} jest używana w sekwencjach: {', '.join(users)}")
    del data["poses"][name]
    _write(data, path)
    return data["poses"]


def get_pose(name, path=None):
    """Kąty logiczne zapisanej pozycji (z IK stóp): {noga: {staw: kąt}}."""
    poses = load_poses(path)
    if not isinstance(name, str) or name not in poses:
        raise ValueError(f"Brak pozycji {name!r}")
    return pose_angles(poses[name], name)


def check_steps(steps, poses):
    """Sprawdź kroki sekwencji względem biblioteki; zwróć kopię z float."""
    if not isinstance(steps, list) or not steps:
        raise ValueError("Sekwencja: oczekiwano niepustej listy kroków")
    checked = []
    for number, step in enumerate(steps, 1):
        if not isinstance(step, dict):
            raise ValueError(f"Krok {number}: oczekiwano obiektu {{pose, duration}}")
        pose, duration = step.get("pose"), step.get("duration")
        if not isinstance(pose, str) or pose not in poses:
            raise ValueError(f"Krok {number}: brak pozycji {pose!r}")
        if (type(duration) not in (int, float) or not math.isfinite(duration)
                or not 0 <= duration <= MAX_STEP_DURATION):
            raise ValueError(f"Krok {number}: czas 0–{MAX_STEP_DURATION:.0f} s")
        checked.append({"pose": pose, "duration": float(duration)})
    return checked


def save_sequence(name, steps, path=None):
    """Zapisz (lub nadpisz) sekwencję; każda pozycja musi istnieć."""
    name = check_name(name, "sekwencji")
    data = _load(path)
    data["sequences"][name] = {"steps": check_steps(steps, data["poses"])}
    _write(data, path)
    return data["sequences"]


def delete_sequence(name, path=None):
    data = _load(path)
    if not isinstance(name, str) or name not in data["sequences"]:
        raise ValueError(f"Brak sekwencji {name!r}")
    del data["sequences"][name]
    _write(data, path)
    return data["sequences"]


def resolve_steps(steps, path=None):
    """Kroki -> [(kąty logiczne, czas, nazwa pozycji)]; wszystkie pozycje sprawdzone z góry."""
    poses = load_poses(path)
    return [(pose_angles(poses[step["pose"]], step["pose"]), step["duration"], step["pose"])
            for step in check_steps(steps, poses)]
