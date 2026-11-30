"""Biblioteka zapamiętanych pozycji robota (poses.json).

Pozycja to 12 kątów LOGICZNYCH (konwencja IK/FK: bez trimu i inwersji), więc
przeżywa ponowną kalibrację serw. Pole "feet" (stopa w osiach celu IK każdej
nogi, z FK) jest tylko informacyjne i nie jest używane przy odtwarzaniu.
"""
import json
import math
import os
import re
from pathlib import Path

from . import config as cfg
from .kinematics import forward_kinematics
from .motion import JOINT_NAMES

POSES_FILE = Path(__file__).resolve().parent.parent / "poses.json"
FORMAT_VERSION = 1
NAME_PATTERN = re.compile(r"^[\w\- ]{1,40}$")


def check_name(name):
    if not isinstance(name, str) or not NAME_PATTERN.match(name.strip()):
        raise ValueError("Nazwa pozycji: 1–40 znaków (litery, cyfry, spacja, _ lub -)")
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
        feet[leg] = [round(v, 1) for v in point]
    return feet


def load_poses(path=None):
    """{nazwa: pozycja}; brak pliku = pusta biblioteka."""
    path = Path(POSES_FILE if path is None else path)
    if not path.exists():
        return {}
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("version") != FORMAT_VERSION or not isinstance(data.get("poses"), dict):
        raise ValueError(f"{path.name}: nieobsługiwany format (oczekiwano version {FORMAT_VERSION})")
    return data["poses"]


def _write(poses, path):
    path = Path(POSES_FILE if path is None else path)
    content = json.dumps({"version": FORMAT_VERSION, "poses": dict(sorted(poses.items()))},
                         indent=2, ensure_ascii=False)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(content + "\n", encoding="utf-8")
    os.replace(temporary, path)  # bez połowicznie zapisanego pliku


def save_pose(name, legs, path=None):
    """Zapisz (lub nadpisz) pozycję z kątów logicznych."""
    name = check_name(name)
    legs = check_legs(legs)
    poses = load_poses(path)
    poses[name] = {
        "legs": {leg: {j: round(a, 2) for j, a in angles.items()} for leg, angles in legs.items()},
        "feet": foot_positions(legs),
    }
    _write(poses, path)
    return poses


def delete_pose(name, path=None):
    poses = load_poses(path)
    if not isinstance(name, str) or name not in poses:
        raise ValueError(f"Brak pozycji {name!r}")
    del poses[name]
    _write(poses, path)
    return poses


def get_pose(name, path=None):
    """Kąty logiczne zapisanej pozycji: {noga: {staw: kąt}}."""
    poses = load_poses(path)
    if not isinstance(name, str) or name not in poses:
        raise ValueError(f"Brak pozycji {name!r}")
    return check_legs(poses[name].get("legs"))
