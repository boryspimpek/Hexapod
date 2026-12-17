"""Local HTML simulator. Run: python simulator.py (no pygame required).
Pomarańczowy: osiągnięty limit serwa. Turkusowy pierścień: zadana pozycja stopy. 
Spód robota i stopy mają wymiary z config.py; mocowania pochodzą z LEG_ORIGINS.
Podgląd wszystkich 12 serw.
Oba tryby wysyłają do ESP tylko po włączeniu przełącznika Robot w górnym pasku i
zajmują wtedy łącze (robot/link_lock.py): Walk (w interfejsie: Drive) chodzi robotem
z pada lub klawiatury (robot/live_drive.py), Servos (w interfejsie: Pose) wysyła suwaki
serw, pozy i sekwencje (robot/servo_driver.py).
Parametry chodu można zmieniać na żywo w panelu symulatora.
Model pokazuje kinematykę bez fizyki i kolizji."""

import argparse
import itertools
import json
import math
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

from robot import config as cfg
from robot.kinematics import forward_kinematics
from robot.motion import (smooth_toward, step_limit, step_motion, JOINT_NAMES, REACH_ANGLES,
                          REACH_TURNS)
from robot.body import body_center, pose_point
from robot.odometry import BODY_CORNERS, read_odometry, advance_odometry, move_body
from robot.gait import gait_settings, next_gait
from robot.stability import support_state, stability_metric, resting_pose
from robot.link_lock import RobotLinkBusy
from robot.live_drive import LiveDrive, keep_full_speed
from robot.pose_hold import (MAX_STEPS, advance_hold, body_shift, is_busy, is_stopped, read_hold,
                             stance_target)
from robot.servo_driver import (ServoDriver, command_feet, command_to_geometric, servo_specs,
                                start_legs)
from robot.servos import correct_angle
from robot import stances as stance_library
from robot import poses as pose_library

ASSETS = Path(__file__).resolve().parent / "simulator"
# Pliki interfejsu serwowane z katalogu simulator/ (także podkatalogi, np. js/).
ASSET_TYPES = {".html": "text/html", ".js": "text/javascript", ".css": "text/css",
               ".svg": "image/svg+xml", ".woff2": "font/woff2", ".json": "application/json"}
PARAMETER_SPECS = {
    "trot_gait_speed": {"min": 0, "max": 2, "step": 0.05, "unit": "Hz"},
    "crawl_gait_speed": {"min": 0, "max": 1, "step": 0.05, "unit": "Hz"},
    "step_length": {"min": 0, "max": 190, "step": 1, "unit": "mm"},
    "step_height": {"min": 0, "max": 80, "step": 1, "unit": "mm"},
    # "turn_step_angle": {"min": 0, "max": 30, "step": 0.5, "unit": "deg"},
    "z_height": {"min": cfg.HEIGHT_LIMITS[0], "max": cfg.HEIGHT_LIMITS[1], "step": 1, "unit": "mm"},
    "x_offset_front": {"min": 0, "max": 150, "step": 1, "unit": "mm"},
    "y_offset_front": {"min": 0, "max": 150, "step": 1, "unit": "mm"},
    # "x_offset_rear": {"min": -150, "max": 150, "step": 1, "unit": "mm"},
    # "y_offset_rear": {"min": 50, "max": 250, "step": 1, "unit": "mm"},
}


def parameter_specs():
    """Zakresy suwaków; strona otwiera się z postawą Normal."""
    defaults = stance_library.load_stances()["normal"]
    return {name: {**spec, "default": defaults.get(name, getattr(cfg, name))}
            for name, spec in PARAMETER_SPECS.items()}


def read_parameters(data):
    """Ustawienia suwaków z żądania (brakujące z configu), sprawdzone z zakresami."""
    parameters = {name: float(data.get(name, getattr(cfg, name))) for name in PARAMETER_SPECS}
    for name, value in parameters.items():
        spec = PARAMETER_SPECS[name]
        if not math.isfinite(value) or not spec["min"] <= value <= spec["max"]:
            raise ValueError(f"{name}: wymagany zakres {spec['min']}–{spec['max']}")
    return parameters


def body_size():
    """Wymiary prostopadłościanu korpusu do rysowania [mm]: (długość, szerokość, grubość)."""
    dimensions = tuple(max(p[i] for p in cfg.LEG_ORIGINS.values())
                       - min(p[i] for p in cfg.LEG_ORIGINS.values()) for i in range(2))
    return (dimensions[0] + 30, dimensions[1],
            cfg.BODY_TOP_ABOVE_COXA + cfg.BODY_BOTTOM_BELOW_COXA)


def body_box_center():
    """Środek prostopadłościanu korpusu (do rysowania); nie jest na osi coxa,
    gdy spód i góra są od niej w różnych odległościach. CoM zostaje w body_center()."""
    cx, cy, cz = body_center()
    return (cx, cy, cz + (cfg.BODY_TOP_ABOVE_COXA - cfg.BODY_BOTTOM_BELOW_COXA) / 2)


def underside(geometry):
    """Spód robota w osiach korpusu: narożniki płyty (BODY_CORNERS) i uchwyty coxa, które
    obracają się z nogami i przy przechyle dotykają podłogi pierwsze."""
    cx, cy, cz = body_center()
    length, width = cfg.BODY_BOTTOM_SIZE
    points = {name: (cx + x * length / 2, cy + y * width / 2, cz - cfg.BODY_BOTTOM_BELOW_COXA)
              for name, (x, y) in zip(BODY_CORNERS, ((1, 1), (1, -1), (-1, 1), (-1, -1)))}
    for name, angles in geometry.items():
        axis, femur = joint_points(name, angles)[:2]
        reach = cfg.COXA_BOTTOM_REACH / cfg.l_coxa
        points[f"coxa_{name}"] = (axis[0] + reach * (femur[0] - axis[0]),
                                  axis[1] + reach * (femur[1] - axis[1]),
                                  axis[2] - cfg.COXA_BOTTOM_BELOW_COXA)
    return points


def resting_on(geometry, previous=None):
    """Na czym oprze się sztywny robot o tych kątach: stopy i spód (oba tryby)."""
    return resting_pose({**{name: joint_points(name, angles)[3]
                            for name, angles in geometry.items()}, **underside(geometry)},
                        body_center(), previous=previous)


def floor_support(legs, rest, com, geometry, body_offset=(0, 0, 0)):
    """Podłoga pod robotem opartym jak w `rest` i jego podparcie: nogi ("feet") i spód ("body")."""
    bottom = {name: pose_point(point, body_offset, rest["roll"], rest["pitch"])
              for name, point in underside(geometry).items()}
    points = {**{name: leg["points"][3] for name, leg in legs.items()}, **bottom}
    ground = min(points[name][2] for name in rest["contacts"] or points)
    support = support_state(points, ground, com)
    # "feet" zostaje listą nóg (UI liczy z niej nogi); punkty spodu osobno.
    support["body"] = [name for name in support["feet"] if name in bottom]
    support["feet"] = [name for name in support["feet"] if name in legs]
    return ground, support, bottom


def asset_file(url_path):
    """(plik, typ MIME) dla ścieżki URL albo None, gdy pliku nie ma lub leży
    poza katalogiem simulator/. Parametry zapytania (?v=...) są pomijane."""
    relative = unquote(urlsplit(url_path).path).lstrip("/") or "index.html"
    candidate = (ASSETS / relative).resolve()
    mime = ASSET_TYPES.get(candidate.suffix)
    if mime is None or ASSETS not in candidate.parents or not candidate.is_file():
        return None
    return candidate, mime


def joint_points(name, angles, body_offset=(0, 0, 0), body_rotation=(0, 0, 0)):
    points = forward_kinematics(angles, cfg.l_coxa, cfg.l_femur, cfg.l_tibia,
                                mount_angle=cfg.COXA_MOUNT_ANGLES[name])
    return [world_point(name, point, body_offset, body_rotation) for point in points]


def world_point(name, point, body_offset=(0, 0, 0), body_rotation=(0, 0, 0)):
    origin = cfg.LEG_ORIGINS[name]
    side = 1 if name.startswith("l") else -1
    if body_rotation[0] or body_rotation[1]:
        local = (origin[0] + point[0], origin[1] + side * point[1], origin[2] + point[2])
        return list(pose_point(local, body_offset, *body_rotation[:2]))
    return [origin[0] + point[0] + body_offset[0],
            origin[1] + side * point[1] + body_offset[1],
            origin[2] + point[2] + body_offset[2]]


def read_body_pose(value):
    """Poprzednia poza korpusu [x, y, roll, pitch] (wygładzanie) albo None."""
    if value is None:
        return None
    if (not isinstance(value, (list, tuple)) or len(value) != 4
            or not all(type(v) in (int, float) and math.isfinite(v) for v in value)):
        raise ValueError("body_pose: oczekiwano [x, y, roll, pitch]")
    return tuple(float(v) for v in value)


def follow_body_pose(previous, requested, elapsed):
    """Korpus podąża za drążkami jak na robocie: BODY_POSE_SMOOTHING_SECONDS."""
    if elapsed <= 0:
        return previous
    smoothed = (smooth_toward(current, target, elapsed, cfg.BODY_POSE_SMOOTHING_SECONDS)
                for current, target in zip(previous, requested))
    return tuple(target if abs(value - target) < 0.01 else value
                 for value, target in zip(smoothed, requested))


def resolve_pose_request(data, poses_file=None):
    """Przycisk pada -> kroki z kątami z biblioteki.

    {"name", "duration"}: jedna pozycja; {"sequence"}: zapisana sekwencja z jej czasami;
    {"stance"}: zmiana postawy, ValueError, gdy robot nie może jej zrobić.
    """
    request = data.get("pose_request")
    if request is None:
        return data
    if not isinstance(request, dict):
        raise ValueError("pose_request: oczekiwano obiektu {name, duration}, {sequence} albo {stance}")
    if "stance" in request:
        name, stances = request["stance"], stance_library.load_stances()
        if not isinstance(name, str) or name not in stances:
            raise ValueError(f"Brak postawy {name!r}")
        if data.get("pose") is None:  # z trzymanej pozycji nie ma kroków
            stance_library.change_seconds(stance_library.check_stance(read_parameters(data)),
                                          stances[name])
        return {**data, "pose_request": {
            "kind": "stance", "name": name, "stance": stances[name],
            "steps": [{"pose": name, "legs": stance_library.stance_legs(stances[name]),
                       "duration": cfg.POSE_TRANSITION_SECONDS}]}}
    if "sequence" in request:
        kind, name = "sequence", request["sequence"]
        sequences = pose_library.load_sequences(poses_file)
        if not isinstance(name, str) or name not in sequences:
            raise ValueError(f"Brak sekwencji {name!r}")
        steps = pose_library.resolve_steps(sequences[name].get("steps"), poses_file)
        if len(steps) > MAX_STEPS:
            raise ValueError(f"Sekwencja {name!r} ma {len(steps)} kroków; "
                             f"w trybie Drive najwyżej {MAX_STEPS}")
    else:
        kind, name = "pose", request.get("name")
        duration = request.get("duration", cfg.POSE_TRANSITION_SECONDS)
        longest = pose_library.MAX_STEP_DURATION
        if type(duration) not in (int, float) or not 0 <= duration <= longest:
            raise ValueError(f"duration: wymagany zakres 0–{longest:.0f} s")
        steps = [(pose_library.get_pose(name, poses_file), float(duration), name)]
    return {**data, "pose_request": {"kind": kind, "name": name, "steps": [
        {"pose": pose, "duration": duration,
         "legs": {leg: {joint: round(angle, 4) for joint, angle in angles.items()}
                  for leg, angles in legs.items()}} for legs, duration, pose in steps]}}


def simulate(data):
    active_gait = data.get("gait", cfg.DEFAULT_GAIT)
    requested_gait = data.get("requested_gait", active_gait)
    gait_settings(active_gait)
    gait_settings(requested_gait)
    gait_button = data.get("gait_button", False)
    previous_gait_button = data.get("previous_gait_button", False)
    if type(gait_button) is not bool or type(previous_gait_button) is not bool:
        raise ValueError("gait_button: oczekiwano true/false")
    # A saved pose or sequence in Drive (pad buttons): locks the controls until it gets there.
    # When it was stopped on the way, anything pressed next only brings back the start pose.
    hold, pose_request = read_hold(data.get("pose")), data.get("pose_request")
    data = {**data, **(stance_target(hold) or {})}  # a change of stance in progress
    locked = is_busy(hold) or is_stopped(hold)
    pressed = gait_button and not previous_gait_button
    if pressed and not locked:
        requested_gait = next_gait(requested_gait)
    odometry = read_odometry(data.get("odometry"))
    parameters = read_parameters(data)
    # The simulator exposes front offsets only; mirror them to the rear pair
    # unless an API caller explicitly supplies a rear offset.
    derived_rear_offsets = {}
    if "x_offset_front" in data and "x_offset_rear" not in data:
        derived_rear_offsets["x_offset_rear"] = -parameters["x_offset_front"]
    if "y_offset_front" in data and "y_offset_rear" not in data:
        derived_rear_offsets["y_offset_rear"] = parameters["y_offset_front"]
    parameters.update(derived_rear_offsets)
    values = {key: float(data.get(key, default)) for key, default in
              (("phase", 0), ("ramp", 0), ("elapsed", 0.02), ("x", 0), ("y", 0),
               ("right_x", 0), ("right_y", 0), ("turn", 0))}
    if not all(math.isfinite(v) for v in values.values()):
        raise ValueError("Wartości muszą być skończone")
    if not (0 <= values["phase"] < 1 and 0 <= values["ramp"] <= 1
            and 0 <= values["elapsed"] <= 0.1
            and all(abs(values[key]) <= 1 for key in ("x", "y", "right_x", "right_y", "turn"))):
        raise ValueError("Parametry poza zakresem")
    direction = tuple(data.get("direction", (0, 0)))
    if len(direction) != 2 or not all(isinstance(v, (int, float)) and math.isfinite(v) and abs(v) <= 1 for v in direction):
        raise ValueError("Nieprawidłowy kierunek")
    reverse = data.get("reverse", False)
    if type(reverse) is not bool:
        raise ValueError("reverse: oczekiwano true/false")
    shifting = data.get("r1", False)
    if not isinstance(shifting, bool):
        raise ValueError("r1: oczekiwano true/false")
    dpad = data.get("dpad", 0)
    previous_dpad = data.get("previous_dpad", 0)
    if any(type(value) not in (int, float) or value not in (-1, 0, 1)
           for value in (dpad, previous_dpad)):
        raise ValueError("D-pad: wymagane -1, 0 lub 1")
    # The sticks do not walk while a pose is held; advance_hold() decides when they take over.
    deflected = any(values[key] for key in ("x", "y", "right_x")) or (
        shifting and (values["right_y"] != 0 or locked))
    if hold is not None or pose_request is not None:
        values.update(x=0.0, y=0.0, right_x=0.0, right_y=0.0)
    original_height = parameters["z_height"]
    if dpad and dpad != previous_dpad and locked:
        pressed = True
    elif dpad and dpad != previous_dpad:
        lo, hi = cfg.HEIGHT_LIMITS
        parameters["z_height"] = max(lo, min(hi, original_height - dpad * cfg.HEIGHT_STEP))
    state = {"phase": values["phase"], "ramp": values["ramp"], "direction": direction,
             "turn": 0.0 if shifting else values["turn"],
             "gait": active_gait, "requested_gait": requested_gait, "reverse": reverse}
    # Last stride and turn angle per cycle, kept while the ramp brings them down.
    for key in ("stride", "turn_stride"):
        if data.get(key) is not None:
            value = data[key]
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f"{key}: oczekiwano liczby >= 0")
            state[key] = float(value)
    # Omitted XY overrides retain each leg's configured starting position.
    motion_parameters = {name: value for name, value in parameters.items()
                         if "_offset_" not in name or name in data}
    motion_parameters.update(derived_rear_offsets)
    body_pose = ((values["right_y"] * cfg.BODY_SHIFT_MAX, values["right_x"] * cfg.BODY_SHIFT_MAX,
                  values["y"] * cfg.BODY_TILT_MAX, values["x"] * cfg.BODY_TILT_MAX)
                 if shifting else (0.0, 0.0, 0.0, 0.0))
    # Without the previous pose (first frame, plain API call) the body follows at once.
    previous_pose = read_body_pose(data.get("body_pose"))
    if previous_pose is not None:
        body_pose = follow_body_pose(previous_pose, body_pose, values["elapsed"])
    turn = 0.0 if shifting else values["right_x"]
    walk_x, walk_y = (0.0, 0.0) if shifting else (values["x"], values["y"])

    def moved(pose):
        return step_motion(state, walk_x, walk_y, values["elapsed"], turn=turn,
                           **dict(zip(("body_x", "body_y", "body_roll", "body_pitch"), pose)),
                           **motion_parameters)
    try:
        state, frame = moved(body_pose)
    except ValueError:
        # Like main.py: an unreachable height or body pose keeps the previous one.
        if parameters["z_height"] == original_height and previous_pose in (None, body_pose):
            raise
        parameters["z_height"] = motion_parameters["z_height"] = original_height
        body_pose = body_pose if previous_pose is None else previous_pose
        state, frame = moved(body_pose)
    # A change of stance steps from standing straight: it also waits for the body (R1).
    changing = hold["stance"] if hold else (pose_request or {}).get("stance")
    standing = state["ramp"] == 0 and not (changing and max(map(abs, body_pose)) > 0.5)
    previous_shift = body_shift(hold)
    hold, held_angles = advance_hold(
        hold, {name: dict(zip(JOINT_NAMES, leg["raw_angles"])) for name, leg in frame["legs"].items()},
        values["elapsed"], stance=stance_library.check_stance(parameters), request=pose_request,
        sticks=deflected,
        leave=data.get("leave_pose") is True or (pressed and is_stopped(hold)), stop=data.get("stop_pose") is True,
        standing=standing)
    frame["pose"], frame["stance"] = hold, stance_target(hold)
    if held_angles and frame["stance"]:
        frame["body_offset"] = (*body_shift(hold), 0.0)  # the body moves over standing feet
    elif is_stopped(hold) and any(previous_shift):
        odometry = move_body(odometry, previous_shift)  # ... and stays where it was stopped
    for name, angles in (held_angles or {}).items():
        frame["legs"][name]["raw_angles"] = tuple(angles[joint] for joint in JOINT_NAMES)
        for joint in JOINT_NAMES:
            sid = cfg.LEGS[name][joint][cfg.SERVO_ID]
            frame["servos"][sid] = correct_angle(sid, angles[joint])
    # Commands for the real robot (trims, LEGS limits); below the frame becomes the preview.
    frame["robot_servos"] = dict(frame["servos"])
    frame["body_pose"] = body_pose
    body_offset = frame["body_offset"]
    planned_rotation = body_rotation = frame["body_rotation"]
    geometry = {}
    for name, leg in frame["legs"].items():
        geometric, limited = [], []
        for joint, raw in zip(JOINT_NAMES, leg["raw_angles"]):
            spec = cfg.LEGS[name][joint]
            inverted = spec[cfg.INVERTED]
            # Symulator: bez trimu, z oryginalnymi (zmierzonymi) limitami.
            requested = 180.0 - raw if inverted else raw
            lo, hi = cfg.SIM_LIMITS[spec[cfg.SERVO_ID]]
            command = max(lo, min(hi, requested))
            limited.append(abs(command - requested) > 1e-8)
            geometric.append(180.0 - command if inverted else command)
            # Keep the simulator frame consistent with the no-trim preview.
            leg["servo_angles"][joint] = command
            frame["servos"][spec[cfg.SERVO_ID]] = command
        geometry[name] = geometric
        leg["requested_angles"] = dict(zip(JOINT_NAMES, leg["raw_angles"]))
        leg["geometric_angles"] = dict(zip(JOINT_NAMES, geometric))
        leg["limited"] = limited
    # The floor is where the feet stand, unless the underside of the body gets there
    # first (low z_height or a deep tilt): then the robot rests on it, as in Pose mode.
    # A held pose can stand on anything, so it always rests.
    ground, rest = parameters["z_height"], None
    if held_angles or min(pose_point(point, body_offset, *planned_rotation[:2])[2]
           for point in underside(geometry).values()) < ground - 1e-6:
        rest = resting_on(geometry, data.get("contacts"))
        body_rotation = frame["body_rotation"] = (rest["roll"], rest["pitch"], 0.0)
    for name, leg in frame["legs"].items():
        leg["points"] = joint_points(name, geometry[name], body_offset, body_rotation)
        leg["target_world"] = (leg["points"][3] if held_angles else
                               world_point(name, leg["target"], body_offset, body_rotation))
    frame.update(state)
    size = body_size()
    center = body_center()
    frame["foot_height"] = cfg.FOOT_HEIGHT
    frame["body"] = {
        "center": pose_point(body_box_center(), body_offset, *body_rotation[:2]),
        "size": size,
        "nose": pose_point((center[0] + (size[0] - 30) / 2 + 15, center[1], center[2]),
                           body_offset, *body_rotation[:2]),
    }
    frame.update(origins={name: world_point(name, (0, 0, 0), body_offset, body_rotation)
                         for name in cfg.LEGS},
                 z_height=parameters["z_height"],
                 previous_dpad=dpad, previous_gait_button=gait_button)
    frame["reference_center"] = center
    # CoM = geometric body center; contacts from the actual (limited) feet.
    com = pose_point(center, body_offset, *body_rotation[:2])
    belly = None  # corners of a body lying flat: the legs cannot push the robot then
    if rest is None:
        support = support_state({name: leg["points"][3] for name, leg in frame["legs"].items()},
                                ground, com)
        support["body"] = []
    else:
        ground, support, bottom = floor_support(frame["legs"], rest, com, geometry, body_offset)
        if sum(name in support["body"] for name in BODY_CORNERS) >= 3:
            belly = {name: bottom[name] for name in BODY_CORNERS}
    support["metric"] = stability_metric(gait_settings(frame["gait"]))
    frame.update(ground=ground, support=support, contacts=support["feet"] + support["body"])
    frame["odometry"] = advance_odometry(
        odometry, {name: world_point(name, leg["target"], body_offset, planned_rotation)
                   for name, leg in frame["legs"].items()},
        frame["sample_phase"], gait=frame["gait"], moving=(parameters[f"{frame['gait']}_gait_speed"] > 0
                                and (values["ramp"] > 0 or frame["ramp"] > 0)),
        turn=frame["turn"], reverse=frame["reverse"], body=belly)
    return frame


def manual_frame(snapshot, odometry=None, gait=None, previous_contacts=None):
    """Klatka trybu Servos w tym samym formacie co simulate().

    Kąty liczone z bieżących komend (bez trimu i inwersji). Przechył korpusu
    wynika z tego, na których stopach sztywny robot stanąłby na płaskiej
    podłodze (resting_pose: CoM = środek geometryczny, bez ugięć serw,
    poślizgu i dynamiki). Podparciem może być też spód robota (underside), gdy
    leży na brzuchu. Środek korpusu zostaje w miejscu, podłoga pod spodem.
    """
    gait = cfg.DEFAULT_GAIT if gait is None else gait
    gait_settings(gait)
    current, target = snapshot["current"], snapshot["target"]
    legs, servos, geometry = {}, {}, {}
    for name, joints in cfg.LEGS.items():
        geometric, limited = [], []
        for joint in JOINT_NAMES:
            sid = joints[joint][cfg.SERVO_ID]
            lo, hi = joints[joint][cfg.LIMITS]
            command = current[sid]
            servos[sid] = command
            geometric.append(command_to_geometric(sid, command))
            limited.append(command <= lo + 1e-6 or command >= hi - 1e-6)
        geometry[name] = geometric
        angles = dict(zip(JOINT_NAMES, geometric))
        legs[name] = {"requested_angles": angles, "geometric_angles": angles,
                      "limited": limited}
    center = body_center()
    pose = resting_on(geometry, previous_contacts)
    rotation = (pose["roll"], pose["pitch"], 0.0)
    for name, leg in legs.items():
        leg["points"] = joint_points(name, geometry[name], (0, 0, 0), rotation)
        leg["target_world"] = leg["points"][3]
    ground, support, _ = floor_support(legs, pose, center, geometry)
    support["metric"] = stability_metric(gait_settings(gait))
    size = body_size()
    frame = {
        "mode": "servos", "legs": legs, "servos": servos, "foot_height": cfg.FOOT_HEIGHT,
        "body_rotation": rotation, "body_offset": (0.0, 0.0, 0.0),
        "body": {"center": pose_point(body_box_center(), (0, 0, 0), *rotation[:2]), "size": size,
                 "nose": pose_point((center[0] + (size[0] - 30) / 2 + 15, center[1], center[2]),
                                    (0, 0, 0), *rotation[:2])},
        "origins": {name: world_point(name, (0, 0, 0), (0, 0, 0), rotation)
                    for name in cfg.LEGS},
        "tipping": pose["tipping"],
        "ground": ground, "support": support, "reference_center": center,
        "odometry": read_odometry(odometry),
        "gait": gait, "phase": 0.0, "ramp": 0.0, "sample_phase": 0.0,
        "servo_current": {str(s): a for s, a in current.items()},
        "servo_target": {str(s): a for s, a in target.items()},
        # Stopy w osiach celu IK nogi (jak "feet" w poses.json): suwaki XYZ.
        "feet_target": command_feet(target),
        "feet_current": command_feet(current),
        "sending": snapshot["sending"],
        "playing": snapshot.get("playing", False), "stopped": snapshot.get("stopped", False),
        "sequence": snapshot.get("sequence"),
        "moving": any(abs(current[s] - target[s]) > 1e-6 for s in current),
        "height_offset": snapshot.get("height_offset", 0.0),
        "feet_offset": snapshot.get("feet_offset", [0.0, 0.0, 0.0]),
    }
    return frame


SERVO_DRIVER = ServoDriver()
LIVE_DRIVE = LiveDrive(simulate, PARAMETER_SPECS, last_sent=SERVO_DRIVER.last_sent)


def drive_request(path, data, live=LIVE_DRIVE):
    """Obsługa POST /api/drive/*: tryb Drive z włączonym robotem (LIVE)."""
    owner = data.get("owner")
    if type(owner) is not str or not owner:
        raise ValueError("owner: oczekiwano identyfikatora karty")
    if path == "/api/drive/start":
        return live.start(owner, data)
    if path == "/api/drive/frame":
        return live.update(owner, resolve_pose_request(data))
    if path == "/api/drive/stop":
        return live.stop(owner)
    raise LookupError(path)


def target_geometric(driver):
    """Bieżące cele suwaków jako kąty logiczne {noga: {staw: kąt}}."""
    target = driver.snapshot(poll=False)["target"]
    return {leg: {joint: command_to_geometric(joints[joint][cfg.SERVO_ID],
                                              target[joints[joint][cfg.SERVO_ID]])
                  for joint in JOINT_NAMES}
            for leg, joints in cfg.LEGS.items()}


def servo_request(path, data, driver=SERVO_DRIVER, poses_file=None):
    """Obsługa POST /api/servos/*; zwraca klatkę trybu Servos."""
    extra = {}
    if path == "/api/servos/save-pose":
        poses = pose_library.save_pose(data.get("name"), target_geometric(driver), poses_file)
        extra = {"poses": sorted(poses), "notice": f"Saved pose {data['name'].strip()!r}"}
    elif path == "/api/servos/delete-pose":
        poses = pose_library.delete_pose(data.get("name"), poses_file)
        extra = {"poses": sorted(poses), "notice": f"Deleted pose {data['name']!r}"}
    elif path == "/api/servos/play-pose":
        name = data.get("name")
        duration, clamped = driver.move_to(pose_library.get_pose(name, poses_file),
                                           data.get("duration", 1.0))
        extra = {"notice": f"Moving to {name!r} in {duration:.1f} s"
                 + (f" · clamped to limits: {', '.join(clamped)}" if clamped else "")}
    elif path == "/api/servos/play-start":
        # Jak "start-pose", ale płynnie i z blokadą: po zatrzymaniu ruchu przyciskiem.
        driver.move_to(start_legs(), cfg.POSE_TRANSITION_SECONDS)
        extra = {"notice": "Back to the start pose"}
    elif path == "/api/servos/save-sequence":
        sequences = pose_library.save_sequence(data.get("name"), data.get("steps"), poses_file)
        extra = {"sequences": sequences,
                 "notice": f"Saved sequence {data['name'].strip()!r}"}
    elif path == "/api/servos/delete-sequence":
        sequences = pose_library.delete_sequence(data.get("name"), poses_file)
        extra = {"sequences": sequences, "notice": f"Deleted sequence {data['name']!r}"}
    elif path == "/api/servos/play-sequence":
        # Kroki z edytora (także niezapisane); nazwa tylko do wyświetlenia.
        name = data.get("name") or "(unsaved)"
        count, clamped = driver.play_sequence(
            name, pose_library.resolve_steps(data.get("steps"), poses_file))
        extra = {"notice": f"Playing {name!r}: {count} steps"
                 + (f" · clamped to limits: {', '.join(clamped)}" if clamped else "")}
    elif path == "/api/servos/stop":
        driver.stop()
        extra = {"notice": "Stopped"}
    elif path == "/api/servos/offset":
        driver.set_feet_offset(data.get("offset"))
    elif path == "/api/servos/height":
        driver.set_height(data.get("offset"))
    elif path == "/api/servos/targets":
        driver.set_targets(data.get("angles"))
    elif path == "/api/servos/feet":
        extra = {"feet_errors": driver.set_feet(data.get("feet"))}
    elif path == "/api/servos/start-pose":
        driver.load_start_pose()
    elif path == "/api/servos/load-pose":
        driver.load_geometric_pose(data.get("legs"))
    elif path == "/api/servos/sending":
        if type(data.get("enabled")) is not bool:
            raise ValueError("enabled: oczekiwano true/false")
        driver.set_sending(data["enabled"])
    elif path != "/api/servos/frame":
        raise LookupError(path)
    frame = manual_frame(driver.snapshot(), data.get("odometry"), data.get("gait"),
                         getattr(driver, "contacts", None))
    # pamięć postawy (wspólna dla kart)
    driver.contacts = frame["support"]["feet"] + frame["support"]["body"]
    frame.update(extra)
    return frame


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/api/servos":
            self.respond(200, json.dumps(servo_specs()).encode(), "application/json")
            return
        if self.path == "/api/gaits":
            self.respond(200, json.dumps({"names": list(cfg.GAITS),
                                         "default": cfg.DEFAULT_GAIT}).encode(), "application/json")
            return
        if self.path == "/api/stances":
            self.respond(200, json.dumps(stance_library.load_stances()).encode(), "application/json")
            return
        if self.path == "/api/parameters":
            self.respond(200, json.dumps(parameter_specs()).encode(), "application/json")
            return
        if self.path == "/api/poses":
            try:
                library = {"poses": sorted(pose_library.load_poses()),
                           "sequences": pose_library.load_sequences()}
            except ValueError as error:
                self.respond(400, json.dumps({"error": str(error)}).encode(), "application/json")
                return
            self.respond(200, json.dumps(library).encode(), "application/json")
            return
        asset = asset_file(self.path)
        if not asset:
            self.send_error(404)
            return
        self.respond(200, asset[0].read_bytes(), asset[1])

    def do_POST(self):
        if (self.path not in ("/api/frame", "/api/stances")
                and not self.path.startswith(("/api/servos/", "/api/drive/"))):
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 65536:  # a Drive state with MAX_STEPS sequence steps fits
                raise ValueError("Nieprawidłowy rozmiar żądania")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("Oczekiwano obiektu JSON")
            frame = (simulate(resolve_pose_request(data)) if self.path == "/api/frame"
                     else save_stance(data) if self.path == "/api/stances"
                     else drive_request(self.path, data) if self.path.startswith("/api/drive/")
                     else servo_request(self.path, data))
            self.respond(200, json.dumps(frame).encode(), "application/json")
        except LookupError:
            self.send_error(404)
        except RobotLinkBusy as error:
            self.respond(409, json.dumps({"error": str(error)}).encode(), "application/json")
        except OSError as error:
            self.respond(500, json.dumps({"error": f"Gniazdo UDP: {error}"}).encode(),
                         "application/json")
        except (ValueError, TypeError) as error:
            self.respond(400, json.dumps({"error": str(error)}).encode(), "application/json")

    def respond(self, status, content, mime):
        self.send_response(status)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)

    def log_message(self, *args):
        pass


class Server(ThreadingHTTPServer):
    request_queue_size = 64  # the page asks for all its files at once; with 5 some were refused


def save_stance(data):
    """Suwaki z przeglądarki jako postawa "name"; zwraca wszystkie postawy."""
    read_parameters(data)  # zakresy suwaków
    stances = stance_library.save_stance(data.get("name"), data)
    threading.Thread(target=prepare_step_limits, args=([stances[data["name"]]],), daemon=True).start()
    return stances


def prepare_step_limits(stances):
    """Longest steps in these stances, so the first move in a direction does not wait.

    Walking straight first, then with a turn (about 15 s for each stance).
    """
    turns = [0]
    for turn in range(REACH_TURNS, math.ceil(cfg.turn_step_angle) + REACH_TURNS, REACH_TURNS):
        turns += [turn, -turn]
    for turn, stance in itertools.product(turns, stances):
        x, y, z = stance["x_offset_front"], stance["y_offset_front"], stance["z_height"]
        for gait, settings in cfg.GAITS.items():
            for reverse in (False, True) if settings.get("mirror_backward") else (False,):
                for angle in range(0, 360, REACH_ANGLES):
                    direction = math.cos(math.radians(angle)), math.sin(math.radians(angle))
                    step_limit(direction, turn, gait, reverse, cfg.step_height, z, x, y, -x, y)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    server = Server(("127.0.0.1", args.port), Handler)
    keep_full_speed()
    stop = threading.Event()
    loops = [threading.Thread(target=driver.run, args=(stop,), daemon=True)
             for driver in (SERVO_DRIVER, LIVE_DRIVE)]
    for loop in loops:
        loop.start()
    sys.setswitchinterval(0.0005)  # the calculation below must not hold up the page and the robot
    stances = stance_library.load_stances()  # Normal first, the page opens with it
    threading.Thread(target=prepare_step_limits, daemon=True, args=(
        [stances["normal"]] + [stance for name, stance in stances.items() if name != "normal"],)).start()
    print(f"Symulator: http://127.0.0.1:{args.port} — Ctrl+C kończy pracę", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        LIVE_DRIVE.shutdown()  # the robot finishes its step before the loop ends
        stop.set()
        for loop in loops:
            loop.join(1.0)
        SERVO_DRIVER.close()
        server.server_close()
