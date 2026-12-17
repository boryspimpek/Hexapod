"""Tryb Drive: od drążków, przycisków i stanu z poprzedniej klatki do komend serw.

Tak samo liczy podgląd w przeglądarce i robot (LIVE, robot/live_drive.py). Dane to zwykły
słownik; read_request() sprawdza je w całości, zanim drive_step() cokolwiek policzy. To, co
potrzebne tylko do narysowania robota, dodaje robot/preview.py.
"""
import math

from . import config as cfg
from . import poses as pose_library
from . import stances as stance_library
from .gait import gait_settings, next_gait
from .motion import JOINT_NAMES, smooth_toward, step_limit, step_motion
from .pose_hold import (MAX_STEPS, advance_hold, body_shift, is_busy, is_stopped, read_hold,
                        stance_target)
from .servos import correct_angle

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


def read_request(data):
    """Sprawdzone dane jednej klatki (brakujące: stojący robot); ValueError, gdy złe."""
    active_gait = data.get("gait", cfg.DEFAULT_GAIT)
    requested_gait = data.get("requested_gait", active_gait)
    gait_settings(active_gait)
    gait_settings(requested_gait)
    gait_button = data.get("gait_button", False)
    previous_gait_button = data.get("previous_gait_button", False)
    if type(gait_button) is not bool or type(previous_gait_button) is not bool:
        raise ValueError("gait_button: oczekiwano true/false")
    hold = read_hold(data.get("pose"))
    data = {**data, **(stance_target(hold) or {})}  # a change of stance in progress
    parameters = read_parameters(data)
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
    # Last stride and turn angle per cycle, kept while the ramp brings them down.
    strides = {}
    for key in ("stride", "turn_stride"):
        if data.get(key) is not None:
            value = data[key]
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f"{key}: oczekiwano liczby >= 0")
            strides[key] = float(value)
    return {**values, "gait": active_gait, "requested_gait": requested_gait,
            "gait_button": gait_button, "previous_gait_button": previous_gait_button,
            "direction": direction, "reverse": reverse, "r1": shifting,
            "dpad": dpad, "previous_dpad": previous_dpad, "strides": strides,
            "body_pose": read_body_pose(data.get("body_pose")), "parameters": parameters,
            # Omitted XY offsets retain each leg's configured starting position.
            "offsets": {name for name in data if "_offset_" in name},
            "hold": hold, "pose_request": data.get("pose_request"),
            "leave_pose": data.get("leave_pose") is True,
            "stop_pose": data.get("stop_pose") is True}


def motion_settings(parameters, offsets):
    """Suwaki jako ustawienia step_motion(); `offsets`: podane rozstawy stóp.

    The simulator exposes front offsets only; mirror them to the rear pair
    unless an API caller explicitly supplies a rear offset.
    """
    settings = {name: value for name, value in parameters.items()
                if "_offset_" not in name or name in offsets}
    if "x_offset_front" in offsets and "x_offset_rear" not in offsets:
        settings["x_offset_rear"] = -parameters["x_offset_front"]
    if "y_offset_front" in offsets and "y_offset_rear" not in offsets:
        settings["y_offset_rear"] = parameters["y_offset_front"]
    return settings


def shown_step(frame, settings):
    """Krok na ekran [mm]: bieżący, a gdy robot stoi, taki, jaki zrobiłby prosto do przodu.

    None przy obrocie w miejscu i dopóki wynik się liczy.
    """
    if frame["ramp"] > 0:
        return frame["stride"] if any(frame["direction"]) else None
    limit = step_limit((1.0, 0.0), 0.0, frame["gait"], False, settings["step_height"],
                       settings["z_height"], *(settings.get(name) for name in (
                           "x_offset_front", "y_offset_front", "x_offset_rear", "y_offset_rear")))
    longest = gait_settings(frame["gait"]).get("max_step_length", math.inf)
    return None if limit is None else min(settings["step_length"], longest, limit)


def drive_step(data):
    """Jedna chwila trybu Drive: (klatka step_motion() z komendami dla robota, dane do rysowania).

    Dane do rysowania: "held" - nogi ustawia pozycja albo zmiana postawy, nie chód; "moving" -
    chód przesuwa robota; "carried" - przesunięcie korpusu, w którym przerwano zmianę postawy;
    "step" - krok do pokazania (shown_step).
    """
    asked = read_request(data)
    # A saved pose or sequence in Drive (pad buttons): locks the controls until it gets there.
    # When it was stopped on the way, anything pressed next only brings back the start pose.
    hold, pose_request = asked["hold"], asked["pose_request"]
    locked = is_busy(hold) or is_stopped(hold)
    requested_gait = asked["requested_gait"]
    pressed = asked["gait_button"] and not asked["previous_gait_button"]
    if pressed and not locked:
        requested_gait = next_gait(requested_gait)
    sticks = {key: asked[key] for key in ("x", "y", "right_x", "right_y")}
    shifting = asked["r1"]
    # The sticks do not walk while a pose is held; advance_hold() decides when they take over.
    deflected = any(sticks[key] for key in ("x", "y", "right_x")) or (
        shifting and (sticks["right_y"] != 0 or locked))
    if hold is not None or pose_request is not None:
        sticks = dict.fromkeys(sticks, 0.0)
    parameters, dpad = asked["parameters"], asked["dpad"]
    original_height = parameters["z_height"]
    if dpad and dpad != asked["previous_dpad"] and locked:
        pressed = True
    elif dpad and dpad != asked["previous_dpad"]:
        lo, hi = cfg.HEIGHT_LIMITS
        parameters["z_height"] = max(lo, min(hi, original_height - dpad * cfg.HEIGHT_STEP))
    state = {"phase": asked["phase"], "ramp": asked["ramp"], "direction": asked["direction"],
             "turn": 0.0 if shifting else asked["turn"], "gait": asked["gait"],
             "requested_gait": requested_gait, "reverse": asked["reverse"], **asked["strides"]}
    settings = motion_settings(parameters, asked["offsets"])
    body_pose = ((sticks["right_y"] * cfg.BODY_SHIFT_MAX, sticks["right_x"] * cfg.BODY_SHIFT_MAX,
                  sticks["y"] * cfg.BODY_TILT_MAX, sticks["x"] * cfg.BODY_TILT_MAX)
                 if shifting else (0.0, 0.0, 0.0, 0.0))
    # Without the previous pose (first frame, plain API call) the body follows at once.
    previous_pose = asked["body_pose"]
    if previous_pose is not None:
        body_pose = follow_body_pose(previous_pose, body_pose, asked["elapsed"])
    turn = 0.0 if shifting else sticks["right_x"]
    walk_x, walk_y = (0.0, 0.0) if shifting else (sticks["x"], sticks["y"])

    def moved(pose):
        return step_motion(state, walk_x, walk_y, asked["elapsed"], turn=turn,
                           **dict(zip(("body_x", "body_y", "body_roll", "body_pitch"), pose)),
                           **settings)
    try:
        state, frame = moved(body_pose)
    except ValueError:
        # Like main.py: an unreachable height or body pose keeps the previous one.
        if parameters["z_height"] == original_height and previous_pose in (None, body_pose):
            raise
        parameters["z_height"] = settings["z_height"] = original_height
        body_pose = body_pose if previous_pose is None else previous_pose
        state, frame = moved(body_pose)
    # A change of stance steps from standing straight: it also waits for the body (R1).
    changing = hold["stance"] if hold else (pose_request or {}).get("stance")
    standing = state["ramp"] == 0 and not (changing and max(map(abs, body_pose)) > 0.5)
    previous_shift = body_shift(hold)
    hold, held_angles = advance_hold(
        hold, {name: dict(zip(JOINT_NAMES, leg["raw_angles"])) for name, leg in frame["legs"].items()},
        asked["elapsed"], stance=stance_library.check_stance(parameters), request=pose_request,
        sticks=deflected, leave=asked["leave_pose"] or (pressed and is_stopped(hold)),
        stop=asked["stop_pose"], standing=standing)
    carried = (0.0, 0.0)
    if held_angles and stance_target(hold):
        frame["body_offset"] = (*body_shift(hold), 0.0)  # the body moves over standing feet
    elif is_stopped(hold):
        carried = previous_shift  # ... and stays where it was stopped
    for name, angles in (held_angles or {}).items():
        frame["legs"][name]["raw_angles"] = tuple(angles[joint] for joint in JOINT_NAMES)
        for joint in JOINT_NAMES:
            sid = cfg.LEGS[name][joint][cfg.SERVO_ID]
            frame["servos"][sid] = correct_angle(sid, angles[joint])
    # Commands for the real robot (trims, LEGS limits); preview.py turns "servos" into the preview.
    frame.update(state, robot_servos=dict(frame["servos"]), body_pose=body_pose, pose=hold,
                 stance=stance_target(hold), z_height=parameters["z_height"],
                 previous_dpad=dpad, previous_gait_button=asked["gait_button"])
    return frame, {
        "held": bool(held_angles), "carried": carried, "step": shown_step(frame, settings),
        "moving": (parameters[f"{frame['gait']}_gait_speed"] > 0
                   and (asked["ramp"] > 0 or frame["ramp"] > 0))}
