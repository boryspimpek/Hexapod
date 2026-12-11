"""Local HTML simulator. Run: python simulator.py (no pygame required).
Pomarańczowy: osiągnięty limit serwa. Turkusowy pierścień: zadana pozycja stopy. 
Bryła korpusu jest przybliżona; mocowania pochodzą z LEG_ORIGINS.
Podgląd wszystkich 12 serw. main.py wysyła. 
Tryb Walk nie łączy się z robotem. Tryb Servos (suwaki serw) wysyła do ESP
tylko po włączeniu "Send to robot" i zajmuje wtedy łącze (robot/link_lock.py).
Parametry chodu można zmieniać na żywo w panelu symulatora.
Model pokazuje kinematykę bez fizyki i kolizji."""

import argparse
import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from robot import config as cfg
from robot.kinematics import forward_kinematics
from robot.motion import step_motion, JOINT_NAMES
from robot.body import body_center, pose_point
from robot.odometry import read_odometry, advance_odometry
from robot.gait import gait_settings, next_gait
from robot.stability import support_state, stability_metric, resting_pose
from robot.link_lock import RobotLinkBusy
from robot.servo_driver import ServoDriver, command_feet, command_to_geometric, servo_specs
from robot import poses as pose_library

ASSETS = Path(__file__).resolve().parent / "simulator"
PARAMETER_SPECS = {
    "trot_gait_speed": {"min": 0, "max": 5, "step": 0.05, "unit": "Hz"},
    "crawl_gait_speed": {"min": 0, "max": 5, "step": 0.05, "unit": "Hz"},
    "step_length": {"min": 0, "max": 250, "step": 1, "unit": "mm"},
    "step_height": {"min": 0, "max": 100, "step": 1, "unit": "mm"},
    # "turn_step_angle": {"min": 0, "max": 30, "step": 0.5, "unit": "deg"},
    "z_height": {"min": -200, "max": 200, "step": 1, "unit": "mm"},
    "x_offset_front": {"min": 0, "max": 150, "step": 1, "unit": "mm"},
    "y_offset_front": {"min": 0, "max": 250, "step": 1, "unit": "mm"},
    # "x_offset_rear": {"min": -150, "max": 150, "step": 1, "unit": "mm"},
    # "y_offset_rear": {"min": 50, "max": 250, "step": 1, "unit": "mm"},
}


def parameter_specs():
    return {name: {**spec, "default": getattr(cfg, name)}
            for name, spec in PARAMETER_SPECS.items()}


def body_size():
    """Wymiary prostopadłościanu korpusu [mm]: (długość, szerokość, grubość)."""
    dimensions = tuple(max(p[i] for p in cfg.LEG_ORIGINS.values())
                       - min(p[i] for p in cfg.LEG_ORIGINS.values()) for i in range(2))
    return (dimensions[0] + 30, dimensions[1],
            cfg.BODY_TOP_ABOVE_COXA + cfg.BODY_BOTTOM_BELOW_COXA)


def body_box_center():
    """Środek prostopadłościanu korpusu (do rysowania); nie jest na osi coxa,
    gdy spód i góra są od niej w różnych odległościach. CoM zostaje w body_center()."""
    cx, cy, cz = body_center()
    return (cx, cy, cz + (cfg.BODY_TOP_ABOVE_COXA - cfg.BODY_BOTTOM_BELOW_COXA) / 2)


def body_bottom_corners():
    """Dolne narożniki korpusu w osiach korpusu: punkty podparcia, gdy leży na brzuchu."""
    cx, cy, cz = body_center()
    length, width, _ = body_size()
    return {f"body_{x_name}{y_name}": (cx + x * length / 2, cy + y * width / 2,
                                       cz - cfg.BODY_BOTTOM_BELOW_COXA)
            for x_name, x in (("f", 1), ("r", -1)) for y_name, y in (("l", 1), ("r", -1))}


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


def simulate(data):
    active_gait = data.get("gait", cfg.DEFAULT_GAIT)
    requested_gait = data.get("requested_gait", active_gait)
    gait_settings(active_gait)
    gait_settings(requested_gait)
    gait_button = data.get("gait_button", False)
    previous_gait_button = data.get("previous_gait_button", False)
    if type(gait_button) is not bool or type(previous_gait_button) is not bool:
        raise ValueError("gait_button: oczekiwano true/false")
    if gait_button and not previous_gait_button:
        requested_gait = next_gait(requested_gait)
    odometry = read_odometry(data.get("odometry"))
    parameters = {name: float(data.get(name, getattr(cfg, name)))
                  for name in PARAMETER_SPECS}
    for name, value in parameters.items():
        spec = PARAMETER_SPECS[name]
        if not math.isfinite(value) or not spec["min"] <= value <= spec["max"]:
            raise ValueError(f"{name}: wymagany zakres {spec['min']}–{spec['max']}")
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
    original_height = parameters["z_height"]
    if dpad and dpad != previous_dpad:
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
    controls = dict(body_x=values["right_y"] * cfg.BODY_SHIFT_MAX if shifting else 0.0,
                    body_y=values["right_x"] * cfg.BODY_SHIFT_MAX if shifting else 0.0,
                    body_roll=values["y"] * cfg.BODY_TILT_MAX if shifting else 0.0,
                    body_pitch=values["x"] * cfg.BODY_TILT_MAX if shifting else 0.0,
                    turn=0.0 if shifting else values["right_x"])
    walk_x, walk_y = (0.0, 0.0) if shifting else (values["x"], values["y"])
    try:
        state, frame = step_motion(state, walk_x, walk_y, values["elapsed"],
                                   **controls, **motion_parameters)
    except ValueError:
        if parameters["z_height"] == original_height:
            raise
        parameters["z_height"] = motion_parameters["z_height"] = original_height
        state, frame = step_motion(state, walk_x, walk_y, values["elapsed"],
                                   **controls, **motion_parameters)
    body_offset = frame["body_offset"]
    body_rotation = frame["body_rotation"]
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
        leg["points"] = joint_points(name, geometric, body_offset, body_rotation)
        leg["requested_angles"] = dict(zip(JOINT_NAMES, leg["raw_angles"]))
        leg["geometric_angles"] = dict(zip(JOINT_NAMES, geometric))
        leg["target_world"] = world_point(name, leg["target"], body_offset, body_rotation)
        leg["limited"] = limited
    frame.update(state)
    size = body_size()
    center = body_center()
    frame["body"] = {
        "center": pose_point(body_box_center(), body_offset, *body_rotation[:2]),
        "size": size,
        "nose": pose_point((center[0] + (size[0] - 30) / 2 + 15, center[1], center[2]),
                           body_offset, *body_rotation[:2]),
    }
    frame.update(origins={name: world_point(name, (0, 0, 0), body_offset, body_rotation)
                         for name in cfg.LEGS},
                 ground=parameters["z_height"], z_height=parameters["z_height"],
                 previous_dpad=dpad, previous_gait_button=gait_button)
    frame["reference_center"] = center
    # CoM = geometric body center; contacts from the actual (limited) feet.
    frame["support"] = support_state(
        {name: leg["points"][3] for name, leg in frame["legs"].items()},
        parameters["z_height"], pose_point(center, body_offset, *body_rotation[:2]))
    frame["support"]["metric"] = stability_metric(gait_settings(frame["gait"]))
    frame["odometry"] = advance_odometry(
        odometry, {name: leg["target_world"] for name, leg in frame["legs"].items()},
        frame["sample_phase"], gait=frame["gait"], moving=(parameters[f"{frame['gait']}_gait_speed"] > 0
                                and (values["ramp"] > 0 or frame["ramp"] > 0)),
        turn=frame["turn"], reverse=frame["reverse"])
    return frame


def manual_frame(snapshot, odometry=None, gait=None, previous_contacts=None):
    """Klatka trybu Servos w tym samym formacie co simulate().

    Kąty liczone z bieżących komend (bez trimu i inwersji). Przechył korpusu
    wynika z tego, na których stopach sztywny robot stanąłby na płaskiej
    podłodze (resting_pose: CoM = środek geometryczny, bez ugięć serw,
    poślizgu i dynamiki). Podparciem mogą być też dolne narożniki korpusu, gdy
    robot leży na brzuchu. Środek korpusu zostaje w miejscu, podłoga pod spodem.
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
    corners = body_bottom_corners()
    pose = resting_pose({**{name: joint_points(name, angles)[3]
                            for name, angles in geometry.items()}, **corners}, center,
                        previous=previous_contacts)
    rotation = (pose["roll"], pose["pitch"], 0.0)
    for name, leg in legs.items():
        leg["points"] = joint_points(name, geometry[name], (0, 0, 0), rotation)
        leg["target_world"] = leg["points"][3]
    supports = {**{name: leg["points"][3] for name, leg in legs.items()},
                **{name: pose_point(p, (0, 0, 0), *rotation[:2]) for name, p in corners.items()}}
    ground = min(supports[name][2] for name in pose["contacts"] or supports)
    size = body_size()
    frame = {
        "mode": "servos", "legs": legs, "servos": servos,
        "body_rotation": rotation, "body_offset": (0.0, 0.0, 0.0),
        "body": {"center": pose_point(body_box_center(), (0, 0, 0), *rotation[:2]), "size": size,
                 "nose": pose_point((center[0] + (size[0] - 30) / 2 + 15, center[1], center[2]),
                                    (0, 0, 0), *rotation[:2])},
        "origins": {name: world_point(name, (0, 0, 0), (0, 0, 0), rotation)
                    for name in cfg.LEGS},
        "tipping": pose["tipping"],
        "ground": ground, "reference_center": center,
        "odometry": read_odometry(odometry),
        "gait": gait, "phase": 0.0, "ramp": 0.0, "sample_phase": 0.0,
        "servo_current": {str(s): a for s, a in current.items()},
        "servo_target": {str(s): a for s, a in target.items()},
        # Stopy w osiach celu IK nogi (jak "feet" w poses.json): suwaki XYZ.
        "feet_target": command_feet(target),
        "feet_current": command_feet(current),
        "sending": snapshot["sending"],
        "playing": snapshot.get("playing", False),
        "sequence": snapshot.get("sequence"),
        "moving": any(abs(current[s] - target[s]) > 1e-6 for s in current),
        "height_offset": snapshot.get("height_offset", 0.0),
        "feet_offset": snapshot.get("feet_offset", [0.0, 0.0, 0.0]),
    }
    support = support_state(supports, ground, center)
    # "feet" zostaje listą nóg (UI liczy z niej nogi); narożniki korpusu osobno.
    support["body"] = [name for name in support["feet"] if name in corners]
    support["feet"] = [name for name in support["feet"] if name in legs]
    frame["support"] = support
    frame["support"]["metric"] = stability_metric(gait_settings(gait))
    return frame


SERVO_DRIVER = ServoDriver()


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
        files = {"/": ("index.html", "text/html"), "/sim.js": ("sim.js", "text/javascript"),
                 "/style.css": ("style.css", "text/css")}
        asset = files.get(self.path)
        if not asset:
            self.send_error(404)
            return
        self.respond(200, (ASSETS / asset[0]).read_bytes(), asset[1])

    def do_POST(self):
        if self.path != "/api/frame" and not self.path.startswith("/api/servos/"):
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 4096:
                raise ValueError("Nieprawidłowy rozmiar żądania")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("Oczekiwano obiektu JSON")
            frame = (simulate(data) if self.path == "/api/frame"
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    stop = threading.Event()
    servo_loop = threading.Thread(target=SERVO_DRIVER.run, args=(stop,), daemon=True)
    servo_loop.start()
    print(f"Symulator: http://127.0.0.1:{args.port} — Ctrl+C kończy pracę", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        servo_loop.join(1.0)
        SERVO_DRIVER.close()
        server.server_close()
