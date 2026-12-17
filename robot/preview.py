"""Klatka na ekran: geometria robota, podłoga i podparcie (bez fizyki i kolizji).

simulate() to klatka trybu Drive (Walk), manual_frame() to klatka trybu Pose (Servos).
Komendy dla robota liczą drive.py i servo_driver.py; tu nic ich już nie zmienia.
Spód robota i stopy mają wymiary z config.py; mocowania pochodzą z LEG_ORIGINS.
"""
from . import config as cfg
from .body import body_center, pose_point
from .drive import drive_step
from .gait import gait_settings
from .kinematics import forward_kinematics
from .motion import JOINT_NAMES
from .odometry import BODY_CORNERS, advance_odometry, move_body, read_odometry
from .servo_driver import command_feet
from .servos import command_to_geometric
from .stability import resting_pose, stability_metric, support_state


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
    """Klatka trybu Drive: ruch (drive_step) i wszystko, co potrzebne do jego narysowania."""
    frame, motion = drive_step(data)
    odometry, held = read_odometry(data.get("odometry")), motion["held"]
    if any(motion["carried"]):
        odometry = move_body(odometry, motion["carried"])
    frame["step"] = motion["step"]
    body_offset = frame["body_offset"]
    planned_rotation = body_rotation = frame["body_rotation"]
    geometry = {}
    for name, leg in frame["legs"].items():
        geometric, limited = [], []
        for joint, raw in zip(JOINT_NAMES, leg["raw_angles"]):
            spec = cfg.LEGS[name][joint]
            inverted = spec[cfg.INVERTED]
            # Symulator: bez trimu, z tym samym zakresem ruchu co na robocie.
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
    ground, rest = frame["z_height"], None
    if held or min(pose_point(point, body_offset, *planned_rotation[:2])[2]
           for point in underside(geometry).values()) < ground - 1e-6:
        rest = resting_on(geometry, data.get("contacts"))
        body_rotation = frame["body_rotation"] = (rest["roll"], rest["pitch"], 0.0)
    for name, leg in frame["legs"].items():
        leg["points"] = joint_points(name, geometry[name], body_offset, body_rotation)
        leg["target_world"] = (leg["points"][3] if held else
                               world_point(name, leg["target"], body_offset, body_rotation))
    size = body_size()
    center = body_center()
    frame["foot_height"] = cfg.FOOT_HEIGHT
    frame["body"] = {
        "center": pose_point(body_box_center(), body_offset, *body_rotation[:2]),
        "size": size,
        "nose": pose_point((center[0] + (size[0] - 30) / 2 + 15, center[1], center[2]),
                           body_offset, *body_rotation[:2]),
    }
    frame["origins"] = {name: world_point(name, (0, 0, 0), body_offset, body_rotation)
                        for name in cfg.LEGS}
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
        frame["sample_phase"], gait=frame["gait"], moving=motion["moving"],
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
