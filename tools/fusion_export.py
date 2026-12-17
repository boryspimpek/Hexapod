"""Export the robot from Fusion 360 for the 3D view: writes simulator/model/robot.json.

Runs inside Fusion with the robot design open (Utilities > Scripts and Add-Ins, or through
the Fusion MCP server). It only reads the design. Only the right front leg is exported; the
simulator mirrors it for the others.

Every moving part is written in its own axes [mm]:
- body: x forward, y left, z up, from the middle between the coxa axes, at the height of
  the femur axis (like the body axes in robot/config.py),
- coxa, femur, tibia: x from its joint to the next one, y up (outward on a hanging tibia),
  z along the axis of the femur and tibia joints.
"""
import json
import math
from pathlib import Path

import adsk.core
import adsk.fusion

OUTPUT = Path(__file__).resolve().parents[1] / "simulator" / "model" / "robot.json"
BODY, LEG = "BASE:1", "FR:1"  # top level components; in the design front = -Z, right = +X, up = +Y
UNIT = 0.05  # mm, whole numbers in the file

# Measured on the cylinders of the joints, in the design [mm].
MIDDLE = (0.0, 26.5, 0.05)
COXA_AXIS = (68.9503, 26.5, -89.0831)
# From the coxa axis in the plane of the leg: (outward, up). The last one is the middle of the
# lower end of the printed tibia, the point that l_tibia in robot/config.py leads to.
JOINTS = {"coxa": (0.0, 0.0), "femur": (40.0, 0.0), "tibia": (97.158, 55.973), "end": (139.238, -57.744)}
S = math.sqrt(0.5)

# Colors of the metal and plastic materials, which have no plain color in the design.
MATERIALS = {"Steel - Satin": "#a8abae", "Beetle graphite": "#4b4f53", "Beetle recessed panels": "#393c40"}
BOARD, CHIP = "#27406e", "#2b2d30"


def to_body(x, y, z):
    return MIDDLE[2] - z, MIDDLE[0] - x, y - MIDDLE[1]


def to_link(name, following):
    (h0, v0), (h1, v1) = JOINTS[name], JOINTS[following]
    length = math.hypot(h1 - h0, v1 - v0)
    c, s = (h1 - h0) / length, (v1 - v0) / length

    def convert(x, y, z):
        x, y, z = x - COXA_AXIS[0], y - COXA_AXIS[1], z - COXA_AXIS[2]
        h, v, side = (x - z) * S - h0, y - v0, (x + z) * S
        return c * h + s * v, c * v - s * h, side
    return convert


def color_of(appearance):
    if appearance is None:
        return "#a8abae"
    if appearance.name in MATERIALS:
        return MATERIALS[appearance.name]
    for item in appearance.appearanceProperties:
        if item.objectType == "adsk::core::ColorProperty" and item.value:
            return "#%02x%02x%02x" % (item.value.red, item.value.green, item.value.blue)
    return "#a8abae"


def outline(points):
    """Convex outline [x, y] of points seen from above (Andrew's algorithm)."""
    points = sorted({(round(x, 1), round(y, 1)) for x, y, _ in points})

    def half(points):
        line = []
        for p in points:
            while len(line) > 1 and ((line[-1][0] - line[-2][0]) * (p[1] - line[-2][1])
                                     - (line[-1][1] - line[-2][1]) * (p[0] - line[-2][0])) <= 0:
                line.pop()
            line.append(p)
        return line[:-1]
    return half(points) + half(points[::-1])


class Part:
    """Triangles of one moving part, grouped by color."""

    def __init__(self, convert):
        self.convert, self.groups = convert, {}

    def add(self, points, triangles, color, servo=False):
        group = self.groups.setdefault((color, servo), {"points": [], "triangles": []})
        first = len(group["points"]) // 3
        for point in points:
            group["points"] += [round(v / UNIT) for v in self.convert(*point)]
        group["triangles"] += [first + i for i in triangles]

    def add_mesh(self, item, color, servo=False, tolerance=0.1, turn=20):
        calculator = item.meshManager.createMeshCalculator()
        calculator.surfaceTolerance = tolerance / 10  # cm
        calculator.maxNormalDeviation = turn  # in degrees, although the documentation says radians
        mesh = calculator.calculate()
        c = mesh.nodeCoordinatesAsFloat
        self.add([(c[i] * 10, c[i + 1] * 10, c[i + 2] * 10) for i in range(0, len(c), 3)],
                 list(mesh.nodeIndices), color, servo)

    def add_box(self, body, color, servo=False):
        """The smallest box around a body, in place of small details (chips, labels)."""
        box = body.orientedMinimumBoundingBox
        axes = [(box.lengthDirection, box.length), (box.widthDirection, box.width), (box.heightDirection, box.height)]
        center = (box.centerPoint.x, box.centerPoint.y, box.centerPoint.z)
        for k in range(3):  # every side has its own corners, so it is shaded flat
            (u, a), (v, b), (w, d) = axes[k], axes[(k + 1) % 3], axes[(k + 2) % 3]
            for sign in (1, -1):
                corners = [[10 * (center[i] + sign * d / 2 * (w.x, w.y, w.z)[i] + p * a / 2 * (u.x, u.y, u.z)[i]
                                  + sign * q * b / 2 * (v.x, v.y, v.z)[i]) for i in range(3)]
                           for p, q in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                self.add(corners, [0, 1, 2, 0, 2, 3], color, servo)

    def add_body(self, body):
        appearances = {face.appearance.name if face.appearance else "" for face in body.faces}
        if len(appearances) == 1:
            self.add_mesh(body, color_of(body.faces.item(0).appearance))
        else:  # painted faces
            for face in body.faces:
                self.add_mesh(face, color_of(face.appearance))

    def add_servo(self, servo):
        """The ends of the case without the small details (most of the triangles of the robot),
        the middle with its engraved labels as a box."""
        for body in servo.bRepBodies:
            if body.name in ("Body1", "Body10"):
                for face in body.faces:
                    if face.area * 100 > 10:  # mm2
                        self.add_mesh(face, "#1f2123", True, turn=45)
            elif body.name == "Body9":
                self.add_box(body, "#a89e8e", True)

    def result(self):
        return [{"color": color, "servo": servo, **group} for (color, servo), group in self.groups.items()]


def run(_context):
    design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    parts = {"body": Part(to_body), "coxa": Part(to_link("coxa", "femur")),
             "femur": Part(to_link("femur", "tibia")), "tibia": Part(to_link("tibia", "end"))}
    shell = []
    for occurrence in design.rootComponent.allOccurrences:
        path = occurrence.fullPathName.split("+")
        if path[0] == BODY:
            part = parts["body"]
        elif path[0] == LEG and len(path) > 1:
            part = parts[path[1].split(":")[0].lower()]
        elif path[0].startswith("Electronics"):  # under the open cover: boards and bigger chips
            for body in occurrence.bRepBodies:
                box = body.orientedMinimumBoundingBox
                sizes = sorted(v * 10 for v in (box.length, box.width, box.height))
                if sizes[1] > 5 and sizes[0] > 1:
                    parts["body"].add_box(body, BOARD if sizes[1] > 20 else CHIP, True)
            continue
        else:
            continue
        if path[-1].startswith("DS3218MG"):
            part.add_servo(occurrence)
        elif not path[-1].startswith("Servo Arm"):  # hidden in the femur
            for body in occurrence.bRepBodies:
                if body.isVisible:
                    part.add_body(body)
                    if path[-1].startswith("Lower shell"):
                        shell += [to_body(*(10 * v for v in vertex.geometry.asArray())) for vertex in body.vertices]
    model = {"unit": UNIT, "outline": outline(shell), **{name: part.result() for name, part in parts.items()}}
    OUTPUT.parent.mkdir(exist_ok=True)
    OUTPUT.write_text(json.dumps(model, separators=(",", ":")), encoding="utf-8", newline="\n")
    for name, part in parts.items():
        print(name, {color: len(g["triangles"]) // 3 for (color, _), g in part.groups.items()})
    print(f"{OUTPUT}: {OUTPUT.stat().st_size / 1024:.0f} KB")
