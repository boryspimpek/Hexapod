"""Screenshots of the robot from Fusion 360 for the README pictures: writes diagrams/raw/*.png.

Runs inside Fusion with the robot design open (Utilities > Scripts and Add-Ins, or through
the Fusion MCP server; there set OUTPUT to an absolute path, because a pasted script has no
__file__). Put the legs in the pose the view needs, set VIEW and run. Only the camera is
changed; construction axes are hidden for the screenshot and shown again.

VIEW         pose of the legs                               files            next step
front_rear   all legs straight out to the side              front, rear      draw_views.py
top          legs along their 45° mounts, Normal stance     top              draw_top.py
straight     FL straight: femur and tibia on one line       straight         draw_tibia_offset.py
femur_up     FL femur raised past vertical, tibia level     femur_up         draw_femur_offset.py
overview     standing                                       overview_front,  compose_overview.py
                                                            overview_side

The draw_*.py scripts place their labels by pixel, so the viewport must be 1920 x 892 px,
as when the pictures were made (the screenshots are 2x or 3x that).
"""
import math
from pathlib import Path

import adsk.core
import adsk.fusion

VIEW = "front_rear"
OUTPUT = Path(__file__).resolve().parent / "raw"
VIEWPORT = (1920, 892)

# Design axes [cm]: front = -Z, right = +X, up = +Y.
FL_COXA = (-6.895, 2.65, -8.9)  # FL coxa axis at the height of the femur axis
H = math.sqrt(0.5)
FL_OUT = (-H, 0.0, -H)  # outward in the FL leg plane
FL_NORMAL = (-H, 0.0, H)  # camera direction for the FL leg plane (along the femur axis)


def fl_point(r, z):
    """Point in the FL leg plane [mm: r outward from the coxa axis, z up] -> design [cm]."""
    return (FL_COXA[0] + FL_OUT[0] * r / 10, FL_COXA[1] + z / 10, FL_COXA[2] + FL_OUT[2] * r / 10)


def camera(vp, target, eye, up, extents=None, perspective_angle=None):
    """Orthographic camera with extents [cm], or perspective with perspective_angle [rad].

    Set twice: coming from a perspective camera, Fusion ignores the extents of the first one.
    """
    for _ in range(2):
        cam = vp.camera
        cam.cameraType = (adsk.core.CameraTypes.OrthographicCameraType if extents else
                          adsk.core.CameraTypes.PerspectiveCameraType)
        cam.isSmoothTransition = False
        cam.target = adsk.core.Point3D.create(*target)
        cam.eye = adsk.core.Point3D.create(*eye)
        cam.upVector = adsk.core.Vector3D.create(*up)
        if extents:
            cam.setExtents(*extents)
        else:
            cam.perspectiveAngle = perspective_angle
        vp.camera = cam
        vp.refresh()
        adsk.doEvents()


def save(vp, name, scale):
    OUTPUT.mkdir(exist_ok=True)
    path = OUTPUT / f"{name}.png"
    options = adsk.core.SaveImageFileOptions.create(str(path))
    options.width = vp.width * scale
    options.height = vp.height * scale
    options.isBackgroundTransparent = True
    options.isAntiAliased = True
    if not vp.saveAsImageFileWithOptions(options):
        raise RuntimeError(f"could not save {path}")
    print("saved", path)


def leg_plane(vp, name, target_rz, extents):
    target = fl_point(*target_rz)
    eye = tuple(t - n * 150.0 for t, n in zip(target, FL_NORMAL))
    camera(vp, target, eye, (0, 1, 0), extents)
    save(vp, name, 2)


def capture(vp):
    if VIEW == "front_rear":
        for name, toward in (("front", 1.0), ("rear", -1.0)):
            camera(vp, (0, 2.0, 0), (0, 2.0, -150.0 * toward), (0, 1, 0), (70.0, 32.0))
            save(vp, name, 2)
    elif VIEW == "top":
        camera(vp, (0, 0, 0), (0, 150.0, 0), (0, 0, -1), (125.0, 56.0))
        save(vp, "top", 3)
    elif VIEW == "straight":
        leg_plane(vp, "straight", (110, 0), (45.0, 15.0))
    elif VIEW == "femur_up":
        leg_plane(vp, "femur_up", (40, 30), (40.0, 15.0))
    elif VIEW == "overview":
        # Azimuth from the front toward the left side, elevation, both in degrees.
        shots = (("warmup", 0, 20), ("overview_front", 15, 30), ("overview_side", 70, 18))
        for name, azimuth, elevation in shots:
            a, e = math.radians(azimuth), math.radians(elevation)
            d = (-math.sin(a) * math.cos(e), math.sin(e), -math.cos(a) * math.cos(e))
            target = (0, 1.5, 0)
            eye = tuple(t + 95.0 * c for t, c in zip(target, d))
            camera(vp, target, eye, (0, 1, 0), perspective_angle=0.5)
            if name != "warmup":  # the first render after switching to perspective comes out empty
                save(vp, name, 2)
    else:
        raise ValueError(f"unknown VIEW {VIEW!r}")


def run(_context):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    vp = app.activeViewport
    if (vp.width, vp.height) != VIEWPORT:
        print(f"warning: viewport is {vp.width} x {vp.height}, the draw scripts expect "
              f"{VIEWPORT[0]} x {VIEWPORT[1]}")
    root = design.rootComponent
    hidden = []
    try:
        for component in [root] + [o.component for o in root.allOccurrences]:
            for i in range(component.constructionAxes.count):
                axis = component.constructionAxes.item(i)
                if axis.isLightBulbOn:
                    axis.isLightBulbOn = False
                    hidden.append(axis)
        capture(vp)
    finally:
        for axis in hidden:
            axis.isLightBulbOn = True
