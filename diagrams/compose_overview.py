"""Two overview pictures for the top of the README: each Fusion render cropped to the robot
and centred on the dark background, both the same size.

Usage: python diagrams/compose_overview.py
Reads diagrams/raw/overview_front.png and overview_side.png (fusion_capture.py, VIEW = "overview"),
writes media/robot_front.png and media/robot_side.png.
"""
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
SIZE = (1200, 820)
FILL = 0.90  # share of the picture the robot may take
BG = (48, 48, 48, 255)

for name in ("front", "side"):
    render = Image.open(ROOT / "diagrams" / "raw" / f"overview_{name}.png").convert("RGBA")
    ys, xs = np.nonzero(np.asarray(render)[..., 3] > 10)
    robot = render.crop((xs.min(), ys.min(), xs.max() + 1, ys.max() + 1))
    scale = min(SIZE[0] * FILL / robot.width, SIZE[1] * FILL / robot.height)
    robot = robot.resize((round(robot.width * scale), round(robot.height * scale)), Image.LANCZOS)
    picture = Image.new("RGBA", SIZE, BG)
    picture.alpha_composite(robot, ((SIZE[0] - robot.width) // 2, (SIZE[1] - robot.height) // 2))
    out = ROOT / "media" / f"robot_{name}.png"
    picture.convert("RGB").save(out, optimize=True)
    print("saved", out)
