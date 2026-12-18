"""Tibia offset: noga wyprostowana, serwo tibii obrócone o 20° względem linii nogi.

Użycie: python diagrams/draw_tibia_offset.py diagrams/raw/straight.png media/tibia_offset.png
"""
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe
from matplotlib.patches import Arc, Circle, FancyArrowPatch
import numpy as np
from PIL import Image

SRC, OUT = sys.argv[1], sys.argv[2]

# --- geometria z Fusion (mm, płaszczyzna nogi FL; noga wyprostowana) ---
F, K = 40.0, 120.05                # osie femura i kolana na linii nogi
T = K + 121.25                     # koniec tibii (l_tibia)
TIP = 249.7                        # koniec gumowej stopy na linii nogi
SERVO = 20.0                       # oś długa serwa tibii względem linii nogi

# --- rzutowanie: obraz 2x viewportu, cel kamery w r = 110 mm na linii nogi ---
S = 2 * 1920 / 450.0
CX0, CY = 980.0, 892.0             # piksel osi coxa (r = 0, z = 0)


def p(r, z=0.0):
    return CX0 + S * r, CY - S * z


BG = (48, 48, 48)
img = np.asarray(Image.open(SRC).convert("RGBA")).astype(np.float64)
alpha = img[..., 3:4] / 255.0
rgb = (img[..., :3] * alpha + np.array(BG) * (1 - alpha)).astype(np.uint8)

X0, Y0, X1, Y1 = 620, 400, 3460, 1470
crop = rgb[Y0:Y1, X0:X1]
W, Hh = X1 - X0, Y1 - Y0
KSCALE = 0.5
DPI = 100 * KSCALE
fig = plt.figure(figsize=(W / 100, Hh / 100), dpi=DPI)
ax = fig.add_axes([0, 0, 1, 1])
ax.imshow(crop, extent=(X0, X1, Y1, Y0), interpolation="lanczos")
ax.set_xlim(X0, X1)
ax.set_ylim(Y1, Y0)
ax.axis("off")


def pt(px):
    return px * 72 / DPI


def o(px):
    return px / KSCALE


WHITE, BLUE, CYAN, YELLOW, DARK = "#ffffff", "#2f6bff", "#22d3ee", "#ffd60a", "#1c1c1c"
OUTLINE = [pe.withStroke(linewidth=pt(6), foreground=DARK)]


def text(xy, s, color=WHITE, size=26, rot=0, ha="center", va="center", bold=False):
    ax.text(xy[0], xy[1], s, color=color, fontsize=pt(size), rotation=rot, ha=ha, va=va,
            rotation_mode="anchor", fontweight="bold" if bold else "normal",
            path_effects=OUTLINE, zorder=10)


def line(a, b, color, w, z=4, ls="-"):
    ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=pt(w), ls=ls, solid_capstyle="round",
            zorder=z)


def arrow(a, b, color, w, head=20, z=6):
    style = f"-|>,head_length={pt(head)},head_width={pt(head) * 0.45}"
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, color=color, lw=pt(w), shrinkA=0,
                                 shrinkB=0, mutation_scale=1, zorder=z, joinstyle="miter"))


def dot(xy, r=11, color=YELLOW):
    ax.add_patch(Circle(xy, o(r), facecolor=color, edgecolor=DARK, lw=pt(2.5), zorder=8))


# osie: +z/-z na osi coxa, +r wzdłuż linii nogi
c = p(0)
arrow(c, p(0, 50), WHITE, 2, head=16)
arrow(c, p(0, -46), WHITE, 2, head=16)
text((c[0] - o(30), p(0, 50)[1] + o(14)), "+z")
text((c[0] - o(30), p(0, -46)[1] - o(14)), "−z")
arrow(c, p(285), WHITE, 2, head=16)
text((p(285)[0] - o(6), c[1] + o(26)), "+r")

# segmenty
for a, b, name in ((0, F, "coxa"), (F, K, "femur"), (K, T, "tibia")):
    line(p(a), p(b), BLUE, 9, z=6)
    text(((p(a)[0] + p(b)[0]) / 2, c[1] + o(28)), name)
for r in (F, K, T):
    dot(p(r))
dot(p(TIP), r=7, color=CYAN)
text((p(TIP)[0] + o(12), c[1] - o(26)), "foot tip", color=CYAN, size=24, ha="left")

# oś długa serwa tibii i kąt do linii nogi
k = p(K)
d = math.radians(SERVO)
a, b = p(K - 45 * math.cos(d), -45 * math.sin(d)), p(K + 95 * math.cos(d), 95 * math.sin(d))
ax.plot([a[0], b[0]], [a[1], b[1]], color=WHITE, lw=pt(3), ls=(0, (5, 3)), zorder=7)
text((b[0] + o(10), b[1] - o(4)), "tibia servo", size=24, ha="left")
radius = o(150)
ax.add_patch(Arc(k, 2 * radius, 2 * radius, theta1=-SERVO, theta2=0, color=CYAN, lw=pt(3.5),
                 zorder=7))
m = math.radians(SERVO / 2)
text((k[0] + (radius + o(36)) * math.cos(m), k[1] - (radius + o(36)) * math.sin(m)), "20°",
     color=CYAN, size=30)

text((X0 + o(20), Y1 - o(18)),
     "Leg straight: the Tibia servo is turned 20° to the leg line (TIBIA_OFFSET = −20°), "
     "so the foot tip lies on the line.", size=22, ha="left", va="bottom")

fig.savefig(OUT, dpi=DPI, facecolor=np.array(BG) / 255)
print("saved", OUT, Image.open(OUT).size)
