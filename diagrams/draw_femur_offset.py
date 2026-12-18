"""Femur offset: femur podniesiony, odchylony za pion w stronę korpusu.

Podpis 15° to FEMUR_OFFSET z configu. W tej pozie modelu linia femura jest 24.4° za pionem:
rozbieżność jest znana i czeka na sprawdzenie na robocie.

Użycie: python diagrams/draw_femur_offset.py diagrams/raw/femur_up.png media/femur_offset.png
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

# --- geometria z Fusion (mm, płaszczyzna nogi FL) ---
F = (40.06, 0.0)
K = (7.01, 72.85)
T = (K[0] + 121.25, K[1])          # tibia poziomo, koniec l_tibia

# --- rzutowanie: obraz 2x viewportu, cel kamery w (r, z) = (40, 30) ---
S = 2 * 1920 / 400.0


def p(r, z=0.0):
    return 1920 + S * (r - 40), 892 - S * (z - 30)


BG = (48, 48, 48)
img = np.asarray(Image.open(SRC).convert("RGBA")).astype(np.float64)
alpha = img[..., 3:4] / 255.0
rgb = (img[..., :3] * alpha + np.array(BG) * (1 - alpha)).astype(np.uint8)

X0, Y0, X1, Y1 = 1180, 60, 3060, 1590
crop = rgb[Y0:Y1, X0:X1]
W, Hh = X1 - X0, Y1 - Y0
KSCALE = 0.55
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


def line(a, b, color, w, z=4):
    ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=pt(w), solid_capstyle="round", zorder=z)


def arrow(a, b, color, w, head=20, z=6):
    style = f"-|>,head_length={pt(head)},head_width={pt(head) * 0.45}"
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, color=color, lw=pt(w), shrinkA=0,
                                 shrinkB=0, mutation_scale=1, zorder=z, joinstyle="miter"))


def dot(xy, r=11):
    ax.add_patch(Circle(xy, o(r), facecolor=YELLOW, edgecolor=DARK, lw=pt(2.5), zorder=8))


def ang(a, b):
    return math.degrees(math.atan2(-(b[1] - a[1]), b[0] - a[0]))


# osie: +z/-z na osi coxa, +r
c = p(0, 0)
arrow(c, p(0, 105), WHITE, 2, head=16)
arrow(c, p(0, -30), WHITE, 2, head=16)
text((c[0] - o(30), p(0, 105)[1] + o(14)), "+z")
text((c[0] - o(30), p(0, -30)[1] - o(14)), "−z")
arrow(c, p(150, 0), WHITE, 2, head=16)
text((p(150, 0)[0] - o(6), c[1] + o(26)), "+r")

# segmenty
f, k, t = p(*F), p(*K), p(*T)
for a, b in ((c, f), (f, k), (k, t)):
    line(a, b, BLUE, 9, z=6)
for xy in (f, k, t):
    dot(xy)
text(((c[0] + f[0]) / 2, c[1] + o(28)), "coxa")
rf = ang(k, f)
mid = ((f[0] + k[0]) / 2, (f[1] + k[1]) / 2)
text((mid[0] + o(30) * math.cos(math.radians(rf - 90)), mid[1] - o(30) * math.sin(math.radians(rf - 90))),
     "femur", rot=rf)
text(((k[0] + t[0]) / 2, k[1] + o(28)), "tibia")

# pion przez oś femura i odchylenie femura
top = p(F[0], 100)
ax.plot([p(F[0], -25)[0], top[0]], [p(F[0], -25)[1], top[1]], color=WHITE, lw=pt(3),
        ls=(0, (5, 3)), zorder=7)
text((top[0] + o(10), top[1] + o(4)), "vertical", size=24, ha="left")
a_fem = ang(f, k)
radius = o(170)
ax.add_patch(Arc(f, 2 * radius, 2 * radius, theta1=-a_fem, theta2=-90, color=CYAN, lw=pt(3.5),
                 zorder=7))
m = math.radians((90 + a_fem) / 2)
text((f[0] + (radius + o(30)) * math.cos(m), f[1] - (radius + o(30)) * math.sin(m)), "15°",
     color=CYAN, size=30)

text((X0 + o(20), Y1 - o(18)),
     "Femur raised: it leans 15° past vertical toward the body (FEMUR_OFFSET = 15°).",
     size=22, ha="left", va="bottom")

fig.savefig(OUT, dpi=DPI, facecolor=np.array(BG) / 255)
print("saved", OUT, Image.open(OUT).size)
