"""Widok z góry: kąt coxa (theta1), x, y, r, r' i kierunki kąta stawu coxa dla każdej nogi.

Użycie: python diagrams/draw_top.py diagrams/raw/top.png media/top_view_1.png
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

# --- geometria (mm) ---
ORIGINS = {"lf": (89, 69), "rf": (89, -69), "lr": (-89, 69), "rr": (-89, -69)}   # robot: x przód, y lewo
MOUNT = {"lf": 45.0, "rf": 45.0, "lr": -45.0, "rr": -45.0}
SIDE = {"lf": 1, "lr": 1, "rf": -1, "rr": -1}
RHO_F, RHO_K, RHO_T = 40.0, 97.16, 141.35   # odległości od osi coxa w rzucie z góry
COXA_ZERO = 90.0

# --- rzutowanie: obraz 3x viewportu, przód robota u góry ---
S = 3 * 1920 / 1250.0                       # px na mm
CX, CY = 2880.0, 1338.0


def scr(robot_xy):
    x, y = robot_xy
    return CX - S * y, CY - S * x


def leg_point(leg, x, y):
    """Punkt (x przód, y na zewnątrz) w układzie nogi -> piksele."""
    ox, oy = ORIGINS[leg]
    return scr((ox + x, oy + SIDE[leg] * y))


def radial(leg, rho, theta1):
    t = math.radians(theta1)
    return leg_point(leg, rho * math.sin(t), rho * math.cos(t))


def screen_dir(leg, theta1):
    """theta1 (od +Y w stronę +X) -> kierunek na obrazie w stopniach matematycznych."""
    return theta1 if SIDE[leg] < 0 else 180.0 - theta1


# --- obraz: usunięcie żółtych osi konstrukcyjnych (poza korpusem z żółtymi złączami) ---
BG = (48, 48, 48)
img = np.asarray(Image.open(SRC).convert("RGBA")).astype(np.int32)
r_, g_, b_, a_ = img[..., 0], img[..., 1], img[..., 2], img[..., 3]
mask = (r_ > 170) & (g_ > 170) & (b_ < 110) & (a_ > 20) & (np.abs(r_ - g_) < 50)
mask[950:1730, 2650:3110] = False
mask = mask | np.roll(mask, 1, 0) | np.roll(mask, -1, 0) | np.roll(mask, 1, 1) | np.roll(mask, -1, 1)
fill = img.copy()
todo = mask.copy()
for k in range(1, 14):
    for sh in (k, -k):
        src = np.roll(img, sh, 0)
        ok = todo & ~np.roll(mask, sh, 0)
        fill[ok] = src[ok]
        todo &= ~ok
img = fill
alpha = img[..., 3:4] / 255.0
rgb = (img[..., :3] * alpha + np.array(BG) * (1 - alpha)).astype(np.uint8)

PAD = 400
canvas = np.empty((rgb.shape[0] + 2 * PAD, rgb.shape[1] + 2 * PAD, 3), np.uint8)
canvas[:] = BG
canvas[PAD:-PAD, PAD:-PAD] = rgb
X0, Y0, X1, Y1 = 1580, 110, 4180, 2560
crop = canvas[Y0 + PAD:Y1 + PAD, X0 + PAD:X1 + PAD]
W, Hh = X1 - X0, Y1 - Y0

KSCALE = 0.42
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


def arrow(a, b, color, w, head=20, both=False, z=6):
    style = f"{'<|' if both else ''}-|>,head_length={pt(head)},head_width={pt(head) * 0.45}"
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, color=color, lw=pt(w), shrinkA=0,
                                 shrinkB=0, mutation_scale=1, zorder=z, joinstyle="miter"))


def dot(xy, r=10):
    ax.add_patch(Circle(xy, o(r), facecolor=YELLOW, edgecolor=DARK, lw=pt(2.5), zorder=8))


def polar(c, radius, deg):
    return c[0] + radius * math.cos(math.radians(deg)), c[1] - radius * math.sin(math.radians(deg))


def arc(center, radius, a0, a1, color, w=3.5):
    lo, hi = sorted((a0, a1))
    if hi - lo > 180:
        lo, hi = hi, lo + 360
    ax.add_patch(Arc(center, 2 * radius, 2 * radius, theta1=-hi, theta2=-lo, color=color,
                     lw=pt(w), zorder=7))
    return (lo + hi) / 2


def leg_label(xy, name):
    ax.add_patch(Circle(xy, o(28), facecolor="none", edgecolor=YELLOW, lw=pt(4), zorder=8))
    text(xy, name, size=24, bold=True)


# ======================= wszystkie nogi: segmenty i kąt stawu coxa =======================
for leg in ORIGINS:
    th = MOUNT[leg]                         # w modelu noga stoi wzdłuż mocowania (kąt stawu 90°)
    c = leg_point(leg, 0, 0)
    f, k, t = (radial(leg, rho, th) for rho in (RHO_F, RHO_K, RHO_T))
    for a, b in ((c, f), (f, k), (k, t)):
        line(a, b, BLUE, 9, z=6)
    for xy in (f, k, t):
        dot(xy)
    # kąt stawu coxa: theta1 = kąt - COXA_ZERO + mocowanie
    for ang in (0, 90, 180):
        d = screen_dir(leg, ang - COXA_ZERO + MOUNT[leg])
        arrow(c, polar(c, o(105), d), WHITE, 5, head=22)
        if ang == 90:   # strzałka leży wzdłuż nogi: napis z boku
            side90 = d + 90 if leg == "rf" else d - 90    # RF: po drugiej stronie niż theta1
            text(polar(polar(c, o(88), d), o(30), side90), f"{ang}°", size=24, bold=True)
        else:
            text(polar(c, o(105) + o(30), d), f"{ang}°", size=24, bold=True)
    ax.add_patch(Circle(c, o(6), facecolor=WHITE, edgecolor=DARK, lw=pt(2), zorder=8))
    d = screen_dir(leg, th)
    leg_label(polar(t, o(62), d + (40 if SIDE[leg] * MOUNT[leg] < 0 else -40)), leg.upper())

# ======================= RF: konstrukcja theta1, x, y, r, r' =======================
leg = "rf"
th = MOUNT[leg]
c = leg_point(leg, 0, 0)
f, t = radial(leg, RHO_F, th), radial(leg, RHO_T, th)
fx, fy = RHO_T * math.sin(math.radians(th)), RHO_T * math.cos(math.radians(th))

# osie nogi: +X (przód), -X, +Y (na zewnątrz)
arrow(c, leg_point(leg, 150, 0), WHITE, 2, head=16)
arrow(c, leg_point(leg, -95, 0), WHITE, 2, head=16)
arrow(c, leg_point(leg, 0, 185), WHITE, 2, head=16)
text(polar(leg_point(leg, 150, 0), o(22), 90), "+X")
text(polar(leg_point(leg, -95, 0), o(22), -90), "−X")
text(polar(leg_point(leg, 0, 185), o(26), 0), "+Y")

# x i y stopy
corner = leg_point(leg, 0, fy)
line(t, corner, CYAN, 3, z=5)
text(((t[0] + corner[0]) / 2 + o(18), (t[1] + corner[1]) / 2), "x", color=CYAN, size=30, ha="left")
line(c, corner, CYAN, 4, z=5)
line((corner[0], corner[1] - o(10)), (corner[0], corner[1] + o(10)), CYAN, 3, z=5)
text((corner[0] - o(40), corner[1] + o(24)), "y", color=CYAN, size=30)

# theta1 od +Y do nogi
d_leg = screen_dir(leg, th)
m = arc(c, o(62), 0.0, d_leg, CYAN)
text(polar(c, o(86), m - 4), r"$\theta_1$", color=CYAN, size=30)

# r i r' równolegle do nogi, po lewej-górnej stronie
side = d_leg + 90
for start, off, lab in ((c, o(64), "r"), (f, o(100), "r′")):
    a, b = polar(start, off, side), polar(t, off, side)
    line(polar(start, o(8), side), polar(start, off + o(10), side), CYAN, 1.5)
    line(polar(t, o(14), side), polar(t, off + o(10), side), CYAN, 1.5)
    arrow(a, b, CYAN, 2.5, head=16, both=True)
    text(polar(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), o(22), side), lab, color=CYAN, size=30)

text((CX, CY - S * 205), "FRONT", size=28, bold=True)
text((CX, CY + S * 205), "REAR", size=28, bold=True)

fig.savefig(OUT, dpi=DPI, facecolor=np.array(BG) / 255)
print("saved", OUT, Image.open(OUT).size)
