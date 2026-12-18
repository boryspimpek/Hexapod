"""Opisy IK na zrzutach z Fusion 360: widok z przodu i z tyłu (nogi prostopadle do korpusu).

Użycie: python diagrams/draw_views.py front diagrams/raw/front.png media/front_view_3.png
        python diagrams/draw_views.py rear diagrams/raw/rear.png media/rear_view_1.png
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

VIEW, SRC, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
VIEWS = {
    # lewa noga, prawa noga, (nazwa, tryb), podpis
    "front": (("RF", "arrows"), ("LF", "ik"), "FRONT"),
    "rear": (("LR", "arrows"), ("RR", "arrows"), "REAR"),
}
LEFT, RIGHT, TITLE = VIEWS[VIEW]

# --- geometria z Fusion (mm, płaszczyzna nogi: r na zewnątrz, z w górę, 0 = oś coxa) ---
L_TIBIA = 121.25
F = (40.0, 0.0)
K = (97.16, 55.97)
P = (141.35, -65.74)                       # spód gumowej stopy (najniższy punkt w modelu)
T = (P[0], K[1] - math.sqrt(L_TIBIA**2 - (P[0] - K[0])**2))  # koniec tibii nad stopą

# --- rzutowanie (obraz 2x viewportu, kamera ortogonalna, szerokość kadru 700 mm) ---
S = 2 * 1920 / 700.0                       # px na mm
CX, CY = 1920.0, 892.0                     # środek obrazu = cel kamery (y = 20 mm)
C_OFF, H = 68.95, 6.5                      # oś coxa od środka, wysokość osi femura nad celem


def projector(sign):
    def proj(p):
        return CX + sign * S * (C_OFF + p[0]), CY - S * (H + p[1])
    return proj


# --- obraz na ciemnym tle ---
BG = (48, 48, 48)
img = np.asarray(Image.open(SRC).convert("RGBA")).astype(np.float64)
alpha = img[..., 3:4] / 255.0
rgb = (img[..., :3] * alpha + np.array(BG) * (1 - alpha)).astype(np.uint8)

X0, Y0, X1, Y1 = 300, 270, 3540, 1370      # kadr we współrzędnych zrzutu
PAD = 400                                  # zapas tła wokół zrzutu na opisy
canvas = np.empty((rgb.shape[0] + 2 * PAD, rgb.shape[1] + 2 * PAD, 3), np.uint8)
canvas[:] = BG
canvas[PAD:-PAD, PAD:-PAD] = rgb
crop = canvas[Y0 + PAD:Y1 + PAD, X0 + PAD:X1 + PAD]
W, Hh = X1 - X0, Y1 - Y0

KSCALE = 0.55                              # skala wyjściowa
DPI = 100 * KSCALE
fig = plt.figure(figsize=(W / 100, Hh / 100), dpi=DPI)
ax = fig.add_axes([0, 0, 1, 1])
ax.imshow(crop, extent=(X0, X1, Y1, Y0), interpolation="lanczos")
ax.set_xlim(X0, X1)
ax.set_ylim(Y1, Y0)
ax.axis("off")


def pt(px):
    """Grubość w pikselach obrazu wynikowego -> punkty."""
    return px * 72 / DPI


def o(px):
    """Odległość w pikselach obrazu wynikowego -> piksele zrzutu."""
    return px / KSCALE


WHITE, BLUE, CYAN, YELLOW, DARK = "#ffffff", "#2f6bff", "#22d3ee", "#ffd60a", "#1c1c1c"
OUTLINE = [pe.withStroke(linewidth=pt(6), foreground=DARK)]


def text(xy, s, color=WHITE, size=28, rot=0, ha="center", va="center", bold=False):
    ax.text(xy[0], xy[1], s, color=color, fontsize=pt(size), rotation=rot, ha=ha, va=va,
            rotation_mode="anchor", fontweight="bold" if bold else "normal",
            path_effects=OUTLINE, zorder=10)


def line(a, b, color, w, z=4):
    ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=pt(w), solid_capstyle="round", zorder=z)


def arrow(a, b, color, w, head=20, both=False, z=6):
    style = f"{'<|' if both else ''}-|>,head_length={pt(head)},head_width={pt(head) * 0.45}"
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, color=color, lw=pt(w), shrinkA=0,
                                 shrinkB=0, mutation_scale=1, zorder=z, joinstyle="miter"))


def dot(xy, r=11):
    ax.add_patch(Circle(xy, o(r), facecolor=YELLOW, edgecolor=DARK, lw=pt(2.5), zorder=8))


def ang(a, b):
    """Kierunek a->b w stopniach, matematycznie (CCW, y w górę)."""
    return math.degrees(math.atan2(-(b[1] - a[1]), b[0] - a[0]))


def polar(c, radius, deg):
    return c[0] + radius * math.cos(math.radians(deg)), c[1] - radius * math.sin(math.radians(deg))


def arc(center, radius, a0, a1, color, w=3.5):
    """Krótszy łuk między kierunkami a0 i a1 (stopnie matematyczne); zwraca kierunek środka."""
    lo, hi = sorted((a0, a1))
    if hi - lo > 180:
        lo, hi = hi, lo + 360
    # oś y obrazu jest odwrócona: kąt widoczny a to kąt -a w danych
    ax.add_patch(Arc(center, 2 * radius, 2 * radius, theta1=-hi, theta2=-lo, color=color,
                     lw=pt(w), zorder=7))
    return (lo + hi) / 2


def mid_dir(a0, a1):
    d = (a1 - a0 + 180) % 360 - 180
    return a0 + d / 2


def leg_label(xy, name):
    ax.add_patch(Circle(xy, o(30), facecolor="none", edgecolor=YELLOW, lw=pt(4), zorder=8))
    text(xy, name, size=26, bold=True)


def axes(proj, sign):
    c = proj((0, 0))
    top, bot = proj((0, 82)), proj((0, -72))
    arrow(c, top, WHITE, 2, head=16)
    arrow(c, bot, WHITE, 2, head=16)
    text((c[0] - sign * o(26), top[1] + o(14)), "+z")
    text((c[0] - sign * o(26), bot[1] - o(14)), "−z")
    end = proj((182, 0))
    arrow(c, end, WHITE, 2, head=16)
    text((end[0] - sign * o(8), end[1] + o(24)), "+r")


def segments(proj, sign, mode):
    c, f, k, t = proj((0, 0)), proj(F), proj(K), proj(T)
    for a, b in ((c, f), (f, k), (k, t)):
        line(a, b, BLUE, 9, z=6)
    for xy in (f, k, t):
        dot(xy)
    text(((c[0] + f[0]) / 2, c[1] - o(20)), "coxa")
    rf = ang(f, k) if sign > 0 else ang(k, f)
    if mode == "ik":
        n = polar(((f[0] + k[0]) / 2, (f[1] + k[1]) / 2), o(24), rf + 90)
    else:  # wzdłuż femura idzie strzałka 0° od kolana: napis bliżej stawu, pod linią
        n = polar((f[0] + 0.55 * (k[0] - f[0]), f[1] + 0.55 * (k[1] - f[1])), o(24), rf - 90)
    text(n, "femur", rot=rf)
    rt = ang(t, k) if sign > 0 else ang(k, t)
    w = 0.5 if mode == "ik" else 0.7       # strzałka 90° kolana biegnie blisko tibii
    n = polar((k[0] + w * (t[0] - k[0]), k[1] + w * (t[1] - k[1])), o(26), rt - 90 * sign + 180)
    text(n, "tibia", rot=rt)
    return c, f, k, t


def ik_construction(proj, sign):
    c, f, k, t, p = proj((0, 0)), proj(F), proj(K), proj(T), proj(P)
    corner = proj((F[0], T[1]))
    line(f, corner, CYAN, 3.5, z=5)
    line(corner, t, CYAN, 3.5, z=5)
    line(f, t, CYAN, 3.5, z=5)
    rot = ang(f, t) if sign > 0 else ang(t, f)
    text(polar(((f[0] + t[0]) / 2, (f[1] + t[1]) / 2), o(22), rot + 90), "R", color=CYAN, size=32,
         rot=rot)
    text((corner[0] - sign * o(20), (f[1] + corner[1]) / 2 + o(30)), "z", color=CYAN, size=32)
    text(((corner[0] + t[0]) / 2 + sign * o(40), corner[1] + o(22)), "r′", color=CYAN, size=32)

    # wymiar r pod nogą
    yd = p[1] + o(48)
    line((p[0], p[1] + o(8)), (p[0], yd + o(10)), CYAN, 1.5)
    arrow((c[0], yd), (p[0], yd), CYAN, 2.5, head=18, both=True)
    text(((c[0] + p[0]) / 2, yd + o(20)), "r", color=CYAN, size=32)

    # FOOT_HEIGHT: koniec tibii -> spód stopy
    xf = p[0] + sign * o(55)
    line((t[0] + sign * o(14), t[1]), (xf + sign * o(10), t[1]), CYAN, 1.5)
    line((p[0] + sign * o(14), p[1]), (xf + sign * o(10), p[1]), CYAN, 1.5)
    arrow((xf, t[1] - o(38)), (xf, t[1]), CYAN, 2.5, head=14)
    arrow((xf, p[1] + o(38)), (xf, p[1]), CYAN, 2.5, head=14)
    text((xf + sign * o(12), (t[1] + p[1]) / 2), "FOOT_HEIGHT", color=CYAN, size=22,
         ha="left" if sign > 0 else "right")
    ax.add_patch(Circle(p, o(6), facecolor=CYAN, edgecolor=DARK, lw=pt(2), zorder=8))

    # kąty przy stawie femura (od -z): alfa, beta, theta2
    down, a_R, a_fem = -90.0, ang(f, t), ang(f, k)
    m = arc(f, o(58), down, a_R, CYAN)
    text(polar(f, o(78), m), "α", color=CYAN, size=30)
    m = arc(f, o(98), a_R, a_fem, CYAN)
    text(polar(f, o(118), m), "β", color=CYAN, size=30)
    arc(f, o(136), down, a_fem, CYAN, w=2.5)
    text(polar(f, o(160), -90 + sign * 43), r"$\theta_2$", color=CYAN, size=30)

    # kąt przy kolanie
    m = arc(k, o(62), ang(k, f), ang(k, t), CYAN)
    text(polar(k, o(88), m), r"$\theta_3$", color=CYAN, size=30)


FEMUR_OFFSET, TIBIA_OFFSET = 15.0, -20.0
THETA2 = math.degrees(math.atan2(K[0] - F[0], -(K[1] - F[1])))   # kierunek femura od -z


def from_down(sign, phi):
    """Kierunek odchylony o phi od -z w stronę +r -> stopnie matematyczne na obrazie."""
    return -90.0 + sign * phi


def angle_arrows(proj, sign):
    """Kąt stawu 0/90/180° (jak zwraca IK, przed inwersją i trimem), wspólny dla wszystkich nóg.

    femur: theta2 = kąt + FEMUR_OFFSET (od -z); tibia: kierunek = theta2 + TIBIA_OFFSET - kąt.
    """
    f, k = proj(F), proj(K)
    al = o(120)
    for c in (0, 90, 180):
        deg = from_down(sign, c + FEMUR_OFFSET)
        arrow(f, polar(f, al, deg), WHITE, 5, head=24)
        text(polar(f, al + o(34), deg), f"{c}°", size=26, bold=True)
    for c in (0, 90, 180):
        deg = from_down(sign, THETA2 + TIBIA_OFFSET - c)
        arrow(k, polar(k, al, deg), WHITE, 5, head=24)
        if c == 180:   # nad strzałką, żeby nie mylić z 180° femura
            text(polar(polar(k, al * 0.55, deg), o(26), deg - 90 * sign), f"{c}°", size=26, bold=True)
        else:
            text(polar(k, al + o(34), deg), f"{c}°", size=26, bold=True)


for (name, mode), sign in ((LEFT, -1), (RIGHT, 1)):
    proj = projector(sign)
    axes(proj, sign)
    segments(proj, sign, mode)
    if mode == "ik":
        ik_construction(proj, sign)
    else:
        angle_arrows(proj, sign)
    t = proj(T)
    leg_label((t[0] + sign * o(105), 1040), name)

text((CX, 1290), TITLE, size=30, bold=True)

fig.savefig(OUT, dpi=DPI, facecolor=np.array(BG) / 255)
print("saved", OUT, Image.open(OUT).size)
