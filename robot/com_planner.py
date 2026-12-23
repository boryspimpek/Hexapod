"""Planer przesunięcia środka ciężkości (CoM) podczas chodu.

Czysta geometria w osiach robota (X przód, Y lewo), bez dynamiki. Trajektorie
stóp są znaną funkcją fazy, więc dla każdego okna unoszenia nóg (gait.swing_windows)
liczymy, gdzie CoM może stać:

* 3+ stopy podparcia (crawl): część wspólna wielokątów podparcia z początku,
  środka i końca okna (stopy przesuwają się względem korpusu), zwężona
  o COM_MARGIN. Gdy tyle miejsca nie ma, bierzemy największy możliwy margines.
  Korpus stoi w celu okna przez całe okno.
* 2 stopy (trot): odcinek podparcia; CoM podąża za nim przez całe okno.

Między oknami, gdy wszystkie nogi stoją na ziemi, korpus przechodzi do celu
następnego okna profilem minimum-jerk. Cel to rzut na obszar okna punktu
|b_i - b_poprz|^2 + CENTER_PULL * |b_i|^2 -> min, czyli możliwie blisko
poprzedniego celu i środka; przekątne symetrycznego robota przecinają się
w środku, więc w trocie cel wypada w środku.
"""
import math

from . import config as cfg
from .gait import swing_windows
from .stability import convex_hull

SAMPLES = (0.0, 0.5, 1.0)  # chwile okna, w których sprawdzamy podparcie
PLAN_PASSES = 3            # obiegi cyklu, aż cele staną się okresowe
BISECTION_STEPS = 16


def _halfplanes(polygon, margin):
    """Wielokąt CCW -> półpłaszczyzny n·p >= c przesunięte do środka o margin."""
    planes = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length > 1e-9:
            nx, ny = -dy / length, dx / length
            planes.append((nx, ny, nx * a[0] + ny * a[1] + margin))
    return planes


def _clip(polygon, plane):
    nx, ny, c = plane
    result = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        da, db = nx * a[0] + ny * a[1] - c, nx * b[0] + ny * b[1] - c
        if da >= 0:
            result.append(a)
        if (da >= 0) != (db >= 0):
            t = da / (da - db)
            result.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return result


def _area(polygon):
    return 0.5 * sum(a[0] * b[1] - a[1] * b[0]
                     for a, b in zip(polygon, polygon[1:] + polygon[:1]))


def _intersection(polygons, margin):
    region = polygons[len(polygons) // 2]
    for polygon in polygons:
        for plane in _halfplanes(polygon, margin):
            region = _clip(region, plane)
            if len(region) < 3:
                return None
    return region if _area(region) > 1e-6 else None


def feasible_region(polygons, margin):
    """Część wspólna wielokątów (CCW) zwężona o margin [mm].

    Gdy jest pusta, zwraca obszar z największym osiągalnym marginesem
    (bisekcja). Gdy wielokąty w ogóle się nie przecinają, planuje dla
    środkowego. Zwraca (obszar, osiągnięty margines).
    """
    region = _intersection(polygons, margin)
    if region:
        return region, margin
    best = _intersection(polygons, 0.0)
    if best is None:
        if len(polygons) == 1:
            return polygons[0], 0.0
        return feasible_region([polygons[len(polygons) // 2]], margin)
    low, high = 0.0, margin
    for _ in range(BISECTION_STEPS):
        middle = (low + high) / 2
        candidate = _intersection(polygons, middle)
        if candidate:
            low, best = middle, candidate
        else:
            high = middle
    return best, low


def _closest_on_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_sq = dx * dx + dy * dy
    t = 0.0 if length_sq < 1e-12 else max(0.0, min(1.0, (
        (p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length_sq))
    return (a[0] + t * dx, a[1] + t * dy)


def project(point, region):
    """Najbliższy punktowi punkt wypukłego obszaru (wielokąt CCW, odcinek, punkt)."""
    if len(region) == 1:
        return tuple(region[0])
    if len(region) >= 3:
        if all(nx * point[0] + ny * point[1] >= c - 1e-9
               for nx, ny, c in _halfplanes(region, 0.0)):
            return tuple(point)
        edges = list(zip(region, region[1:] + region[:1]))
    else:
        edges = [(region[0], region[1])]
    candidates = [_closest_on_segment(point, a, b) for a, b in edges]
    return min(candidates, key=lambda q: math.hypot(q[0] - point[0], q[1] - point[1]))


def _limit(vector, limit):
    length = math.hypot(*vector)
    if length <= limit or length < 1e-12:
        return tuple(vector)
    return (vector[0] * limit / length, vector[1] * limit / length)


def _min_jerk(t):
    return t * t * t * (10 - 15 * t + 6 * t * t)


CENTER_PULL = 0.5          # waga odchylenia od środka przy wyborze celów okien
_layout_cache = {}  # cache_key -> okna z obszarami i celami


def _window_plans(settings, support, center, margin, pull, limit):
    """Okna unoszenia z obszarami dopuszczalnymi i celami (start planu)."""
    legs = list(settings["phase_offsets"])
    plans = []
    for start, end, lifted in swing_windows(settings):
        stance = [name for name in legs if name not in lifted]
        shapes = [support(stance, start + s * (end - start)) for s in SAMPLES]
        if stance and all(len(shape) >= 3 for shape in shapes):
            region, _ = feasible_region(shapes, margin)
            plans.append({"start": start, "end": end, "stance": stance,
                          "region": region, "tracking": False})
        else:
            # Linia/punkt: brak wspólnego obszaru, CoM podąża za podparciem.
            plans.append({"start": start, "end": end, "stance": stance,
                          "region": shapes[1], "tracking": bool(stance)})

    previous = (0.0, 0.0)
    for _ in range(PLAN_PASSES):
        for plan in plans:
            if not plan["stance"]:
                plan["target"] = (0.0, 0.0)
                continue
            wish = (center[0] + previous[0] / (1 + pull),
                    center[1] + previous[1] / (1 + pull))
            point = project(wish, plan["region"])
            plan["target"] = previous = _limit(
                (point[0] - center[0], point[1] - center[1]), limit)
    return plans


def plan_com_shift(phase, settings, foot_xy, center, *, margin=None, pull=None,
                   limit=None, cache_key=None):
    """Przesunięcie korpusu (X przód, Y lewo) [mm] dla fazy globalnej.

    foot_xy(name, phase) -> (x, y) stopy w osiach robota bez przesunięcia
    korpusu; center: (x, y) CoM bez przesunięcia. Zwraca słownik:
    shift, region (obszar dopuszczalny bieżącego lub następnego okna)
    i target (docelowy CoM w tym oknie).
    cache_key: opcjonalny klucz, który jednoznacznie wyznacza foot_xy
    (parametry kroku); plan cyklu liczy się wtedy raz dla danego klucza.
    """
    margin = cfg.COM_MARGIN if margin is None else margin
    pull = CENTER_PULL if pull is None else pull
    limit = cfg.COM_SHIFT_MAX if limit is None else limit

    def support(stance, at):
        return convex_hull([foot_xy(name, at % 1.0) for name in stance])

    key = None if cache_key is None else (
        cache_key, tuple(center), margin, pull, limit, settings["swing_ratio"],
        tuple(sorted(settings["phase_offsets"].items())))
    plans = _layout_cache.get(key) if key is not None else None
    if plans is None:
        plans = _window_plans(settings, support, center, margin, pull, limit)
        if key is not None:
            if len(_layout_cache) > 1000:
                _layout_cache.clear()
            _layout_cache[key] = plans

    def shift_in(plan, at):
        if not plan["tracking"]:
            return plan["target"], plan["region"]
        region = support(plan["stance"], at)
        point = project((center[0] + plan["target"][0], center[1] + plan["target"][1]),
                        region)
        return _limit((point[0] - center[0], point[1] - center[1]), limit), region

    for index, plan in enumerate(plans):
        elapsed = (phase - plan["start"]) % 1.0
        duration = plan["end"] - plan["start"]
        if elapsed <= duration:
            shift, region = shift_in(plan, phase)
            return _result(shift, region, center)
        following = plans[(index + 1) % len(plans)]
        gap = (following["start"] - plan["end"]) % 1.0
        if elapsed - duration < gap:
            t = (elapsed - duration) / gap if gap > 1e-12 else 1.0
            a, _ = shift_in(plan, plan["end"])
            b, region = shift_in(following, following["start"])
            blend = _min_jerk(min(1.0, max(0.0, t)))
            shift = (a[0] + (b[0] - a[0]) * blend, a[1] + (b[1] - a[1]) * blend)
            return _result(shift, region, center, target=b)
    raise ValueError("Nieprawidłowe okna unoszenia nóg")


def _result(shift, region, center, target=None):
    target = shift if target is None else target
    return {"shift": tuple(shift),
            "region": [list(p) for p in region],
            "target": [center[0] + target[0], center[1] + target[1]]}
