"""Planer przesunięcia środka ciężkości (CoM) podczas chodu.

Czysta geometria w osiach robota (X przód, Y lewo), bez dynamiki. Trajektorie
stóp są znaną funkcją fazy, więc dla każdego okna unoszenia nóg (gait.swing_windows)
liczymy, gdzie CoM może stać:

* 3+ stopy podparcia (crawl): część wspólna wielokątów podparcia z początku,
  środka i końca okna (stopy przesuwają się względem korpusu), zwężona
  o COM_MARGIN. Gdy tyle miejsca nie ma, bierzemy największy możliwy margines.
* 2 stopy (trot): odcinek podparcia; CoM podąża za nim przez całe okno.

Crawl (3+ stopy we wszystkich oknach): korpus porusza się płynnie przez cały
cykl, a nie tylko w fazie podparcia na wszystkich nogach. Trajektoria to
okresowa krzywa z odcinków Béziera 3. stopnia (po jednym na każde okno
unoszenia i każdą przerwę między oknami), sklejonych z ciągłą prędkością (C1).
Każdy punkt kontrolny leży w obszarze dopuszczalnym swojego odcinka, a krzywa
Béziera leży w otoczce wypukłej punktów kontrolnych, więc cała trajektoria
jest stabilna. Punkty kontrolne minimalizują
    ∫|przyspieszenie|^2 dt + w_v ∫|prędkość|^2 dt + w_c ∫|przesunięcie|^2 dt
(rzutowany Gauss-Seidel; koszt jest izotropowy w x/y, więc krok dla jednego
punktu to rzut minimum bez ograniczeń na jego wielokąt). Kształt wyznaczają
głównie ograniczenia (COM_MARGIN) i SMOOTH_VELOCITY; mała waga w_c
(CENTER_PULL) tylko czyni rozwiązanie jednoznacznym.

Trot (2 stopy): w oknie CoM podąża za linią podparcia (rzut celu na nią),
między oknami przechodzi do następnego celu profilem minimum-jerk. Cel to rzut
na linię punktu |b_i - b_poprz|^2 + CENTER_PULL * |b_i|^2 -> min; przekątne
symetrycznego robota przecinają się w środku, więc cel wypada w środku.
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


# --- Gładka trajektoria (crawl) ---

WINDOW_PIECES = 3          # pododcinki okna (krótsze = mniej zachowawcze obszary)
GAP_PIECES = 2             # pododcinki przerwy z podparciem na wszystkich nogach
CENTER_PULL = 0.5          # wewnętrzna waga odchylenia od środka (regularyzacja)
SMOOTH_VELOCITY = 10.0     # waga ∫|v|^2 (ogranicza przestrzelenie poza potrzebę)
SMOOTH_SWEEPS = 300        # maks. liczba przebiegów rzutowanego Gauss-Seidla
SMOOTH_TOLERANCE = 5e-3    # [mm] koniec, gdy żaden punkt nie ruszył się bardziej
SMOOTH_OVERRELAX = 1.8     # nadrelaksacja (0 < w < 2) przyspiesza zbieżność
_POSITION_GRAM = ((20, 10, 4, 1), (10, 12, 9, 4), (4, 9, 12, 10), (1, 4, 10, 20))
_VELOCITY_GRAM = ((6, 3, 1), (3, 4, 3), (1, 3, 6))
_warm_start = {}    # struktura odcinków -> ostatnie rozwiązanie (start obliczeń)
_matrix_cache = {}  # struktura odcinków -> macierz kosztu
_layout_cache = {}  # cache_key -> (okna, krzywa)


def _translate(polygon, dx, dy):
    return [(x + dx, y + dy) for x, y in polygon]


def _clip_region(region, other):
    """Część wspólna wielokątów wypukłych CCW; None, gdy pusta."""
    result = list(region)
    for plane in _halfplanes(other, 0.0):
        result = _clip(result, plane)
        if len(result) < 3:
            return None
    return result if _area(result) > 1e-6 else None


def _bezier(points, s):
    u = 1 - s
    w = (u * u * u, 3 * u * u * s, 3 * u * s * s, s * s * s)
    return (sum(c * p[0] for c, p in zip(w, points)),
            sum(c * p[1] for c, p in zip(w, points)))


def _controls(durations, index):
    """Punkty kontrolne odcinka [J_we, P1, P2, J_wy] jako {zmienna: współczynnik}.

    Zmienne 2k i 2k+1 to P1 i P2 odcinka k. Ciągłość prędkości (C1): punkt
    styku J dzieli odcinek P2_a -> P1_b w proporcji czasów trwania a i b.
    """
    count = len(durations)

    def joint(a, b):
        ta, tb = durations[a], durations[b]
        return {2 * a + 1: tb / (ta + tb), 2 * b: ta / (ta + tb)}

    return [joint((index - 1) % count, index), {2 * index: 1.0},
            {2 * index + 1: 1.0}, joint(index, (index + 1) % count)]


def _combine(*terms):
    result = {}
    for factor, vector in terms:
        for var, value in vector.items():
            result[var] = result.get(var, 0.0) + factor * value
    return result


def _quadratic_form(durations, pull, velocity):
    """Koszt = sum M_ij X_i·X_j (M skalarna, rzadka: {(i, j): m})."""
    matrix = {}

    def add(u, v, weight):
        for i, ui in u.items():
            for j, vj in v.items():
                matrix[i, j] = matrix.get((i, j), 0.0) + weight * ui * vj

    for index, duration in enumerate(durations):
        duration = max(duration, 1e-3)
        p = _controls(durations, index)
        # Przyspieszenie: B'' = 6[(1-s) a + s b] / T^2, ∫|B''|^2 dt = 12/T^3 (a²+a·b+b²).
        a = _combine((1, p[0]), (-2, p[1]), (1, p[2]))
        b = _combine((1, p[1]), (-2, p[2]), (1, p[3]))
        weight = 12 / duration ** 3
        add(a, a, weight)
        add(b, b, weight)
        add(a, b, weight / 2)
        add(b, a, weight / 2)
        # Prędkość: B' = 3 sum d_k b_k(s) / T (Bernstein st. 2), ∫|B'|^2 dt = 3/(10T) d·G·d.
        d = [_combine((1, p[k + 1]), (-1, p[k])) for k in range(3)]
        for i in range(3):
            for j in range(3):
                add(d[i], d[j], velocity * 3 / (10 * duration) * _VELOCITY_GRAM[i][j])
        # Odchylenie od środka: ∫|B|^2 dt = T/140 * Gram Bernsteina st. 3.
        for i in range(4):
            for j in range(4):
                add(p[i], p[j], pull * duration * _POSITION_GRAM[i][j] / 140)
    return matrix


def _within_limit(region, limit):
    """Czy koło o promieniu limit (środek w zerze) dosięga wielokąta."""
    return math.hypot(*project((0.0, 0.0), region)) <= limit


def _projector(region, limit):
    """Szybki rzut na część wspólną wielokąta wypukłego CCW i koła |p| <= limit.

    Krawędzie i ich przecięcia z okręgiem liczymy raz. Gdy rzut na wielokąt
    wypada poza kołem, wynikiem jest rzut na koło, a gdy ten wypada poza
    wielokątem, najbliższe przecięcie krawędzi z okręgiem. Gdy koło nie dosięga
    wielokąta, liczy się sam wielokąt.
    """
    if len(region) < 3:
        return lambda point: project(point, region)
    edges, corners = [], []
    for a, b in zip(region, region[1:] + region[:1]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-18:
            continue
        edges.append((a[0], a[1], dx, dy, length_sq))
        along = a[0] * dx + a[1] * dy
        root = along * along - length_sq * (a[0] * a[0] + a[1] * a[1] - limit * limit)
        if root > 0:
            root = math.sqrt(root)
            corners += [(a[0] + t * dx, a[1] + t * dy)
                        for t in ((-along - root) / length_sq, (-along + root) / length_sq)
                        if 0 <= t <= 1]
    limit_sq = limit * limit * (1 + 1e-12)

    def on_polygon(point):
        # Najbliższy punkt brzegu dla punktu na zewnątrz leży na krawędzi, której
        # półpłaszczyznę punkt narusza, więc sprawdzamy tylko te krawędzie.
        px, py = point
        best, best_distance = None, math.inf
        for ax, ay, dx, dy, length_sq in edges:
            rx, ry = px - ax, py - ay
            if dx * ry - dy * rx >= -1e-9:  # po wewnętrznej stronie krawędzi
                continue
            t = (rx * dx + ry * dy) / length_sq
            t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
            qx, qy = ax + t * dx, ay + t * dy
            distance = (qx - px) ** 2 + (qy - py) ** 2
            if distance < best_distance:
                best, best_distance = (qx, qy), distance
        return point if best is None else best

    def run(point):
        nearest = on_polygon(point)
        if nearest[0] * nearest[0] + nearest[1] * nearest[1] <= limit_sq:
            return nearest
        on_circle = _limit(point, limit)
        if all(dx * (on_circle[1] - ay) - dy * (on_circle[0] - ax) >= -1e-9
               for ax, ay, dx, dy, _ in edges):
            return on_circle
        if not corners:
            return nearest
        return min(corners, key=lambda c: (c[0] - point[0]) ** 2 + (c[1] - point[1]) ** 2)

    return run


def _solve_smooth(durations, projectors, start, pull, velocity):
    """Rzutowany Gauss-Seidel: każdy punkt P1/P2 w swoim obszarze (_projector).

    Koszt dla jednego punktu (przy pozostałych stałych) to h|X|^2 + g·X,
    jednakowo w x i y, więc jego minimum w obszarze to rzut -g/2h.
    """
    structure = (tuple(durations), pull, velocity)
    if structure not in _matrix_cache:
        if len(_matrix_cache) > 16:
            _matrix_cache.clear()
        _matrix_cache[structure] = _quadratic_form(durations, pull, velocity)
    matrix = _matrix_cache[structure]
    size = len(projectors)
    diagonal = [matrix[i, i] for i in range(size)]
    neighbours = [[] for _ in range(size)]
    for (i, j), m in matrix.items():
        if i != j and m:
            neighbours[i].append((j, m))
    values = [projector(p) for p, projector in zip(start, projectors)]
    for _ in range(SMOOTH_SWEEPS):
        largest = 0.0
        for i in range(size):
            gx = gy = 0.0
            for j, m in neighbours[i]:
                gx += m * values[j][0]
                gy += m * values[j][1]
            old = values[i]
            wish = (old[0] + SMOOTH_OVERRELAX * (-gx / diagonal[i] - old[0]),
                    old[1] + SMOOTH_OVERRELAX * (-gy / diagonal[i] - old[1]))
            values[i] = projectors[i](wish)
            largest = max(largest, abs(values[i][0] - old[0]), abs(values[i][1] - old[1]))
        if largest < SMOOTH_TOLERANCE:
            break
    return values


def _smooth_curve(pieces, center, pull, velocity, limit):
    """Okresowa krzywa przesunięcia korpusu z odcinków Béziera.

    pieces: kolejne w czasie odcinki cyklu {"start", "duration", "region"
    (obszar dopuszczalny CoM, osie robota), "guess" (przesunięcie na start)}.
    Punkty P1/P2 odcinka k leżą w części wspólnej jego obszaru z obszarem
    sąsiada, więc punkt styku J (między nimi) leży w obu obszarach. Przesunięcie
    ogranicza koło o promieniu limit; obszaru, którego nie dosięga, nie przycina.
    """
    shifted = [_translate(piece["region"], -center[0], -center[1]) for piece in pieces]
    reached = [_within_limit(area, limit) for area in shifted]

    def shared(k, other):
        """Część wspólna odcinków k i other; None: każdy zostaje przy swoim obszarze."""
        region = _clip_region(shifted[k], shifted[other])
        if region and (reached[k] or reached[other]) and not _within_limit(region, limit):
            return None
        return region

    common = [shared(k, (k + 1) % len(pieces)) for k in range(len(pieces))]
    projectors, start = [], []
    for k, piece in enumerate(pieces):
        for region in (common[k - 1], common[k]):
            projectors.append(_projector(region or shifted[k], limit))
        start += [piece["guess"], piece["guess"]]
    durations = [p["duration"] for p in pieces]
    # Start od ostatniego rozwiązania o tej samej strukturze: przy płynnej
    # zmianie kroku (rampa, joystick) wystarcza kilka przebiegów.
    structure = (tuple(durations), pull, velocity)
    values = _solve_smooth(durations, projectors, _warm_start.get(structure, start),
                           pull, velocity)
    if len(_warm_start) > 16:
        _warm_start.clear()
    _warm_start[structure] = values
    return [{"start": piece["start"], "duration": piece["duration"],
             "points": [(sum(c * values[v][0] for v, c in point.items()),
                         sum(c * values[v][1] for v, c in point.items()))
                        for point in _controls(durations, k)]}
            for k, piece in enumerate(pieces)]


def _curve_at(curve, phase):
    for segment in curve:
        elapsed = (phase - segment["start"]) % 1.0
        if elapsed <= segment["duration"] + 1e-12:
            s = elapsed / segment["duration"] if segment["duration"] > 1e-12 else 1.0
            return _bezier(segment["points"], min(1.0, s))
    return curve[0]["points"][0]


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


def _smooth_layout(plans, legs, support, center, margin, pull, limit):
    """Gładka krzywa przesunięcia dla gaitów z 3+ stopami podparcia."""
    pieces = []
    for index, plan in enumerate(plans):
        following = plans[(index + 1) % len(plans)]
        gap = (following["start"] - plan["end"]) % 1.0
        for stance, begin, length, parts, edge, guess in (
                (plan["stance"], plan["start"], plan["end"] - plan["start"],
                 WINDOW_PIECES, margin, (plan["target"], plan["target"])),
                (legs, plan["end"], gap, GAP_PIECES, 0.0,
                 (plan["target"], following["target"]))):
            for part in range(parts):
                a, b = begin + length * part / parts, begin + length * (part + 1) / parts
                shapes = [support(stance, a + s * (b - a)) for s in SAMPLES]
                blend = (part + .5) / parts
                pieces.append({
                    "start": a % 1.0, "duration": b - a,
                    "region": feasible_region(shapes, edge)[0],
                    "guess": tuple(g0 + (g1 - g0) * blend for g0, g1 in zip(*guess))})
    return _smooth_curve(pieces, center, pull * (2 * math.pi) ** 4,
                         SMOOTH_VELOCITY * (2 * math.pi) ** 2, limit)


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
    legs = list(settings["phase_offsets"])

    def support(stance, at):
        return convex_hull([foot_xy(name, at % 1.0) for name in stance])

    key = None if cache_key is None else (
        cache_key, tuple(center), margin, pull, limit, settings["swing_ratio"],
        tuple(sorted(settings["phase_offsets"].items())),
        WINDOW_PIECES, GAP_PIECES, SMOOTH_VELOCITY)
    layout = _layout_cache.get(key) if key is not None else None
    if layout is None:
        plans = _window_plans(settings, support, center, margin, pull, limit)
        curve = None
        if all(not plan["tracking"] and plan["stance"] for plan in plans):
            curve = _smooth_layout(plans, legs, support, center, margin, pull, limit)
        layout = (plans, curve)
        if key is not None:
            if len(_layout_cache) > 1000:
                _layout_cache.clear()
            _layout_cache[key] = layout
    plans, curve = layout

    if curve is not None:
        shift = _limit(_curve_at(curve, phase), limit)
        # Podgląd: obszar bieżącego (lub następnego) okna i CoM w jego połowie.
        shown = plans[0]
        for index, plan in enumerate(plans):
            following = plans[(index + 1) % len(plans)]
            elapsed = (phase - plan["start"]) % 1.0
            if elapsed < (following["start"] - plan["start"]) % 1.0 or len(plans) == 1:
                shown = plan if elapsed <= plan["end"] - plan["start"] else following
                break
        middle = _curve_at(curve, (shown["start"] + shown["end"]) / 2 % 1.0)
        return _result(shift, shown["region"], center, target=middle)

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
