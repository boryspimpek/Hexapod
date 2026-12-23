"""Shared robot frame calculations; no controller or hardware side effects."""
from . import config as cfg
import functools
import math
from .gait import calculate_trajectory, calc_dir, gait_settings, stride_progress
from .com_planner import plan_com_shift
from .servos import apply_offsets, correct_angle
from .kinematics import inverse_kinematics
from .body import pose_point

JOINT_NAMES = ("coxa", "femur", "tibia")
# The CoM plan of a cycle is made for the step rounded to this grid [mm] and for turns every
# PLAN_TURN_GRID [°], blended in between; the feet follow the exact values.
PLAN_STRIDE_GRID = 2.0
PLAN_TURN_GRID = 5.0


def calculate_frame(phase=0.0, ramp=0.0, direction=(0.0, 0.0), *,
                    step_length=None, step_height=None, z_height=None,
                    x_offset_front=None, y_offset_front=None,
                    x_offset_rear=None, y_offset_rear=None,
                    body_x=0.0, body_y=0.0, body_roll=0.0, body_pitch=0.0,
                    turn=0.0, turn_step_angle=None, gait=None, reverse=False):
    """Body translation in mm: +body_x forward, +body_y right.

    Roll/pitch in degrees: positive lowers right/front. Invert the full body
    pose on foot targets to keep the world foot trajectory unchanged.
    reverse: leg order for walking backward (gait.gait_settings).
    """
    gait = cfg.DEFAULT_GAIT if gait is None else gait
    settings = gait_settings(gait, reverse=reverse)
    swing_ratio = settings["swing_ratio"]
    step_length = cfg.step_length if step_length is None else step_length
    step_height = cfg.step_height if step_height is None else step_height
    z_height = cfg.z_height if z_height is None else z_height
    turn_step_angle = cfg.turn_step_angle if turn_step_angle is None else turn_step_angle
    # Rotation axis through the center of the mounting positions.
    center_x = (min(p[0] for p in cfg.LEG_ORIGINS.values())
                + max(p[0] for p in cfg.LEG_ORIGINS.values())) / 2
    center_y = (min(p[1] for p in cfg.LEG_ORIGINS.values())
                + max(p[1] for p in cfg.LEG_ORIGINS.values())) / 2

    def leg_target(name, global_phase, stride=step_length * ramp, heading=direction,
                   turn_angle=turn_step_angle * turn * ramp):
        """Foot target in leg axes, before body pose compensation.

        stride [mm] and heading: the step of this cycle; turn_angle [°]: its turn.
        """
        x_offset, y_offset = ((x_offset_front, y_offset_front) if name.endswith("f")
                              else (x_offset_rear, y_offset_rear))
        side = 1 if name.startswith("l") else -1
        start = (cfg.p_start[name][0] if x_offset is None else x_offset,
                 cfg.p_start[name][1] if y_offset is None else y_offset,
                 z_height)
        # Input direction: forward/right. Local +Y points outward on each leg.
        local_direction = (heading[0],
                           -heading[1] if name.startswith("l") else heading[1])
        leg_phase = (global_phase + settings["phase_offsets"][name]) % 1.0
        target = calculate_trajectory(
            leg_phase,
            stride, step_height * ramp,
            start, *local_direction, swing_ratio=swing_ratio,
        )
        if turn_angle:
            # Swing follows the turn; stance pushes in the opposite direction.
            progress = stride_progress(leg_phase, swing_ratio) - .5
            angle = -math.radians(turn_angle) * progress
            c, s = math.cos(angle), math.sin(angle)
            origin = cfg.LEG_ORIGINS[name]
            x, y = origin[0] + target[0] - center_x, origin[1] + side * target[1] - center_y
            target = (center_x + c * x - s * y - origin[0],
                      side * (center_y + s * x + c * y - origin[1]), target[2])
        return target

    # Automatic CoM shift (robot axes, Y left) adds to the manual body pose.
    com_plan = None
    if ramp and settings.get("com_shift"):
        # Plans are made for the step rounded to PLAN_STRIDE_GRID and for turns every
        # PLAN_TURN_GRID; the shift is blended from the two turns around the real one. A stick
        # that trembles or a turn that grows then reuses a few plans instead of a new one per frame.
        stride = tuple(round(step_length * ramp * part / PLAN_STRIDE_GRID) * PLAN_STRIDE_GRID
                       for part in direction)
        turn_steps = turn_step_angle * turn * ramp / PLAN_TURN_GRID
        blend = turn_steps - math.floor(turn_steps)

        def planned(turn_angle):
            def foot_xy(name, global_phase):
                """Foot in robot axes (X forward, Y left) without body translation."""
                target = leg_target(name, global_phase, math.hypot(*stride), calc_dir(*stride),
                                    turn_angle)
                origin = cfg.LEG_ORIGINS[name]
                side = 1 if name.startswith("l") else -1
                return (origin[0] + target[0], origin[1] + side * target[1])
            # Everything foot_xy depends on: the cycle plan is computed once per key.
            cache_key = (stride, turn_angle,
                         x_offset_front, y_offset_front, x_offset_rear, y_offset_rear,
                         tuple((name, tuple(cfg.p_start[name][:2]),
                                tuple(cfg.LEG_ORIGINS[name][:2])) for name in cfg.LEGS))
            return plan_com_shift(phase, settings, foot_xy, (center_x, center_y),
                                  cache_key=cache_key)
        below = math.floor(turn_steps) * PLAN_TURN_GRID
        com_plan = planned(below)
        if blend > 1e-9:
            above = planned(below + PLAN_TURN_GRID)
            shift = tuple(a + (b - a) * blend for a, b in zip(com_plan["shift"], above["shift"]))
            # The 2D view shows the region and target of the nearer plan.
            com_plan = {**(above if blend > 0.5 else com_plan), "shift": shift}
        shift_x, shift_left = (ramp * v for v in com_plan["shift"])
    else:
        shift_x = shift_left = 0.0
    body_x += shift_x
    body_y -= shift_left  # body_y points right
    legs, servos = {}, {}
    for name, joints in cfg.LEGS.items():
        side = 1 if name.startswith("l") else -1
        target = leg_target(name, phase)
        if body_roll or body_pitch:
            origin = cfg.LEG_ORIGINS[name]
            world = (origin[0] + target[0], origin[1] + side * target[1],
                     origin[2] + target[2])
            local = pose_point(world, (body_x, -body_y, 0), body_roll, body_pitch,
                               inverse=True)
            target = (local[0] - origin[0], side * (local[1] - origin[1]),
                      local[2] - origin[2])
        else:
            target = (target[0] - body_x, target[1] + side * body_y, target[2])
        raw = inverse_kinematics(*target, cfg.l_coxa, cfg.l_femur, cfg.l_tibia,
                                 mount_angle=cfg.COXA_MOUNT_ANGLES[name])
        corrected = {}
        for joint, angle in zip(JOINT_NAMES, raw):
            sid = joints[joint][cfg.SERVO_ID]
            corrected[joint] = correct_angle(sid, angle)
            servos[sid] = corrected[joint]
        legs[name] = {"target": target, "raw_angles": raw, "servo_angles": corrected}
    return {"legs": legs, "servos": servos, "body_offset": (body_x, -body_y, 0.0),
            "com_shift": (shift_x, shift_left, 0.0), "com_plan": com_plan,
            "body_rotation": (body_roll, body_pitch, 0.0),
            "gait": gait, "reverse": reverse, "sample_phase": phase}


def smoothstep(t):
    """0..1 -> 0..1 z zerową prędkością na początku i końcu."""
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)


def smooth_toward(current, target, elapsed, time_constant):
    """Wygładź zmianę wartości z filtrem wykładniczym."""
    if elapsed <= 0.0 or time_constant <= 0.0:
        return target
    blend = 1.0 - math.exp(-elapsed / time_constant)
    return current + (target - current) * blend


def advance_ramp(ramp, running, elapsed):
    ramp_step = elapsed / cfg.ramp_time
    ramp = min(1.0, ramp + ramp_step) if running else max(0.0, ramp - ramp_step)
    return ramp


def next_phase(phase, ramp, elapsed, *, gait, trot_gait_speed=None,
               crawl_gait_speed=None):
    gait_settings(gait)
    selected_speed = {"trot": cfg.trot_gait_speed if trot_gait_speed is None else trot_gait_speed,
                      "crawl": cfg.crawl_gait_speed if crawl_gait_speed is None else crawl_gait_speed}[gait]
    return (phase + selected_speed * elapsed) % 1.0 if ramp > 0.0 else 0.0


LONGEST_STEP = 200  # dalej nie szukamy [mm]
REACH_SAMPLES = 60  # klatek cyklu do sprawdzenia, czy krok mieści się w zasięgu nóg
REACH_ANGLES = 15  # co tyle stopni kierunku liczymy najdłuższy krok; pomiędzy interpolacja
REACH_TURNS = 10  # skręt zaokrąglany w górę do wielokrotności [° na cykl]
_last_longest = {}  # (gait, reverse) -> ostatni wynik longest_step(), początek następnego szukania


@functools.lru_cache(maxsize=4096)
def longest_step(angle, turn_angle, gait, reverse, step_height, z_height,
                 x_offset_front, y_offset_front, x_offset_rear, y_offset_rear):
    """Najdłuższy krok (co 5 mm) w kierunku `angle` [°, 0 = przód, 90 = prawo].

    W całym cyklu, razem z ruchem korpusu, nogi muszą sięgać, a serwa mieścić się
    w limitach. Gdy nie wystarcza do tego nawet krok 20 mm, zostaje 20 mm.
    """
    direction = (math.cos(math.radians(angle)), math.sin(math.radians(angle)))

    def reaches(length):
        try:
            frames = (calculate_frame(
                i / REACH_SAMPLES, 1.0, direction, step_length=length, step_height=step_height,
                z_height=z_height, x_offset_front=x_offset_front, y_offset_front=y_offset_front,
                x_offset_rear=x_offset_rear, y_offset_rear=y_offset_rear,
                turn=turn_angle, turn_step_angle=1.0, gait=gait, reverse=reverse)
                for i in range(REACH_SAMPLES))
            return all(abs(apply_offsets(cfg.LEGS[name][joint][cfg.SERVO_ID], raw)
                           - leg["servo_angles"][joint]) < 1e-6
                       for frame in frames for name, leg in frame["legs"].items()
                       for joint, raw in zip(JOINT_NAMES, leg["raw_angles"]))
        except ValueError:
            return False

    def search():
        """Najdłuższy dobry krok; None, gdy nawet 20 mm jest za długie.

        Od ostatniego wyniku coraz większymi odstępami, potem połowienie: sąsiednie
        kierunki i skręty mają podobne wyniki, więc wystarcza kilka sprawdzeń.
        """
        start, step = _last_longest.get((gait, reverse), LONGEST_STEP // 2), 5
        if reaches(start):
            good, bad = start, LONGEST_STEP + 5
            while good < LONGEST_STEP:
                longer = min(LONGEST_STEP, good + step)
                if not reaches(longer):
                    bad = longer
                    break
                good, step = longer, 2 * step
        else:
            good, bad = None, start
            while good is None:
                if bad <= 20:
                    return None
                shorter = max(20, bad - step)
                if reaches(shorter):
                    good = shorter
                else:
                    bad, step = shorter, 2 * step
        while bad - good > 5:
            middle = (good + bad) // 10 * 5
            good, bad = (middle, bad) if reaches(middle) else (good, middle)
        return good

    longest = search() or 20
    _last_longest[gait, reverse] = longest
    return longest


# Skąd step_limit() bierze wyniki. Symulator podstawia tu StepLimits (step_limits.py), które
# liczy w osobnych procesach i zwraca None, dopóki wynik nie jest gotowy.
find_longest_step = longest_step


def _outward(value, grid):
    return value and math.copysign(math.ceil(abs(value) / grid - 1e-9) * grid, value)


def reach_stance(*stance):
    """Postawa dla longest_step(), zaokrąglona w trudniejszą stronę co 5 mm."""
    return tuple(_outward(value, 5) for value in stance)


def step_limit(direction, turn_angle, gait, reverse, *stance):
    """longest_step() dla dowolnego kierunku; skręt i postawa zaokrąglone w trudniejszą stronę.

    None: wynik jeszcze się liczy (find_longest_step).
    """
    angle = round(math.degrees(math.atan2(direction[1], direction[0])), 3) / REACH_ANGLES
    before, part = math.floor(angle), angle % 1
    lengths = [find_longest_step(side * REACH_ANGLES % 360, _outward(turn_angle, REACH_TURNS),
                                 gait, reverse, *reach_stance(*stance))
               for side in ((before, before + 1) if part else (before,))]
    if None in lengths:
        return None
    return lengths[0] + (lengths[-1] - lengths[0]) * part


def servo_paced(elapsed, max_speed, servos, servos_after):
    """Skraca `elapsed`, aż żadne serwo nie obraca się szybciej niż `max_speed` [°/s].

    servos_after(czas): kąty serw po przesunięciu cyklu o ten czas.
    """
    allowed = max_speed * elapsed
    shortened = elapsed
    for _ in range(4):  # blisko wyprostu nogi kąt nie rośnie proporcjonalnie do czasu
        try:
            after = servos_after(shortened)
        except ValueError:
            break  # poza zasięgiem nogi: zgłosi to następna klatka
        change = max(abs(after[sid] - angle) for sid, angle in servos.items())
        if change <= allowed * 1.02:
            break
        shortened *= allowed / change
    return shortened


def wanted_reverse(gait, x, y, current):
    """Czy gait ma iść w kolejności nóg "do tyłu" dla wychylenia (x przód, y prawo).

    Bez wyraźnej składowej przód/tył (obrót, chód w bok) zostaje bieżąca.
    """
    if not gait_settings(gait).get("mirror_backward"):
        return False
    if math.hypot(x, y) > cfg.stick_deadzone:
        forward = calc_dir(x, y)[0]
        if abs(forward) > cfg.BACKWARD_SWITCH:
            return forward < 0
    return current


def initial_state():
    """Nowy, niezależny stan ruchu."""
    gait_settings()
    return {"phase": 0.0, "ramp": 0.0, "direction": (0.0, 0.0), "turn": 0.0,
            "gait": cfg.DEFAULT_GAIT, "requested_gait": cfg.DEFAULT_GAIT,
            "reverse": False}


def step_motion(state, x, y, elapsed, *, trot_gait_speed=None,
                crawl_gait_speed=None, step_length=None,
                step_height=None, z_height=None,
                x_offset_front=None, y_offset_front=None,
                x_offset_rear=None, y_offset_rear=None,
                body_x=0.0, body_y=0.0, body_roll=0.0, body_pitch=0.0,
                turn=0.0, turn_step_angle=None, gait=None):
    """Zwraca (nowy stan, klatka), nie modyfikując przekazanego stanu.

    Klatka używa bieżącej fazy i nowej rampy; zwrócony stan zawiera
    fazę następnego kroku. Przy hamowaniu zachowujemy ostatni kierunek,
    długość kroku ("stride") i kąt skrętu na cykl ("turn_stride").
    step_length to górna granica: krok skraca się sam, gdy w tym kierunku
    (i przy tym skręcie) noga nie sięga. Dopóki ta granica się liczy (step_limit
    zwraca None), robot idzie dalej poprzednim krokiem, a stojący jeszcze stoi.
    Zmiana gaitu lub kolejności nóg (przód/tył, "mirror_backward") najpierw
    wygasza rampę do zera, a dopiero potem rusza z nowym ustawieniem.
    """
    active_gait = state.get("gait", cfg.DEFAULT_GAIT)
    requested_gait = state.get("requested_gait", active_gait) if gait is None else gait
    reverse = bool(state.get("reverse", False))
    gait_settings(requested_gait)
    switching = active_gait != requested_gait
    phase = state["phase"]
    translating = math.hypot(x, y) > cfg.stick_deadzone
    turning = abs(turn) > cfg.stick_deadzone
    reversing = wanted_reverse(active_gait, x, y, reverse) != reverse
    running = translating or turning
    if switching or reversing:
        running = translating = turning = False
    direction = calc_dir(x, y) if translating else ((0.0, 0.0) if running else tuple(state["direction"]))
    active_turn = turn if turning else (0.0 if running else state.get("turn", 0.0))
    ramp = advance_ramp(state["ramp"], running, elapsed)
    if (switching or reversing) and ramp == 0:
        active_gait = requested_gait
        reverse = wanted_reverse(active_gait, x, y, reverse)
        phase = 0.0
    max_step_length = min(cfg.step_length if step_length is None else step_length,
                          gait_settings(active_gait).get("max_step_length", math.inf))
    if translating:
        stick_magnitude = min(1.0, math.hypot(x, y))
        intensity = (stick_magnitude - cfg.stick_deadzone) / (1.0 - cfg.stick_deadzone)
        minimum = min(cfg.MIN_STEP_LENGTH, max_step_length)
        active_step_length = minimum + (max_step_length - minimum) * intensity
    else:
        # Stick released: keep the last stride, the ramp alone brings it down.
        active_step_length = min(state.get("stride", max_step_length), max_step_length)
    max_turn_step_angle = (cfg.turn_step_angle if turn_step_angle is None
                           else turn_step_angle)
    if turning:
        turn_intensity = (min(1.0, abs(turn)) - cfg.stick_deadzone) / (1.0 - cfg.stick_deadzone)
        minimum_turn = min(cfg.MIN_TURN_STEP_ANGLE, max_turn_step_angle)
        active_turn_step_angle = minimum_turn + (max_turn_step_angle - minimum_turn) * turn_intensity
    else:
        active_turn_step_angle = min(state.get("turn_stride", max_turn_step_angle),
                                     max_turn_step_angle)

    def within_reach(length):
        """Krok skrócony do zasięgu nóg w bieżącym kierunku i przy bieżącym skręcie.

        None, gdy ten zasięg jeszcze się liczy.
        """
        if not running or not any(direction):
            return length
        reach = step_limit(direction, active_turn * active_turn_step_angle, active_gait, reverse,
                           cfg.step_height if step_height is None else step_height,
                           cfg.z_height if z_height is None else z_height,
                           x_offset_front, y_offset_front, x_offset_rear, y_offset_rear)
        if reach is None:
            return None
        # Korpus wracający z przesunięcia lub pochylenia (R1) zabiera nogom zasięg.
        reach -= 2 * math.hypot(body_x, body_y) + 4 * (abs(body_roll) + abs(body_pitch))
        return min(length, max(reach, cfg.MIN_STEP_LENGTH))

    active_step_length = within_reach(active_step_length)
    waiting = active_step_length is None
    # While walking, the stride (length and direction together, as a vector) and the turn
    # change at a limited rate: any change also moves the stance feet (trajectory =
    # function of phase, stride and turn).
    if not waiting and state["ramp"] > 0 and state.get("stride") is not None:
        previous = [state["stride"] * part for part in state["direction"]]
        wanted = [active_step_length * part for part in direction]
        gap, step = math.dist(previous, wanted), cfg.STRIDE_RATE * elapsed
        if gap > step:
            stride = [a + (b - a) * step / gap for a, b in zip(previous, wanted)]
            direction, active_step_length = calc_dir(*stride), math.hypot(*stride)
    if state["ramp"] > 0 and state.get("turn_stride") is not None:
        previous = state.get("turn", 0.0) * state["turn_stride"]
        gap = active_turn * active_turn_step_angle - previous
        step = cfg.TURN_STRIDE_RATE * elapsed
        if abs(gap) > step:
            angle = previous + math.copysign(step, gap)
            active_turn, active_turn_step_angle = math.copysign(1.0, angle), abs(angle)
    if not waiting:
        active_step_length = within_reach(active_step_length)
    if active_step_length is None:
        ramp = ramp if state["ramp"] > 0 else 0.0
        direction, active_turn = tuple(state["direction"]), state.get("turn", 0.0)
        active_step_length = min(state.get("stride", max_step_length), max_step_length)
        active_turn_step_angle = min(state.get("turn_stride", max_turn_step_angle),
                                     max_turn_step_angle)

    def frame_at(sample_phase):
        return calculate_frame(sample_phase, ramp, direction,
                               step_length=active_step_length, step_height=step_height,
                               z_height=z_height,
                               x_offset_front=x_offset_front, y_offset_front=y_offset_front,
                               x_offset_rear=x_offset_rear, y_offset_rear=y_offset_rear,
                               body_x=body_x, body_y=body_y,
                               body_roll=body_roll, body_pitch=body_pitch,
                               turn=active_turn, turn_step_angle=active_turn_step_angle,
                               gait=active_gait, reverse=reverse)

    def phase_after(seconds):
        return next_phase(phase, ramp, seconds, gait=active_gait,
                          trot_gait_speed=trot_gait_speed, crawl_gait_speed=crawl_gait_speed)

    frame = frame_at(phase)
    max_speed = gait_settings(active_gait).get("max_servo_speed")
    if max_speed and ramp > 0 and elapsed > 0:
        elapsed = servo_paced(elapsed, max_speed, frame["servos"],
                              lambda seconds: frame_at(phase_after(seconds))["servos"])
    updated = {"phase": phase_after(elapsed),
               "ramp": ramp, "direction": direction, "turn": active_turn,
               "gait": active_gait, "requested_gait": requested_gait,
               "reverse": reverse, "stride": active_step_length,
               "turn_stride": active_turn_step_angle}
    return updated, frame
