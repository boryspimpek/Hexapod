"""Najdłuższy krok (step_length) dla zadanej postawy, wysokości kroku i chodu.

python -m tools.max_step --x 100 --y 100 --z -50 --height 60 --gait crawl

Pominięte parametry pochodzą z robot/config.py. Liczy zasięg nóg i limity serw w całym
cyklu chodu, razem z ruchem korpusu od przesuwania CoM, dla pełnego wychylenia drążka
bez skrętu. Nie uwzględnia prędkości serw. Niczego nie wysyła do robota.
"""
import argparse
import math

from robot import config as cfg
from robot.gait import gait_settings
from robot.motion import JOINT_NAMES, calculate_frame, wanted_reverse
from robot.servos import apply_offsets

N_STEPS = 100  # próbek na cykl
LONGEST = 400  # dalej żadna noga nie sięga [mm]
DIRECTIONS = {  # (przód, prawo)
    "przód": (1, 0), "tył": (-1, 0), "lewo": (0, -1), "prawo": (0, 1),
    "przód-lewo": (1, -1), "przód-prawo": (1, 1), "tył-lewo": (-1, -1), "tył-prawo": (-1, 1),
}


def find_problem(step_length, direction, gait, x, y, z, step_height, backward=False):
    """Co w cyklu z takim krokiem wychodzi poza możliwości robota; "" gdy nic.

    backward: robot szedł wcześniej do tyłu (kolejność nóg crawla przy chodzie w bok).
    """
    for i in range(N_STEPS):
        try:
            frame = calculate_frame(
                i / N_STEPS, 1.0, direction, gait=gait,
                reverse=wanted_reverse(gait, *direction, backward),
                step_length=step_length, step_height=step_height, z_height=z,
                x_offset_front=x, x_offset_rear=-x, y_offset_front=y, y_offset_rear=y)
        except ValueError:
            return "zasięg nogi"
        for name, leg in frame["legs"].items():
            for joint, raw in zip(JOINT_NAMES, leg["raw_angles"]):
                wanted = apply_offsets(cfg.LEGS[name][joint][cfg.SERVO_ID], raw)
                if abs(wanted - leg["servo_angles"][joint]) > 1e-6:
                    return f"limit serwa {name.upper()} {joint}"
    return ""


def max_step(direction, *stance, longest=LONGEST, backward=False):
    """(najdłuższy krok w pełnych mm do `longest` albo None, co nie pozwala na dłuższy)."""
    problem = find_problem(longest, direction, *stance, backward)
    if not problem:
        return longest, ""
    found = find_problem(0, direction, *stance, backward)
    if found:
        return None, found
    good, bad = 0, longest
    while bad - good > 1:
        middle = (good + bad) // 2
        found = find_problem(middle, direction, *stance, backward)
        if found:
            bad, problem = middle, found
        else:
            good = middle
    return good, problem


def safe_steps(longest, gait, *stance):
    """Skraca `longest` (najkrótszy z DIRECTIONS), aż pasuje do każdego kierunku.

    Zwraca po kolei długości po sprawdzeniu następnego kierunku; ostatnia jest wynikiem.
    """
    angles = [angle for angle in range(0, 360, 15) if angle % 45]
    cases = [(angle, False) for angle in angles]
    if gait_settings(gait).get("mirror_backward"):
        # Blisko boku kolejność nóg zostaje z poprzedniego ruchu, a najgorzej jest tuż
        # przed jej zmianą.
        edge = math.degrees(math.asin(cfg.BACKWARD_SWITCH)) - 0.01
        cases = [(side + turn, backward) for side in (90, 270)
                 for turn in (-edge, edge, 0, -15, 15) for backward in (False, True)] + [
                     case for case in cases if case[0] % 180 not in (75, 105)]
    for angle, backward in cases:
        direction = (math.cos(math.radians(angle)), math.sin(math.radians(angle)))
        longest, _ = max_step(direction, gait, *stance, longest=longest, backward=backward)
        yield longest


def main():
    parser = argparse.ArgumentParser(description="Najdłuższy krok dla zadanej postawy.")
    parser.add_argument("--x", type=float, default=cfg.x_offset_front, help="x_offset_front [mm]")
    parser.add_argument("--y", type=float, default=cfg.y_offset_front, help="y_offset_front [mm]")
    parser.add_argument("--z", type=float, default=cfg.z_height, help="z_height [mm]")
    parser.add_argument("--height", type=float, default=cfg.step_height, help="step_height [mm]")
    parser.add_argument("--gait", choices=list(cfg.GAITS), default=cfg.DEFAULT_GAIT)
    args = parser.parse_args()

    print(f"{args.gait}: x={args.x:g} y={args.y:g} z={args.z:g}, "
          f"wysokość kroku {args.height:g} mm\n")
    print(f"{'kierunek':<13}{'max krok':<11}ogranicza")
    stance = (args.gait, args.x, args.y, args.z, args.height)
    lengths = []
    for name, direction in DIRECTIONS.items():
        length, problem = max_step(direction, *stance)
        lengths.append(length)
        print(f"{name:<13}{'brak' if length is None else f'{length} mm':<11}{problem}")
    if None in lengths:
        print("\nbrak: nawet krok w miejscu się nie mieści; zmniejsz --height albo zmień postawę.")
    else:
        *_, safe = safe_steps(min(lengths), *stance)
        print(f"\nBezpiecznie w każdym kierunku, także pośrednim: {safe} mm")


if __name__ == "__main__":
    main()
