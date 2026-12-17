"""Planer CoM: margines w crawlu, linia podparcia w trocie, ciągłość i niezależność od R1."""
import math
import unittest
from unittest.mock import patch

from robot import com_planner, config as cfg
from robot.com_planner import _projector, feasible_region, project
from robot.gait import gait_settings, swing_windows
from robot.motion import calculate_frame, initial_state, step_motion
from robot.preview import simulate

MOVES = ({"x": 1}, {"y": 1}, {"y": -1}, {"x": .6, "y": -.6},
         {"right_x": 1}, {"y": -.5, "right_x": .5})


def walk(gait, controls, cycles=2):
    """Klatki symulatora po rozpędzeniu (ramp == 1) przez zadaną liczbę cykli."""
    speed = getattr(cfg, f"{gait}_gait_speed")
    state, frames = {"gait": gait}, []
    for _ in range(int(cycles / speed / .02) + 20):
        frame = simulate({**state, **controls})
        state = {k: frame[k] for k in ("gait", "phase", "ramp", "direction", "turn", "odometry")}
        if frame["ramp"] == 1:
            frames.append(frame)
    return frames


class GeometryTests(unittest.TestCase):
    def test_region_shrinks_by_margin_and_falls_back_to_best_margin(self):
        square = [(0, 0), (100, 0), (100, 100), (0, 100)]
        region, margin = feasible_region([square], 10)
        self.assertEqual(margin, 10)
        for x, y in region:
            self.assertTrue(10 - 1e-9 <= x <= 90 + 1e-9 and 10 - 1e-9 <= y <= 90 + 1e-9)
        _, margin = feasible_region([square], 80)
        self.assertAlmostEqual(margin, 50, delta=.1)

    def test_project_onto_polygon_and_segment(self):
        square = [(0, 0), (10, 0), (10, 10), (0, 10)]
        self.assertEqual(project((5, 5), square), (5, 5))
        self.assertEqual(project((20, 5), square), (10, 5))
        self.assertEqual(project((5, 7), [(0, 0), (10, 0)]), (5, 0))

    def test_projection_stays_in_polygon_and_circle(self):
        """Rzut na część wspólną wielokąta i koła: nie gorszy niż najlepszy punkt gęstej siatki."""
        limit = 50
        for polygon in ([(-20, -30), (90, -10), (30, 70)],     # okrąg przecina krawędzie
                        [(30, -80), (80, -80), (80, 80), (30, 80)],  # zostaje wycinek koła
                        [(-9, -9), (9, -9), (9, 9), (-9, 9)],  # cały w kole
                        [(-99, -99), (99, -99), (99, 99), (-99, 99)]):  # koło w środku
            def inside(p, slack=0.0):
                return math.hypot(*p) <= limit + slack and all(
                    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= -slack * 200
                    for a, b in zip(polygon, polygon[1:] + polygon[:1]))
            grid = [(x, y) for x in range(-50, 51) for y in range(-50, 51) if inside((x, y))]
            run = _projector(polygon, limit)
            for point in ((0, 0), (40, 5), (70, 60), (-80, 20), (10, -90), (60, -60), (5, 200)):
                with self.subTest(polygon=polygon, point=point):
                    found = run(point)
                    self.assertTrue(inside(found, 1e-6), found)
                    best = min(math.dist(point, p) for p in grid)
                    self.assertLessEqual(math.dist(point, found), best + 1e-6)
                    self.assertGreater(math.dist(point, found), best - 1.5)  # oczko siatki
        # Koło nie dosięga wielokąta: liczy się sam wielokąt.
        self.assertEqual(_projector([(60, -10), (80, -10), (80, 10), (60, 10)], limit)((0, 0)),
                         (60, 0))

    def test_swing_windows_group_trot_pairs_and_require_full_support(self):
        trot = swing_windows(gait_settings("trot"))
        self.assertEqual([w[2] for w in trot], [{"lf", "rr"}, {"lr", "rf"}])
        crawl = swing_windows(gait_settings("crawl"))
        self.assertEqual(len(crawl), 4)
        overlapping = {**cfg.GAITS["crawl"], "swing_ratio": .3}
        with patch.dict(cfg.GAITS, {"crawl": overlapping}):
            with self.assertRaises(ValueError):
                gait_settings("crawl")
        with patch.dict(cfg.GAITS, {"crawl": {**cfg.GAITS["crawl"], "com_shift": 1}}):
            with self.assertRaises(ValueError):
                gait_settings("crawl")


class ComShiftTests(unittest.TestCase):
    def test_crawl_keeps_margin_on_three_legs(self):
        for controls in MOVES:
            with self.subTest(controls=controls):
                margins = [f["support"]["margin"] for f in walk("crawl", controls)
                           if len(f["support"]["feet"]) == 3]
                self.assertTrue(margins)
                self.assertGreaterEqual(min(margins), cfg.COM_MARGIN - .5)

    def test_trot_keeps_com_on_support_line(self):
        for controls in MOVES:
            with self.subTest(controls=controls):
                distances = [abs(f["support"]["margin"]) for f in walk("trot", controls)
                             if f["support"]["kind"] == "line"]
                self.assertTrue(distances)
                self.assertLess(max(distances), .5)

    def test_without_planner_crawl_would_tip(self):
        settings = {**cfg.GAITS["crawl"], "com_shift": False}
        with patch.dict(cfg.GAITS, {"crawl": settings}):
            margins = [f["support"]["margin"] for f in walk("crawl", {"y": 1})
                       if len(f["support"]["feet"]) == 3]
        self.assertLess(min(margins), 0)

    def test_shift_is_continuous_and_limited(self):
        for gait in ("crawl", "trot"):
            for turn in (0, .7):
                previous = calculate_frame(0, 1, (1, 0), gait=gait, turn=turn)["com_shift"]
                for i in range(1, 2001):
                    shift = calculate_frame(i / 2000 % 1, 1, (1, 0), gait=gait,
                                            turn=turn)["com_shift"]
                    self.assertLess(math.dist(shift, previous), 1.0, (gait, turn, i))
                    self.assertLessEqual(math.hypot(*shift[:2]), cfg.COM_SHIFT_MAX + 1e-9)
                    previous = shift

    def test_crawl_shift_does_not_depend_on_previous_plans(self):
        """Start obliczeń od planu innego kroku daje to samo co liczenie od zera."""
        def cycle(direction, turn, length):
            com_planner._layout_cache.clear()
            return [calculate_frame(i / 40, 1, direction, gait="crawl", turn=turn,
                                    step_length=length)["com_shift"] for i in range(40)]
        for direction, turn, length in (((1, 0), 0, 150), ((0, 1), 0, 100), ((.8, .6), .5, 80)):
            com_planner._warm_start.clear()
            fresh = cycle(direction, turn, length)
            cycle((-direction[1], direction[0]), -turn, 60)
            for a, b in zip(fresh, cycle(direction, turn, length)):
                self.assertLess(math.dist(a, b), 1.5, (direction, turn, length))

    def test_crawl_body_keeps_moving_during_swing(self):
        """Crawl: korpus nie stoi w oknie unoszenia, a przyspieszenie jest małe.

        Poprzedni planer (postój w oknie + minimum-jerk w przerwie) miał przy
        chodzie w bok drugą różnicę ok. 0.27 mm na 1/400 cyklu.
        """
        start, end, _ = swing_windows(gait_settings("crawl"))[0]
        for direction in ((1, 0), (0, 1)):
            window = [calculate_frame((start + (end - start) * i / 10) % 1, 1, direction,
                                      gait="crawl")["com_shift"] for i in range(11)]
            self.assertGreater(math.dist(window[0], window[-1]), 1.0, direction)
            cycle = [calculate_frame(i / 400, 1, direction, gait="crawl")["com_shift"]
                     for i in range(400)]
            accel = max(math.hypot(*(cycle[(i + 1) % 400][k] - 2 * cycle[i][k] + cycle[i - 1][k]
                                     for k in range(2))) for i in range(400))
            self.assertLess(accel, .2, direction)

    def test_ramp_scales_shift_and_disabled_gait_stays_centered(self):
        full = calculate_frame(.1, 1, (1, 0), gait="crawl")["com_shift"]
        self.assertGreater(math.hypot(*full[:2]), 1)
        self.assertEqual(calculate_frame(.1, 0, (1, 0), gait="crawl")["com_shift"], (0, 0, 0))
        with patch.dict(cfg.GAITS, {"crawl": {**cfg.GAITS["crawl"], "com_shift": False}}):
            frame = calculate_frame(.1, 1, (1, 0), gait="crawl")
        self.assertEqual(frame["body_offset"], (0, 0, 0))
        self.assertIsNone(frame["com_plan"])

    def test_manual_pose_adds_to_shift_without_moving_world_targets(self):
        for controls in ({"x": 1, "right_x": .4},
                         {"r1": True, "x": .3, "y": -.4, "right_x": .2, "right_y": .3}):
            for gait in ("crawl", "trot"):
                request = {"gait": gait, "phase": .1, "ramp": 1,
                           "direction": (1, 0), **controls}
                enabled = simulate(request)
                with patch.dict(cfg.GAITS, {gait: {**cfg.GAITS[gait], "com_shift": False}}):
                    disabled = simulate(request)
                for name in cfg.LEGS:
                    for a, b in zip(enabled["legs"][name]["target_world"],
                                    disabled["legs"][name]["target_world"]):
                        self.assertAlmostEqual(a, b, places=7)
                for i in range(3):
                    self.assertAlmostEqual(enabled["body_offset"][i],
                                           disabled["body_offset"][i] + enabled["com_shift"][i])

    def test_stopping_returns_to_center(self):
        state = {**initial_state(), "gait": "crawl", "requested_gait": "crawl",
                 "phase": .1, "ramp": 1, "direction": (1, 0)}
        for _ in range(30):
            state, frame = step_motion(state, 0, 0, .02)
        self.assertEqual(state["ramp"], 0)
        self.assertEqual(frame["body_offset"], (0, 0, 0))

    def test_sway_does_not_create_false_odometry(self):
        for gait in ("crawl", "trot"):
            state = {"gait": gait}
            for _ in range(200):
                frame = simulate({**state, "x": 1, "step_length": 0})
                for a, b in zip(frame["odometry"]["position"], frame["reference_center"][:2]):
                    self.assertAlmostEqual(a, b, places=7)
                self.assertAlmostEqual(frame["odometry"]["yaw"], 0)
                state = {k: frame[k] for k in ("gait", "phase", "ramp", "direction", "turn", "odometry")}


if __name__ == "__main__":
    unittest.main()
