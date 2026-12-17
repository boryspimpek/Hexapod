"""Gait timing, turning, switching, and controller integration without hardware."""
import math
import unittest
from unittest.mock import Mock, patch

import main
from robot import config as cfg
from robot.body import body_center
from robot.gait import gait_settings, next_gait
from robot.joystick import get_gait_button
from robot import motion
from robot.motion import calculate_frame, initial_state, step_limit, step_motion
from robot.preview import simulate, world_point
from robot.step_limits import StepLimits
from tools.max_step import max_step


class GaitTests(unittest.TestCase):
    def test_lifted_legs_follow_phase_offsets(self):
        # Mid-swing of each leg: exactly the legs sharing its offset are in the air.
        for gait in cfg.GAITS:
            settings = gait_settings(gait)
            offsets = settings["phase_offsets"]
            for name, offset in offsets.items():
                phase = (settings["swing_ratio"] / 2 - offset) % 1
                frame = calculate_frame(phase, 1, gait=gait)
                with self.subTest(gait=gait, leg=name):
                    self.assertEqual({n for n, leg in frame["legs"].items()
                                      if leg["target"][2] > cfg.z_height + 1e-8},
                                     {n for n, o in offsets.items() if o == offset})
        # The configured patterns: crawl lifts one leg at a time, trot diagonal pairs.
        crawl = gait_settings("crawl")["phase_offsets"]
        self.assertEqual(len(set(crawl.values())), 4)
        trot = gait_settings("trot")["phase_offsets"]
        self.assertEqual(trot["lf"], trot["rr"])
        self.assertEqual(trot["rf"], trot["lr"])
        self.assertNotEqual(trot["lf"], trot["rf"])

    def test_crawl_turns_follow_swing_and_stance_durations(self):
        center = body_center()
        settings = gait_settings("crawl")
        ratio = settings["swing_ratio"]
        for name in cfg.LEGS:
            # Half of swing turns +1/2 of the step angle, half of stance -1/2.
            for local_phase, elapsed_phase, progress in ((0, ratio / 2, .5),
                                                         (ratio, (1 - ratio) / 2, -.5)):
                phase = (local_phase - settings["phase_offsets"][name]) % 1
                frames = [calculate_frame(p % 1, 1, turn=1, gait="crawl")
                          for p in (phase, phase + elapsed_phase)]
                vectors = []
                for frame in frames:
                    point = world_point(name, frame["legs"][name]["target"], frame["body_offset"])
                    vectors.append((point[0] - center[0], point[1] - center[1]))
                a, b = vectors
                delta = math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])
                self.assertAlmostEqual(delta, -math.radians(cfg.turn_step_angle) * progress)

    def test_moving_switch_returns_to_neutral_before_starting_new_gait(self):
        state = {**initial_state(), "ramp": 1, "phase": .17,
                 "direction": (1, 0), "turn": .5}
        original = dict(state)
        state, frame = step_motion(state, 1, 0, .02, gait="crawl", step_length=40)
        self.assertLess(state["ramp"], 1)
        self.assertEqual(state["gait"], "trot")
        self.assertEqual(original["ramp"], 1)
        for _ in range(30):
            state, frame = step_motion(state, 1, 0, .02, step_length=40)
            if state["gait"] == "crawl":
                break
        self.assertEqual(state["gait"], "crawl")
        self.assertEqual(state["ramp"], 0)
        self.assertEqual(state["phase"], 0)
        for name, leg in frame["legs"].items():
            self.assertEqual(leg["target"], cfg.p_start[name])
        state, _ = step_motion(state, 1, 0, .02, step_length=40)
        self.assertGreater(state["ramp"], 0)
        self.assertEqual(state["gait"], "crawl")

    def test_default_and_cycle_are_configurable(self):
        with patch.object(cfg, "DEFAULT_GAIT", "crawl"):
            self.assertEqual(initial_state()["gait"], "crawl")
            self.assertEqual(calculate_frame()["gait"], "crawl")
        self.assertEqual(next_gait("trot"), "crawl")
        self.assertEqual(next_gait("crawl"), "trot")

    def test_hardware_button_switches_once_per_press(self):
        frames = []
        with patch.object(main, "get_left_stick", side_effect=[(0, 0)] * 4 + [KeyboardInterrupt]), \
                patch.object(main, "get_right_stick", return_value=(0, 0)), \
                patch.object(main, "get_gait_button", side_effect=[True, True, False, True]), \
                patch.object(main, "get_r1", return_value=False), \
                patch.object(main, "get_dpad_vertical", return_value=0), \
                patch.object(main.time, "monotonic", side_effect=[i * .02 for i in range(6)]), \
                patch.object(main.time, "sleep"), patch("builtins.print"), \
                patch.object(main, "send_frame", side_effect=lambda sock, frame: frames.append(frame)):
            with self.assertRaises(KeyboardInterrupt):
                main.main_loop(Mock(), Mock())
        self.assertEqual([f["gait"] for f in frames], ["trot", "crawl", "crawl", "crawl", "trot"])

    def test_button_mapping_and_missing_button(self):
        controller = Mock()
        controller.get_numbuttons.return_value = 0
        self.assertFalse(get_gait_button(controller))
        controller.get_numbuttons.return_value = 20
        controller.get_button.return_value = 1
        self.assertTrue(get_gait_button(controller))
        controller.get_button.assert_called_once_with(cfg.GAIT_BUTTON)

    def test_simulator_button_is_edge_triggered(self):
        state = {}
        for pressed, expected in ((True, "crawl"), (True, "crawl"),
                                  (False, "crawl"), (True, "trot")):
            frame = simulate({**state, "gait_button": pressed})
            state = {k: frame[k] for k in ("gait", "requested_gait", "previous_gait_button")}
            self.assertEqual(frame["gait"], expected)

    def test_crawl_odometry_uses_stance_feet(self):
        settings = gait_settings("crawl")
        state = {"gait": "crawl", "requested_gait": "crawl"}
        for _ in range(200):
            frame = simulate({**state, "x": 1, "step_length": 40})
            contacts = frame["odometry"]["contacts"]
            swinging = {name for name, offset in settings["phase_offsets"].items()
                        if (frame["sample_phase"] + offset) % 1 < settings["swing_ratio"]}
            self.assertEqual(set(contacts), set(cfg.LEGS) - swinging)
            self.assertGreaterEqual(len(contacts), 3)
            for name in contacts:
                self.assertAlmostEqual(frame["legs"][name]["target"][2], cfg.z_height)
            state = {k: frame[k] for k in ("gait", "requested_gait", "phase", "ramp",
                                           "direction", "turn", "odometry")}
        # Each cycle travels one stride; allow for the ramp-up.
        cycles = 200 * .02 * cfg.crawl_gait_speed
        self.assertGreater(frame["odometry"]["position"][0] - body_center()[0], .75 * 40 * cycles)

    @staticmethod
    def swing_order(settings):
        """Kolejność unoszenia nóg w cyklu, zaczynając od lf."""
        order = sorted(settings["phase_offsets"],
                       key=lambda n: (-settings["phase_offsets"][n]) % 1)
        start = order.index("lf")
        return order[start:] + order[:start]

    def test_crawl_backward_mirrors_forward_order(self):
        # Przód: tylna noga, potem przednia z tej samej strony (LR->LF->RR->RF).
        self.assertEqual(self.swing_order(gait_settings("crawl")), ["lf", "rr", "rf", "lr"])
        # Tył: to samo względem kierunku ruchu (LF->LR->RF->RR).
        self.assertEqual(self.swing_order(gait_settings("crawl", reverse=True)),
                         ["lf", "lr", "rf", "rr"])
        self.assertEqual(gait_settings("trot", reverse=True), gait_settings("trot"))
        self.assertEqual(gait_settings("crawl")["phase_offsets"],
                         cfg.GAITS["crawl"]["phase_offsets"])
        # Uniesione nogi w klatce idą za lustrzanymi fazami.
        settings = gait_settings("crawl", reverse=True)
        for name, offset in settings["phase_offsets"].items():
            phase = (settings["swing_ratio"] / 2 - offset) % 1
            frame = calculate_frame(phase, 1, (-1, 0), gait="crawl", reverse=True)
            with self.subTest(leg=name):
                self.assertEqual({n for n, leg in frame["legs"].items()
                                  if leg["target"][2] > cfg.z_height + 1e-8}, {name})
                self.assertTrue(frame["reverse"])

    def test_crawl_picks_backward_order_from_standstill(self):
        state = {**initial_state(), "gait": "crawl", "requested_gait": "crawl"}
        state, frame = step_motion(state, -1, 0, .02)
        self.assertTrue(state["reverse"])
        self.assertEqual(state["phase"], 0)
        state, frame = step_motion(state, -1, 0, .02)
        self.assertTrue(frame["reverse"])
        self.assertGreater(state["ramp"], 0)
        # Trot nie zmienia kolejności.
        state, _ = step_motion(initial_state(), -1, 0, .02)
        self.assertFalse(state["reverse"])
        self.assertGreater(state["ramp"], 0)

    def test_crawl_direction_flip_stops_before_changing_order(self):
        state = {**initial_state(), "gait": "crawl", "requested_gait": "crawl",
                 "ramp": 1, "phase": .3, "direction": (1, 0)}
        state, frame = step_motion(state, -1, 0, .02, step_length=40)
        self.assertLess(state["ramp"], 1)
        self.assertFalse(state["reverse"])
        self.assertEqual(state["direction"], (1, 0))  # hamuje w starym kierunku
        for _ in range(200):
            state, frame = step_motion(state, -1, 0, .02, step_length=40)
            if state["reverse"]:
                break
        self.assertTrue(state["reverse"])
        self.assertEqual(state["ramp"], 0)
        self.assertEqual(state["phase"], 0)
        state, _ = step_motion(state, -1, 0, .02, step_length=40)
        self.assertGreater(state["ramp"], 0)
        self.assertEqual(state["direction"], (-1, 0))

    def test_sideways_and_turning_keep_current_order(self):
        for reverse in (False, True):
            state = {**initial_state(), "gait": "crawl", "requested_gait": "crawl",
                     "reverse": reverse, "ramp": 1, "phase": .3, "direction": (0, 1)}
            for x, y, turn in ((0, 1, 0), (.2, 1, 0), (-.2, 1, 0), (0, 0, 1)):
                with self.subTest(reverse=reverse, x=x, y=y, turn=turn):
                    new, _ = step_motion(state, x, y, .02, turn=turn)
                    self.assertEqual(new["reverse"], reverse)
                    self.assertEqual(new["ramp"], 1)

    def test_crawl_backward_odometry(self):
        settings = gait_settings("crawl", reverse=True)
        state = {"gait": "crawl", "requested_gait": "crawl"}
        for _ in range(200):
            frame = simulate({**state, "x": -1, "step_length": 40})
            if frame["reverse"]:
                swinging = {name for name, offset in settings["phase_offsets"].items()
                            if (frame["sample_phase"] + offset) % 1 < settings["swing_ratio"]}
                self.assertEqual(set(frame["odometry"]["contacts"]), set(cfg.LEGS) - swinging)
            state = {k: frame[k] for k in ("gait", "requested_gait", "phase", "ramp",
                                           "direction", "turn", "odometry", "reverse")}
        self.assertTrue(frame["reverse"])
        cycles = 200 * .02 * cfg.crawl_gait_speed
        self.assertLess(frame["odometry"]["position"][0] - body_center()[0], -.75 * 40 * cycles)

    def test_stick_release_does_not_jump_stride(self):
        """Puszczenie gałki: krok maleje płynnie (rampa + limit), bez skoku do maksimum."""
        state = {**initial_state(), "gait": "crawl", "requested_gait": "crawl"}
        for _ in range(30):
            state, _ = step_motion(state, 1, 0, .02)
        effective = [state["stride"] * state["ramp"]]
        for x in (.7, .4, .15) + (0,) * 20:
            state, _ = step_motion(state, x, 0, .02)
            effective.append(state["stride"] * state["ramp"])
        limit = cfg.STRIDE_RATE * .02 + cfg.step_length * .02 / cfg.ramp_time + 1e-9
        for a, b in zip(effective, effective[1:]):
            self.assertLessEqual(b, a + 1e-9)
            self.assertLessEqual(a - b, limit)
        self.assertEqual(effective[-1], 0)

    def test_crawl_slows_down_only_where_servos_cannot_keep_up(self):
        limit = cfg.GAITS["crawl"]["max_servo_speed"]
        state = {**initial_state(), "gait": "crawl", "requested_gait": "crawl"}
        previous, speeds, advances = None, [], []
        for tick in range(500):
            phase = state["phase"]
            state, frame = step_motion(state, 1, 0, .02, step_length=150)
            if tick > 100:  # ramp and stride have settled
                speeds.append(max(abs(angle - previous[sid]) / .02
                                  for sid, angle in frame["servos"].items()))
                advances.append((state["phase"] - phase) % 1)
            previous = frame["servos"]
        full = .02 * cfg.crawl_gait_speed
        self.assertLess(max(speeds), limit * 1.05)
        self.assertLess(min(advances), .8 * full)
        self.assertAlmostEqual(max(advances), full)
        self.assertGreater(sum(advances) / len(advances), .9 * full)

    def test_step_is_shortened_to_what_the_legs_reach_in_each_direction(self):
        stance = (cfg.x_offset_front, cfg.y_offset_front, cfg.z_height, cfg.step_height)
        x, y, z, height = stance
        for gait, angle in (("crawl", 0), ("crawl", 90), ("crawl", 100), ("crawl", 160),
                            ("trot", 45), ("trot", 70)):
            direction = math.cos(math.radians(angle)), math.sin(math.radians(angle))
            longest, _ = max_step(direction, gait, *stance)
            limit = step_limit(direction, 0, gait, angle > 108, height, z, x, y, -x, y)
            with self.subTest(gait=gait, angle=angle):
                self.assertLess(abs(min(longest, 200) - limit), 6)

    def test_longest_step_does_not_depend_on_where_the_search_starts(self):
        stance = (cfg.step_height, cfg.z_height, cfg.x_offset_front, cfg.y_offset_front,
                  cfg.x_offset_rear, cfg.y_offset_rear)
        for gait, angle, turn in (("crawl", 0, 0), ("crawl", 90, 0), ("crawl", 60, 30), ("trot", 75, 0)):
            direction = math.cos(math.radians(angle)), math.sin(math.radians(angle))
            found = []
            for start in (20, 100, 200):
                motion.longest_step.cache_clear()
                motion._last_longest[gait, False] = start
                found.append(motion.longest_step(angle, turn, gait, False, *stance))
                for i in range(200):  # raises ValueError when a leg does not reach
                    calculate_frame(i / 200, 1, direction, step_length=found[-1], turn=turn,
                                    turn_step_angle=1, gait=gait)
            with self.subTest(gait=gait, angle=angle, turn=turn):
                self.assertLessEqual(max(found) - min(found), 5)

    def test_longest_step_never_goes_out_of_reach(self):
        walk = {"gait": "crawl", "requested_gait": "crawl"}
        strides = []
        for x, y, turn in ((1, 0, 0), (0, 1, 0), (-.25, .95, 0), (1, 0, 1)):
            for _ in range(220):  # over a cycle
                frame = simulate({**walk, "x": x, "y": y, "right_x": turn, "step_length": 190})
                self.assertFalse(any(any(leg["limited"]) for leg in frame["legs"].values()))
                walk = {key: frame[key] for key in (
                    "gait", "requested_gait", "phase", "ramp", "direction", "turn", "reverse",
                    "stride", "turn_stride", "body_pose")}
            strides.append(frame["stride"])
        forward, sideways, _, turning = strides
        self.assertEqual(forward, 190)
        self.assertLess(sideways, 140)
        self.assertLess(turning, forward)

    def test_step_is_the_shortest_where_no_step_fits_the_servo_limits(self):
        stance = (60, -50, 135, 5, -135, 5)  # the coxas are past their limits at any step sideways
        self.assertEqual(motion.longest_step(90, 0, "crawl", False, *stance), 20)
        self.assertGreater(motion.longest_step(0, 0, "crawl", False, *stance), 20)

    def test_shown_step_is_known_before_walking(self):
        data = {"gait": "trot", "requested_gait": "trot", "step_length": 190, "z_height": -50,
                "x_offset_front": 100, "y_offset_front": 100}
        standing = simulate(data)["step"]
        self.assertLess(standing, 190)
        self.assertEqual(simulate({**data, "x": 1})["step"], standing)
        self.assertEqual(simulate({**data, "step_length": 40})["step"], 40)
        self.assertIsNone(simulate({**data, "right_x": 1})["step"])  # turning on the spot

    def test_unknown_step_limit_keeps_the_stride_until_it_is_ready(self):
        kept = ("direction", "stride", "turn", "turn_stride")
        state, _ = step_motion({**initial_state(), "gait": "crawl", "requested_gait": "crawl"}, 0, 0, .02)
        with patch("robot.motion.find_longest_step", return_value=None):
            waiting, _ = step_motion(state, 1, 0, .02)
        self.assertEqual(waiting["ramp"], 0)  # a standing robot waits
        for _ in range(60):
            state, _ = step_motion(state, 1, 0, .02)
        with patch("robot.motion.find_longest_step", return_value=None):
            walking, _ = step_motion(state, 0, 1, .02, turn=1)
            stopping, _ = step_motion(walking, 0, 0, .02)
        self.assertEqual([walking[key] for key in kept], [state[key] for key in kept])
        self.assertGreater(walking["phase"], state["phase"])
        self.assertLess(stopping["ramp"], 1)  # releasing the sticks never waits
        turned, _ = step_motion(walking, 0, 1, .02, turn=1)
        self.assertNotEqual(turned["direction"], state["direction"])

    def test_step_limits_from_processes_are_the_same(self):
        stance = motion.reach_stance(cfg.step_height, cfg.z_height, cfg.x_offset_front,
                                     cfg.y_offset_front, cfg.x_offset_rear, cfg.y_offset_rear)
        limits = StepLimits([])
        self.addCleanup(limits.close)
        key = (90, 10, "trot", False, *stance)
        self.assertIsNone(limits(*key))
        limits.known[key].result(timeout=30)
        self.assertLessEqual(abs(limits(*key) - motion.longest_step(*key)), 5)

    def test_sudden_stick_changes_do_not_jump_the_servos(self):
        for before, after in (((1, 0, 0), (0, 1, 0)), ((0, 1, 0), (0, -1, 0)),
                              ((1, 0, 0), (1, 0, 1)), ((0, 0, -1), (0, 0, 1))):
            state = {**initial_state(), "gait": "crawl", "requested_gait": "crawl"}
            previous = None
            for tick in range(200):
                x, y, turn = before if tick < 100 else after
                state, frame = step_motion(state, x, y, .02, turn=turn)
                if tick >= 100:  # 10 degrees in one frame: 500 degrees/s
                    with self.subTest(before=before, after=after, tick=tick):
                        self.assertLess(max(abs(angle - previous[sid])
                                            for sid, angle in frame["servos"].items()), 10)
                previous = frame["servos"]
            for part, wanted in zip((*state["direction"], state["turn"]), after):
                self.assertAlmostEqual(part, wanted)

    def test_invalid_gaits_are_rejected(self):
        for value in ("missing", [], 3):
            with self.subTest(value=value), self.assertRaises(ValueError):
                simulate({"requested_gait": value})
        for ratio in (0, 1, float("nan")):
            with patch.dict(cfg.GAITS, {"bad": {"swing_ratio": ratio,
                                               "phase_offsets": cfg.LEG_PHASE_OFFSET}}):
                with self.assertRaises(ValueError):
                    gait_settings("bad")


if __name__ == "__main__":
    unittest.main()
