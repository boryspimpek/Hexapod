"""Checks for live gait settings and independent simulator sessions."""
import unittest
from unittest.mock import patch

import tests  # noqa: F401, config stances instead of the saved ones
from robot import config as cfg
from robot.drive import parameter_specs
from robot.gait import gait_settings
from robot.motion import initial_state, step_motion
from robot.preview import simulate


def swing_phase(fraction, leg="rf", gait="trot"):
    """Global phase at which the leg has done `fraction` of its swing."""
    settings = gait_settings(gait)
    return (settings["swing_ratio"] * fraction - settings["phase_offsets"][leg]) % 1


class GaitParameterTests(unittest.TestCase):
    def test_dpad_height_press_hold_release_and_reverse(self):
        h, step = cfg.z_height, cfg.HEIGHT_STEP
        request = {}
        heights = []
        for dpad in (1, 1, 0, 1, 0, -1):
            frame = simulate({**request, "dpad": dpad})
            heights.append(frame["z_height"])
            self.assertEqual(frame["ground"], frame["z_height"])
            for leg in frame["legs"].values():
                self.assertEqual(leg["target"][2], frame["z_height"])
            request = {"z_height": frame["z_height"], "previous_dpad": frame["previous_dpad"]}
        self.assertEqual(heights, [h - step, h - step, h - step, h - 2 * step, h - 2 * step, h - step])
        self.assertEqual(simulate({})["z_height"], cfg.z_height)

    def test_dpad_height_limits_and_unreachable_change(self):
        for height, dpad in ((cfg.HEIGHT_LIMITS[0], 1), (cfg.HEIGHT_LIMITS[1], -1)):
            self.assertEqual(simulate({"z_height": height, "dpad": dpad})["z_height"], height)
        with patch.object(cfg, "HEIGHT_STEP", 500), patch.object(cfg, "HEIGHT_LIMITS", (-500, 0)):
            frame = simulate({"z_height": -40, "dpad": 1})
            self.assertEqual(frame["z_height"], -40)
            self.assertEqual(frame["previous_dpad"], 1)

    def test_rejects_invalid_dpad_values(self):
        for key in ("dpad", "previous_dpad"):
            for value in (-2, .5, float("nan"), "1", True):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    simulate({key: value})

    def test_live_settings_change_phase_and_trajectory(self):
        # A quarter into the swing: a quarter of the stride from the back, sin(45°) up.
        phase = swing_phase(.25)
        frame = simulate({"x": 1, "phase": phase, "ramp": 1,
                          "trot_gait_speed": 2, "step_length": 80, "step_height": 20})
        self.assertAlmostEqual(frame["phase"], (phase + .04) % 1)
        target = frame["legs"]["rf"]["target_world"]
        start = simulate({})["legs"]["rf"]["target_world"]
        self.assertAlmostEqual(target[0] - start[0], -20)
        self.assertAlmostEqual(target[2] - start[2], 20 * 2 ** -.5)

    def test_zero_settings_and_session_isolation(self):
        request = {"x": 1, "phase": .125, "ramp": 1}
        before = simulate(request)
        stopped = simulate({**request, "trot_gait_speed": 0, "step_length": 0, "step_height": 0})
        self.assertEqual(stopped["phase"], .125)
        for name, leg in stopped["legs"].items():
            for actual, expected in zip(leg["target_world"], simulate({})["legs"][name]["target_world"]):
                self.assertAlmostEqual(actual, expected)
        self.assertEqual(simulate(request), before)
        state, frame = step_motion(initial_state(), 1, 0, .02)
        default = simulate({"x": 1})
        self.assertEqual(default["phase"], state["phase"])
        self.assertEqual(default["legs"]["rf"]["target"], frame["legs"]["rf"]["target"])

    def test_parameter_defaults_and_validation(self):
        specs = parameter_specs()
        for name, spec in specs.items():
            self.assertEqual(spec["default"], getattr(cfg, name))
            for value in (spec["min"] - 1, spec["max"] + 1, float("nan"), float("inf"), "invalid"):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    simulate({name: value})
        defaults = {name: spec["default"] for name, spec in specs.items()}
        self.assertEqual(simulate(defaults), simulate({}))

    def test_common_height_preserves_individual_xy_and_sessions(self):
        starts = {name: (i * 5, 150 + i * 4, cfg.z_height)
                  for i, name in enumerate(cfg.LEGS)}
        with patch.dict(cfg.p_start, starts):
            before = simulate({})
            frame = simulate({"z_height": -80})
            self.assertEqual(frame["ground"], -80)
            for name, leg in frame["legs"].items():
                self.assertEqual(leg["target"], (*starts[name][:2], -80))
                self.assertEqual(leg["target_world"][2], cfg.LEG_ORIGINS[name][2] - 80)
            self.assertEqual(simulate({}), before)
            self.assertEqual(cfg.p_start, starts)

    def test_height_default_and_swing(self):
        normal = {**cfg.STANCES["normal"], "z_height": -65}
        with (patch.object(cfg, "z_height", -65),
              patch.object(cfg, "STANCES", {**cfg.STANCES, "normal": normal})):
            self.assertEqual(parameter_specs()["z_height"]["default"], -65)
            self.assertEqual(simulate({})["ground"], -65)
            _, frame = step_motion(initial_state(), 0, 0, .02)
            for leg in frame["legs"].values():
                self.assertEqual(leg["target"][2], -65)
        # Mid-swing rf is at full step height; its diagonal partner's pair stays down.
        frame = simulate({"z_height": -80, "phase": swing_phase(.5), "ramp": 1,
                          "x": 1, "step_height": 20})
        self.assertAlmostEqual(frame["legs"]["rf"]["target"][2], -60)
        self.assertAlmostEqual(frame["legs"]["lf"]["target"][2], -80)

    def test_rear_offsets_mirror_front_and_world_coordinates(self):
        before = simulate({})
        settings = {"x_offset_front": 25, "y_offset_front": 140, "z_height": -60}
        frame = simulate(settings)
        for name, leg in frame["legs"].items():
            x, y = (25, 140) if name.endswith("f") else (-25, 140)
            self.assertEqual(leg["target"], (x, y, -60))
            origin = cfg.LEG_ORIGINS[name]
            self.assertEqual(leg["target_world"],
                             [origin[0] + x, origin[1] + (y if name.startswith("l") else -y),
                              origin[2] - 60])
        self.assertEqual(simulate({}), before)
        # While walking the offsets move the world foot path by the same amount.
        moving = simulate({**settings, "phase": .125, "ramp": 1, "x": 1})
        baseline = simulate({"phase": .125, "ramp": 1, "x": 1, "z_height": -60})
        for name in cfg.LEGS:
            x, y = (25, 140) if name.endswith("f") else (-25, 140)
            side = 1 if name.startswith("l") else -1
            a, b = moving["legs"][name]["target_world"], baseline["legs"][name]["target_world"]
            self.assertAlmostEqual(a[0] - b[0], x - cfg.p_start[name][0])
            self.assertAlmostEqual(a[1] - b[1], side * (y - cfg.p_start[name][1]))
            self.assertAlmostEqual(a[2], b[2])


if __name__ == "__main__":
    unittest.main()
