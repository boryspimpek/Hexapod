"""Body tilt of a rigid robot resting on flat ground (Servos mode)."""
import unittest

import simulator
from robot import config as cfg
from robot.body import pose_point
from robot.servo_driver import ServoDriver
from robot.stability import resting_pose

COM = (0.0, 0.0, 0.0)
SQUARE = {"lf": (100, 80, -100), "rf": (100, -80, -100),
          "lr": (-100, 80, -100), "rr": (-100, -80, -100)}


def world_heights(feet, pose):
    return {name: pose_point(p, (0, 0, 0), pose["roll"], pose["pitch"])[2]
            for name, p in feet.items()}


class RestingPoseTests(unittest.TestCase):
    def test_level_feet_keep_body_level_on_four_legs(self):
        pose = resting_pose(SQUARE, COM)
        self.assertAlmostEqual(pose["roll"], 0.0)
        self.assertAlmostEqual(pose["pitch"], 0.0)
        self.assertEqual(sorted(pose["contacts"]), ["lf", "lr", "rf", "rr"])
        self.assertFalse(pose["tipping"])

    def test_contacts_share_the_ground_and_others_stay_above(self):
        feet = dict(SQUARE, rf=(100, -80, -115))
        pose = resting_pose(feet, COM)
        heights = world_heights(feet, pose)
        ground = min(heights.values())
        for name in pose["contacts"]:
            self.assertAlmostEqual(heights[name], ground, places=6)
        self.assertEqual(len(pose["contacts"]), 3)
        self.assertIn("rf", pose["contacts"])
        self.assertGreater(pose["margin"], 0)

    def test_foot_raised_above_body_does_not_flip_robot_over(self):
        # Stopa LF ponad środkiem ciężkości: płaszczyzna przez nią i dwie stopy
        # prawej strony wyglądała na stabilną podłogę "do góry nogami".
        # Stopy z trybu Servos: wysokość -20 mm, komenda LF tibia 10.
        feet = {"lf": (214, 194, 139), "rf": (189, -169, -30),
                "lr": (-189, 169, -30), "rr": (-189, -169, -30)}
        pose = resting_pose(feet, COM)
        self.assertLess(abs(pose["roll"]), 90)
        self.assertLess(abs(pose["pitch"]), 90)

    def test_points_within_tolerance_do_not_widen_support(self):
        # Korpus płasko (4 narożniki), stopy 3 mm wyżej: poza tolerancją 2.95 mm.
        # Przechylona płaszczyzna przez lewe stopy i lewy brzeg korpusu ma prawe
        # narożniki 3 * 138/141 = 2.94 mm nad sobą, czyli W tolerancji: "pożyczała"
        # je do wielokąta i wygrywała marginesem z leżeniem na płasko.
        feet = {"lf": (230, 210, -23), "rf": (230, -210, -23),
                "lr": (-230, 210, -23), "rr": (-230, -210, -23),
                "fl": (104, 69, -26), "fr": (104, -69, -26),
                "rl": (-104, 69, -26), "rr_": (-104, -69, -26)}
        pose = resting_pose(feet, COM, tolerance=2.95)
        self.assertAlmostEqual(pose["roll"], 0.0)
        self.assertAlmostEqual(pose["pitch"], 0.0)

    def test_wobbly_table_keeps_the_previous_support(self):
        feet = dict(SQUARE, rf=(100, -80, -110))
        for previous in (["lf", "rf", "lr"], ["rf", "lr", "rr"]):
            self.assertEqual(resting_pose(feet, COM, previous=previous)["contacts"], previous)

    def test_lifted_leg_with_com_inside_triangle_stays_level(self):
        # Body shifted toward LR: CoM well inside the LF-LR-RR triangle.
        feet = dict(SQUARE, rf=(100, -80, -40))
        pose = resting_pose(feet, (-30, 30, 0))
        self.assertEqual(sorted(pose["contacts"]), ["lf", "lr", "rr"])
        self.assertAlmostEqual(pose["roll"], 0.0)
        self.assertAlmostEqual(pose["pitch"], 0.0)


class BodySupportTests(unittest.TestCase):
    """Servos mode: robot lying on its belly rests on the body, not on raised legs."""

    def frame(self, offset, **commands):
        driver = ServoDriver()
        driver.set_height(offset)
        current = dict(driver.target)
        for joint, command in commands.items():
            current[cfg.LEGS["lf"][joint][cfg.SERVO_ID]] = command
        return simulator.manual_frame({"current": current, "target": current, "sending": False})

    def test_lying_body_stays_level_when_a_leg_is_raised(self):
        for commands in ({}, {"tibia": 0}, {"femur": 180}):
            with self.subTest(commands=commands):
                frame = self.frame(-60, **commands)
                self.assertAlmostEqual(frame["body_rotation"][0], 0.0)
                self.assertAlmostEqual(frame["body_rotation"][1], 0.0)
                self.assertEqual(len(frame["support"]["body"]), 4)
                self.assertEqual(frame["support"]["feet"], [])

    def test_standing_robot_does_not_touch_with_the_body(self):
        frame = self.frame(0)
        self.assertEqual(frame["support"]["body"], [])
        self.assertEqual(sorted(frame["support"]["feet"]), ["lf", "lr", "rf", "rr"])


if __name__ == "__main__":
    unittest.main()
