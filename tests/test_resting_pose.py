"""Body tilt of a rigid robot resting on flat ground (Servos mode)."""
import unittest

from robot.body import pose_point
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


if __name__ == "__main__":
    unittest.main()
