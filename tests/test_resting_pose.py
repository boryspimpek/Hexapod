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

    def test_feet_at_the_height_of_the_belly_touch_together_with_it(self):
        # Like the saved "zero": the feet are the undersides of the rubber, not the tibia ends.
        frame = self.frame(cfg.z_height + cfg.BODY_BOTTOM_BELOW_COXA)
        self.assertAlmostEqual(frame["ground"], -cfg.BODY_BOTTOM_BELOW_COXA)
        self.assertEqual(len(frame["support"]["body"]), 4)
        self.assertEqual(sorted(frame["support"]["feet"]), ["lf", "lr", "rf", "rr"])

    def test_height_is_the_distance_from_the_coxa_axes_to_the_floor(self):
        support = simulator.simulate({"z_height": -50})["support"]
        self.assertAlmostEqual(support["com"][2] - support["com_ground"][2], 50)
        # Angles that put the ends of the tibiae 50 mm below the axes: the rubber is lower.
        foot = simulator.joint_points("lf", (90, 124.4, 95.38))[3]
        self.assertAlmostEqual(foot[2], -50 - cfg.FOOT_HEIGHT, delta=.05)

    def test_standing_robot_does_not_touch_with_the_body(self):
        frame = self.frame(0)
        self.assertEqual(frame["support"]["body"], [])
        self.assertEqual(sorted(frame["support"]["feet"]), ["lf", "lr", "rf", "rr"])


class DriveBodySupportTests(unittest.TestCase):
    """Drive mode: the robot sits down on the underside of the body, like in Pose mode."""
    BOTTOM = -cfg.BODY_BOTTOM_BELOW_COXA

    def walk(self, frames, **data):
        state, history = {}, []
        for _ in range(frames):
            frame = simulator.simulate({**state, **data})
            state = {key: frame[key] for key in
                     ("phase", "ramp", "direction", "turn", "stride", "turn_stride", "reverse",
                      "gait", "requested_gait", "odometry", "body_pose", "contacts")}
            history.append(frame)
        return history

    def test_lowered_body_stops_at_its_underside(self):
        for height in (-60, -30, -20, 0, 40):
            with self.subTest(height=height):
                frame = simulator.simulate({"z_height": height})
                self.assertAlmostEqual(frame["ground"], min(height, self.BOTTOM))
                self.assertEqual(frame["z_height"], height)
                self.assertAlmostEqual(frame["body_rotation"][0], 0)
                self.assertAlmostEqual(frame["body_rotation"][1], 0)
                lying = height > self.BOTTOM
                self.assertEqual(len(frame["support"]["body"]), 4 if lying else 0)
                self.assertEqual(len(frame["support"]["feet"]), 0 if lying else 4)

    def test_same_rest_as_pose_mode(self):
        for data in ({"z_height": 0}, {"z_height": -20}, {"r1": True, "x": 1},
                     {"r1": True, "x": -1, "y": .6, "z_height": -35}):
            with self.subTest(data):
                drive = simulator.simulate(data)
                commands = {}
                for leg, joints in cfg.LEGS.items():
                    for joint, (sid, inverted, _, trim) in joints.items():
                        angle = drive["legs"][leg]["geometric_angles"][joint]
                        commands[sid] = (180 - angle if inverted else angle) + trim
                pose = simulator.manual_frame({"current": commands, "target": commands,
                                               "sending": False})
                self.assertTrue(drive["support"]["body"])
                for a, b in zip(drive["body_rotation"], pose["body_rotation"]):
                    self.assertAlmostEqual(a, b)
                self.assertAlmostEqual(drive["ground"], pose["ground"])
                for key in ("feet", "body"):
                    self.assertEqual(drive["support"][key], pose["support"][key])

    def test_nothing_sinks_below_the_floor_and_motion_is_continuous(self):
        for height in (-60, -50, -35, -20):
            for roll in (0, .5, -1):
                previous, contacts = None, None
                for step in range(101):
                    frame = simulator.simulate({"r1": True, "x": step / 100, "y": roll,
                                                "z_height": height, "contacts": contacts})
                    contacts = frame["contacts"]
                    tilt = frame["body_rotation"][:2]
                    angles = {name: list(leg["geometric_angles"].values())
                              for name, leg in frame["legs"].items()}
                    bottom = [pose_point(p, frame["body_offset"], *tilt)[2]
                              for p in simulator.underside(angles).values()]
                    feet = [leg["points"][3][2] for leg in frame["legs"].values()]
                    self.assertGreaterEqual(min(bottom + feet), frame["ground"] - 1e-6)
                    now = (*tilt, frame["ground"])
                    if previous is not None:
                        for a, b in zip(previous, now):
                            self.assertLess(abs(a - b), 1.5, (height, roll, step))
                    previous = now

    def test_tilted_robot_touches_with_a_coxa_first(self):
        frame = simulator.simulate({"r1": True, "x": 1, "z_height": -35})
        self.assertIn("coxa_rf", frame["support"]["body"])
        self.assertFalse({"body_fr", "body_rr"} & set(frame["support"]["body"]))

    def test_legs_do_not_push_a_lying_robot(self):
        walking = self.walk(75, x=1)
        self.assertGreater(walking[-1]["odometry"]["position"][0], 50)
        for gait in ("trot", "crawl"):
            # The body stays where it lies, also when the planner "shifts" it.
            places = [[p + o for p, o in zip(frame["odometry"]["position"], frame["body_offset"])]
                      for frame in self.walk(150, x=1, right_x=.5, z_height=-15, gait=gait,
                                             requested_gait=gait)]
            for place in places:
                self.assertAlmostEqual(place[0], places[0][0])
                self.assertAlmostEqual(place[1], places[0][1])

    def test_standing_up_again_walks_on(self):
        state = self.walk(20, z_height=0)[-1]
        frame = simulator.simulate({"z_height": -50, "odometry": state["odometry"],
                                    "contacts": state["contacts"]})
        self.assertEqual(frame["odometry"]["position"], [0, 0])
        self.assertEqual(sorted(frame["contacts"]), ["lf", "lr", "rf", "rr"])


if __name__ == "__main__":
    unittest.main()
