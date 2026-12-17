"""Stances Low / Normal / High: saved values and the change between them, leg by leg."""
import itertools
import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robot import config as cfg, stances
from robot.drive import parameter_specs, resolve_pose_request
from robot.kinematics import forward_kinematics
from robot.motion import JOINT_NAMES
from robot.pose_hold import is_busy
from robot.preview import simulate
from robot.servo_driver import ServoDriver
from robot.servos import correct_angle
from robot.stability import convex_hull, stability_margin
from tests.test_live_drive import DT, LiveDriveCase
from tests.test_pose_hold import PAW, STATE, request

LOW, NORMAL, HIGH = ({key: float(value) for key, value in stance.items()}
                     for stance in cfg.STANCES.values())
SERVO_STEP = cfg.STANCE_CHANGE_SERVO_SPEED * DT


def ground_feet(angles, body):
    """Feet {leg: (x, y, z)} over the ground, for a body shifted by `body`."""
    feet = {}
    for leg, joints in angles.items():
        x, y, z = forward_kinematics([joints[j] for j in JOINT_NAMES], cfg.l_coxa, cfg.l_femur,
                                     cfg.l_tibia, mount_angle=cfg.COXA_MOUNT_ANGLES[leg])[3]
        origin, side = cfg.LEG_ORIGINS[leg], 1 if leg.startswith("l") else -1
        feet[leg] = (origin[0] + x + body[0], origin[1] + side * y + body[1], z)
    return feet


class StanceFileTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.file = Path(folder.name) / "stances.json"

    def test_config_stances_until_something_is_saved(self):
        self.assertEqual(stances.load_stances(self.file),
                         {"low": LOW, "normal": NORMAL, "high": HIGH})
        self.assertEqual(NORMAL, {key: getattr(cfg, key) for key in stances.KEYS})

    def test_saved_stance_replaces_the_one_from_the_config(self):
        wide = {"x_offset_front": 120, "y_offset_front": 110, "z_height": -55}
        stances.save_stance("low", {**wide, "step_length": 100}, self.file)
        self.assertEqual(list(stances.load_stances(self.file).items()),
                         [("low", wide), ("normal", NORMAL), ("high", HIGH)])

    def test_bad_stances_are_not_saved(self):
        for name, stance in (("top", LOW), (None, LOW), ("low", {}), ("low", None),
                             ("low", {**LOW, "z_height": "1"}), ("low", {**LOW, "z_height": math.nan}),
                             ("low", {**LOW, "x_offset_front": 250})):  # out of reach
            with self.subTest(name=name, stance=stance), self.assertRaises(ValueError):
                stances.save_stance(name, stance, self.file)
        self.assertFalse(self.file.exists())
        for text in ("{", "[]", '{"low": {"z_height": 1}}'):
            self.file.write_text(text, encoding="utf-8")
            with self.subTest(text), self.assertRaises(ValueError):
                stances.load_stances(self.file)

    def test_normal_is_the_start_pose_of_the_simulator(self):
        stances.save_stance("normal", HIGH, self.file)
        saved = patch.object(stances, "STANCES_FILE", self.file)
        saved.start()
        self.addCleanup(saved.stop)
        specs = parameter_specs()
        self.assertEqual({key: specs[key]["default"] for key in stances.KEYS}, HIGH)
        driver = ServoDriver()
        driver.load_start_pose()
        for leg, joints in stances.stance_legs(HIGH).items():
            for joint, angle in joints.items():
                sid = cfg.LEGS[leg][joint][cfg.SERVO_ID]
                self.assertAlmostEqual(driver.target[sid], correct_angle(sid, angle))


class StepByStepTests(unittest.TestCase):
    def test_one_leg_at_a_time_and_the_others_stay_where_they_stand(self):
        for start, end in itertools.permutations((LOW, NORMAL, HIGH), 2):
            with self.subTest(start=start, end=end):
                previous, stepped = None, []
                for i in range(401):
                    angles, body = stances.change_at(start, end, i / 400)
                    feet = ground_feet(angles, body)
                    floor = min(foot[2] for foot in feet.values())
                    lifted = [leg for leg, foot in feet.items() if foot[2] > floor + .01]
                    self.assertLessEqual(len(lifted), 1)
                    stepped += [leg for leg in lifted if leg not in stepped]
                    support = convex_hull([feet[leg][:2] for leg in feet if leg not in lifted])
                    self.assertGreater(stability_margin(support, body), cfg.STANCE_CHANGE_MARGIN - .5)
                    for leg in feet:
                        if previous and leg not in lifted:
                            self.assertLess(math.dist(feet[leg][:2], previous[leg][:2]), .1)
                    previous = feet
                self.assertEqual(stepped, list(stances.ORDER))
                for part, stance in ((0, start), (1, end)):
                    angles, body = stances.change_at(start, end, part)
                    self.assertEqual(body, (0, 0))
                    for leg, joints in stances.stance_legs(stance).items():
                        for joint, angle in joints.items():
                            self.assertAlmostEqual(angles[leg][joint], angle)

    def test_height_alone_needs_no_steps(self):
        low = {**NORMAL, "z_height": -80.0}
        for i in range(21):
            angles, body = stances.change_at(NORMAL, low, i / 20)
            feet = ground_feet(angles, body)
            for leg, foot in ground_feet(stances.stance_legs(NORMAL), (0, 0)).items():
                self.assertLess(math.dist(feet[leg][:2], foot[:2]), 1e-6)
        self.assertEqual(stances.change_seconds(NORMAL, low), cfg.POSE_TRANSITION_SECONDS)

    def test_slower_when_a_servo_would_be_too_fast(self):
        with patch.object(cfg, "STANCE_CHANGE_SECONDS", .1):
            self.assertGreater(stances.change_seconds(LOW, HIGH), 2)


class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.state, self.frame, self.frames = {}, None, []
        self.sliders = dict(NORMAL)

    def run_for(self, seconds, **data):
        once = {key: data.pop(key) for key in ("stance", "pose_request", "leave_pose", "stop_pose")
                if key in data}
        if "stance" in once:
            once = {"pose_request": {"stance": once["stance"]}}
        for _ in range(round(seconds / DT)):
            request = {**self.state, **self.sliders, **data, **once}
            if "stance" in once.get("pose_request", {}):
                request = resolve_pose_request(request)
            self.frame, once = simulate(request), {}
            self.sliders.update(self.frame["stance"] or {})
            self.state = json.loads(json.dumps({key: self.frame[key] for key in STATE}))
            self.frames.append(self.frame)
        return self.frame

    def assert_stance(self, stance):
        for leg, joints in stances.stance_legs(stance).items():
            for joint, angle in joints.items():
                self.assertAlmostEqual(self.frame["legs"][leg]["geometric_angles"][joint], angle,
                                       delta=1e-6)

    def largest_step(self):
        return max(abs(b["robot_servos"][sid] - a["robot_servos"][sid])
                   for a, b in zip(self.frames, self.frames[1:]) for sid in a["robot_servos"])

    def world_feet(self, frame):
        """Feet as they are drawn: with the position of the robot on the ground."""
        center, position = frame["reference_center"], frame["odometry"]["position"]
        c, s = math.cos(frame["odometry"]["yaw"]), math.sin(frame["odometry"]["yaw"])
        return {leg: (position[0] + c * (x - center[0]) - s * (y - center[1]),
                      position[1] + s * (x - center[0]) + c * (y - center[1]))
                for leg, (x, y, _) in ((leg, data["points"][3]) for leg, data in frame["legs"].items())}

    def test_change_ends_in_the_new_stance_and_moves_the_sliders(self):
        self.run_for(.1)
        for name, stance in (("low", LOW), ("high", HIGH), ("normal", NORMAL)):
            self.run_for(DT, stance=name)
            self.assertEqual(self.sliders, stance)
            self.assertTrue(is_busy(self.frame["pose"]))
            self.run_for(cfg.STANCE_CHANGE_SECONDS - .1)
            self.assertTrue(is_busy(self.frame["pose"]))
            self.run_for(.1)
            self.assertIsNone(self.frame["pose"])
            self.assertIsNone(self.frame["stance"])
            self.assertEqual(self.frame["z_height"], stance["z_height"])
            self.assert_stance(stance)
        self.assertLessEqual(self.largest_step(), SERVO_STEP * 1.05)
        self.assertEqual(self.frame["odometry"]["position"], [0, 0])
        for frame in self.frames:
            self.assertGreaterEqual(len(frame["support"]["feet"]), 3)
            self.assertLess(max(map(abs, frame["body_rotation"])), .5)
            if frame["stance"]:
                self.assertGreater(frame["support"]["margin"], cfg.STANCE_CHANGE_MARGIN - 1)

    def test_walking_robot_stops_changes_and_walks_on(self):
        for gait in cfg.GAITS:
            with self.subTest(gait):
                self.setUp()
                walk = {"x": 1.0, "gait": gait, "requested_gait": gait}
                self.run_for(1.3, **walk)
                self.run_for(DT, stance="high", **walk)
                self.assertEqual(self.sliders, NORMAL)  # still finishing the step
                self.frames.clear()
                self.run_for(cfg.STANCE_CHANGE_SECONDS + .5, **walk)
                for frame in self.frames:
                    if frame["ramp"] > 0 and is_busy(frame["pose"]):
                        self.assertIsNone(frame["stance"])
                self.assertEqual(self.sliders, HIGH)
                self.run_for(1, **walk)
                self.assertIsNone(self.frame["pose"])
                self.assertEqual(self.frame["ramp"], 1)
                standing = [f for f in self.frames if f["stance"]]
                self.frames = standing
                self.assertLessEqual(self.largest_step(), SERVO_STEP * 1.05)

    def test_controls_are_locked_on_the_way(self):
        self.run_for(1, stance="low")
        for controls in ({"dpad": 1}, {"gait_button": True}, {"leave_pose": True}, {"right_x": 1, "r1": True}):
            self.run_for(.1, **controls)
            self.assertEqual(self.frame["pose"]["kind"], "stance")
            self.assertEqual(self.sliders, LOW)
            self.assertEqual(self.frame["requested_gait"], cfg.DEFAULT_GAIT)
        self.run_for(cfg.STANCE_CHANGE_SECONDS)
        self.assert_stance(LOW)

    def test_shifted_body_comes_back_first(self):
        self.run_for(1.5, right_x=1.0, right_y=1.0, r1=True)
        self.frames.clear()
        self.run_for(DT, stance="low")
        self.assertIsNone(self.frame["stance"])
        self.run_for(cfg.STANCE_CHANGE_SECONDS + 2)
        self.assert_stance(LOW)
        self.assertLessEqual(self.largest_step(), 2 * SERVO_STEP)

    def test_stop_freezes_the_robot_and_the_picture(self):
        for moment in (.3, 1, 2.1, 3.9):
            with self.subTest(moment):
                self.setUp()
                self.run_for(1, right_x=1.0)  # turned, so the body shift is not along the axes
                self.run_for(.5)
                self.run_for(moment, stance="high")
                before = self.frame
                self.run_for(.5, stop_pose=True)
                self.assertEqual(self.frame["pose"]["kind"], "stopped")
                for sid, angle in before["robot_servos"].items():
                    self.assertAlmostEqual(self.frame["robot_servos"][sid], angle, places=3)
                feet = self.world_feet(self.frame)
                for leg, point in self.world_feet(before).items():
                    self.assertLess(math.dist(point, feet[leg]), .5)
                self.assertEqual(self.sliders, HIGH)
                # As after any stop: the next press only goes back to the start pose.
                self.run_for(2, stance="low")
                self.assertEqual(self.frame["pose"]["kind"], "start")
                self.assert_stance(NORMAL)
                self.run_for(2, stance="low")
                self.assertEqual(self.sliders, LOW)

    def test_stop_before_the_change_began_cancels_it(self):
        self.run_for(1, x=1)
        self.run_for(DT, x=1, stance="low")
        self.run_for(1, stop_pose=True)
        self.assertIsNone(self.frame["pose"])
        self.assertEqual(self.sliders, NORMAL)

    def test_held_pose_goes_to_the_stance_with_all_legs(self):
        self.run_for(1.5, **request(PAW, "paw"))
        self.frames.clear()
        self.run_for(DT, stance="low")
        self.assertEqual(self.sliders, LOW)
        self.run_for(cfg.POSE_TRANSITION_SECONDS + .5)
        self.assertIsNone(self.frame["pose"])
        self.assert_stance(LOW)
        self.assertLessEqual(self.largest_step(), cfg.SERVO_PANEL_MAX_SPEED * DT + 1e-6)

    def test_change_out_of_reach_is_refused(self):
        self.sliders = {"x_offset_front": 0.0, "y_offset_front": 0.0, "z_height": -40.0}
        for bad in ({"stance": "low"}, {"stance": "top"}, {"stance": None}):
            with self.subTest(bad), self.assertRaises(ValueError):
                resolve_pose_request({**self.sliders, "pose_request": bad})

    def test_bad_state_is_refused(self):
        self.run_for(1, stance="low")
        for bad in ({"stance": None}, {"stance": {}}, {"stance": {"from": LOW}}, {"kind": "pose"},
                    {"stance": {"from": LOW, "to": {**LOW, "z_height": None}}}, {"stance": 5}):
            with self.subTest(bad), self.assertRaises(ValueError):
                simulate({"pose": {**self.state["pose"], **bad}})


class LiveTests(LiveDriveCase):
    def setUp(self):
        super().setUp()
        self.sliders = dict(NORMAL)

    def request(self, name="frame", **data):
        response = super().request(name, **{**getattr(self, "sliders", {}), **data})
        self.sliders.update(response.get("stance") or {})
        return response

    def assert_sent(self, stance):
        for leg, joints in stances.stance_legs(stance).items():
            for joint, angle in joints.items():
                sid = cfg.LEGS[leg][joint][cfg.SERVO_ID]
                self.assertAlmostEqual(self.socket.sent[-1][sid], correct_angle(sid, angle), delta=.0501)

    def test_robot_changes_the_stance_and_walks_on(self):
        self.start()
        self.run_for(1, x=1)
        self.request(pose_request={"stance": "low"}, x=1)
        self.socket.sent.clear()
        self.run_for(cfg.STANCE_CHANGE_SECONDS + .4)
        self.assertEqual(self.sliders, LOW)
        self.assertIsNone(self.live.frame["pose"])
        self.assert_sent(LOW)
        self.assertEqual(self.run_for(1, x=1)["ramp"], 1)

    def test_old_values_from_the_browser_do_not_bring_the_stance_back(self):
        self.start()
        self.request(pose_request={"stance": "high"})
        self.tick()
        for _ in range(5):  # sent before the page has seen the change
            super().request(**NORMAL)
            self.tick()
        self.run_for(cfg.STANCE_CHANGE_SECONDS + .2)
        self.assert_sent(HIGH)
        self.assertLessEqual(self.largest_jump(), SERVO_STEP * 1.05 + .11)

    def test_change_pressed_while_a_slider_is_still_catching_up(self):
        self.start()
        self.sliders["z_height"] = -100.0
        self.run_for(.04)
        self.request(pose_request={"stance": "low"})
        self.run_for(cfg.STANCE_CHANGE_SECONDS + .2)
        self.assert_sent(LOW)
        self.assertLessEqual(self.largest_jump(), SERVO_STEP * 1.05 + .11)

    def test_stop_and_the_way_back(self):
        self.start()
        self.request(pose_request={"stance": "high"})
        self.run_for(1.3)
        self.request(stop_pose=True)
        self.run_for(.1)
        stopped = self.socket.sent[-1]
        self.run_for(1)
        self.assertEqual(self.socket.sent[-1], stopped)
        self.run_for(2, x=1)
        self.assert_sent(NORMAL)


if __name__ == "__main__":
    unittest.main()
