"""Pose library (poses.json) and synchronized transitions in the Servos mode."""

import json
import tempfile
import unittest
from pathlib import Path

import simulator
from robot import config as cfg
from robot import poses
from robot.motion import JOINT_NAMES
from robot.servo_driver import ServoDriver, command_to_geometric


class FakeLink:
    def close(self):
        pass


def make_driver():
    return ServoDriver(max_speed=100.0, lock_factory=FakeLink, socket_factory=lambda: None,
                       clock=lambda: 0.0)


def geometric(driver, key="target"):
    state = driver.snapshot(poll=False)[key]
    return {leg: {j: command_to_geometric(joints[j][cfg.SERVO_ID], state[joints[j][cfg.SERVO_ID]])
                  for j in JOINT_NAMES} for leg, joints in cfg.LEGS.items()}


class PoseLibraryTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.file = Path(self.dir.name) / "poses.json"

    def tearDown(self):
        self.dir.cleanup()

    def test_missing_file_is_empty_library(self):
        self.assertEqual(poses.load_poses(self.file), {})

    def test_save_load_roundtrip_with_feet(self):
        legs = geometric(make_driver())
        poses.save_pose(" stand ", legs, self.file)
        data = json.loads(self.file.read_text(encoding="utf-8"))
        self.assertEqual(data["version"], poses.FORMAT_VERSION)
        self.assertIn("stand", data["poses"])
        self.assertEqual(set(data["poses"]["stand"]["feet"]), set(cfg.LEGS))
        loaded = poses.get_pose("stand", self.file)
        for leg in cfg.LEGS:
            for joint in JOINT_NAMES:
                self.assertAlmostEqual(loaded[leg][joint], legs[leg][joint], places=2)

    def test_rejects_bad_names_and_incomplete_legs(self):
        legs = geometric(make_driver())
        for name in ("", "a/b", None, "x" * 41):
            with self.assertRaises(ValueError):
                poses.save_pose(name, legs, self.file)
        del legs["lf"]
        with self.assertRaises(ValueError):
            poses.save_pose("broken", legs, self.file)
        with self.assertRaises(ValueError):
            poses.get_pose("nope", self.file)

    def test_delete(self):
        legs = geometric(make_driver())
        poses.save_pose("a", legs, self.file)
        poses.save_pose("b", legs, self.file)
        self.assertEqual(sorted(poses.delete_pose("a", self.file)), ["b"])
        with self.assertRaises(ValueError):
            poses.delete_pose("a", self.file)


class MoveToTests(unittest.TestCase):
    def shifted_pose(self, driver, delta):
        legs = geometric(driver)
        for angles in legs.values():
            angles["femur"] += delta
        return legs

    def test_all_servos_finish_together(self):
        driver = make_driver()
        start = dict(driver.current)
        legs = self.shifted_pose(driver, 10.0)
        legs["lf"]["coxa"] += 5.0  # different travel per servo
        duration, clamped = driver.move_to(legs, 2.0)
        self.assertEqual(duration, 2.0)
        self.assertEqual(clamped, [])
        end = dict(driver.target)
        driver.step(1.0)  # half time: smoothstep = 0.5 for every servo
        for sid in start:
            if end[sid] != start[sid]:
                progress = (driver.current[sid] - start[sid]) / (end[sid] - start[sid])
                self.assertAlmostEqual(progress, 0.5)
        self.assertTrue(driver.snapshot(poll=False)["playing"])
        driver.step(1.0)
        self.assertEqual(driver.current, end)
        self.assertFalse(driver.snapshot(poll=False)["playing"])

    def test_duration_is_stretched_to_respect_max_speed(self):
        driver = make_driver()
        duration, _ = driver.move_to(self.shifted_pose(driver, 20.0), 0.0)
        self.assertAlmostEqual(duration, 1.5 * 20.0 / driver.max_speed)

    def test_slider_cancels_transition(self):
        driver = make_driver()
        driver.move_to(self.shifted_pose(driver, 20.0), 5.0)
        sid = cfg.LEGS["lf"]["femur"][cfg.SERVO_ID]
        driver.set_targets({sid: driver.target[sid]})
        self.assertFalse(driver.snapshot(poll=False)["playing"])

    def test_reports_clamped_joints(self):
        driver = make_driver()
        legs = geometric(driver)
        legs["rf"]["tibia"] += 1000.0
        _, clamped = driver.move_to(legs, 1.0)
        self.assertEqual(clamped, ["rf/tibia"])

    def test_rejects_bad_duration(self):
        driver = make_driver()
        for duration in (-1, float("nan"), "1", None):
            with self.assertRaises(ValueError):
                driver.move_to(geometric(driver), duration)


class SimulatorPoseEndpointTests(unittest.TestCase):
    def test_save_then_play_through_server(self):
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "poses.json"
            driver = make_driver()
            original = geometric(driver)
            frame = simulator.servo_request("/api/servos/save-pose", {"name": "start"}, driver, file)
            self.assertEqual(frame["poses"], ["start"])
            sid = cfg.LEGS["lr"]["femur"][cfg.SERVO_ID]
            driver.set_targets({sid: driver.target[sid] + 15.0})
            driver.step(10.0)
            frame = simulator.servo_request("/api/servos/play-pose",
                                            {"name": "start", "duration": 1.0}, driver, file)
            self.assertTrue(frame["playing"])
            self.assertIn("start", frame["notice"])
            driver.step(1.0)
            restored = geometric(driver, "current")
            for leg in cfg.LEGS:
                for joint in JOINT_NAMES:
                    self.assertAlmostEqual(restored[leg][joint], original[leg][joint], places=1)


if __name__ == "__main__":
    unittest.main()


class BodyHeightTests(unittest.TestCase):
    def feet(self, driver):
        from robot.kinematics import forward_kinematics
        return {leg: forward_kinematics([a[j] for j in JOINT_NAMES], cfg.l_coxa, cfg.l_femur,
                                        cfg.l_tibia, mount_angle=cfg.COXA_MOUNT_ANGLES[leg])[3]
                for leg, a in geometric(driver).items()}

    def test_raises_body_keeping_feet_in_place(self):
        driver = make_driver()
        before = self.feet(driver)
        self.assertEqual(driver.set_height(20), [])
        after = self.feet(driver)
        for leg in before:
            self.assertAlmostEqual(after[leg][0], before[leg][0], delta=0.2)
            self.assertAlmostEqual(after[leg][1], before[leg][1], delta=0.2)
            self.assertAlmostEqual(after[leg][2], before[leg][2] - 20, delta=0.2)
        self.assertEqual(driver.snapshot(poll=False)["height_offset"], 20.0)

    def test_offset_is_relative_to_base_and_zero_restores_it(self):
        driver = make_driver()
        start = driver.snapshot(poll=False)["target"]
        driver.set_height(-15)
        driver.set_height(10)
        driver.set_height(0)
        for sid, angle in driver.snapshot(poll=False)["target"].items():
            self.assertAlmostEqual(angle, start[sid], delta=0.1)

    def test_other_changes_reset_base(self):
        driver = make_driver()
        driver.set_height(15)
        driver.load_start_pose()
        self.assertEqual(driver.snapshot(poll=False)["height_offset"], 0.0)
        self.assertIsNone(driver.height_base)

    def test_unreachable_height_is_rejected_without_change(self):
        driver = make_driver()
        start = driver.snapshot(poll=False)["target"]
        with self.assertRaises(ValueError):
            driver.set_height(500)
        self.assertEqual(driver.snapshot(poll=False)["target"], start)

    def test_through_server(self):
        driver = make_driver()
        frame = simulator.servo_request("/api/servos/height", {"offset": 10}, driver)
        self.assertEqual(frame["height_offset"], 10.0)
