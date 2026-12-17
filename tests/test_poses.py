"""Pose library (poses.json) and synchronized transitions in the Servos mode."""

import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import simulator
from robot import config as cfg
from robot import poses
from robot.motion import JOINT_NAMES
from robot.config import FEMUR_OFFSET, TIBIA_OFFSET
from robot.kinematics import forward_kinematics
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


def foot_beyond_tibia_limit():
    """LF foot within reach, but the tibia servo would need 3° below its limit (any trim)."""
    _, _, (low, _), trim = cfg.LEGS["lf"]["tibia"]
    return list(forward_kinematics([90.0, 95.0, low - trim - 3.0], cfg.l_coxa, cfg.l_femur,
                                   cfg.l_tibia, mount_angle=cfg.COXA_MOUNT_ANGLES["lf"])[3])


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


def shifted(driver, delta, joint="femur"):
    legs = geometric(driver)
    for angles in legs.values():
        angles[joint] += delta
    return legs


class SequenceLibraryTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.file = Path(self.dir.name) / "poses.json"
        driver = make_driver()
        poses.save_pose("a", geometric(driver), self.file)
        poses.save_pose("b", shifted(driver, 10.0), self.file)

    def tearDown(self):
        self.dir.cleanup()

    def test_save_load_and_delete(self):
        steps = [{"pose": "a", "duration": 1}, {"pose": "b", "duration": 0.5}, {"pose": "a", "duration": 2}]
        poses.save_sequence(" wave ", steps, self.file)
        saved = poses.load_sequences(self.file)["wave"]["steps"]
        self.assertEqual([s["pose"] for s in saved], ["a", "b", "a"])
        self.assertEqual([s["duration"] for s in saved], [1.0, 0.5, 2.0])
        self.assertEqual(poses.delete_sequence("wave", self.file), {})
        with self.assertRaises(ValueError):
            poses.delete_sequence("wave", self.file)

    def test_rejects_bad_steps(self):
        for steps in ([], None, [{"pose": "nope", "duration": 1}], [{"pose": "a", "duration": -1}],
                      [{"pose": "a", "duration": float("nan")}], [{"pose": "a"}], ["a"]):
            with self.subTest(steps=steps), self.assertRaises(ValueError):
                poses.save_sequence("s", steps, self.file)
        with self.assertRaises(ValueError):
            poses.save_sequence("a/b", [{"pose": "a", "duration": 1}], self.file)

    def test_pose_used_by_sequence_cannot_be_deleted(self):
        poses.save_sequence("s", [{"pose": "b", "duration": 1}], self.file)
        with self.assertRaisesRegex(ValueError, "s"):
            poses.delete_pose("b", self.file)
        self.assertIn("b", poses.load_poses(self.file))
        poses.delete_pose("a", self.file)  # unused: still deletable

    def test_steps_follow_pose_by_name(self):
        poses.save_sequence("s", [{"pose": "b", "duration": 1}], self.file)
        legs = shifted(make_driver(), 25.0)
        poses.save_pose("b", legs, self.file)  # overwrite keeps the sequence
        self.assertIn("s", poses.load_sequences(self.file))
        resolved, duration, name = poses.resolve_steps(
            poses.load_sequences(self.file)["s"]["steps"], self.file)[0]
        self.assertEqual((duration, name), (1.0, "b"))
        self.assertAlmostEqual(resolved["lf"]["femur"], legs["lf"]["femur"], places=2)

    def test_reads_version_1_file(self):
        data = json.loads(self.file.read_text(encoding="utf-8"))
        self.file.write_text(json.dumps({"version": 1, "poses": data["poses"]}), encoding="utf-8")
        self.assertEqual(poses.load_sequences(self.file), {})
        self.assertEqual(sorted(poses.load_poses(self.file)), ["a", "b"])
        poses.save_sequence("s", [{"pose": "a", "duration": 1}], self.file)
        self.assertEqual(json.loads(self.file.read_text(encoding="utf-8"))["version"], 2)


class PlaySequenceTests(unittest.TestCase):
    def setUp(self):
        self.driver = make_driver()
        self.sid = cfg.LEGS["lf"]["femur"][cfg.SERVO_ID]
        self.home = self.driver.current[self.sid]
        self.steps = [(shifted(self.driver, 10.0), 1.0, "up"),
                      (shifted(self.driver, -10.0), 1.0, "down"),
                      (shifted(self.driver, 0.0), 1.0, "home")]

    def progress(self):
        sequence = self.driver.snapshot(poll=False)["sequence"]
        return None if sequence is None else (sequence["step"], sequence["pose"])

    def test_plays_steps_in_order_once(self):
        count, clamped = self.driver.play_sequence("s", self.steps)
        self.assertEqual((count, clamped), (3, []))
        seen = []
        for _ in range(40):
            seen.append(self.progress())
            self.driver.step(0.1)
        self.assertEqual([p for i, p in enumerate(seen) if p is not None and (i == 0 or seen[i - 1] != p)],
                         [(1, "up"), (2, "down"), (3, "home")])
        self.assertIsNone(self.progress())
        self.assertFalse(self.driver.snapshot(poll=False)["playing"])
        self.assertAlmostEqual(self.driver.current[self.sid], self.home)

    def test_each_step_starts_where_the_previous_ended(self):
        self.driver.play_sequence("s", self.steps)
        self.driver.step(1.0)
        self.assertEqual(self.progress(), (2, "down"))
        top = self.driver.current[self.sid]
        self.assertNotAlmostEqual(top, self.home)
        self.driver.step(0.0001)
        self.assertAlmostEqual(self.driver.current[self.sid], top, places=2)

    def test_slider_interrupts_sequence(self):
        self.driver.play_sequence("s", self.steps)
        self.driver.step(0.5)
        self.driver.set_targets({self.sid: self.driver.target[self.sid]})
        self.assertIsNone(self.progress())
        for _ in range(30):
            self.driver.step(0.1)
        self.assertIsNone(self.progress())

    def test_stop_freezes_in_place(self):
        self.driver.play_sequence("s", self.steps)
        self.driver.step(0.5)
        here = dict(self.driver.current)
        self.driver.stop()
        self.driver.step(1.0)
        self.assertEqual(self.driver.current, here)
        self.assertIsNone(self.progress())

    def test_single_pose_cancels_sequence(self):
        self.driver.play_sequence("s", self.steps)
        self.driver.move_to(geometric(self.driver), 1.0)
        self.assertIsNone(self.progress())

    def test_through_server_with_missing_pose(self):
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "poses.json"
            simulator.servo_request("/api/servos/save-pose", {"name": "a"}, self.driver, file)
            steps = [{"pose": "a", "duration": 0.5}, {"pose": "a", "duration": 0.5}]
            frame = simulator.servo_request("/api/servos/save-sequence",
                                            {"name": "s", "steps": steps}, self.driver, file)
            self.assertEqual(list(frame["sequences"]), ["s"])
            frame = simulator.servo_request("/api/servos/play-sequence",
                                            {"name": "s", "steps": steps}, self.driver, file)
            self.assertEqual(frame["sequence"]["count"], 2)
            self.assertIn("2 steps", frame["notice"])
            with self.assertRaises(ValueError):
                simulator.servo_request("/api/servos/play-sequence",
                                        {"steps": [{"pose": "gone", "duration": 1}]}, self.driver, file)
            frame = simulator.servo_request("/api/servos/stop", {}, self.driver, file)
            self.assertIsNone(frame["sequence"])


class FootPoseTests(unittest.TestCase):
    """Poses are stored as feet; angles come from IK when played back."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.file = Path(self.dir.name) / "poses.json"
        self.legs = geometric(make_driver())
        poses.save_pose("stand", self.legs, self.file)

    def tearDown(self):
        self.dir.cleanup()

    def set_foot(self, leg, point):
        data = json.loads(self.file.read_text(encoding="utf-8"))
        data["poses"]["stand"]["feet"][leg] = point
        self.file.write_text(json.dumps(data), encoding="utf-8")

    def foot(self, leg, angles, **lengths):
        sizes = {"l_coxa": cfg.l_coxa, "l_femur": cfg.l_femur, "l_tibia": cfg.l_tibia, **lengths}
        return forward_kinematics([angles[j] for j in JOINT_NAMES], sizes["l_coxa"], sizes["l_femur"],
                                  sizes["l_tibia"], mount_angle=cfg.COXA_MOUNT_ANGLES[leg])[3]

    def test_feet_are_the_source_of_truth(self):
        stored = json.loads(self.file.read_text(encoding="utf-8"))["poses"]["stand"]["feet"]["lf"]
        moved = [stored[0], stored[1], stored[2] + 10.0]
        self.set_foot("lf", moved)
        played = poses.get_pose("stand", self.file)
        for got, want in zip(self.foot("lf", played["lf"]), moved):
            self.assertAlmostEqual(got, want, places=6)
        self.assertNotAlmostEqual(played["lf"]["femur"], self.legs["lf"]["femur"], places=1)

    def test_longer_tibia_keeps_feet_in_place(self):
        before = {leg: self.foot(leg, self.legs[leg]) for leg in cfg.LEGS}
        with mock.patch.object(cfg, "l_tibia", cfg.l_tibia + 15.0):
            played = poses.get_pose("stand", self.file)
            for leg in cfg.LEGS:
                for got, want in zip(self.foot(leg, played[leg], l_tibia=cfg.l_tibia), before[leg]):
                    self.assertAlmostEqual(got, want, delta=0.02)
        self.assertNotAlmostEqual(played["lf"]["tibia"], self.legs["lf"]["tibia"], places=1)

    def test_unreachable_foot_is_rejected_on_playback(self):
        self.set_foot("rf", [400.0, 400.0, 0.0])
        with self.assertRaisesRegex(ValueError, "RF.*zasięgiem"):
            poses.get_pose("stand", self.file)
        with self.assertRaisesRegex(ValueError, "RF.*zasięgiem"):
            poses.resolve_steps([{"pose": "stand", "duration": 1.0}], self.file)

    def test_foot_needing_angle_beyond_servo_limit_is_rejected(self):
        self.set_foot("lf", foot_beyond_tibia_limit())
        with self.assertRaisesRegex(ValueError, "LF/tibia.*limit"):
            poses.get_pose("stand", self.file)

    def test_knee_in_the_other_configuration_is_not_saved(self):
        legs = {leg: dict(angles) for leg, angles in self.legs.items()}
        a = legs["lf"]
        x, y, z = self.foot("lf", a)
        alpha = math.degrees(math.atan2(math.hypot(x, y) - cfg.l_coxa,
                                        -z - cfg.FOOT_HEIGHT))
        beta = a["femur"] + FEMUR_OFFSET - alpha
        # Mirror the knee across the hip–foot line: same foot, other IK solution.
        legs["lf"] = {"coxa": a["coxa"], "femur": alpha - beta - FEMUR_OFFSET,
                      "tibia": 360.0 - a["tibia"] + 2 * TIBIA_OFFSET}
        for got, want in zip(self.foot("lf", legs["lf"]), (x, y, z)):
            self.assertAlmostEqual(got, want, places=6)
        with self.assertRaisesRegex(ValueError, "kolano LF"):
            poses.save_pose("flipped", legs, self.file)
        self.assertNotIn("flipped", poses.load_poses(self.file))

    def test_old_pose_without_feet_plays_from_angles(self):
        data = json.loads(self.file.read_text(encoding="utf-8"))
        del data["poses"]["stand"]["feet"]
        self.file.write_text(json.dumps(data), encoding="utf-8")
        played = poses.get_pose("stand", self.file)
        self.assertAlmostEqual(played["rr"]["tibia"], self.legs["rr"]["tibia"], places=2)


class FootSliderTests(unittest.TestCase):
    """XYZ sliders: feet set through IK, unreachable legs stay put."""

    def feet(self, driver):
        return simulator.command_feet(driver.snapshot(poll=False)["target"])

    def test_moves_one_foot_and_keeps_the_others(self):
        driver = make_driver()
        before = self.feet(driver)
        x, y, z = before["lf"]
        self.assertEqual(driver.set_feet({"lf": [x + 20, y, z]}), {})
        after = self.feet(driver)
        for got, want in zip(after["lf"], (x + 20, y, z)):
            self.assertAlmostEqual(got, want, places=6)
        for leg in ("rf", "lr", "rr"):
            for got, want in zip(after[leg], before[leg]):
                self.assertAlmostEqual(got, want, places=6)

    def test_unreachable_leg_stays_and_others_move(self):
        driver = make_driver()
        before = self.feet(driver)
        x, y, z = before["rr"]
        errors = driver.set_feet({"lf": [400, 400, 0], "rr": [x, y, z + 10]})
        self.assertEqual(list(errors), ["lf"])
        self.assertIn("zasięgiem", errors["lf"])
        after = self.feet(driver)
        self.assertEqual(after["lf"], before["lf"])
        self.assertAlmostEqual(after["rr"][2], z + 10, places=6)

    def test_point_beyond_servo_limit_is_reported(self):
        driver = make_driver()
        errors = driver.set_feet({"lf": foot_beyond_tibia_limit()})
        self.assertRegex(errors["lf"], "LF/tibia.*limit")

    def test_slider_cancels_playback_and_body_height(self):
        driver = make_driver()
        driver.set_height(15)
        driver.move_to(geometric(driver), 5.0)
        driver.set_feet({"lf": self.feet(driver)["lf"]})
        snapshot = driver.snapshot(poll=False)
        self.assertFalse(snapshot["playing"])
        self.assertEqual(snapshot["height_offset"], 0.0)

    def test_through_server(self):
        driver = make_driver()
        frame = simulator.servo_request("/api/servos/frame", {}, driver)
        x, y, z = frame["feet_target"]["lf"]
        frame = simulator.servo_request("/api/servos/feet", {"feet": {"lf": [x, y + 15, z]}}, driver)
        self.assertEqual(frame["feet_errors"], {})
        self.assertAlmostEqual(frame["feet_target"]["lf"][1], y + 15, places=6)
        frame = simulator.servo_request("/api/servos/feet", {"feet": {"lf": [500, 0, 0]}}, driver)
        self.assertIn("lf", frame["feet_errors"])
        with self.assertRaises(ValueError):
            simulator.servo_request("/api/servos/feet", {"feet": {"xx": [0, 0, 0]}}, driver)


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
        self.assertIsNone(driver.offset_base)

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


class AllLegsOffsetTests(unittest.TestCase):
    """"All legs" group: one [dx, dy, dz] added to every foot, in leg axes."""

    def feet(self, driver):
        return simulator.command_feet(driver.snapshot(poll=False)["target"])

    def test_every_foot_moves_by_the_offset(self):
        driver = make_driver()
        before = self.feet(driver)
        driver.set_feet_offset([15, -10, 5])
        after = self.feet(driver)
        for leg in cfg.LEGS:
            for got, start, delta in zip(after[leg], before[leg], (15, -10, 5)):
                self.assertAlmostEqual(got, start + delta, places=6)
        self.assertEqual(driver.snapshot(poll=False)["feet_offset"], [15.0, -10.0, 5.0])

    def test_offset_is_relative_to_the_first_move(self):
        driver = make_driver()
        before = self.feet(driver)
        driver.set_feet_offset([20, 0, 0])
        driver.set_feet_offset([5, 0, 0])  # not cumulative
        for leg in cfg.LEGS:
            self.assertAlmostEqual(self.feet(driver)[leg][0], before[leg][0] + 5, places=6)

    def test_all_or_nothing_when_a_foot_hits_a_limit(self):
        driver = make_driver()
        start = driver.snapshot(poll=False)["target"]
        with self.assertRaisesRegex(ValueError, "All legs"):
            driver.set_feet_offset([0, 0, 300])
        self.assertEqual(driver.snapshot(poll=False)["target"], start)

    def test_body_height_is_feet_down(self):
        driver = make_driver()
        driver.set_height(12)
        self.assertEqual(driver.snapshot(poll=False)["feet_offset"], [0.0, 0.0, -12.0])

    def test_through_server(self):
        driver = make_driver()
        frame = simulator.servo_request("/api/servos/offset", {"offset": [0, 10, 0]}, driver)
        self.assertEqual(frame["feet_offset"], [0.0, 10.0, 0.0])
        for bad in ([1, 2], "x", [0, float("nan"), 0]):
            with self.assertRaises(ValueError):
                simulator.servo_request("/api/servos/offset", {"offset": bad}, driver)


if __name__ == "__main__":
    unittest.main()
