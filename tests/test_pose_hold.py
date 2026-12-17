"""Saved poses on the pad buttons in Drive: hold a pose, then walk on."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import simulator
from robot import config as cfg, poses
from robot.drive import resolve_pose_request
from robot.kinematics import inverse_kinematics
from robot.live_drive import LiveDrive
from robot.motion import JOINT_NAMES
from robot.pose_hold import is_busy
from robot.preview import manual_frame, simulate
from robot.servo_driver import ServoDriver, start_legs, start_pose
from robot.servos import correct_angle
from tests.test_live_drive import DT, LiveDriveCase

STATE = ("phase", "ramp", "direction", "turn", "stride", "turn_stride", "reverse", "gait",
         "requested_gait", "odometry", "body_pose", "contacts", "pose")


def pose_at(z, **legs):
    """Logical angles of a pose with the feet under the start stance at height z."""
    feet = {leg: legs.get(leg, (*cfg.p_start[leg][:2], z)) for leg in cfg.LEGS}
    return {leg: dict(zip(JOINT_NAMES, inverse_kinematics(
        *point, cfg.l_coxa, cfg.l_femur, cfg.l_tibia, mount_angle=cfg.COXA_MOUNT_ANGLES[leg])))
        for leg, point in feet.items()}


ZERO = pose_at(-cfg.BODY_BOTTOM_BELOW_COXA)
PAW = pose_at(-60, lf=(110, 110, 80))
START = start_legs()


def request(legs=ZERO, name="zero", duration=.4):
    return {"pose_request": {"kind": "pose", "name": name, "steps": [
        {"pose": name, "legs": legs, "duration": duration}]}}


HIGH = pose_at(-90)
STEPS = [("zero", ZERO, .4), ("high", HIGH, .6), ("paw", PAW, .4)]


def sequence(steps=STEPS, name="wave"):
    return {"pose_request": {"kind": "sequence", "name": name, "steps": [
        {"pose": pose, "legs": legs, "duration": duration} for pose, legs, duration in steps]}}


class PoseHoldTests(unittest.TestCase):
    def setUp(self):
        self.state, self.frame, self.frames = {}, None, []

    def run_for(self, seconds, **data):
        once = {key: data.pop(key) for key in ("pose_request", "leave_pose", "stop_pose")
                if key in data}
        for _ in range(round(seconds / DT)):
            self.frame = simulate({**self.state, **data, **once})
            once = {}
            # As in the browser: the state travels through JSON.
            self.state = json.loads(json.dumps({key: self.frame[key] for key in STATE}))
            self.frames.append(self.frame)
        return self.frame

    def assert_pose(self, legs, delta=1e-6):
        for leg, angles in legs.items():
            for joint, angle in angles.items():
                self.assertAlmostEqual(self.frame["legs"][leg]["geometric_angles"][joint], angle,
                                       delta=delta)

    def largest_step(self):
        return max(abs(b["robot_servos"][sid] - a["robot_servos"][sid])
                   for a, b in zip(self.frames, self.frames[1:]) for sid in a["robot_servos"])

    def test_button_moves_to_the_pose_and_holds_it(self):
        self.run_for(.1)
        self.run_for(1, **request())
        self.assert_pose(ZERO)
        self.run_for(1)
        self.assert_pose(ZERO)
        self.assertEqual(self.frame["pose"]["name"], "zero")
        self.assertLessEqual(self.largest_step(), cfg.SERVO_PANEL_MAX_SPEED * DT + 1e-6)
        for leg, angles in ZERO.items():
            for joint, angle in angles.items():
                sid = cfg.LEGS[leg][joint][cfg.SERVO_ID]
                self.assertAlmostEqual(self.frame["robot_servos"][sid], correct_angle(sid, angle))

    def test_walking_robot_finishes_its_step_first(self):
        self.run_for(.63, x=1)
        position = None
        self.run_for(DT, x=1, **request(PAW, "paw"))
        for _ in range(150):  # the stick is still held
            frame = self.run_for(DT, x=1)
            if frame["ramp"] > 0:
                self.assertEqual(frame["pose"]["elapsed"], 0)
            else:
                position = position or frame["odometry"]["position"]
                self.assertEqual(frame["odometry"]["position"], position)
        self.assert_pose(PAW)

    def test_stick_returns_to_the_slider_stance_and_walks(self):
        stance = {"z_height": -80}
        self.run_for(.1, **stance)
        self.run_for(1.5, **stance, **request())
        self.frames.clear()
        frame = self.run_for(.5, x=1, **stance)
        self.assertIsNone(frame["pose"]["to"])
        self.assertEqual(frame["ramp"], 0)
        self.run_for(1.5, x=1, **stance)
        self.assertIsNone(self.frame["pose"])
        self.assertEqual(self.frame["ramp"], 1)
        standing = [f for f in self.frames if f["ramp"] == 0]
        self.frames = standing
        self.assertLessEqual(self.largest_step(), cfg.SERVO_PANEL_MAX_SPEED * DT + 1e-6)
        self.assertAlmostEqual(standing[-1]["ground"], -80, delta=.5)

    def test_second_button_starts_from_the_current_position(self):
        self.run_for(.1)
        self.run_for(.2, **request())
        self.run_for(2, **request(PAW, "paw"))
        self.assert_pose(PAW)
        self.assertLessEqual(self.largest_step(), cfg.SERVO_PANEL_MAX_SPEED * DT + 1e-6)

    def test_stance_change_leaves_the_pose(self):
        self.run_for(1, **request())
        self.run_for(1.5, leave_pose=True)
        self.assertIsNone(self.frame["pose"])
        self.assertEqual(self.frame["ground"], cfg.z_height)

    def test_held_pose_rests_like_in_pose_mode(self):
        for legs in (ZERO, PAW):
            self.run_for(2, **request(legs))
            commands = dict(self.frame["robot_servos"])
            pose = manual_frame({"current": commands, "target": commands,
                                           "sending": False})
            self.assertAlmostEqual(self.frame["ground"], pose["ground"], places=4)
            for a, b in zip(self.frame["body_rotation"], pose["body_rotation"]):
                self.assertAlmostEqual(a, b, places=4)
            self.assertEqual(self.frame["support"]["feet"], pose["support"]["feet"])

    def test_library_lookup_and_bad_requests(self):
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "poses.json"
            poses.save_pose("zero", ZERO, file)
            data = resolve_pose_request({"pose_request": {"name": "zero"}}, file)
            step, = data["pose_request"]["steps"]
            self.assertAlmostEqual(step["legs"]["lf"]["femur"], ZERO["lf"]["femur"], delta=.05)
            poses.save_pose("high", HIGH, file)
            poses.save_sequence("wave", [{"pose": "zero", "duration": .4},
                                         {"pose": "high", "duration": 2}], file)
            data = resolve_pose_request({"pose_request": {"sequence": "wave"}}, file)
            self.assertEqual([(s["pose"], s["duration"]) for s in data["pose_request"]["steps"]],
                             [("zero", .4), ("high", 2)])
            poses.save_sequence("long", [{"pose": "zero", "duration": 1}] * 101, file)
            for bad in ({"sequence": "nope"}, {"sequence": None}, {"sequence": "long"},
                        {"name": "nope"}, {"name": None}, {"name": "zero", "duration": -1},
                        {"name": "zero", "duration": "1"}, "zero"):
                with self.subTest(bad), self.assertRaises(ValueError):
                    resolve_pose_request({"pose_request": bad}, file)
        self.run_for(.1, **sequence())
        for bad in ({"name": 1}, {"elapsed": -1}, {"duration": None}, {"to": {"lf": {}}},
                    {"kind": "dance"}, {"steps": None}, {"steps": [{}]}, {"count": 1},
                    {"count": 1000}, {"steps": [{"pose": "a", "legs": ZERO, "duration": -1}]}):
            with self.subTest(bad), self.assertRaises(ValueError):
                simulate({"pose": {**self.state["pose"], **bad}})

    def test_sequence_goes_through_every_pose_and_holds_the_last_one(self):
        self.run_for(.1)
        self.frames.clear()
        self.run_for(4, **sequence())
        self.assert_pose(PAW)
        self.assertLessEqual(self.largest_step(), cfg.SERVO_PANEL_MAX_SPEED * DT + 1e-6)
        reached = []
        for legs in (ZERO, HIGH, PAW):
            reached.append(next(i for i, frame in enumerate(self.frames) if all(
                abs(frame["legs"][leg]["geometric_angles"][joint] - angle) < 1e-6
                for leg, angles in legs.items() for joint, angle in angles.items())))
        self.assertEqual(reached, sorted(reached))
        self.assertGreaterEqual(reached[1] - reached[0], round(.6 / DT))
        progress = [(f["pose"]["pose"], len(f["pose"]["steps"])) for f in self.frames]
        self.assertEqual(list(dict.fromkeys(progress)), [("zero", 2), ("high", 1), ("paw", 0)])
        self.assertEqual({f["pose"]["count"] for f in self.frames}, {3})

    def test_instant_and_repeated_steps_do_not_stall(self):
        self.run_for(1, **request())
        self.run_for(1.5, **sequence([("zero", ZERO, 0)] * 5 + [("paw", PAW, 0)]))
        self.assert_pose(PAW)

    def test_longest_sequence_fits_in_a_request(self):
        steps = [("ż" * 40, {leg: {j: round(a, 4) for j, a in angles.items()}
                             for leg, angles in PAW.items()}, 59.9999)] * 100
        self.run_for(.1, **sequence(steps))
        size = len(json.dumps(self.state, ensure_ascii=False).encode())
        self.assertLess(size, 65536 - 4096)

    def test_controls_are_locked_until_the_sequence_ends(self):
        self.run_for(.1)
        self.run_for(.6, **sequence())
        expected = PoseHoldTests()
        expected.state, expected.frames = dict(self.state), []
        expected.run_for(4)
        self.frames.clear()
        for controls in ({"x": 1}, {"right_x": 1, "r1": True}, {"dpad": 1},
                         {"gait_button": True, "previous_gait_button": False}, {"leave_pose": True}):
            self.run_for(.1, **controls)
            self.assertEqual(self.frame["z_height"], cfg.z_height)
            self.assertEqual(self.frame["requested_gait"], cfg.DEFAULT_GAIT)
        self.assertEqual([f["robot_servos"] for f in self.frames],
                         [f["robot_servos"] for f in expected.frames[:len(self.frames)]])
        # A stick pushed on the way must be released before it walks.
        self.run_for(3, x=1)
        self.assert_pose(PAW)
        self.run_for(.1)
        self.run_for(2.5, x=1)
        self.assertEqual(self.frame["ramp"], 1)

    def test_busy_until_the_last_pose_is_reached(self):
        self.run_for(.6, x=1)
        self.run_for(DT, x=1, **sequence([("zero", ZERO, 0), ("paw", PAW, 0)]))
        self.assertTrue(is_busy(self.frame["pose"]))  # still finishing the step
        busy = [is_busy(f["pose"]) for f in (self.run_for(DT) for _ in range(150))]
        end = busy.index(False)
        self.assertFalse(any(busy[end:]))
        self.assertGreater(end, 10)
        self.assert_pose(PAW)
        self.run_for(DT * 3, **sequence())
        self.assertTrue(is_busy(self.frame["pose"]))
        self.run_for(DT, stop_pose=True)
        self.assertFalse(is_busy(self.frame["pose"]))

    def test_stop_freezes_the_robot_where_it_is(self):
        self.run_for(.1)
        self.run_for(.6, **sequence())
        before = dict(self.frame["robot_servos"])
        self.run_for(1, stop_pose=True)
        for sid, angle in before.items():
            self.assertAlmostEqual(self.frame["robot_servos"][sid], angle)
        self.assertEqual(self.frame["pose"]["kind"], "stopped")

    def test_anything_pressed_after_a_stop_only_goes_back_to_the_start_pose(self):
        presses = {"stick": {"x": .5}, "turn": {"right_x": 1}, "r1": {"r1": True},
                   "dpad": {"dpad": 1, "previous_dpad": 0}, "slider": {"leave_pose": True},
                   "gait": {"gait_button": True, "previous_gait_button": False},
                   "pose": request(), "sequence": sequence()}
        stance = {"z_height": -80}  # sliders away from the start pose
        for name, press in presses.items():
            with self.subTest(name):
                self.state = {}
                self.run_for(.1, **stance)
                self.run_for(.9, **stance, **sequence())
                self.run_for(.2, **stance, stop_pose=True)
                self.frames = [self.frame]
                self.run_for(DT, **stance, **press)
                self.assertEqual(self.frame["pose"]["kind"], "start")
                self.assertTrue(is_busy(self.frame["pose"]))
                self.assertEqual(self.frame["z_height"], -80)
                self.assertEqual(self.frame["requested_gait"], cfg.DEFAULT_GAIT)
                self.run_for(2, **stance)
                self.assert_pose(START)
                self.assertFalse(is_busy(self.frame["pose"]))
                self.assertLessEqual(self.largest_step(), cfg.SERVO_PANEL_MAX_SPEED * DT + 1e-6)
                self.run_for(2, **stance, **request())  # the next press works again
                self.assert_pose(ZERO)

    def test_stick_held_since_a_stop_must_be_released(self):
        self.run_for(.1)
        self.run_for(.6, x=1, r1=True, **sequence())
        self.run_for(DT, x=1, r1=True, stop_pose=True)
        self.run_for(1, x=1, r1=True)
        self.assertEqual(self.frame["pose"]["kind"], "stopped")
        self.run_for(.1)
        self.run_for(3, x=1)  # held all the way to the start pose: it does not walk yet
        self.assertEqual((self.frame["pose"]["kind"], self.frame["ramp"]), ("start", 0))
        self.run_for(.1)
        self.run_for(.6, x=1)  # already in the walking stance: no waiting
        self.assertIsNone(self.frame["pose"])
        self.assertEqual(self.frame["ramp"], 1)

    def test_way_back_to_the_start_pose_can_be_stopped(self):
        self.run_for(.1)
        self.run_for(.9, **sequence())
        self.run_for(.1, stop_pose=True)
        self.run_for(.4, leave_pose=True)
        self.assertEqual(self.frame["pose"]["kind"], "start")
        before = dict(self.frame["robot_servos"])
        self.run_for(.5, stop_pose=True)
        self.assertEqual(self.frame["pose"]["kind"], "stopped")
        for sid, angle in before.items():
            self.assertAlmostEqual(self.frame["robot_servos"][sid], angle)

    def test_stop_while_returning_to_the_stance_holds_still(self):
        self.run_for(1, **request())
        self.run_for(.3, x=1)
        self.assertIsNone(self.frame["pose"]["to"])
        self.run_for(DT, x=1, stop_pose=True)
        self.run_for(.5, x=1)  # the same push of the stick does not move it again
        self.assertEqual(self.frame["pose"]["kind"], "stopped")

    def test_pose_mode_remembers_a_stop_until_the_next_move(self):
        driver = ServoDriver()
        def post(path, **data):
            return simulator.servo_request(f"/api/servos/{path}", data, driver)
        self.assertFalse(post("stop")["stopped"])  # nothing was playing
        driver.move_to(PAW, 1)
        driver.step(.5)
        self.assertTrue(post("stop")["stopped"])
        self.assertTrue(post("stop")["stopped"])
        frame = post("play-start")
        self.assertTrue(frame["playing"])
        self.assertFalse(frame["stopped"])
        for _ in range(150):
            driver.step(DT)
        self.assertFalse(post("frame")["playing"])
        for sid, angle in start_pose().items():
            self.assertAlmostEqual(driver.current[sid], angle)
        driver.move_to(PAW, 1)
        driver.step(.5)
        post("stop")
        self.assertFalse(post("targets", angles={"1": 90})["stopped"])  # a slider

    def test_stop_before_the_move_began_cancels_it(self):
        self.run_for(.6, x=1)
        self.run_for(DT, x=1, **sequence())
        self.assertGreater(self.frame["ramp"], 0)
        self.run_for(1, x=1, stop_pose=True)
        self.assertIsNone(self.frame["pose"])
        self.assertEqual(self.frame["ramp"], 1)
        self.run_for(1.5)
        self.run_for(1, stop_pose=True)  # nothing to stop
        self.assertIsNone(self.frame["pose"])


class LivePoseTests(LiveDriveCase):
    """The same through the live loop, up to the commands sent to the robot."""
    def press(self, legs=ZERO, name="zero", **data):
        with patch.object(simulator.pose_library, "get_pose", return_value=legs):
            return self.request(pose_request={"name": name, "duration": .4}, **data)

    def commands(self, legs):
        return {cfg.LEGS[leg][j][cfg.SERVO_ID]: correct_angle(cfg.LEGS[leg][j][cfg.SERVO_ID], a)
                for leg, angles in legs.items() for j, a in angles.items()}

    def assert_sent(self, legs):
        for sid, angle in self.commands(legs).items():
            self.assertAlmostEqual(self.socket.sent[-1][sid], angle, delta=.0501)

    def test_button_then_stick(self):
        self.start()
        self.press()
        self.run_for(1.5)
        self.assert_sent(ZERO)
        self.assertLessEqual(self.largest_jump(), cfg.SERVO_PANEL_MAX_SPEED * DT + .11)
        self.assertEqual(self.live.frame["pose"]["name"], "zero")
        self.assertEqual(self.run_for(2.5, x=1)["ramp"], 1)

    @staticmethod
    def hold(name, to, elapsed, steps=()):
        return {"kind": "sequence" if steps else "pose", "name": name, "pose": name,
                "from": None, "to": to, "elapsed": elapsed, "duration": 1, "armed": True,
                "steps": [{"pose": "next", "legs": legs, "duration": .4} for legs in steps],
                "count": 1 + len(steps)}

    def test_sequence_shown_on_the_screen_waits_until_live_has_started(self):
        self.request("start", pose=self.hold("zero", ZERO, .5, [HIGH, PAW]))
        self.assertGreater(self.live.transition["duration"], .9)
        self.run_for(.9)
        self.assertEqual(self.live.frame["pose"]["elapsed"], .5)
        self.run_for(4)
        self.assert_sent(PAW)
        self.assertLessEqual(self.largest_jump(), cfg.SERVO_PANEL_MAX_SPEED * DT + .11)

    def test_controls_are_locked_on_the_way(self):
        self.start()
        self.press()
        self.run_for(.2)
        for controls in ({"dpad": 1}, {"previous_dpad": 1, "dpad": 1}, {"gait_button": True},
                         {"previous_gait_button": True, "gait_button": True}, {"x": 1},
                         {"leave_pose": True}):
            response = self.run_for(DT, **controls)
            self.assertEqual(response["z_height"], cfg.z_height)
            self.assertEqual(response["requested_gait"], "trot")
        self.run_for(1)
        self.assert_sent(ZERO)
        self.assertNotEqual(self.request(dpad=1)["z_height"], cfg.z_height)  # unlocked

    def test_after_a_stop_the_next_press_goes_back_to_the_start_pose(self):
        self.start()
        for press in ({"dpad": 1}, {"gait_button": True}, {"x": 1}, {"r1": True},
                      {"leave_pose": True}):
            with self.subTest(press):
                self.press(PAW, "paw")
                self.run_for(.3)
                self.request(stop_pose=True)
                self.run_for(.2)
                self.assertEqual(self.live.frame["pose"]["kind"], "stopped")
                response = self.run_for(DT * 2, **press)
                self.assertEqual(self.live.frame["pose"]["kind"], "start")
                self.assertEqual(response["z_height"], cfg.z_height)
                self.assertEqual(response["requested_gait"], "trot")
                self.run_for(2)
                self.assert_sent(START)
        self.assertLessEqual(self.largest_jump(), cfg.SERVO_PANEL_MAX_SPEED * DT + .11)
        self.assertEqual(self.run_for(1, x=1)["ramp"], 1)

    def test_sequence_and_stop(self):
        self.start()
        steps = [(legs, duration, pose) for pose, legs, duration in STEPS]
        with (patch.object(simulator.pose_library, "load_sequences",
                           return_value={"wave": {"steps": []}}),
              patch.object(simulator.pose_library, "resolve_steps", return_value=steps)):
            self.request(pose_request={"sequence": "wave"})
            self.run_for(4)
            self.assert_sent(PAW)
            self.request(pose_request={"sequence": "wave"})
        self.run_for(.3)
        self.request(stop_pose=True)
        self.run_for(.1)
        stopped = self.socket.sent[-1]
        self.run_for(1)
        self.assertEqual(self.socket.sent[-1], stopped)
        self.assertEqual(self.live.frame["pose"]["kind"], "stopped")
        self.assertLessEqual(self.largest_jump(), cfg.SERVO_PANEL_MAX_SPEED * DT + .11)

    def test_live_starts_in_the_pose_shown_on_the_screen(self):
        self.start(pose=self.hold("zero", ZERO, 1))
        self.run_for(.1)
        self.assert_sent(ZERO)

    def test_button_pressed_while_starting_waits(self):
        self.request("start", z_height=-80)
        self.press()
        self.run_for(.5, z_height=-80)
        self.assertIsNone(self.live.frame["pose"])
        self.run_for(2.5, z_height=-80)
        self.assert_sent(ZERO)

    def test_latest_wish_wins_while_starting(self):
        self.request("start")
        self.request(leave_pose=True)
        self.press()
        self.run_for(2.5)
        self.assert_sent(ZERO)
        self.request("stop")
        self.tick(.2)
        self.request("start")
        self.press(PAW, "paw")
        self.request(leave_pose=True)
        self.run_for(3)
        self.assertIsNone(self.live.frame["pose"])

    def test_unknown_pose_changes_nothing(self):
        self.start()
        before = self.run_for(.1)["robot_servos"]
        with self.assertRaises(ValueError):
            self.request(pose_request={"name": "no such pose", "duration": 1})
        self.assertEqual(self.run_for(.5)["robot_servos"], before)

    def test_silent_browser_in_a_pose_switches_off_without_moving(self):
        self.start()
        self.press()
        self.run_for(1.5)
        self.tick(LiveDrive.WATCHDOG_SECONDS + .3)
        self.assertFalse(self.lock.taken)
        self.assert_sent(ZERO)

    def test_switch_off_in_a_pose_stays_there(self):
        self.start()
        self.press()
        self.run_for(1.5)
        self.request("stop")
        self.tick(.2)
        self.assertFalse(self.lock.taken)
        self.assert_sent(ZERO)


if __name__ == "__main__":
    unittest.main()
