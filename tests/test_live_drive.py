"""Walking the real robot from the simulator (Drive, Robot = LIVE) with a fake link."""
import json
import threading
import time
import unittest
from unittest.mock import patch

import simulator
import tests  # noqa: F401, config stances instead of the saved ones
from robot import config as cfg
from robot.link_lock import RobotLinkBusy
from robot.live_drive import LiveDrive
from robot.motion import initial_state, step_motion
from robot.servo_driver import ServoDriver, start_pose

DT = cfg.LOOP_INTERVAL
PARAMETERS = {name: spec["default"] for name, spec in simulator.parameter_specs().items()}


class FakeSocket:
    def __init__(self):
        self.sent, self.closed, self.broken = [], False, False

    def sendto(self, payload, address):
        if self.broken:
            raise OSError("network down")
        self.sent.append({int(s): a for s, a in json.loads(payload)["set_servo"].items()})

    def close(self):
        self.closed = True


class FakeLock:
    """One link shared by everything that takes it, like the real port lock."""
    def __init__(self):
        self.taken = False

    def __call__(self):
        if self.taken:
            raise RobotLinkBusy("busy")
        self.taken = True
        return self

    def close(self):
        self.taken = False


class LiveDriveCase(unittest.TestCase):
    """LiveDrive with a fake link and clock, driven like by the browser."""
    def setUp(self):
        self.now = 0.0
        self.lock, self.socket = FakeLock(), FakeSocket()
        self.last_sent = {}
        self.live = LiveDrive(simulator.simulate, simulator.PARAMETER_SPECS, self.last_sent,
                              self.lock, lambda: self.socket, lambda: self.now)
        quiet = patch("builtins.print")
        quiet.start()
        self.addCleanup(quiet.stop)

    def request(self, name="frame", owner="tab", **data):
        data = {**PARAMETERS, "gait": "trot", "odometry": self.odometry(), **data}
        return simulator.drive_request(f"/api/drive/{name}", {"owner": owner, **data}, self.live)

    def odometry(self):
        return self.live.frame["odometry"] if self.live.frame else None

    def run_for(self, seconds, **data):
        """The loop at 50 Hz with the browser answering on every step."""
        for _ in range(round(seconds / DT)):
            response = self.request(**data)
            self.tick()
        return response

    def tick(self, seconds=DT):
        for _ in range(round(seconds / DT)):
            self.now += DT
            self.live.step(DT)

    def start(self, **data):
        self.request("start", **data)
        self.run_for(cfg.POSE_TRANSITION_SECONDS + .5, **data)
        self.assertFalse(self.request(**data)["live"]["starting"])
        self.socket.sent.clear()

    def largest_jump(self):
        return max(abs(b[s] - a[s]) for a, b in zip(self.socket.sent, self.socket.sent[1:])
                   for s in a)


class LiveDriveTests(LiveDriveCase):
    def test_nothing_is_sent_until_live(self):
        self.assertFalse(self.request()["live"]["active"])
        self.tick(.2)
        self.assertEqual(self.socket.sent, [])
        self.assertFalse(self.lock.taken)

    def test_start_moves_slowly_from_the_start_pose_and_ignores_sticks(self):
        response = self.request("start", z_height=-100, x=1)
        self.assertTrue(response["live"]["starting"])
        for _ in range(int(cfg.POSE_TRANSITION_SECONDS / DT) - 1):
            response = self.request(z_height=-100, x=1)
            self.assertEqual(response["ramp"], 0)
            self.tick()
        for sid, angle in start_pose().items():
            self.assertAlmostEqual(self.socket.sent[0][sid], angle, delta=.5)
        self.assertLess(self.largest_jump(), cfg.SERVO_PANEL_MAX_SPEED * DT)
        response = self.run_for(.2, z_height=-100, x=1)
        self.assertFalse(response["live"]["starting"])
        self.assertGreater(response["ramp"], 0)

    def test_start_begins_where_the_robot_was_left(self):
        left = {sid: angle + 10 for sid, angle in start_pose().items()}
        self.last_sent.update(left)
        self.request("start")
        self.tick()
        for sid, angle in left.items():
            self.assertAlmostEqual(self.socket.sent[0][sid], angle, delta=.2)

    def test_robot_gets_the_commands_of_main_py(self):
        self.start()
        self.run_for(1, x=.8, y=.3, right_x=.2)
        state, expected = initial_state(), []
        for _ in range(50):
            state, frame = step_motion(state, .8, .3, DT, turn=.2)
            expected.append(frame["servos"])
        self.assertEqual(len(self.socket.sent), 50)
        for sent, commands in zip(self.socket.sent, expected):
            for sid, angle in commands.items():
                self.assertAlmostEqual(sent[sid], angle, delta=.0501)  # rounded to 0.1
        # The screen shows the same step: logical angles equal apart from the trims.
        shown = self.live.frame
        for leg, joints in cfg.LEGS.items():
            for joint, (sid, inverted, _, trim) in joints.items():
                logical = expected[-1][sid] - trim
                self.assertAlmostEqual(shown["legs"][leg]["geometric_angles"][joint],
                                       180 - logical if inverted else logical)

    def test_silent_browser_stops_the_robot_then_frees_the_link(self):
        self.start()
        self.run_for(.6, x=1)
        self.tick(1)
        self.assertEqual(self.live.state["ramp"], 0)
        self.assertTrue(self.lock.taken)
        self.tick(1.5)
        self.assertFalse(self.lock.taken)
        self.assertTrue(self.socket.closed)
        response = self.request(x=1)
        self.assertFalse(response["live"]["active"])
        self.assertIn("przestał odpowiadać", response["live"]["reason"])

    def test_stop_finishes_the_step_before_closing(self):
        self.start()
        self.run_for(.63, x=1)
        self.assertFalse(self.request("stop")["live"]["active"])
        self.assertTrue(self.lock.taken)
        self.tick(cfg.ramp_time + .1)
        self.assertFalse(self.lock.taken)
        for sid, angle in start_pose().items():
            self.assertAlmostEqual(self.socket.sent[-1][sid], angle, delta=.0501)

    def test_stop_while_starting_freezes_in_place(self):
        self.request("start", z_height=-100)
        self.tick(.3)
        self.request("stop")
        count = len(self.socket.sent)
        self.tick(.1)
        self.assertEqual(len(self.socket.sent), count)
        self.assertFalse(self.lock.taken)

    def test_one_tab_owns_the_robot(self):
        self.start()
        with self.assertRaises(RobotLinkBusy):
            self.request("start", owner="other")
        response = self.request(owner="other", x=1)
        self.assertFalse(response["live"]["active"])
        self.request("stop", owner="other")
        self.run_for(.1)
        self.assertEqual(self.live.state["ramp"], 0)
        self.assertTrue(self.request()["live"]["active"])

    def test_height_jump_is_spread_over_time(self):
        self.start()
        response = self.run_for(.1, z_height=-100)
        self.assertEqual(response["z_height"], -100)  # what the slider shows
        self.assertAlmostEqual(self.live.frame["ground"], cfg.z_height - .1 * LiveDrive.RATE)
        self.run_for(.5, z_height=-100)
        self.assertEqual(self.live.frame["ground"], -100)

    def test_dpad_and_gait_button_count_once_per_press(self):
        self.start()
        response = self.request(dpad=1, gait_button=True)
        self.assertEqual(response["z_height"], cfg.z_height - cfg.HEIGHT_STEP)
        self.assertEqual(response["requested_gait"], "crawl")
        held = {k: response[k] for k in ("z_height", "requested_gait", "previous_dpad",
                                         "previous_gait_button")}
        response = self.request(dpad=1, gait_button=True, **held)
        self.assertEqual(response["z_height"], cfg.z_height - cfg.HEIGHT_STEP)
        self.assertEqual(response["requested_gait"], "crawl")
        self.tick(.1)
        self.assertEqual(self.live.frame["gait"], "crawl")

    def test_unreachable_stance_keeps_the_previous_one(self):
        close = {"z_height": -cfg.FOOT_HEIGHT, "x_offset_front": 0, "y_offset_front": 0}
        with self.assertRaisesRegex(ValueError, "poza zasięgiem"):
            self.request("start", **close)
        self.assertFalse(self.lock.taken)
        self.start()
        response = self.run_for(.2, **close)
        self.assertEqual(response["z_height"], cfg.z_height)
        self.assertTrue(response["live"]["error"])
        self.assertEqual(self.live.frame["ground"], cfg.z_height)
        self.assertFalse(self.run_for(.1)["live"]["error"])

    def test_step_out_of_reach_waits_for_released_sticks(self):
        # The step gets shorter by itself where a leg cannot reach; turning on the spot does not.
        far = {"y_offset_front": 150, "x_offset_front": 150, "z_height": -90 - cfg.FOOT_HEIGHT}
        self.start(**far)
        response = self.run_for(3, right_x=1, **far)
        self.assertIn("Puść drążki", response["live"]["error"])
        self.assertEqual(self.live.state["ramp"], 0)
        self.run_for(.1, **far)
        self.assertEqual(self.run_for(.1, **far)["live"]["error"], "")
        self.assertGreater(self.run_for(.1, x=.2, **{**far, "step_length": 40})["ramp"], 0)

    def test_network_error_is_reported_and_survived(self):
        self.start()
        self.socket.broken = True
        self.assertIn("network down", self.run_for(.1)["live"]["error"])
        self.socket.broken = False
        self.assertEqual(self.run_for(.1)["live"]["error"], "")

    def test_reset_position_restarts_odometry(self):
        self.start()
        self.run_for(1.5, x=1)
        self.assertGreater(self.live.frame["odometry"]["position"][0], 50)
        self.assertEqual(list(self.request(odometry=None)["odometry"]["position"]), [0, 0])
        self.run_for(.04)
        self.assertLess(abs(self.live.frame["odometry"]["position"][0]), 20)

    def test_server_shutdown_finishes_the_step(self):
        self.start()
        self.run_for(.63, x=1)
        stop = threading.Event()
        self.live.clock = time.monotonic
        self.live.last_input = self.live.clock()
        loop = threading.Thread(target=self.live.run, args=(stop,), daemon=True)
        loop.start()
        self.live.shutdown()
        stop.set()
        loop.join(1)
        self.assertFalse(self.lock.taken)
        for sid, angle in start_pose().items():
            self.assertAlmostEqual(self.socket.sent[-1][sid], angle, delta=.0501)

    def test_rejects_bad_sticks_and_owner(self):
        self.start()
        for bad in ({"x": 2}, {"y": float("nan")}, {"right_x": "1"}, {"r1": 1}, {"owner": ""}):
            with self.subTest(bad), self.assertRaises(ValueError):
                self.request(**bad)


class PoseHandoverTests(unittest.TestCase):
    def test_pose_mode_continues_from_the_last_walking_command(self):
        socket = FakeSocket()
        driver = ServoDriver(max_speed=100, lock_factory=FakeLock(),
                             socket_factory=lambda: socket, clock=lambda: 0.0)
        driver.last_sent.update({sid: angle - 8 for sid, angle in start_pose().items()})
        with patch("builtins.print"):
            driver.set_sending(True)
        driver.step(DT)
        for sid, angle in start_pose().items():
            self.assertAlmostEqual(socket.sent[0][sid], angle - 6, delta=.0501)


class BodySmoothingTests(unittest.TestCase):
    def test_preview_body_follows_the_stick_like_the_robot(self):
        pose, rolls = (0, 0, 0, 0), []
        for _ in range(15):
            frame = simulator.simulate({"r1": True, "y": 1, "elapsed": DT, "body_pose": pose})
            pose = frame["body_pose"]
            rolls.append(frame["body_rotation"][0])
        self.assertTrue(all(0 < a < b < cfg.BODY_TILT_MAX for a, b in zip(rolls, rolls[1:])))
        for _ in range(200):
            pose = simulator.simulate({"elapsed": DT, "body_pose": pose})["body_pose"]
        self.assertEqual(pose, (0, 0, 0, 0))


if __name__ == "__main__":
    unittest.main()
