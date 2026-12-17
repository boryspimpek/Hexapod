"""Check foot motion in body coordinates across mirrored leg frames."""
import math
import unittest

from robot import config as cfg
from robot.gait import gait_settings
from robot.motion import calculate_frame
from robot.preview import world_point


def quarter_steps(swing_ratio):
    """(local phase, phase step, travel sign): a quarter of swing, then of stance."""
    return ((swing_ratio / 4, swing_ratio / 4, 1),
            (swing_ratio + (1 - swing_ratio) / 4, (1 - swing_ratio) / 4, -1))


class MotionDirectionTests(unittest.TestCase):
    def test_swing_and_stance_follow_body_direction(self):
        # Compare each leg at the same local phase despite gait phase offsets.
        step_length = 40
        for gait in cfg.GAITS:
            settings = gait_settings(gait)
            for direction in ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1)):
                magnitude = math.hypot(*direction)
                for name in cfg.LEGS:
                    for local_phase, step, sign in quarter_steps(settings["swing_ratio"]):
                        with self.subTest(gait=gait, direction=direction, leg=name,
                                          phase=local_phase):
                            phase = (local_phase - settings["phase_offsets"][name]) % 1
                            a, b = (calculate_frame(p % 1, 1, direction, gait=gait,
                                                    step_length=step_length)
                                    for p in (phase, phase + step))
                            # World feet: body offset (CoM shift) is compensated.
                            p, q = (world_point(name, f["legs"][name]["target"], f["body_offset"])
                                    for f in (a, b))
                            # Body +X is forward, body +Y is left; input +Y is right.
                            travel = sign * step_length / 4 / magnitude
                            self.assertAlmostEqual(q[0] - p[0], travel * direction[0])
                            self.assertAlmostEqual(q[1] - p[1], -travel * direction[1])


if __name__ == "__main__":
    unittest.main()
