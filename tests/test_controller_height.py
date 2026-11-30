"""Controller height changes without hardware or UDP."""
import unittest
from unittest.mock import Mock, patch

import main
from robot import config as cfg
from robot.joystick import get_dpad_vertical


class ControllerHeightTests(unittest.TestCase):
    def test_hat_and_button_fallback(self):
        controller = Mock()
        controller.get_numhats.return_value = 1
        for direction in (-1, 0, 1):
            controller.get_hat.return_value = (0, direction)
            self.assertEqual(get_dpad_vertical(controller), direction)
        controller.get_numhats.return_value = 0
        controller.get_numbuttons.return_value = 16
        controller.get_button.side_effect = lambda i: i == cfg.DPAD_UP_BUTTON
        self.assertEqual(get_dpad_vertical(controller), 1)
        controller.get_button.side_effect = lambda i: i == cfg.DPAD_DOWN_BUTTON
        self.assertEqual(get_dpad_vertical(controller), -1)
        controller.get_numbuttons.return_value = 0
        self.assertEqual(get_dpad_vertical(controller), 0)

    def run_loop(self, directions, limits=None):
        """Foot heights sent by main.py, starting from the configured z_height."""
        frames = []
        with patch.object(cfg, 'HEIGHT_LIMITS', limits or cfg.HEIGHT_LIMITS), \
                patch.object(main, 'get_left_stick', return_value=(0, 0)), \
                patch.object(main, 'get_right_stick', return_value=(0, 0)), \
                patch.object(main, 'get_r1', return_value=False), \
                patch.object(main, 'get_gait_button', return_value=False), \
                patch.object(main, 'get_dpad_vertical', side_effect=[*directions, KeyboardInterrupt]), \
                patch.object(main, 'send_frame', side_effect=lambda sock, frame: frames.append(frame)), \
                patch.object(main.time, 'sleep'), patch('builtins.print'):
            with self.assertRaises(KeyboardInterrupt):
                main.main_loop(Mock(), Mock())
        return [frame['legs']['lf']['target'][2] for frame in frames]

    def test_press_hold_release_and_reverse(self):
        # Up lowers z (body rises); one change per press.
        h, step = cfg.z_height, cfg.HEIGHT_STEP
        self.assertEqual(self.run_loop([1, 1, 0, 1, 0, -1]),
                         [h, h - step, h - step, h - step, h - 2 * step, h - 2 * step, h - step])

    def test_height_limits(self):
        h = cfg.z_height
        self.assertEqual(self.run_loop([1], (h, h + 100)), [h, h])
        self.assertEqual(self.run_loop([-1], (h - 100, h)), [h, h])


if __name__ == '__main__':
    unittest.main()
