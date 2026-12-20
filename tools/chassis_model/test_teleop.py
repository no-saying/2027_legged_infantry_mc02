"""Keyboard state machine checks for the interactive MuJoCo teleop."""
import unittest

from gui_teleop import TeleopController, MODES


class TeleopControllerTests(unittest.TestCase):
    def test_estop_reenable_waits_for_explicit_recovery(self):
        c = TeleopController()
        sp, ya, wm, rec, jump, step, hold = c.update({'space': True}, MODES['mature'], .001)
        self.assertTrue(c.estop)
        self.assertTrue(hold)
        self.assertEqual((rec, jump, step), (False, False, False))
        sp, ya, wm, rec, jump, step, hold = c.update({'Return': True}, MODES['dead'], .001)
        self.assertFalse(c.estop)
        self.assertTrue(c.standby)
        self.assertTrue(hold)
        self.assertFalse(rec)
        for _ in range(500):
            sp, ya, wm, rec, jump, step, hold = c.update({}, MODES['dead'], .001)
            self.assertTrue(hold)
            self.assertFalse(rec)
        sp, ya, wm, rec, jump, step, hold = c.update({'r': True}, MODES['dead'], .001)
        self.assertTrue(rec)
        self.assertFalse(hold)
        self.assertFalse(c.standby)
        self.assertEqual(sp, 0.)

    def test_step_and_gyro_keys(self):
        c = TeleopController(gyro_rate=1.8, yaw_accel=10.)
        sp, ya, wm, rec, jump, step, hold = c.update({'t': True}, MODES['mature'], .001)
        self.assertTrue(step)
        self.assertFalse(rec)
        c.update({'g': True}, MODES['mature'], .001)
        for _ in range(300):
            sp, ya, wm, rec, jump, step, hold = c.update({}, MODES['mature'], .001)
        self.assertEqual(wm, 'gyro')
        self.assertAlmostEqual(ya, 1.8, places=2)
        sp, ya, wm, rec, jump, step, hold = c.update({'j': True}, MODES['mature'], .001)
        self.assertTrue(jump)
        self.assertFalse(step)


if __name__ == '__main__':
    unittest.main()
