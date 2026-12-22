"""Onestep/Twostep step-up sub-FSM on a 20 cm MuJoCo step."""
import unittest

import numpy as np

from fsm_host import FirmwareFsm, MODES
from recovery_scene import RecoveryScene


class StepUpTests(unittest.TestCase):
    def test_auto_detect_and_climb_20cm_step(self):
        scene = RecoveryScene(pitch=np.radians(.5), lengths=(.115, .115),
                              swings=(0., 0.), step_up_height=0.2,
                              step_up_front_y=0.55, contact_debounce=True)
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.set_auto_step(True)
        mode_seq = []
        last = None
        result = None
        speed = 0.3
        for k in range(10000):
            if last == MODES['mature'] and k > 2000:
                speed = 0.0
            values, result = scene.step(fsm, speed=speed, yaw_rate=0.)
            if result.mode != last:
                last = result.mode
                mode_seq.append((k / 1000., result.mode))
        modes = [m for _, m in mode_seq]
        self.assertIn(MODES['step'], modes)
        self.assertIn(MODES['mature'], modes)
        self.assertEqual(result.mode, MODES['mature'])
        self.assertFalse(result.hard_stop)
        m, d = scene.model, scene.data
        wl = d.xpos[m.body('wheel_L').id]
        wr = d.xpos[m.body('wheel_R').id]
        # Both wheels are on the step top, chassis stable above them.
        self.assertGreater(wl[1], 0.55)
        self.assertGreater(wr[1], 0.55)
        self.assertGreater(wl[2], 0.25)
        self.assertGreater(wr[2], 0.25)
        self.assertGreater(d.qpos[2], 0.36)
        self.assertLess(abs(np.degrees(values[0]['th_b'])), 12.)
        self.assertGreater(values[8][0], 50.)
        self.assertGreater(values[8][1], 50.)

    def test_flat_ground_driving_does_not_trigger_step(self):
        scene = RecoveryScene(lengths=(.18, .18), swings=(0., 0.),
                              contact_debounce=True)
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.set_auto_step(True)
        for k in range(2000):
            speed = 0.3 if k < 1000 else 0.0
            _, r = scene.step(fsm, speed=speed, yaw_rate=0.)
            self.assertEqual(r.mode, MODES['mature'])


if __name__ == '__main__':
    unittest.main()
