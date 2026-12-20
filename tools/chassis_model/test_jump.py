"""Active Jump sub-FSM vertical jump regression in MuJoCo."""
import unittest

import numpy as np

from fsm_host import FirmwareFsm, MODES
from recovery_scene import RecoveryScene


class JumpTests(unittest.TestCase):
    def test_vertical_jump_and_land(self):
        scene = RecoveryScene(pitch=np.radians(.5), lengths=(.115, .115),
                              swings=(0., 0.), contact_debounce=True)
        fsm = FirmwareFsm('mature', fall_seq=True)
        z0 = float(scene.data.qpos[2])
        modes = []
        phases = []
        last_mode = None
        last_phase = None
        max_dz = 0.
        result = None
        for k in range(3000):
            values, result = scene.step(fsm, speed=0., yaw_rate=0.,
                                        jump=(k == 100))
            st = values[0]
            max_dz = max(max_dz, float(scene.data.qpos[2]) - z0)
            if result.mode != last_mode:
                last_mode = result.mode
                modes.append(result.mode)
            if result.mode == MODES['jump']:
                phase, _ = fsm.jump_debug()
                if phase != last_phase:
                    last_phase = phase
                    phases.append(phase)
        self.assertEqual(modes[:3], [MODES['mature'], MODES['jump'],
                                     MODES['mature']])
        self.assertEqual(modes.count(MODES['jump']), 1)
        self.assertEqual(result.mode, MODES['mature'])
        self.assertFalse(result.hard_stop)
        self.assertFalse(result.overtime)
        self.assertGreater(max_dz, 0.08)
        self.assertLess(abs(np.degrees(values[0]['th_b'])), 10.)
        self.assertGreater(values[8][0], 50.)
        self.assertGreater(values[8][1], 50.)
        self.assertTrue(values[7][0] and values[7][1])
        self.assertEqual(phases[:5], [0, 1, 2, 3, 4])

    def test_run_up_jump_onto_20cm_step(self):
        scene = RecoveryScene(pitch=np.radians(.5), lengths=(.19, .19),
                              swings=(0., 0.), step_up_height=0.20,
                              step_up_front_y=1.20, step_up_depth=1.5,
                              contact_debounce=True)
        fsm = FirmwareFsm('mature', fall_seq=True)
        z0 = float(scene.data.qpos[2])
        fired = False
        modes = []
        last_mode = None
        max_dz = 0.
        result = None
        for k in range(2500):
            speed = 1.0 if not fired else 0.0
            fire = (not fired and float(scene.data.qpos[1]) >= 0.54)
            values, result = scene.step(fsm, speed=speed, yaw_rate=0.,
                                        jump=fire)
            if fire:
                fired = True
            st = values[0]
            max_dz = max(max_dz, float(scene.data.qpos[2]) - z0)
            if result.mode != last_mode:
                last_mode = result.mode
                modes.append(result.mode)
        self.assertEqual(modes[:3], [MODES['mature'], MODES['jump'],
                                     MODES['mature']])
        self.assertEqual(result.mode, MODES['mature'])
        self.assertFalse(result.hard_stop)
        self.assertGreater(max_dz, 0.14)
        m, d = scene.model, scene.data
        wl = d.xpos[m.body('wheel_L').id]
        wr = d.xpos[m.body('wheel_R').id]
        self.assertGreater(wl[1], 1.22)
        self.assertGreater(wr[1], 1.22)
        self.assertGreater(wl[2], 0.25)
        self.assertGreater(wr[2], 0.25)
        self.assertGreater(d.qpos[2], 0.35)
        self.assertLess(abs(np.degrees(st['th_b'])), 10.)
        self.assertGreater(values[8][0], 40.)
        self.assertGreater(values[8][1], 40.)


if __name__ == '__main__':
    unittest.main()
