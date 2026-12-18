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


if __name__ == '__main__':
    unittest.main()
