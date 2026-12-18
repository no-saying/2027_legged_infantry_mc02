"""Flight (passive airborne) sub-FSM through the six-DOF CAD fixture."""
import unittest

import mujoco
import numpy as np

from fsm_host import FirmwareFsm, MODES
from recovery_scene import RecoveryScene


def _drive(fsm, scene, speed, seconds):
    modes = []
    last = None
    st = None
    for k in range(int(seconds * 1000)):
        values, result = scene.step(fsm, speed=speed, yaw_rate=0.)
        st = values[0]
        if result is not None and result.mode != last:
            last = result.mode
            modes.append((k / 1000., result.mode))
    return modes, result, st


class FlightStepTests(unittest.TestCase):
    def test_vertical_20cm_drop_enters_flight_and_lands_symmetric(self):
        scene = RecoveryScene(pitch=np.radians(.5), contact_debounce=True)
        fsm = FirmwareFsm('mature', fall_seq=True)
        scene.data.qpos[2] += 0.2
        mujoco.mj_forward(scene.model, scene.data)
        modes, result, st = _drive(fsm, scene, 0., 2.0)
        mode_seq = [m for _, m in modes]
        self.assertIn(MODES['flight'], mode_seq)
        # Flight must hand back to Mature and stay there.
        self.assertEqual(mode_seq[-1], MODES['mature'])
        self.assertEqual(mode_seq.count(MODES['flight']), 1)
        self.assertFalse(result.hard_stop)
        self.assertLess(abs(np.degrees(st['th_b'])), 5.)
        self.assertLess(abs(st['lL'] - st['lR']), 0.010)
        self.assertLess(abs(st['s_d']), 0.05)

    def test_drive_off_20cm_step_returns_to_mature_and_recovers(self):
        scene = RecoveryScene(pitch=np.radians(.5),
                              platform_height=0.2, platform_half_x=0.6,
                              platform_half_y=0.8, platform_front_y=0.4,
                              contact_debounce=True)
        fsm = FirmwareFsm('mature', fall_seq=True)
        modes, result, st = _drive(fsm, scene, 1.2, 2.6)
        mode_seq = [m for _, m in modes]
        self.assertIn(MODES['flight'], mode_seq)
        self.assertEqual(mode_seq[-1], MODES['mature'])
        self.assertFalse(result.hard_stop)
        # Wheel has cleared the platform and is on the lower floor.
        self.assertGreater(scene.data.qpos[1], 2.0)
        self.assertLess(abs(scene.data.qpos[2] - 0.26), 0.03)
        self.assertLess(abs(np.degrees(st['th_b'])), 6.)
        self.assertGreater(st['s_d'], 1.0)


if __name__ == '__main__':
    unittest.main()
