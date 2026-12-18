"""Basic simulated KNN liftoff detection on the six-DOF CAD fixture."""
import unittest

import mujoco
import numpy as np

from fsm_host import FirmwareFsm, MODES
from recovery_scene import RecoveryScene


class LiftoffKnnSimTests(unittest.TestCase):
    def test_ground_driving_does_not_trigger_knn_liftoff(self):
        # contact_debounce=False means the support-based flight flag is never
        # raised; the only possible Flight trigger is detect.liftoff (KNN).
        scene = RecoveryScene(pitch=-.04, roll=.02, lengths=(.15, .15),
                              swings=(0., 0.), contact_debounce=False)
        fsm = FirmwareFsm('mature', fall_seq=True)
        for k in range(1000):
            speed = 1.0 if k < 500 else -0.8
            _, r = scene.step(fsm, speed=speed, yaw_rate=0.)
            self.assertEqual(r.mode, MODES['mature'])
            self.assertEqual(r.liftoff, 0)

    def test_ground_standing_across_leg_lengths_never_triggers(self):
        for lengths in ((.115, .115), (.21, .21), (.30, .30),
                        (.15, .27)):
            with self.subTest(lengths=lengths):
                scene = RecoveryScene(lengths=lengths, swings=(0., 0.),
                                      contact_debounce=False)
                fsm = FirmwareFsm('mature', fall_seq=True)
                for _ in range(500):
                    _, r = scene.step(fsm, speed=0., yaw_rate=0.)
                    self.assertEqual(r.mode, MODES['mature'])
                    self.assertEqual(r.liftoff, 0)

    def test_knn_only_drop_triggers_on_short_and_long_legs(self):
        for lengths in ((.115, .125), (.25, .27)):
            with self.subTest(lengths=lengths):
                scene = RecoveryScene(pitch=np.radians(.5), lengths=lengths,
                                      swings=(0., 0.), contact_debounce=False)
                fsm = FirmwareFsm('mature', fall_seq=True)
                scene.data.qpos[2] += 0.2
                mujoco.mj_forward(scene.model, scene.data)
                peak_conf = 0.
                entered = False
                for _ in range(120):
                    _, r = scene.step(fsm, speed=0., yaw_rate=0.)
                    peak_conf = max(peak_conf, r.liftoff_conf)
                    if r.mode == MODES['flight']:
                        entered = True
                        break
                self.assertTrue(entered)
                self.assertGreaterEqual(peak_conf, 0.75)

    def test_knn_only_vertical_drop_enters_flight_and_lands(self):
        scene = RecoveryScene(pitch=np.radians(.5), lengths=(.115, .115),
                              swings=(0., 0.), contact_debounce=False)
        fsm = FirmwareFsm('mature', fall_seq=True)
        scene.data.qpos[2] += 0.2
        mujoco.mj_forward(scene.model, scene.data)
        modes = []
        peak_conf = 0.
        last = None
        for k in range(800):
            values, r = scene.step(fsm, speed=0., yaw_rate=0.)
            peak_conf = max(peak_conf, r.liftoff_conf)
            if r.mode != last:
                last = r.mode
                modes.append((k / 1000., r.mode))
        self.assertGreaterEqual(peak_conf, 0.75)
        self.assertIn(MODES['flight'], [m for _, m in modes])
        self.assertEqual(r.mode, MODES['mature'])
        self.assertFalse(r.hard_stop)
        self.assertLess(abs(np.degrees(values[0]['th_b'])), 6.)


if __name__ == '__main__':
    unittest.main()
