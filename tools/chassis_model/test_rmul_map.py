"""Import the official RMUL 2027 STEP-R1 arena into the MuJoCo scene."""
import unittest

import numpy as np

from recovery_scene import RecoveryScene
from fsm_host import FirmwareFsm, MODES
from rmul2027_map import find_map_root


@unittest.skipUnless(find_map_root() is not None, 'RMUL2027 map package not found')
class RmulMapTests(unittest.TestCase):
    def test_official_map_loads_and_robot_drives_on_floor(self):
        scene = RecoveryScene(pitch=-.02, lengths=(.185, .185),
                              yaw=-np.pi / 2, contact_debounce=True,
                              rmul_map=True, map_spawn=(1.25, 6.75))
        names = {scene.model.geom(i).name for i in range(scene.model.ngeom)}
        for name in ('rmul_wall_west', 'rmul_wall_east', 'rmul_red_highland',
                     'rmul_blue_highland', 'rmul_red_tunnel_roof',
                     'rmul_blue_tunnel_roof', 'rmul_floor_visual'):
            self.assertIn(name, names)
        floor = scene.model.geom('floor').id
        self.assertAlmostEqual(float(scene.model.geom_friction[floor, 0]), .8)
        fsm = FirmwareFsm('mature', fall_seq=True)
        result = None
        for k in range(1000):
            values, result = scene.step(fsm, speed=.3 if k > 200 else 0.)
        self.assertEqual(result.mode, MODES['mature'])
        self.assertFalse(result.hard_stop)
        # Robot local +Y is rotated -90 deg at spawn, so forward is map +X/east.
        self.assertGreater(float(scene.data.qpos[0]), .05)
        self.assertLess(abs(float(values[0]['th_b'])), .2)

    def test_auto_step_climbs_onto_map_highland(self):
        scene = RecoveryScene(pitch=np.radians(.5), lengths=(.115, .115),
                              yaw=-np.pi / 2, contact_debounce=True,
                              rmul_map=True, map_spawn=(1.25, 6.75))
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.set_auto_step(True)
        entered = returned = False
        last = None
        for k in range(11000):
            speed = .3
            if fsm.mode == MODES['step']:
                speed = 0.
            values, result = scene.step(fsm, speed=speed, yaw_rate=0.)
            if result.mode != last:
                if result.mode == MODES['step']:
                    entered = True
                if entered and result.mode == MODES['mature']:
                    returned = True
                last = result.mode
            if result.hard_stop or returned:
                break
        self.assertTrue(entered)
        self.assertTrue(returned)
        self.assertEqual(result.mode, MODES['mature'])
        self.assertFalse(result.hard_stop)
        # Both wheels end on top of the 0.2 m red highland (world x > 1.25).
        m, d = scene.model, scene.data
        wl = d.xpos[m.body('wheel_L').id]
        wr = d.xpos[m.body('wheel_R').id]
        self.assertGreater(float(d.qpos[0]), 1.25)
        self.assertGreater(float(wl[2]), .25)
        self.assertGreater(float(wr[2]), .25)
        self.assertLess(abs(np.degrees(values[0]['th_b'])), 12.)


if __name__ == '__main__':
    unittest.main()
