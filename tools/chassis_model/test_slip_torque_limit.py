"""Slip-confidence wheel-torque limiting and mass/friction robustness in MuJoCo."""
import unittest

import mujoco
import numpy as np

from recovery_scene import RecoveryScene
from fsm_host import FirmwareFsm, MODES


def _set_friction(scene, mu):
    scene.model.geom_friction[:, 0] = mu


def _set_base_mass_delta(scene, delta):
    if delta == 0.0:
        return
    m, d, base = scene.model, scene.data, scene.base
    old = float(m.body_mass[base])
    new = old + delta
    m.body_mass[base] = new
    m.body_inertia[base] *= new / old
    qpos, qvel = d.qpos.copy(), d.qvel.copy()
    mujoco.mj_setConst(m, d)
    # mj_setConst resets MjData to model defaults; restore the posed robot.
    d.qpos[:] = qpos
    d.qvel[:] = qvel
    mujoco.mj_forward(m, d)


def _drive(scene, fsm, speed_at, ticks):
    rows = []
    for k in range(ticks):
        t = k / 1000.0
        speed = speed_at(t)
        values, result = scene.step(fsm, speed=speed, yaw_rate=0.0)
        rows.append((t, values[0], result))
    return rows


class SlipTorqueLimitTests(unittest.TestCase):
    def test_low_friction_wheelspin_reduces_tracking_scale(self):
        scene = RecoveryScene(pitch=-.04, roll=.02, lengths=(.19, .19),
                              contact_debounce=True)
        _set_friction(scene, .15)
        fsm = FirmwareFsm('mature', fall_seq=True)
        rows = _drive(scene, fsm, lambda t: .6 if .3 <= t < 1.3 else 0., 1400)
        drive = [(st, r) for t, st, r in rows if .3 <= t < 1.3]
        self.assertTrue(any(r.slip_track_scale < .6 and r.slip_trust < .35
                            for _, r in drive))
        self.assertTrue(all(not r.hard_stop for _, _, r in rows))
        self.assertEqual(rows[-1][2].mode, MODES['mature'])
        # Slip scaling only trims drive tracking; attitude remains bounded.
        self.assertLess(max(abs(st['th_b']) for st, _ in drive), .35)
        self.assertLess(max(abs(st['s_d']) for st, _ in drive), 1.0)

    def test_base_mass_and_friction_grid_runs_and_stops_in_mature(self):
        for mu, dm in ((.4, -2.0), (.4, 2.0), (1.0, -2.0), (1.0, 2.0)):
            with self.subTest(mu=mu, mass_delta_kg=dm):
                scene = RecoveryScene(pitch=-.04, roll=.02,
                                      lengths=(.185, .185),
                                      contact_debounce=True)
                _set_base_mass_delta(scene, dm)
                _set_friction(scene, mu)
                fsm = FirmwareFsm('mature', fall_seq=True)
                rows = _drive(scene, fsm,
                              lambda t: 0. if t < .3 else
                              (.5 if t < 1.8 else 0.), 2600)
                self.assertTrue(all(r.mode == MODES['mature']
                                    for _, _, r in rows))
                self.assertTrue(all(not r.hard_stop for _, _, r in rows))
                drive = [st for t, st, _ in rows if .9 <= t < 1.8]
                self.assertGreater(np.mean([st['s_d'] for st in drive]), .35)
                self.assertLess(max(abs(st['th_b']) for _, st, _ in rows), .30)
                tail = rows[-1][1]
                self.assertLess(abs(tail['s_d']), .15)
                for side in ('L', 'R'):
                    self.assertGreater(tail['l' + side], .16)
                    self.assertLess(tail['l' + side], .21)


if __name__ == '__main__':
    unittest.main()
