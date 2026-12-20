"""Behavioral checks for the firmware LESO + slow CoM-bias estimator."""
import json
import unittest
from pathlib import Path

import numpy as np

from balance_host import FirmwareBalance


class LesoTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(__file__).resolve().parents[2]
        self.design = json.loads(
            (self.root / 'doc/validation/lqr_weight_retune_20261219/lqr_scheduled.json').read_text())
        self.grid = np.asarray(self.design['leg_length_grid_m'], float)
        self.index = 3
        self.length = float(self.grid[self.index])
        self.A = np.asarray(self.design['A'][self.index], float)
        self.B = np.asarray(self.design['B'][self.index], float)
        trim = np.asarray(
            self.design['trim_force_moment_wheel_theta_pitch_dz'][self.index], float)
        self.ud = np.asarray(self.design['ud_wheel_then_hip'][self.index], float)
        self.trim = trim
        self.trim_state = np.array(
            [0., 0., 0., 0., trim[6], 0., trim[7], 0., trim[8], 0.])
        self.balance = FirmwareBalance()

    def state_from_internal(self, x):
        return dict(s=-x[0], s_d=-x[1], phi=-x[2], phi_d=x[3],
                    thL=x[4], thLd=x[5], thR=x[6], thRd=x[7],
                    th_b=x[8], pr=x[9], lL=self.length, lR=self.length)

    def step_linear(self, x, dtrue, leso_enabled=True, integral_enabled=True):
        st = self.state_from_internal(x)
        u = np.asarray(self.balance.command(
            st, 0., self.trim[8], [self.trim[6], self.trim[7]],
            integral_enabled=integral_enabled, leso_enabled=leso_enabled), float)
        xi = x - self.trim_state
        x_next = self.trim_state + self.A @ xi + self.B @ ((u - self.ud) + dtrue)
        return x_next, u

    def test_leso_header_enabled_and_design_has_ab(self):
        header = (self.root / 'application/chassis/model/lqr_ident_table/lqr_ident_table.h').read_text()
        self.assertIn('#define LQR_IDENT_HAS_LESO 1', header)
        self.assertIn('#define LQR_IDENT_LESO_BANDWIDTH_RAD_S 30f', header)
        self.assertEqual(np.asarray(self.design['A']).shape, (11, 10, 10))
        self.assertEqual(np.asarray(self.design['B']).shape, (11, 10, 4))

    def test_leso_estimates_and_cancels_matched_disturbance(self):
        dtrue = np.array([0.2, 0.2, 0.5, 0.5])
        x = self.trim_state.copy()
        for _ in range(12000):
            x, _ = self.step_linear(x, dtrue, leso_enabled=True,
                                    integral_enabled=True)
        leso_d = np.asarray(self.balance.controller.leso_d, float)
        leso_com = np.asarray(self.balance.controller.leso_com, float)
        np.testing.assert_allclose(leso_d, dtrue, rtol=0.03, atol=0.02)
        # Slow CoM/trim component converges to the same slow disturbance.
        np.testing.assert_allclose(leso_com, dtrue, rtol=0.03, atol=0.02)
        self.assertEqual(self.balance.controller.leso_enabled, 1)
        self.assertEqual(self.balance.controller.leso_init, 1)

    def test_leso_disabled_or_inhibited_resets_observer(self):
        dtrue = np.array([0.1, 0.1, 0.3, 0.3])
        x = self.trim_state.copy()
        for _ in range(500):
            x, _ = self.step_linear(x, dtrue, leso_enabled=True)
        self.assertGreater(abs(self.balance.controller.leso_d[2]), 0.1)
        self.balance.command(self.state_from_internal(x), 0., self.trim[8],
                             [self.trim[6], self.trim[7]],
                             integral_enabled=True, leso_enabled=False)
        self.assertEqual(list(self.balance.controller.leso_d), [0., 0., 0., 0.])
        self.assertEqual(self.balance.controller.leso_init, 0)
        # int_inhibit (integral disabled) also pauses/resets the observer.
        self.balance.command(self.state_from_internal(x), 0., self.trim[8],
                             [self.trim[6], self.trim[7]],
                             integral_enabled=False, leso_enabled=True)
        self.assertEqual(list(self.balance.controller.leso_d), [0., 0., 0., 0.])
        self.assertEqual(self.balance.controller.leso_init, 0)

    def test_leso_disturbance_estimates_are_bounded(self):
        # Large matched disturbances must not wind the observer estimate up.
        dtrue = np.array([30., 30., 60., 60.])
        x = self.trim_state.copy()
        for _ in range(1000):
            x, _ = self.step_linear(x, dtrue, leso_enabled=True)
        d = np.asarray(self.balance.controller.leso_d, float)
        np.testing.assert_array_less(np.abs(d[:2]), 1.0 + 1e-4)
        np.testing.assert_array_less(np.abs(d[2:]), 3.0 + 1e-4)


if __name__ == '__main__':
    unittest.main()
