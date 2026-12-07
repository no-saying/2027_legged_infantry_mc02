"""Behavioral checks against the compiled firmware balance controller."""
import unittest
import json
from pathlib import Path

import numpy as np

from balance_host import FirmwareBalance


def observation(**changes):
    result=dict(s=0.,s_d=0.,phi=0.,phi_d=0.,thL=0.,thR=0.,
                thLd=0.,thRd=0.,th_b=0.,pr=0.,lL=.19,lR=.19)
    result.update(changes)
    return result


class IntegralTests(unittest.TestCase):
    def test_exported_gain_and_no_integral_output_match_candidate(self):
        j=json.loads(Path(__file__).with_name('lqr_gain_diagnostic.json').read_text())
        grid=np.array(j['leg_length_grid_m']);gain=np.array(j['K'])
        b=FirmwareBalance()
        for left,right in ((.17,.18),(.184,.194),(.195,.197),(.28,.30)):
            s=observation(s=.01,s_d=-.02,phi=.03,phi_d=.04,
                thL=.01,thR=-.02,thLd=.03,thRd=-.04,th_b=.015,pr=-.02,
                lL=left,lR=right)
            output=b.command(s,0.,0.,[0.,0.],False)
            length=.5*(np.clip(left,.176,.289)+np.clip(right,.176,.289))
            idx=np.clip(np.searchsorted(grid,length)-1,0,len(grid)-2)
            t=(length-grid[idx])/(grid[idx+1]-grid[idx])
            expected_k=gain[idx]+t*(gain[idx+1]-gain[idx])
            np.testing.assert_allclose(b.controller.K,expected_k,rtol=2e-6,atol=2e-6)
            err=np.array([s[n] for n in ('s','s_d','phi','phi_d','thL','thLd','thR','thRd','th_b','pr')])
            expected=-expected_k@err
            expected[:2]=np.clip(expected[:2],-3.,3.)
            expected[2:]=np.clip(expected[2:],-12.,12.)
            np.testing.assert_allclose(output,expected,rtol=2e-6,atol=2e-6)

    def test_waits_then_corrects_bias_and_resets_on_inhibit(self):
        b=FirmwareBalance();s=observation(th_b=.01,s_d=.01)
        for _ in range(300):
            b.command(s,0.,0.,[0.,0.],False)
        self.assertEqual((b.controller.int_on,b.controller.int_hold), (0,0))
        self.assertEqual((b.controller.i_sd,b.controller.i_thb), (0.,0.))
        for _ in range(99):
            b.command(s,0.,0.,[0.,0.])
        self.assertEqual(b.controller.int_on,0)
        for _ in range(501):
            b.command(s,0.,0.,[0.,0.])
        self.assertEqual(b.controller.int_on,1)
        self.assertGreater(b.controller.i_sd,0.)
        self.assertGreater(b.controller.i_thb,0.)
        b.command(s,0.,0.,[0.,0.],False)
        self.assertEqual((b.controller.i_sd,b.controller.i_thb), (0.,0.))
        self.assertEqual((b.controller.int_on,b.controller.int_hold), (0,0))

    def test_wheel_saturation_blocks_further_windup_but_allows_unwinding(self):
        b=FirmwareBalance();s=observation(s=-.5,th_b=.14,s_d=.05)
        for _ in range(800):
            u=b.command(s,0.,0.,[0.,0.])
        self.assertTrue(b.controller.int_on)
        self.assertAlmostEqual(b.controller.i_sd,0.,places=7)
        self.assertEqual(u[0],-3.)
        b.controller.i_sd=.1
        s['s_d']=-.01
        previous=b.controller.i_sd
        b.command(s,0.,0.,[0.,0.])
        self.assertLess(b.controller.i_sd,previous)

    def test_hip_saturation_blocks_further_windup_and_large_pitch_resets(self):
        b=FirmwareBalance();s=observation(s=.5,s_d=.9,phi=.5,
                                         thL=-.14,thR=-.14,th_b=.14)
        for _ in range(500):
            u=b.command(s,0.,0.,[0.,0.])
        self.assertTrue(b.controller.int_on)
        self.assertAlmostEqual(b.controller.i_thb,0.,places=7)
        self.assertTrue(min(u[2:])<=-12.)
        s['th_b']=.46
        b.command(s,0.,0.,[0.,0.])
        self.assertEqual((b.controller.int_on,b.controller.int_hold), (0,0))
        self.assertEqual((b.controller.i_sd,b.controller.i_thb), (0.,0.))

    def test_reengages_after_push_leaves_moderate_stationary_pitch(self):
        b=FirmwareBalance();s=observation(th_b=.21,thL=.18,thR=.18)
        for _ in range(600):
            b.command(s,0.,0.,[0.,0.])
        self.assertTrue(b.controller.int_on)
        self.assertGreater(b.controller.i_thb,0.)

    def test_integral_correction_has_independent_limits(self):
        b=FirmwareBalance();s=observation(th_b=.14,s_d=.1)
        for _ in range(5000):
            b.command(s,0.,0.,[0.,0.])
        self.assertAlmostEqual(b.controller.i_sd,.3,places=6)
        self.assertAlmostEqual(b.controller.i_thb,.3,places=6)
        self.assertLessEqual(abs(2.*b.controller.i_sd),.600001)
        self.assertLessEqual(abs(20.*b.controller.i_thb),6.000001)


if __name__=='__main__':
    unittest.main()
