"""Behavioral checks against the compiled firmware balance controller."""
import unittest
import json
import hashlib
import re
import ctypes as ct
import tempfile
from pathlib import Path

import numpy as np

from balance_host import FirmwareBalance


def observation(**changes):
    result=dict(s=0.,s_d=0.,phi=0.,phi_d=0.,thL=0.,thR=0.,
                thLd=0.,thRd=0.,th_b=0.,pr=0.,lL=.19,lR=.19)
    result.update(changes)
    return result


def balance_with_test_gains(gain):
    """Use a known table so anti-windup tests do not depend on tuned LQR gains."""
    gain=np.asarray(gain,dtype=float)
    table=np.stack((gain,gain))
    def c_array(array):
        array=np.asarray(array)
        if array.ndim==0:
            value=f'{float(array):.9g}'
            if '.' not in value and 'e' not in value:
                value += '.0'
            return value+'f'
        return '{'+','.join(c_array(item) for item in array)+'}'
    with tempfile.TemporaryDirectory(prefix='integral_test_gain_') as directory:
        root=Path(directory)
        header=root/'lqr_ident_table.h'
        source=root/'lqr_ident_table.c'
        header.write_text('''#ifndef LQR_IDENT_TABLE_H
#define LQR_IDENT_TABLE_H
#define LQR_IDENT_GRID_N 2
#define LQR_IDENT_CONTROL_PERIOD_S 0.001f
extern const float lqr_ident_grid[LQR_IDENT_GRID_N];
extern const float lqr_ident_K[LQR_IDENT_GRID_N][4][10];
extern const float lqr_ident_ud[LQR_IDENT_GRID_N][4];
extern const float lqr_ident_trim_pitch[LQR_IDENT_GRID_N];
extern const float lqr_ident_trim_swing[LQR_IDENT_GRID_N];
#endif
''')
        source.write_text('''#include "lqr_ident_table.h"
const float lqr_ident_grid[LQR_IDENT_GRID_N] = {0.17625f, 0.33f};
const float lqr_ident_K[LQR_IDENT_GRID_N][4][10] = %s;
const float lqr_ident_ud[LQR_IDENT_GRID_N][4] = {{0}};
const float lqr_ident_trim_pitch[LQR_IDENT_GRID_N] = {0, 0};
const float lqr_ident_trim_swing[LQR_IDENT_GRID_N] = {0, 0};
'''%c_array(table))
        balance=FirmwareBalance(source,header)
    return balance


class IntegralTests(unittest.TestCase):
    def test_loaded_support_uses_each_legs_length_and_own_trim(self):
        diagnostic=Path(__file__).resolve().parents[2] / 'doc/validation/lqr_gimbal_20261217/lqr_scheduled.json'
        design=json.loads(diagnostic.read_text())
        grid=np.array(design['leg_length_grid_m'])
        support=np.array(design['support_force_trim_n'])
        b=FirmwareBalance()
        pair=ct.c_float*2
        b.lib.LQRSupport_Get.argtypes=[ct.c_float,ct.c_float,pair]
        lengths=list(grid)+list((grid[:-1]+grid[1:])*.5)+[.09,.35]
        for left,right in zip(lengths,reversed(lengths)):
            actual=pair()
            b.lib.LQRSupport_Get(left,right,actual)
            expected=[np.interp(left,grid,support[:,0]),np.interp(right,grid,support[:,1])]
            np.testing.assert_allclose(actual,expected,atol=1.e-5,rtol=1.e-6)

    def test_scheduled_gain_and_no_integral_output_match_table(self):
        diagnostic=Path(__file__).resolve().parents[2] / 'doc/validation/lqr_gimbal_20261217/lqr_scheduled.json'
        header=Path(__file__).resolve().parents[2] / 'application/chassis/model/lqr_ident_table/lqr_ident_table.h'
        self.assertIn(hashlib.sha256(diagnostic.read_bytes()).hexdigest(), header.read_text())
        j=json.loads(diagnostic.read_text())
        grid=np.array(j['leg_length_grid_m']);gain=np.array(j['K'])
        trim_input=np.array(j['ud_wheel_then_hip'])
        b=FirmwareBalance()
        lengths = list(grid) + list((grid[:-1]+grid[1:])*.5)
        pairs = [(l,l) for l in lengths] + [(.09,.10),(.10,.12),(.32,.35)]
        for left,right in pairs:
            s=observation(s=.01,s_d=-.02,phi=.03,phi_d=.04,
                thL=.01,thR=-.02,thLd=.03,thRd=-.04,th_b=.015,pr=-.02,
                lL=left,lR=right)
            output=b.command(s,0.,0.,[0.,0.],False)
            length=.5*(np.clip(left,grid[0],grid[-1])+np.clip(right,grid[0],grid[-1]))
            idx=np.clip(np.searchsorted(grid,length)-1,0,len(grid)-2)
            t=(length-grid[idx])/(grid[idx+1]-grid[idx])
            expected_k=gain[idx]+t*(gain[idx+1]-gain[idx])
            # 固件对速度误差列另有运行时缩放 (手感调节), 见 balance_control.c。
            source=Path(__file__).resolve().parents[2]/'application/chassis/balance_task/balance_control/balance_control.c'
            scale=re.search(r'#define\s+LQR_SPEED_GAIN_SCALE\s+([0-9.]+)f',
                            source.read_text()).group(1)
            expected_k=np.array(expected_k,dtype=float)
            expected_k[:,1]*=float(scale)
            np.testing.assert_allclose(b.controller.K,expected_k,rtol=3e-5,atol=2e-5)
            # 整套辨识 A/B 和控制器均采用此内部基底，参考同步变换。
            err=np.array([-s['s'],-s['s_d'],-s['phi'],s['phi_d'],s['thL'],s['thLd'],
                          s['thR'],s['thRd'],s['th_b'],s['pr']])
            expected_ud=trim_input[idx]+t*(trim_input[idx+1]-trim_input[idx])
            expected=expected_ud-expected_k@err
            expected[:2]=np.clip(expected[:2],-3.,3.)
            expected[2:]=np.clip(expected[2:],-12.,12.)
            np.testing.assert_allclose(output,expected,rtol=3e-5,atol=2e-5)

    def test_waits_then_corrects_bias_and_resets_on_inhibit(self):
        b=balance_with_test_gains(np.zeros((4,10)));s=observation(th_b=.01,s_d=.01)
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
        gain=np.zeros((4,10));gain[0,0]=-100.
        b=balance_with_test_gains(gain);s=observation(s=.5,th_b=.14,s_d=.05)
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
        # 使用足够大的位置增益，确保在当前误差包络内腿矩仍饱和。
        gain=np.zeros((4,10));gain[2,0]=gain[3,0]=200.
        b=balance_with_test_gains(gain);s=observation(s=-.5,s_d=.9,phi=.5,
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
        b=balance_with_test_gains(np.zeros((4,10)));s=observation(th_b=.21,thL=.18,thR=.18)
        for _ in range(600):
            b.command(s,0.,0.,[0.,0.])
        self.assertTrue(b.controller.int_on)
        self.assertGreater(b.controller.i_thb,0.)

    def test_loaded_table_integral_setting_matches_firmware_header(self):
        header = (Path(__file__).resolve().parents[2] /
                  'application/chassis/model/lqr_ident_table/lqr_ident_table.h').read_text()
        self.assertIn('#define LQR_IDENT_USE_AUX_INTEGRAL 1', header)
        b=FirmwareBalance();s=observation(th_b=.01,s_d=.01)
        for _ in range(600):
            b.command(s,0.,0.,[0.,0.],True)
        self.assertFalse(b.controller.int_inhibit)
        self.assertEqual(b.controller.int_on,1)

    def test_integral_correction_has_independent_limits(self):
        b=balance_with_test_gains(np.zeros((4,10)))
        s=observation(th_b=.14,s_d=.1)
        for _ in range(12000):
            b.command(s,0.,0.,[0.,0.])
        self.assertAlmostEqual(b.controller.i_sd,.8,places=6)
        self.assertAlmostEqual(b.controller.i_thb,.3,places=6)
        self.assertLessEqual(abs(3.*b.controller.i_sd),2.400001)
        self.assertLessEqual(abs(20.*b.controller.i_thb),6.000001)


if __name__=='__main__':
    unittest.main()
