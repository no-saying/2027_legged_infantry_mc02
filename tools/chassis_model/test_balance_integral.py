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


def symmetrized_gain(gain):
    """新表已烘入全表左右反射对称化，固件不再做运行时后处理。"""
    return np.asarray(gain,dtype=float).copy()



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
    def test_scheduled_table_is_left_right_reflection_symmetric(self):
        diagnostic=Path(__file__).resolve().parents[2] / 'doc/validation/lqr_translation_retune_20261221/lqr_scheduled_pos650_swing90.json'
        j=json.loads(diagnostic.read_text())
        k=np.asarray(j['K'],dtype=float)
        px=np.eye(10); px[2,2]=px[3,3]=-1.0
        for a,b in ((4,6),(5,7)):
            px[a,a]=px[b,b]=0.0; px[a,b]=px[b,a]=1.0
        pu=np.eye(4)
        for a,b in ((0,1),(2,3)):
            pu[a,a]=pu[b,b]=0.0; pu[a,b]=pu[b,a]=1.0
        mirror=np.einsum('ij,njk,kl->nil',pu,k,px)
        np.testing.assert_allclose(k,mirror,rtol=0.0,atol=1e-9)

    def test_loaded_support_uses_each_legs_length_and_own_trim(self):
        diagnostic=Path(__file__).resolve().parents[2] / 'doc/validation/lqr_translation_retune_20261221/lqr_scheduled_pos650_swing90.json'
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
        diagnostic=Path(__file__).resolve().parents[2] / 'doc/validation/lqr_translation_retune_20261221/lqr_scheduled_pos650_swing90.json'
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
            expected_k=symmetrized_gain(gain[idx]+t*(gain[idx+1]-gain[idx]))
            # 固件对速度误差列另有运行时缩放 (手感调节), 见 balance_control.c。
            source=Path(__file__).resolve().parents[2]/'application/chassis/balance_task/balance_control/balance_control.c'
            scale=re.search(r'#define\s+LQR_SPEED_GAIN_SCALE\s+([0-9.]+)f',
                            source.read_text()).group(1)
            expected_k=np.array(expected_k,dtype=float)
            expected_k[:,1]*=float(scale)
            yaw_scale=re.search(r'#define\s+LQR_LEG_YAW_GAIN_SCALE\s+([0-9.]+)f',
                                source.read_text()).group(1)
            expected_k[2:,2:4]*=float(yaw_scale)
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

    def test_slip_tracking_scale_preserves_attitude_and_leg_rows(self):
        b_full=FirmwareBalance(); b_slip=FirmwareBalance()
        s=observation(s=.02,s_d=.05,phi=.01,phi_d=.02,thL=.02,thR=-.03,
                      thLd=.04,thRd=-.01,th_b=.015,pr=-.02)
        u_full=b_full.command(s,0.,0.,[0.,0.],False,leso_enabled=False)
        b_slip.controller.track_scale=.4
        u_slip=b_slip.command(s,0.,0.,[0.,0.],False,leso_enabled=False)
        # Leg torque rows are attitude/leg-swing feedback and stay full authority.
        np.testing.assert_allclose(u_slip[2:],u_full[2:],rtol=0,atol=1e-6)
        # Wheel rows only lose the position/speed columns (K columns 0/1).
        err=np.array([-.02,-.05,-.01,.02,.02,.04,-.03,-.01,.015,-.02])
        k=np.asarray(b_slip.controller.K,dtype=float)
        track=k[:,0]*err[0]+k[:,1]*err[1]
        diff=.6*track[:2]
        expected=np.clip(np.asarray(u_full[:2])+diff,-3.,3.)
        np.testing.assert_allclose(u_slip[:2],expected,rtol=3e-5,atol=2e-5)
        self.assertGreater(abs(u_slip[0]-u_full[0])+abs(u_slip[1]-u_full[1]),1e-4)

    def test_slip_scale_freezes_speed_integral_until_grip_returns(self):
        b=balance_with_test_gains(np.zeros((4,10)))
        s=observation(th_b=.01,s_d=.01)
        for _ in range(600):
            b.command(s,0.,0.,[0.,0.])
        self.assertTrue(b.controller.int_on)
        before=b.controller.i_sd
        self.assertGreater(before,0.)
        b.controller.track_scale=.4
        s['s_d']=.30
        b.command(s,0.,0.,[0.,0.])
        self.assertAlmostEqual(b.controller.i_sd,before,places=7)
        b.controller.track_scale=1.
        b.command(s,0.,0.,[0.,0.])
        self.assertGreater(b.controller.i_sd,before)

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
