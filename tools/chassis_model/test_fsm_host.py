"""Regressions through linked firmware FSMs, rather than copied task blocks."""
import math
import ctypes as ct
from pathlib import Path
import tempfile
import unittest

from fsm_host import FirmwareFsm, MODES, load_fsm


Q = (5.7, 1.9, -.5, 1.9)  # Valid active joint poses; synthetic sensor tests.


def state(**changes):
    st = dict(s=0., s_d=0., phi=0., phi_d=0., thL=0., thR=0., thLd=0.,
              thRd=0., th_b=0., pr=0., lL=.19, lR=.19)
    st.update(changes)
    return st


class FsmTests(unittest.TestCase):
    def fixture(self, mode='mature', **changes):
        fsm = FirmwareFsm(mode)
        fsm.observe(state(**changes), Q)
        return fsm

    def test_first_command_is_shaped_and_position_integrated_once(self):
        for sign in (-1., 1.):
            fsm = self.fixture()
            r = fsm.step(speed=sign)
            self.assertEqual(r.command[0], sign)
            self.assertGreater(sign*r.reference.speed_ref, 0.)
            self.assertLess(abs(r.reference.speed_ref), .003)
            previous = r.reference.position_ref
            for _ in range(700):
                r = fsm.step(speed=sign)
                self.assertAlmostEqual(r.command[0], sign)
                self.assertAlmostEqual(r.reference.position_ref-previous,
                                       r.reference.speed_ref*.001, delta=1.e-7)
                previous = r.reference.position_ref

    def test_minimum_length_entry_and_independent_height_targets(self):
        short = self.fixture(lL=.09999999, lR=.10000001)
        short.height(.1, initialize=True)
        other = self.fixture(lL=.33, lR=.33)
        other.height(.33, initialize=True)
        for _ in range(20):
            a, b = short.step(), other.step()
            for length in a.reference.leg_len:
                self.assertAlmostEqual(length, .1, delta=1.e-6)
            for length in b.reference.leg_len:
                self.assertAlmostEqual(length, .33, delta=1.e-6)
        # At the short target there must be no unconditional 90 N escape force.
        self.assertLess(max(a.force), 100.)

    def test_speed_trajectory_bounds_jerk_and_settles_symmetrically(self):
        shape = load_fsm().SwingFeedforward_ShapeSpeed
        shape.argtypes = [ct.c_float]*4 + [ct.POINTER(ct.c_float)]*2
        trajectories = []
        for sign in (-1., 1.):
            v, a = ct.c_float(0.), ct.c_float(0.)
            samples = []
            for target in (sign*.6, 0., -sign*.6, sign*.6):
                for _ in range(3000):
                    previous_v, previous_a = v.value, a.value
                    shape(target, previous_v, .19, .001, ct.byref(v), ct.byref(a))
                    self.assertLessEqual(abs(a.value-previous_a), .00301)
                    self.assertLessEqual(abs(a.value), 2.50001)
                    self.assertAlmostEqual(v.value-previous_v, a.value*.001, delta=5.e-8)
                    self.assertLessEqual(abs(v.value), .600002)
                    samples.append(v.value)
                self.assertAlmostEqual(v.value, target, delta=1.e-6)
                self.assertLess(abs(a.value), 1.e-4)
            trajectories.append(samples)
        for backward, forward in zip(*trajectories):
            self.assertAlmostEqual(backward, -forward, delta=1.e-6)

    def test_candidate_tables_are_isolated_and_used_by_the_whole_c_fsm(self):
        baseline = self.fixture()
        before = list(baseline.step().raw_output)
        with tempfile.TemporaryDirectory(prefix='fsm_candidate_test_') as temp:
            for value in (.25, .75):
                directory = Path(temp)/str(value)
                directory.mkdir()
                (directory/'lqr_ident_table.h').write_text('''
#define LQR_IDENT_GRID_N 2
#define LQR_IDENT_CONTROL_PERIOD_S .001f
#define LQR_IDENT_USE_TRIM_FEEDFORWARD 1
#define LQR_IDENT_USE_LOADED_TRIM 1
#define LQR_IDENT_USE_AUX_INTEGRAL 0
#define LQR_IDENT_HAS_LEG_TRIMS 1
extern const float lqr_ident_grid[2], lqr_ident_K[2][4][10];
extern const float lqr_ident_ud[2][4], lqr_ident_trim_pitch[2];
extern const float lqr_ident_trim_swing[2], lqr_ident_trim_swing_lr[2][2];
''')
                (directory/'lqr_ident_table.c').write_text('''
#include "lqr_ident_table.h"
const float lqr_ident_grid[2]={.176f,.289f};
const float lqr_ident_K[2][4][10]={0};
const float lqr_ident_trim_pitch[2]={.01f,.01f};
const float lqr_ident_trim_swing[2]={.02f,.02f};
const float lqr_ident_trim_swing_lr[2][2]={{.02f,.02f},{.02f,.02f}};
const float lqr_ident_ud[2][4]={{VALUE,VALUE,-1.f,-1.f},{VALUE,VALUE,-1.f,-1.f}};
'''.replace('VALUE',str(value)+'f'))
                candidate = FirmwareFsm(gain_table=directory)
                candidate.observe(state(), Q)
                r = candidate.step()
                self.assertEqual(list(r.raw_output), [value,value,-1.,-1.])
                # References must use the candidate header/trims as well.
                self.assertGreater(r.reference.leg_swing[0], 0.)
                self.assertNotEqual(list(r.raw_output), before)
        after = self.fixture().step()
        self.assertEqual(list(after.raw_output), before)

    def test_final_angle_and_rate_agree_during_acceleration_braking_reversal(self):
        for sign in (-1., 1.):
            fsm = self.fixture(thL=.12, thR=-.10)
            r = fsm.step()
            previous = list(r.reference.leg_swing)
            for cmd in (sign, 0., -sign, 0.):
                for _ in range(700):
                    r = fsm.step(speed=cmd)
                    for i in range(2):
                        angle = r.reference.leg_swing[i]
                        self.assertLessEqual(abs(angle-previous[i]), .000151)
                        self.assertAlmostEqual(r.reference.leg_swing_dot[i],
                                               (angle-previous[i])/.001, delta=2.e-5)
                        previous[i] = angle

    def test_waiting_unarmed_does_not_consume_recovery_timeout_or_pose(self):
        fsm = self.fixture('recovery', lL=.15, lR=.15)
        for _ in range(32000):
            r = fsm.step(enabled=False)
        self.assertFalse(r.hard_stop or r.overtime or r.output_valid)
        self.assertEqual(r.mode, MODES['recovery'])
        self.assertEqual(list(r.recovery_start_length), [0., 0.])
        fsm.observe(state(lL=.165, lR=.167, thL=.2, thR=.2), Q)
        r = fsm.step()
        self.assertTrue(r.output_valid)
        self.assertFalse(r.hard_stop)
        self.assertEqual(r.recovery_t0, 32000)
        self.assertAlmostEqual(r.recovery_start_length[0], .165)
        self.assertAlmostEqual(r.recovery_start_length[1], .167)
        # Re-arm in Recovery captures the new pose and a new deadline.
        fsm.step(enabled=False)
        fsm.observe(state(lL=.155, lR=.156, thL=.2, thR=.2), Q)
        r = fsm.step()
        self.assertEqual(r.recovery_t0, 32002)
        self.assertAlmostEqual(r.recovery_start_length[0], .155)
        # An actually armed action still has its 30 s standup timeout.
        for _ in range(30002):
            r = fsm.step()
        self.assertTrue(r.hard_stop)

    def test_experimental_fallen_fault_estop_and_invalid_imu(self):
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.use_fault_detect()
        fsm.observe(state(th_b=.8), Q)
        fsm.attitude(0., (0.,0.,0.), (0.,0.,9.81), (0.,0.))
        self.assertEqual(fsm.step().mode, MODES['recovery'])
        fsm.events(estop=True)
        r = fsm.step()
        self.assertEqual(r.mode, MODES['dead'])
        self.assertFalse(r.output_valid)
        self.assertEqual(list(r.output), [0.]*4)

        fsm = FirmwareFsm('recovery', fall_seq=True)
        fsm.use_fault_detect()
        fsm.observe(state(), Q)
        fsm.attitude(0., (float('nan'),0.,0.), (0.,0.,9.81), (0.,0.))
        r = fsm.step()
        self.assertEqual(r.mode, MODES['dead'])
        self.assertFalse(r.output_valid)

    def test_experimental_recovery_never_hands_over_without_support(self):
        fsm = FirmwareFsm('recovery', fall_seq=True)
        fsm.use_fault_detect()
        fsm.observe(state(), Q)
        fsm.attitude(0., (0.,0.,0.), (0.,0.,9.81), (0.,0.))
        fsm.events(ground=(False,False))
        fsm.support((0.,0.))
        for _ in range(2000):
            r = fsm.step()
        self.assertEqual(r.mode, MODES['recovery'])
        self.assertEqual(r.handover_alpha, 0.)

    def test_flight_and_step_keep_control_permission_and_disarm_clears_output(self):
        for mode in ('flight', 'step'):
            with self.subTest(mode=mode):
                fsm = self.fixture()
                fsm.step()
                fsm.events(ground=(False, False), **{mode: True})
                r = fsm.step()
                self.assertEqual(r.mode, MODES[mode])
                for _ in range(3):
                    r = fsm.step()
                self.assertEqual(r.armed_mask, 15)
                self.assertTrue(r.output_valid)
                self.assertEqual(list(r.output[:2]), [0., 0.])
                if mode == 'flight':
                    self.assertEqual(list(r.force), [80., 80.])
                r = fsm.step(enabled=False)
                self.assertEqual(r.armed_mask, 0)
                self.assertFalse(r.output_valid)
                self.assertEqual(list(r.output), [0.]*4)

    def test_final_total_torque_limit_and_startup_continuity_with_split_error(self):
        fsm = self.fixture(thL=-.2, thR=.2, thLd=-2., thRd=2.)
        r = fsm.step()
        self.assertGreater(max(abs(v) for v in r.raw_output[2:]), 12.)
        self.assertLessEqual(max(abs(v) for v in r.output[2:]), 12.)
        startup = [2., -2., -14., 18.]
        fsm = self.fixture(thL=-.2, thR=.2, thLd=-2., thRd=2.)
        fsm.start_handover(startup)
        r = fsm.step()
        for actual, expected in zip(r.output, startup):
            self.assertAlmostEqual(actual, expected, delta=2.e-5)
        for _ in range(100):
            r = fsm.step()
            self.assertLessEqual(max(abs(v) for v in r.output[2:]), 20.)
        self.assertEqual(r.feedback_authority, 1.)
        self.assertLessEqual(max(abs(v) for v in r.output[2:]), 12.)

    def test_outward_torque_cannot_bypass_swing_constraint(self):
        for sign in (-1., 1.):
            fsm = self.fixture(thL=sign*.72, thR=sign*.72,
                               thLd=-sign*10., thRd=-sign*10.)
            r = fsm.step()
            for torque in r.output[2:]:
                self.assertLessEqual(sign*torque, 0.)

    def test_yaw_integrates_final_executable_rate_once(self):
        fsm = self.fixture()
        r = fsm.step(yaw_rate=1.)
        previous = r.reference.yaw_ref
        for _ in range(300):
            r = fsm.step(yaw_rate=1.)
            self.assertAlmostEqual(r.reference.yaw_ref-previous,
                                   r.reference.yaw_rate_ref*.001, delta=5.e-8)
            previous = r.reference.yaw_ref
        # At large swing both speed/yaw references are derated; no hidden yaw
        # trajectory integrates a raw command that the controller cannot use.
        fsm.observe(state(thL=math.radians(46), thR=math.radians(46)), Q)
        for _ in range(200):
            r = fsm.step(yaw_rate=1.)
            self.assertAlmostEqual(r.reference.yaw_ref-previous,
                                   r.reference.yaw_rate_ref*.001, delta=5.e-8)
            previous = r.reference.yaw_ref
        self.assertAlmostEqual(r.reference.yaw_rate_ref, 0.)


if __name__ == '__main__':
    unittest.main()
