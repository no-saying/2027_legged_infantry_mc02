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
    def test_atomic_returns_keep_measured_speed_offsets_and_reset_old_control_history(self):
        for mode in ('flight', 'jump', 'step'):
            for sign in (-1., 1.):
                with self.subTest(mode=mode, sign=sign):
                    fsm = FirmwareFsm(fall_seq=True)
                    fsm.observe(state(), Q)
                    fsm.step()
                    fsm.lib.HostFsmSeedMotionHistory(fsm.pointer)
                    fsm.observe(state(s=3., s_d=sign*.4, th_b=.2,
                                      thL=.1, thR=-.08, lL=.19, lR=.20), Q)
                    fsm.lib.HostFsmPrepareReturn(fsm.pointer, MODES[mode], sign*1.2)
                    r = fsm.step(speed=sign*.9, yaw_rate=1.)
                    self.assertEqual(r.mode, MODES['mature'])
                    self.assertTrue(r.output_valid)
                    self.assertEqual(list(r.command), [0., 0.])
                    self.assertAlmostEqual(r.reference.speed_ref, sign*.4, places=6)
                    limit = .5 if mode == 'step' else .8
                    self.assertAlmostEqual(r.reference.position_ref,
                                           sign*(limit+.4*.001), places=6)
                    self.assertEqual(r.reference.gain_mask,
                                     0x3ff if mode == 'step' else 0x3fe)
                    self.assertAlmostEqual(r.reference.pitch, .197, places=6)
                    for value, actual in zip(r.reference.leg_swing, (.01, .01)):  # 共用均值起点
                        # MATURE_SWING_REF_RATE=1.0 rad/s, 1ms 步长
                        self.assertAlmostEqual(abs(value-actual), .001, places=6)
                    for value in r.reference.leg_len:
                        self.assertAlmostEqual(value, .19, delta=.00004)
                    debug, motion = (ct.c_float*12)(), (ct.c_float*20)()
                    fsm.lib.HostFsmMatureDebug(fsm.pointer, debug)
                    for i in range(2, 11):
                        self.assertAlmostEqual(debug[i], 0., delta=.001)
                    self.assertEqual(debug[0], 0 if mode == 'step' else 299)
                    self.assertEqual(debug[1], 0 if mode == 'step' else 1)
                    fsm.lib.HostFsmMotionDebug(fsm.pointer, motion)
                    self.assertAlmostEqual(motion[0], 0., places=6)
                    self.assertAlmostEqual(motion[1], sign*.4, places=6)
                    self.assertAlmostEqual(motion[3], 1.7, places=6)  # KF retained in flight.
                    fsm.observe(state(s=3.01), Q)
                    fsm.step()
                    fsm.lib.HostFsmMotionDebug(fsm.pointer, motion)
                    self.assertAlmostEqual(motion[0], .01, places=5)

    def test_landing_masks_position_for_exactly_300_ticks_then_restores(self):
        fsm = FirmwareFsm(fall_seq=True)
        fsm.observe(state(), Q)
        fsm.step()
        fsm.lib.HostFsmPrepareReturn(fsm.pointer, MODES['flight'], .2)
        for _ in range(300):
            r = fsm.step()
            self.assertEqual(r.reference.gain_mask, 0x3fe)
        self.assertEqual(fsm.step().reference.gain_mask, 0x3ff)
        debug = (ct.c_float*12)()
        fsm.lib.HostFsmMatureDebug(fsm.pointer, debug)
        self.assertEqual(list(debug[:2]), [0., 0.])

    def test_warning_and_either_bank_mask_do_not_leak_or_reenable_channels(self):
        fsm = FirmwareFsm(fall_seq=True)
        fsm.observe(state(), Q)
        fsm.step()
        for fault, left, right, expected in ((1,0,0,0x3f2),(0,1,0,0x3fc),
                (0,0,1,0x3fc),(1,0,1,0x3f0),(0,0,0,0x3ff)):
            fsm.lib.HostFsmMatureEvents(fsm.pointer, fault, left, right)
            r = fsm.step(speed=.4, yaw_rate=1.)
            self.assertEqual(r.reference.gain_mask, expected)
            self.assertAlmostEqual(r.reference.speed_ref, .4, places=6)
            self.assertEqual(r.reference.yaw_rate_ref, 0. if fault else 1.)
        for _ in range(30):
            r = fsm.step()
        baseline = r.reference.pitch
        fsm.lib.HostFsmMatureEvents(fsm.pointer, 0, 0, 1)
        for _ in range(30):
            r = fsm.step()
        self.assertAlmostEqual(r.reference.pitch-baseline, -math.radians(2), places=6)

    def test_direct_speed_commands_and_one_metre_integration_guard_are_symmetric(self):
        for sign in (-1.,1.):
            fsm = FirmwareFsm(fall_seq=True)
            fsm.observe(state(), Q)
            fsm.step()
            # Exact boundary is blocked; just inside integrates once, then stops.
            for initial in (sign, sign*1.1):
                fsm.lib.HostFsmPositionReference(fsm.pointer, initial)
                r = fsm.step(speed=sign*.5)
                self.assertAlmostEqual(r.reference.position_ref, initial, places=6)
            fsm.lib.HostFsmPositionReference(fsm.pointer, sign*.9998)
            r = fsm.step(speed=sign*.5)
            self.assertAlmostEqual(r.reference.speed_ref, sign*.5, places=6)
            self.assertAlmostEqual(r.reference.position_ref, sign*1.0003, places=6)
            stopped = fsm.step(speed=sign*.5)
            self.assertEqual(stopped.reference.position_ref, r.reference.position_ref)
            self.assertEqual(fsm.step().reference.speed_ref, 0.)

    def test_handover_does_not_erase_position_reference_when_moving(self):
        fsm = FirmwareFsm(fall_seq=True)
        fsm.observe(state(s=2.), Q)
        fsm.step()
        fsm.start_handover((0.,)*4)
        fsm.observe(state(s=2.05,s_d=.3), Q)
        r = fsm.step()
        self.assertLess(r.handover_alpha, 1.)
        self.assertAlmostEqual(r.reference.position_ref, 0., places=6)
        _, err, ud, u = (ct.c_float*40)(),(ct.c_float*10)(),(ct.c_float*4)(),(ct.c_float*4)()
        fsm.lib.HostFsmBalanceDebug(fsm.pointer,_,err,ud,u)
        self.assertAlmostEqual(abs(err[0]), .05, places=6)

    def test_return_then_mature_reset_motion_kf_minimum_height_and_work_mode(self):
        fsm = self.ground_draw_fixture()
        fsm.lib.HostFsmSeedMotionHistory(fsm.pointer)
        r = None
        for _ in range(1200):
            fsm.observe(state(s=2.4,s_d=.05,phi=.7,th_b=-.12,
                              thL=.03,thR=-.02,lL=.12,lR=.12), Q)
            r = fsm.step(work_mode='gyro')
            if r.mode == MODES['mature']:
                break
        self.assertEqual(r.mode, MODES['mature'])
        debug = (ct.c_float*20)()
        fsm.lib.HostFsmMotionDebug(fsm.pointer,debug)
        for i in (0,1,2,3,4,6,8,9,10,11,13,14,15,17,18,19):
            self.assertAlmostEqual(debug[i], 0., places=6)
        self.assertAlmostEqual(debug[5], 1., places=6)
        self.assertAlmostEqual(debug[7], .01, places=6)
        self.assertAlmostEqual(debug[12], .12, places=6)
        self.assertEqual(debug[16], 1.)
        self.assertAlmostEqual(r.reference.position_ref, 0., places=6)
        self.assertAlmostEqual(r.reference.speed_ref, 0., places=6)
        self.assertAlmostEqual(r.reference.yaw_ref, .7, places=6)
        self.assertAlmostEqual(r.reference.pitch, -.12, delta=.00301)
        for actual,target in zip(r.reference.leg_len,(.12,.12)):
            self.assertAlmostEqual(actual,target,delta=.00004)
        # The new odometry origin persists without teleporting model geometry.
        fsm.observe(state(s=2.41,s_d=.8,phi=.7,lL=.19,lR=.20), Q)
        fsm.step()
        fsm.lib.HostFsmMotionDebug(fsm.pointer,debug)
        self.assertAlmostEqual(debug[0], .01, places=5)
        self.assertAlmostEqual(debug[16], 1., places=6)

    def ground_draw_fixture(self):
        fsm = FirmwareFsm('recovery', fall_seq=True)
        fsm.up((0.,0.,1.))
        fsm.attitude(0., (0.,0.,0.), (0.,0.,9.81), (0.,0.))
        fsm.events(ground=(True,True))
        fsm.support((80.,80.))
        for _ in range(300):
            fsm.observe(state(lL=.3,lR=.3,thL=.8,thR=.8), Q)
            r = fsm.step()
            if r.recovery_phase == 11:
                # DRAW_BACK 现在紧跟 YawFront 进入, 交接承重滤波需要先积累;
                # 摆角 0.8 rad 仍大于交接门限, 不会提前触发 Return.
                for _ in range(150):
                    fsm.observe(state(lL=.3,lR=.3,thL=.8,thR=.8), Q)
                    fsm.step()
                return fsm
        self.fail('did not enter DRAW_BACK')

    def test_turnover_init_branches_on_vertical_acceleration(self):
        # 文档式(121): a_z>0.4g 说明机体已朝上躺好, 跳过 TurnOver;
        # 否则进入 TurnOver 扫腿.
        fsm = FirmwareFsm('recovery', fall_seq=True)
        fsm.up((math.sin(.1),0.,math.cos(.1)))
        fsm.attitude(0.,(0.,0.,0.),(0.,0.,9.81),(0.,0.))
        fsm.events(ground=(True,True))
        for _ in range(10):
            fsm.observe(state(lL=.3,lR=.3,th_b=.1), Q)
            r = fsm.step()
        self.assertIn(r.recovery_phase, (7, 11))

        fsm = FirmwareFsm('recovery', fall_seq=True)
        fsm.up((math.sin(1.),0.,math.cos(1.)))
        fsm.attitude(0.,(0.,0.,0.),(0.,0.,9.81),(0.,0.))
        fsm.events(ground=(True,True))
        for _ in range(10):
            fsm.observe(state(lL=.3,lR=.3,th_b=1.), Q)
            r = fsm.step()
        self.assertEqual(r.recovery_phase, 6)

    def test_turnover_uses_joint_position_output(self):
        # 翻身时前关节使用低速高扭矩控制，后关节保持腿长。
        fsm = FirmwareFsm('recovery', fall_seq=True)
        fsm.up((math.sin(1.), 0., math.cos(1.)))
        fsm.attitude(0., (0.,0.,0.), (0.,0.,9.81), (0.,0.))
        fsm.events(ground=(True,True))
        for _ in range(60):
            fsm.observe(state(lL=.3,lR=.3,th_b=1.), Q)
            r = fsm.step()
        self.assertEqual(r.recovery_phase, 6)
        tau = list(r.joint_tau)
        self.assertTrue(all(math.isfinite(x) for x in tau))
        self.assertLessEqual(max(abs(x) for x in tau), 30.0 + 1e-6)
        self.assertGreater(max(abs(x) for x in tau), 0.1)
        self.assertEqual(list(r.output[:2]), [0., 0.])

    def test_turnover_wrap_does_not_blow_up_joint_targets(self):
        # 虚拟角在 ±π 附近时, 相对 setpoint 仍然只领先 0.3 rad, 关节力矩有界.
        for th in (math.pi - 0.03, -math.pi + 0.03):
            fsm = FirmwareFsm('recovery', fall_seq=True)
            fsm.up((math.sin(1.), 0., math.cos(1.)))
            fsm.attitude(0., (0.,0.,0.), (0.,0.,9.81), (0.,0.))
            fsm.events(ground=(True,True))
            for _ in range(5):
                fsm.observe(state(lL=.3,lR=.3,thL=th,thR=th,th_b=1.), Q)
                r = fsm.step()
            self.assertEqual(r.recovery_phase, 6)
            tau = list(r.joint_tau)
            self.assertTrue(all(math.isfinite(x) for x in tau))
            self.assertLessEqual(max(abs(x) for x in tau), 30.0 + 1e-6)

    def test_turnover_stops_joint_drive_while_upright_is_confirmed(self):
        fsm = FirmwareFsm('recovery', fall_seq=True)
        fsm.up((math.sin(1.), 0., math.cos(1.)))
        fsm.attitude(0., (0.,0.,0.), (0.,0.,9.81), (0.,0.))
        for _ in range(10):
            fsm.observe(state(lL=.3,lR=.3,th_b=1.), Q)
            r = fsm.step()
        self.assertEqual(r.recovery_phase, 6)
        fsm.up((0.,0.,1.))
        fsm.observe(state(lL=.3,lR=.3,thL=.5,thR=.5), Q)
        r = fsm.step()
        self.assertEqual(r.recovery_phase, 6)
        self.assertTrue(r.joint_tau_valid)
        self.assertLessEqual(max(abs(x) for x in r.joint_tau), 20.0 + 1e-6)
        # 翻正后停止主动扫掠, N_over 计满后进入下一阶段.
        for _ in range(110):
            fsm.observe(state(lL=.3,lR=.3,thL=.5,thR=.5), Q)
            r = fsm.step()
        self.assertIn(r.recovery_phase, (7, 11))

    def test_drawback_waits_for_length_without_abandoning_support(self):
        fsm = self.ground_draw_fixture()
        for _ in range(1000):
            # Wheels carry load, but leg length is still below admission.
            fsm.observe(state(lL=.09,lR=.09), Q)
            r = fsm.step()
            self.assertEqual(r.mode, MODES['recovery'])
        self.assertEqual(r.recovery_phase, 11)
        # 三段式 DrawBack 在 pitch 小时参考已切到收短腿目标 (0.11),
        # 仍应保持在交接目标附近的工作区内.
        self.assertGreaterEqual(r.reference.leg_len[0], .10)
        self.assertLessEqual(r.reference.leg_len[0],
                             fsm.recovery_handover_length + 1e-6)
        # DrawBack 已改走虚拟力路径: 腿长 LegLengthCtrl (PID+重力前馈),
        # 摆角走虚拟摆矩, 不再直接下发关节角力矩.
        self.assertTrue(r.output_valid)
        self.assertFalse(r.joint_tau_valid)
        self.assertTrue(any(abs(x) > 0.0 for x in r.force) or
                        any(abs(x) > 0.0 for x in r.output[2:]))
        # Once the delayed length feedback catches up, the exit needs the
        # 50 ms debounce; step through it.
        for _ in range(400):
            fsm.observe(state(lL=.120, lR=.120), Q)
            r = fsm.step()
            if r.mode == MODES['mature']:
                break
        self.assertEqual(r.mode, MODES['mature'])

    def test_drawback_leaves_wheels_uncontrolled(self):
        # DrawBack 靠腿撑住/摆到 0 后直接交 LQR; 轮矩恒 0.
        fsm = self.ground_draw_fixture()
        for pitch in (.2, -.2):
            fsm.observe(state(lL=.12,lR=.12,thL=.4,thR=.4,th_b=pitch), Q)
            r = fsm.step()
            self.assertEqual(r.recovery_phase, 11)
            self.assertEqual(list(r.output[:2]), [0., 0.])

    def test_ground_handover_restores_full_speed_error_after_handover_ramp(self):
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.observe(state(), Q)
        fsm.step()  # Mature Init clears Recovery motion history.
        fsm.observe(state(s_d=1.2), Q)
        fsm.start_handover((0.,0.,0.,0.))
        fsm.step()
        k,err,ud,u = (ct.c_float*40)(),(ct.c_float*10)(),(ct.c_float*4)(),(ct.c_float*4)()
        fsm.lib.HostFsmBalanceDebug(fsm.pointer,k,err,ud,u)
        self.assertAlmostEqual(abs(err[1]), .8, places=6)
        for _ in range(301):
            fsm.step()
        fsm.lib.HostFsmBalanceDebug(fsm.pointer,k,err,ud,u)
        self.assertAlmostEqual(abs(err[1]), 1., places=6)

    def test_recovery_return_preserves_measured_speed_for_lqr_seed(self):
        fsm = FirmwareFsm('mature', fall_seq=True)
        values = (ct.c_float*4)()
        for measured, filtered, expected in ((.37, .31, .37),
                                              (-.28, -.22, -.28),
                                              (3.0, 2.5, 2.0)):
            with self.subTest(measured=measured):
                fsm.lib.HostFsmRecoveryReturnSeed(fsm.pointer, measured,
                                                  filtered, values)
                self.assertAlmostEqual(values[0], 0.0, places=6)
                self.assertAlmostEqual(values[1], expected, places=6)
                self.assertAlmostEqual(values[2], expected, places=6)
                self.assertAlmostEqual(values[3], expected, places=6)

    def test_mature_slip_trust_scales_only_tracking_and_releases_slowly(self):
        def run(trust):
            fsm=FirmwareFsm(fall_seq=True)
            fsm.observe(state(), Q)
            fsm.step()  # Mature Init runs RecoveryReturn, resetting the estimator.
            fsm.observe(state(s=.02,s_d=.4,th_b=.015,thL=.02,thR=-.03,
                              thLd=.04,thRd=-.01,pr=-.02), Q)
            fsm.set_slip_override(True,trust,.2)
            return fsm,fsm.step(speed=.2)
        _,full=run(1.)
        slip,low=run(0.)
        self.assertEqual(full.mode,MODES['mature'])
        self.assertEqual(low.mode,MODES['mature'])
        self.assertTrue(low.output_valid)
        self.assertAlmostEqual(full.slip_track_scale,1.,places=6)
        self.assertAlmostEqual(low.slip_track_scale,.4,places=6)
        for i in (2,3):
            self.assertAlmostEqual(full.output[i],low.output[i],places=6)
        self.assertGreater(abs(full.output[0]-low.output[0])+abs(full.output[1]-low.output[1]),1e-4)
        # trust 恢复后按 1/s 缓放: 0.3 s 从 0.4 升到约 0.7
        slip.set_slip_override(True,1.,.2)
        for _ in range(300):
            r=slip.step(speed=.2)
        self.assertAlmostEqual(r.slip_track_scale,.7,delta=.01)

    def test_recovery_reentry_relatches_mature_attitude_reference(self):
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.observe(state(th_b=.3), Q)
        fsm.step()
        fsm.events(recovery=True)
        self.assertEqual(fsm.step().mode, MODES['recovery'])
        fsm.up((0.,0.,1.))
        fsm.attitude(0., (0.,0.,0.), (0.,0.,9.81), (0.,0.))
        fsm.support((80.,80.))
        for _ in range(300):
            fsm.observe(state(lL=.12, lR=.12), Q)
            r = fsm.step()
            if r.mode == MODES['mature']:
                break
        self.assertEqual(r.mode, MODES['mature'])
        self.assertAlmostEqual(r.reference.pitch, 0., delta=.00301)

    def test_ground_recovery_swings_and_drives_together_then_hands_over(self):
        fsm = FirmwareFsm('recovery', fall_seq=True)
        st = state(lL=.30, lR=.30, thL=.8, thR=.8)
        fsm.up((0., 0., 1.))
        fsm.attitude(0., (0., 0., 0.), (0., 0., 9.81), (0., 0.))
        fsm.events(ground=(True, True))
        fsm.support((80., 80.))
        for _ in range(300):
            fsm.observe(st, Q)
            r = fsm.step()
            if r.recovery_phase == 11:  # DRAW_BACK telemetry ID
                break
        self.assertEqual(r.recovery_phase, 11)
        self.assertEqual(r.mode, MODES['recovery'])
        # DrawBack 已改走虚拟力路径: 腿长 LegLengthCtrl (PID+重力前馈),
        # 摆角走虚拟摆矩, 不再直接下发关节角力矩.
        self.assertTrue(r.output_valid)
        self.assertFalse(r.joint_tau_valid)
        self.assertTrue(any(abs(x) > 0.0 for x in r.force) or
                        any(abs(x) > 0.0 for x in r.output[2:]))
        # Angle reaches zero: no extra extension or timed settling stage.
        # 交接需要承重滤波累计 >=20ms; 先生成承重历史, 再看是否当拍交接.
        for _ in range(400):
            fsm.observe(st, Q)
            fsm.step()
        for _ in range(1000):
            fsm.observe(state(lL=.12, lR=.12), Q)
            r = fsm.step()
            if r.mode == MODES['mature']:
                break
        self.assertEqual(r.mode, MODES['mature'])
        self.assertTrue(r.output_valid)
        self.assertLess(r.handover_alpha, .01)

    def fixture(self, mode='mature', **changes):
        fsm = FirmwareFsm(mode)
        fsm.observe(state(**changes), Q)
        return fsm

    def test_first_command_is_shaped_and_position_integrated_once(self):
        for sign in (-1., 1.):
            fsm = self.fixture()
            entry = fsm.step(speed=sign)
            self.assertEqual(entry.command[0], 0.)  # Init clears commands once.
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
                        self.assertLessEqual(abs(angle-previous[i]), .005001)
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
        r = fsm.step()
        # Falls go to DEAD with zero output; recovery is operator-triggered.
        self.assertEqual(r.mode, MODES['dead'])
        self.assertFalse(r.output_valid)
        self.assertEqual(list(r.output), [0.]*4)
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

    def test_recovery_request_works_from_dead_after_estop(self):
        fsm=FirmwareFsm('mature',fall_seq=True)
        fsm.observe(state(),Q)
        fsm.step()
        fsm.events(estop=True)
        r=fsm.step()
        self.assertEqual(r.mode,MODES['dead'])
        # Released E-stop + explicit R request must enter Recovery even though
        # the post-estop dead posture stays below the automatic stand-up gate.
        fsm.events(estop=False,recovery=True)
        r=fsm.step()
        self.assertEqual(r.mode,MODES['recovery'])
        self.assertTrue(r.output_valid or r.recovery_phase in (0,5,6,7,11))

    def test_experimental_recovery_never_hands_over_without_support(self):
        fsm = FirmwareFsm('recovery', fall_seq=True)
        fsm.use_fault_detect()
        fsm.observe(state(), Q)
        fsm.attitude(0., (0.,0.,0.), (0.,0.,9.81), (0.,0.))
        fsm.up((0.,0.,1.))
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
                if mode == 'flight':
                    self.assertEqual(list(r.output[:2]), [0., 0.])
                else:
                    # Step now uses wheel torque for backoff/balance and
                    # wheel-assisted hooking; outputs must be finite.
                    self.assertTrue(all(math.isfinite(v) for v in r.output))
                if mode == 'flight':
                    # 文档的 80 N 是净下推力；force 是执行器指令，物理气弹簧
                    # 另加 gas_force，因此执行器指令应为 80 - gas_force。
                    for f, g in zip(r.force, r.gas_force):
                        self.assertAlmostEqual(f + g, 80., places=4)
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
            # 50 ms 过渡包络内保留启动力矩到 20 N·m, 之后收回到 12.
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


    def test_manual_leg_target_is_rate_limited_and_clear_holds(self):
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.observe(state(), Q)
        r = fsm.step()
        base = r.reference.leg_len[0]
        fsm.set_leg_target_mm(120)
        r = fsm.step()
        # MANUAL_LEG_TRACK_RATE = 0.08 m/s at 1 ms => 0.08 mm per tick.
        self.assertAlmostEqual(r.reference.leg_len[0], base - .00008, places=6)
        for _ in range(10):
            r = fsm.step()
        self.assertAlmostEqual(r.reference.leg_len[0], base - .00088, places=6)
        held = r.reference.leg_len[0]
        # Clearing the remote LS target must not jump: handover height ref was
        # synchronized while manual tracking was active.
        fsm.set_leg_target_mm(0)
        r = fsm.step()
        self.assertAlmostEqual(r.reference.leg_len[0], held, delta=2e-5)
        # Max target clamps to LEG_KIN_LEN_MAX and still slews at manual rate.
        fsm.set_leg_target_mm(340)
        r = fsm.step()
        self.assertAlmostEqual(r.reference.leg_len[0], held + .00008, places=6)

    def test_manual_step_request_enters_step_from_mature(self):
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.observe(state(), Q)
        r = fsm.step()
        self.assertEqual(r.mode, MODES['mature'])
        fsm.events(ground=(True, True))
        fsm.request_step()
        r = fsm.step()
        self.assertEqual(r.mode, MODES['step'])

    def test_estop_release_does_not_auto_recover(self):
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.observe(state(), Q)
        fsm.step()
        fsm.events(estop=True)
        self.assertEqual(fsm.step().mode, MODES['dead'])
        # Upright re-enable goes back to MATURE without entering RECOVERY.
        fsm.events(estop=False)
        modes = set()
        for _ in range(300):
            r = fsm.step()
            modes.add(r.mode)
        self.assertNotIn(MODES['recovery'], modes)
        self.assertEqual(r.mode, MODES['mature'])
        # Fallen re-enable stays DEAD until an explicit recovery request.
        fsm = FirmwareFsm('mature', fall_seq=True)
        fsm.observe(state(), Q)
        fsm.step()
        fsm.events(estop=True)
        self.assertEqual(fsm.step().mode, MODES['dead'])
        fsm.observe(state(th_b=.8), Q)
        fsm.events(estop=False)
        for _ in range(300):
            r = fsm.step()
        self.assertEqual(r.mode, MODES['dead'])
        fsm.events(estop=False, recovery=True)
        self.assertEqual(fsm.step().mode, MODES['recovery'])


if __name__ == '__main__':
    unittest.main()
