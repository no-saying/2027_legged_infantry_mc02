"""Behavioral checks for task references, takeover authority and recovery bounds."""
import unittest
from pathlib import Path
import tempfile

from balance_host import FirmwareBalance
from handover_host import Handover
from task_host import FirmwareTask


def state(**changes):
    value=dict(s=0.,s_d=0.,phi=0.,phi_d=0.,thL=0.,thR=0.,
               thLd=0.,thRd=0.,th_b=0.,pr=0.,lL=.19,lR=.19)
    value.update(changes)
    return value


class TaskTests(unittest.TestCase):
    def task(self,latch_once=False):
        return FirmwareTask(FirmwareBalance(include_task=True),latch_once)

    def handover(self,alpha=1.):
        value=Handover()
        value.started=1
        value.alpha=alpha
        return value

    def observe(self,task,**changes):
        task.observe(state(**changes),[5.7,1.9,-.5,1.9],False)

    def test_position_reference_anchors_at_init_and_holds(self):
        # Init 已按来路设好原点 (fsm_mature.c: mature_position_reference),
        # 不再等交接完成才锁存, 第一拍即有效。
        task=self.task()
        h=self.handover(.5)
        self.observe(task,s=.25)
        self.assertAlmostEqual(task.references(h,.001).position_ref,.25)
        self.assertTrue(task.debug()['position_ref_valid'])
        for _ in range(350):
            task.references(h,.001)
        self.assertTrue(task.debug()['position_ref_valid'])
        h.alpha=1.
        self.assertAlmostEqual(task.references(h,.001).position_ref,.25)
        self.assertTrue(task.debug()['position_ref_valid'])
        # 锁存后再加速/再移动, 参考都不再跟随 (位置误差交给 K[*][0] 刹车)
        self.observe(task,s=.5,s_d=.4)
        self.assertAlmostEqual(task.references(h,.001).position_ref,.25)
        self.observe(task,s=.6,s_d=0.0)
        for _ in range(50):
            self.assertAlmostEqual(task.references(h,.001).position_ref,.25)

    def test_single_latch_experiment_matches_firmware_hold(self):
        tasks=[self.task(False),self.task(True)]
        h=self.handover()
        for task in tasks:
            self.observe(task,s=.25)
            for _ in range(300):
                task.references(h,.001)
            self.observe(task,s=.5,s_d=.4,th_b=.11)
        original=tasks[0].references(h,.001)
        alternative=tasks[1].references(h,.001)
        self.assertAlmostEqual(original.position_ref,.25)
        self.assertAlmostEqual(alternative.position_ref,.25)
        self.assertTrue(tasks[0].debug()['position_ref_valid'])
        self.assertTrue(tasks[1].debug()['position_ref_valid'])
        self.assertEqual(original.pitch,alternative.pitch)
        self.assertEqual(list(original.leg_swing),list(alternative.leg_swing))

    def test_posture_references_slew_from_measured_pose(self):
        # 速率取自 fsm_mature.c: MATURE_PITCH_REF_RATE=3.0, MATURE_SWING_REF_RATE=1.0
        task=self.task()
        self.observe(task,th_b=.15,thL=.10,thR=-.10)
        ref=task.references(self.handover(),.001)
        self.assertAlmostEqual(ref.pitch,.15-.003,places=7)
        # MATURE 摆角参考改为两腿共用均值起点 (均值 0), 再按 1rad/s 斜坡
        self.assertAlmostEqual(ref.leg_swing[0],-.001,places=7)
        self.assertAlmostEqual(ref.leg_swing[1],-.001,places=7)

    def test_feedback_reversal_passes_without_task_slew_delay(self):
        task = self.task()
        h = self.handover(.1)
        self.observe(task)
        task.limit([3., 3., -12., -12.], h, .001)
        demand = [-3., -3., 12., 12.]
        self.assertEqual(task.limit(demand, h, .001), demand)

    def test_detects_unimplemented_recovery_domain(self):
        task=self.task()
        # 40° 阈值: 34.4° 不触发, 43° 触发
        self.observe(task,thL=.60)
        self.assertFalse(task.debug()['swing_recover_required'])
        self.observe(task,thL=.75)
        self.assertTrue(task.debug()['swing_recover_required'])
        self.observe(task)
        self.assertFalse(task.debug()['swing_recover_required'])
        task.observe(state(),[5.7,1.9,-1.9,1.9],False)
        self.assertTrue(task.debug()['swing_recover_required'])

    def test_swing_constraint_clears_outward_command(self):
        for direction in (-1., 1.):
            for side in range(2):
                for angle in (.60, .71):
                    with self.subTest(direction=direction, side=side, angle=angle):
                        task = self.task()
                        h = self.handover(.3)
                        command = [0., 0., 0., 0.]
                        command[side + 2] = direction * 10.
                        self.observe(task)
                        task.limit(command, h, .001)
                        swing = {'thL' if side == 0 else 'thR': direction * angle}
                        self.observe(task, **swing)
                        output = task.limit(command, h, .001)
                        scale = max(0., (.6981317 - angle) / (.6981317 - .436332))
                        expected = direction * 10. * scale
                        self.assertAlmostEqual(output[side + 2], expected, places=5)
                        self.assertEqual(output[3 - side], 0.)
                        # Current feedback becomes available as soon as the constraint clears.
                        self.observe(task)
                        output = task.limit(command, h, .001)
                        self.assertAlmostEqual(output[side + 2], direction * 10., places=5)

    def test_swing_constraint_allows_inward_commands(self):
        for direction in (-1., 1.):
            task = self.task()
            self.observe(task, thL=direction * .71, thR=direction * .71)
            command = [0., 0., -direction * 10., -direction * 10.]
            self.assertEqual(task.limit(command, self.handover(.3), .001), command)


class LoadedTableTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory(prefix='loaded_table_test_')
        cls.path = Path(cls.directory.name)
        (cls.path / 'lqr_ident_table.h').write_text('''
#ifndef LQR_IDENT_TABLE_H
#define LQR_IDENT_TABLE_H
#define LQR_IDENT_GRID_N 3
#define LQR_IDENT_CONTROL_PERIOD_S .001f
#define LQR_IDENT_USE_TRIM_FEEDFORWARD 1
#define LQR_IDENT_USE_LOADED_TRIM 1
#define LQR_IDENT_USE_AUX_INTEGRAL 0
#define LQR_IDENT_HAS_LEG_TRIMS 1
extern const float lqr_ident_grid[3];
extern const float lqr_ident_K[3][4][10];
extern const float lqr_ident_ud[3][4];
extern const float lqr_ident_trim_pitch[3];
extern const float lqr_ident_trim_swing[3];
extern const float lqr_ident_trim_swing_lr[3][2];
#endif
''')
        (cls.path / 'lqr_ident_table.c').write_text('''
#include "lqr_ident_table.h"
const float lqr_ident_grid[3] = {.176f,.190f,.220f};
const float lqr_ident_K[3][4][10] = {{{10.f},{10.f}},{{20.f},{20.f}},{{30.f},{30.f}}};
const float lqr_ident_ud[3][4] = {{0.f},{.1f,.1f,-1.f,-1.f},{.3f,.3f,-3.f,-3.f}};
const float lqr_ident_trim_pitch[3] = {0.f,.01f,.03f};
const float lqr_ident_trim_swing[3] = {0.f,.03f,.05f};
const float lqr_ident_trim_swing_lr[3][2] = {{0.f,0.f},{.02f,.04f},{.04f,.06f}};
''')

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def balance(self):
        return FirmwareBalance(self.path / 'lqr_ident_table.c',
                               self.path / 'lqr_ident_table.h', include_task=True)

    def test_candidate_header_gain_interpolation_feedforward_and_integral(self):
        balance = self.balance()
        st = state(lL=.205,lR=.205)
        output = balance.command(st,0.,0.,[0.,0.],integral_enabled=True)
        self.assertAlmostEqual(balance.controller.K[0][0],25.,places=4)
        for actual, expected in zip(output,[.2,.2,-2.,-2.]):
            self.assertAlmostEqual(actual,expected,places=5)
        self.assertTrue(balance.controller.int_inhibit)
        self.assertFalse(balance.controller.int_on)
        self.assertEqual(balance.controller.i_sd,0.)
        self.assertEqual(balance.controller.i_thb,0.)

    def test_loaded_references_and_commanded_position_trajectory(self):
        task = FirmwareTask(self.balance())
        h = Handover()
        h.started,h.alpha = 1,1.
        st = state(s=.25,s_d=.5,lL=.205,lR=.205,th_b=.02,thL=.03,thR=.05)
        task.observe(st,[5.7,1.9,-.5,1.9],False)
        self.assertAlmostEqual(task.speed_err_limit(h),.12,places=6)
        h.alpha=.5
        self.assertAlmostEqual(task.speed_err_limit(h),.12,places=6)
        h.alpha=1.
        task.references(h,.001,.3)  # Initial position latch.
        for _ in range(1000):
            ref = task.references(h,.001,.3)
        self.assertAlmostEqual(ref.position_ref,.55,places=4)
        self.assertAlmostEqual(ref.pitch,.02,places=6)
        self.assertAlmostEqual(ref.leg_swing[0],.03,places=6)
        self.assertAlmostEqual(ref.leg_swing[1],.05,places=6)
        held = task.references(h,.001,0.).position_ref
        self.assertAlmostEqual(held,.55,places=4)
        reverse = task.references(h,.001,-.3).position_ref
        self.assertAlmostEqual(reverse,held-.0003,places=6)


if __name__=='__main__':
    unittest.main()
