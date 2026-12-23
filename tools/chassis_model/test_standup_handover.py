"""Exercise the actual C handover at 1 kHz, including load loss and invalid telemetry."""
import ctypes as ct
import math
import unittest

from handover_host import Handover, Observation, Pair, Quad, load_handover


class StandupHandoverTest(unittest.TestCase):
    def setUp(self):
        self.lib = load_handover()
        self.h = Handover()
        self.o = Observation(length=Pair(.178, .178), swing=Pair(0., 0.),
                             swing_rate=Pair(0., 0.), support=Pair(79., 79.),
                             support_valid=1, on_ground=(1, 1))

    def observe(self, ticks=100):
        for _ in range(ticks):
            self.lib.StandupHandover_Observe(ct.byref(self.h), ct.byref(self.o), 79., .001)

    def ready(self):
        return bool(self.lib.StandupHandover_Ready(ct.byref(self.h), ct.byref(self.o)))

    def start(self):
        self.observe()
        self.assertTrue(self.ready())
        self.lib.StandupHandover_Start(ct.byref(self.h), ct.byref(self.o), Quad(1., -1., 4., -4.))

    def update(self):
        self.lib.StandupHandover_Update(ct.byref(self.h), ct.byref(self.o), .001)

    def test_load_gate_rejects_single_leg_and_invalid_measurements(self):
        self.o.support = Pair(158., 0.)
        self.observe()
        self.assertFalse(self.ready())
        self.o.support = Pair(79., 79.)
        self.observe()
        self.assertTrue(self.ready())
        self.o.length = Pair(.120, .200)  # one leg below min_leg
        self.assertFalse(self.ready())
        self.o.length = Pair(.178, .178)
        self.o.pitch = math.nan
        self.assertFalse(self.ready())
        self.o.pitch = 0.
        self.o.support_valid = 0
        self.observe(1)
        self.assertFalse(self.ready())

    def test_first_output_matches_startup_then_correction_disappears(self):
        self.start()
        self.update()
        u = Quad(-2., 2., -3., 3.)
        self.lib.StandupHandover_Blend(ct.byref(self.h), u)
        self.assertEqual(list(u), [1., -1., 4., -4.])
        for _ in range(305):
            self.update()
        u = Quad(-2., 2., -3., 3.)
        self.lib.StandupHandover_Blend(ct.byref(self.h), u)
        self.assertEqual(list(u), [-2., 2., -3., 3.])

    def test_short_target_admission_keeps_load_and_pose_gates(self):
        self.lib.StandupHandover_Reset(ct.byref(self.h))
        self.lib.StandupHandover_SetHeightTarget(ct.byref(self.h), .150)
        self.o.length = Pair(.140, .140)
        self.observe()
        self.assertTrue(self.ready())
        self.o.length = Pair(.110, .150)  # Average passes, one leg too short.
        self.assertFalse(self.ready())
        self.o.length = Pair(.095, .095)  # Average too short.
        self.assertFalse(self.ready())
        self.o.length = Pair(.150, .150)
        self.o.pitch = .70
        self.assertFalse(self.ready())
        self.o.pitch = 0.
        self.o.support = Pair(158., 0.)
        self.observe()
        self.assertFalse(self.ready())
        # Reset restores the bench 190 mm target and original admission.
        self.lib.StandupHandover_Reset(ct.byref(self.h))
        self.o.support = Pair(79., 79.)
        self.o.length = Pair(.120, .120)  # below the 190-target admission
        self.observe()
        self.assertFalse(self.ready())
        self.o.length = Pair(.178, .178)
        self.assertTrue(self.ready())

    def test_raw_feedback_changes_pass_through_before_saturation(self):
        self.start()
        self.update()
        self.update()
        first = Quad(1., -1., 23., -23.)
        self.lib.StandupHandover_Blend(ct.byref(self.h), first)
        changed = Quad(1., -1., 26., -26.)
        self.lib.StandupHandover_Blend(ct.byref(self.h), changed)
        # Hold time fixed to isolate the feedback increment from bias decay.
        self.assertAlmostEqual(changed[2] - first[2], 3., places=4)
        self.assertAlmostEqual(changed[3] - first[3], -3., places=4)

    def test_opposing_startup_torque_disappears_within_50ms_both_directions(self):
        for sign in (-1., 1.):
            with self.subTest(sign=sign):
                self.lib.StandupHandover_Start(ct.byref(self.h), ct.byref(self.o),
                                               Quad(3.*sign, 3.*sign, -11.*sign, -14.*sign))
                self.update()
                u = Quad(-8.*sign, -8.*sign, 23.*sign, 26.*sign)
                self.lib.StandupHandover_Blend(ct.byref(self.h), u)
                self.assertEqual(list(u), [3.*sign, 3.*sign, -11.*sign, -14.*sign])
                for _ in range(51):
                    self.update()
                    u = Quad(-8.*sign, -8.*sign, 23.*sign, 26.*sign)
                    self.lib.StandupHandover_Blend(ct.byref(self.h), u)
                    self.assertLessEqual(max(abs(u[0]), abs(u[1])), 3.)
                    self.assertLessEqual(max(abs(u[2]), abs(u[3])), 20.)
                self.assertEqual(list(u), [-3.*sign, -3.*sign, 12.*sign, 12.*sign])
                self.assertLess(self.h.alpha, .1)

    def test_wheel_torque_takes_over_in_10ms_while_leg_torque_keeps_50ms_ramp(self):
        self.start()
        self.update()
        command = Quad(-2., 2., -3., 3.)
        self.lib.StandupHandover_Blend(ct.byref(self.h), command)
        self.assertEqual(list(command), [1., -1., 4., -4.])
        for _ in range(10):
            self.update()
            command = Quad(-2., 2., -3., 3.)
            self.lib.StandupHandover_Blend(ct.byref(self.h), command)
        self.assertAlmostEqual(command[0], -2., places=6)
        self.assertAlmostEqual(command[1], 2., places=6)
        self.assertGreater(command[2], -3.)
        self.assertLess(command[2], 4.)
        for _ in range(40):
            self.update()
            command = Quad(-2., 2., -3., 3.)
            self.lib.StandupHandover_Blend(ct.byref(self.h), command)
        self.assertAlmostEqual(command[2], -3., delta=2e-6)
        self.assertAlmostEqual(command[3], 3., delta=2e-6)

    def test_height_starts_without_a_step_reaches_190_and_pauses_on_load_loss(self):
        self.start()
        initial = list(self.h.height_ref)
        previous = list(self.h.height_ref)
        for _ in range(300):
            self.update()
        self.assertLess(self.h.height_ref[0], .190)
        self.o.support_valid = 0
        self.observe(1)
        frozen = list(self.h.height_ref)
        for _ in range(100):
            self.update()
        self.assertEqual(list(self.h.height_ref), frozen)
        self.o.support_valid = 1
        self.observe()
        previous = list(self.h.height_ref)
        for _ in range(2000):
            self.update()
            for i in range(2):
                self.assertLessEqual(abs(self.h.height_ref[i] - previous[i]), .0000301)
            previous = list(self.h.height_ref)
        for value in self.h.height_ref:
            self.assertAlmostEqual(value, .190, places=6)
        self.assertLess(initial[0], self.h.height_ref[0])


if __name__ == '__main__':
    unittest.main()
