"""Host checks for per-wheel slip compensation of wheel-speed observations."""
import ctypes as ct
import subprocess
import tempfile
import unittest
from pathlib import Path


class WheelMismatch(ct.Structure):
    _fields_ = [
        ('error', ct.c_float), ('acceleration_error', ct.c_float),
        ('enter_t', ct.c_float), ('exit_t', ct.c_float),
        ('score', ct.c_float), ('trust', ct.c_float),
        ('ready', ct.c_int), ('raw', ct.c_int),
        ('active', ct.c_int), ('valid', ct.c_int),
    ]


class SlipObserver(ct.Structure):
    _fields_ = [
        ('vx', ct.c_float), ('vy', ct.c_float), ('ax', ct.c_float), ('ay', ct.c_float),
        ('left', ct.c_float), ('right', ct.c_float),
        ('enter_t', ct.c_float), ('exit_t', ct.c_float),
        ('age', ct.c_float), ('warmup_t', ct.c_float),
        ('linear_enter_t', ct.c_float), ('linear_exit_t', ct.c_float),
        ('error_slow', ct.c_float), ('grip_t', ct.c_float),
        ('velocity_error', ct.c_float), ('yaw_error', ct.c_float),
        ('ready', ct.c_int), ('active', ct.c_int),
        ('raw', ct.c_int), ('linear_active', ct.c_int),
        ('wheel', WheelMismatch * 2),
    ]


class SlipCompensationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[2]
        src = root / 'application/chassis/sense_algorithm/slip_observer/slip_observer.c'
        cls.obj = tempfile.NamedTemporaryFile(suffix='.so', delete=False)
        cls.obj.close()
        subprocess.run(['cc', '-std=c99', '-shared', '-fPIC', '-O2',
                        '-I', str(src.parent), str(src), '-lm', '-o', cls.obj.name],
                       check=True)
        cls.lib = ct.CDLL(cls.obj.name)
        p_obs = ct.POINTER(SlipObserver)
        cls.lib.SlipObserver_Step.argtypes = [p_obs, ct.c_float, ct.c_float,
                                              ct.c_float, ct.c_float, ct.c_float,
                                              ct.c_float, ct.c_int, ct.c_float]
        cls.lib.SlipObserver_Step.restype = ct.c_float
        cls.lib.SlipObserver_CompensatedWheelSpeed.argtypes = [
            p_obs, ct.c_float, ct.c_float, ct.POINTER(ct.c_float)]
        cls.lib.SlipObserver_CompensatedWheelSpeed.restype = ct.c_float

    @classmethod
    def tearDownClass(cls):
        Path(cls.obj.name).unlink(missing_ok=True)

    def _warmed(self):
        s = SlipObserver()
        for _ in range(300):
            self.lib.SlipObserver_Step(ct.byref(s), 1.0, 1.0, 0.0, 0.0,
                                       0.0, 0.0, 1, 0.001)
        return s

    def test_single_wheel_slip_uses_healthy_wheel(self):
        s = self._warmed()
        trust = ct.c_float()
        for _ in range(20):
            self.lib.SlipObserver_Step(ct.byref(s), 1.0, 4.0, 0.0, 0.0,
                                       0.0, 0.0, 1, 0.001)
            obs = self.lib.SlipObserver_CompensatedWheelSpeed(
                ct.byref(s), 1.0, 4.0, ct.byref(trust))
        self.assertTrue(s.wheel[1].active)
        self.assertAlmostEqual(obs, 1.0, places=5)
        self.assertAlmostEqual(trust.value, 1.0, places=5)

    def test_both_wheels_slipping_disables_wheel_observation(self):
        s = self._warmed()
        trust = ct.c_float()
        for _ in range(20):
            self.lib.SlipObserver_Step(ct.byref(s), 4.0, 4.0, 0.0, 0.0,
                                       0.0, 0.0, 1, 0.001)
            self.lib.SlipObserver_CompensatedWheelSpeed(
                ct.byref(s), 4.0, 4.0, ct.byref(trust))
        self.assertTrue(s.wheel[0].active and s.wheel[1].active)
        self.assertAlmostEqual(trust.value, 0.0, places=6)


if __name__ == '__main__':
    unittest.main()
