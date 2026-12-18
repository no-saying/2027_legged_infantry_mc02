"""Host tests for the document-based chassis power model and derating lambda."""
import ctypes as ct
import math
import subprocess
import tempfile
from pathlib import Path

import pytest


class PowerModel6(ct.Structure):
    _fields_ = [(name, ct.c_float) for name in
                ('c0', 'c5', 'c6', 'c7', 'c8', 'c11')]


class PowerLimitInput(ct.Structure):
    _fields_ = [
        ('v', ct.c_float), ('omega', ct.c_float),
        ('power_limit_w', ct.c_float),
        ('supercap_energy_pct', ct.c_float),
        ('buffer_energy_j', ct.c_float),
        ('energy_valid', ct.c_uint8),
        ('buffer_energy_valid', ct.c_uint8),
        ('mode', ct.c_int),
        ('allow_derate', ct.c_uint8),
    ]


class PowerLimitOutput(ct.Structure):
    _fields_ = [
        ('lambda', ct.c_float), ('p_pred', ct.c_float),
        ('p_max', ct.c_float), ('p_referee', ct.c_float),
        ('limited', ct.c_uint8), ('danger_zero', ct.c_uint8),
        ('valid', ct.c_uint8), ('model_from_rk', ct.c_uint8),
        ('model_fallback', ct.c_uint8),
    ]


@pytest.fixture(scope='module')
def power_lib():
    root = Path(__file__).resolve().parents[2]
    chassis = root / 'application/chassis'
    with tempfile.TemporaryDirectory(prefix='power_limit_test_') as tmp:
        so = Path(tmp) / 'libpower.so'
        subprocess.run([
            'cc', '-std=c99', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
            '-I', str(chassis), '-I', str(chassis / 'power/power_limit'),
            '-I', str(chassis / 'power/power_model'),
            str(chassis / 'power/power_model/power_model.c'),
            str(chassis / 'power/power_limit/power_limit.c'),
            '-o', str(so), '-lm'], check=True)
        lib = ct.CDLL(str(so))
    lib.PowerModel_Init.argtypes = []
    lib.PowerModel_Set6.argtypes = [ct.POINTER(PowerModel6)]
    lib.PowerModel_Set6.restype = ct.c_int
    lib.PowerModel_Get6.argtypes = [ct.POINTER(PowerModel6)]
    lib.PowerModel_Predict6.argtypes = [ct.POINTER(PowerModel6), ct.c_float, ct.c_float]
    lib.PowerModel_Predict6.restype = ct.c_float
    lib.PowerLimit_Init.argtypes = []
    lib.PowerLimit_ComputeLambda.argtypes = [ct.POINTER(PowerModel6), ct.c_float,
                                              ct.c_float, ct.c_float]
    lib.PowerLimit_ComputeLambda.restype = ct.c_float
    lib.PowerLimit_Evaluate.argtypes = [ct.POINTER(PowerLimitInput),
                                         ct.POINTER(PowerLimitOutput)]
    lib.PowerLimit_Step.argtypes = [ct.POINTER(PowerLimitInput),
                                     ct.POINTER(PowerLimitOutput)]
    lib.PowerLimit_GetLast.argtypes = [ct.POINTER(PowerLimitOutput)]
    lib.PowerLimit_SetModelFromRk.argtypes = [ct.POINTER(PowerModel6), ct.c_uint32]
    lib.PowerLimit_SetModelFromRk.restype = ct.c_int
    lib.PowerLimit_UseDefaultModel.argtypes = []
    lib.PowerLimit_Tick.argtypes = [ct.c_uint32]
    lib.PowerLimit_IsModelFallback.restype = ct.c_uint8
    return lib


def make_model(c0=10., c5=20., c6=10., c7=5., c8=2., c11=3.):
    return PowerModel6(c0, c5, c6, c7, c8, c11)


def test_default_model_and_placeholder_coefficients(power_lib):
    power_lib.PowerModel_Init()
    m = PowerModel6()
    power_lib.PowerModel_Get6(ct.byref(m))
    # 占位系数来自参考文档，后续辨识完成后替换；非负且可预测。
    assert m.c0 >= 0 and m.c5 >= 0 and m.c7 >= 0
    p = power_lib.PowerModel_Predict6(ct.byref(m), 1.0, 0.5)
    assert math.isfinite(p) and p > m.c0


def test_quadratic_derating_root(power_lib):
    power_lib.PowerLimit_Init()
    m = make_model()
    assert power_lib.PowerModel_Set6(ct.byref(m)) == 0
    # P(v,w) at v=2, w=1: 10 + 20*2 + 10*1 + 5*4 + 2*1 + 3*2 = 88
    p_now = power_lib.PowerModel_Predict6(ct.byref(m), 2.0, 1.0)
    assert p_now == pytest.approx(88.0, abs=1e-4)
    # Pmax at lambda=0.5: 10 + 0.5*50 + 0.25*28 = 42
    lam = power_lib.PowerLimit_ComputeLambda(ct.byref(m), 2.0, 1.0, 42.0)
    assert lam == pytest.approx(0.5, abs=1e-4)


def test_lambda_degeneracies_and_no_limit(power_lib):
    power_lib.PowerLimit_Init()
    m = make_model(c0=10., c5=20., c6=0., c7=0., c8=0., c11=0.)
    assert power_lib.PowerModel_Set6(ct.byref(m)) == 0
    # A=B=0: only constant power.
    assert power_lib.PowerLimit_ComputeLambda(ct.byref(m), 0.0, 0.0, 5.0) == 0.0
    assert power_lib.PowerLimit_ComputeLambda(ct.byref(m), 0.0, 0.0, 20.0) == 1.0
    # A=0, B>0: linear root.
    lam = power_lib.PowerLimit_ComputeLambda(ct.byref(m), 1.0, 0.0, 20.0)
    assert lam == pytest.approx(0.5, abs=1e-5)
    # Already below limit -> 1.
    assert power_lib.PowerLimit_ComputeLambda(ct.byref(m), 0.1, 0.0, 100.0) == 1.0


def test_available_power_energy_and_mode(power_lib):
    power_lib.PowerLimit_Init()
    m = make_model()
    assert power_lib.PowerModel_Set6(ct.byref(m)) == 0
    inp = PowerLimitInput(v=3., omega=1., power_limit_w=100.,
                          supercap_energy_pct=50., buffer_energy_j=20.,
                          energy_valid=1, buffer_energy_valid=1,
                          mode=0, allow_derate=1)
    out = PowerLimitOutput()
    power_lib.PowerLimit_Evaluate(ct.byref(inp), ct.byref(out))
    assert out.p_referee == pytest.approx(100.)
    assert out.p_max == pytest.approx(100.)  # 100 + 2.5*(50-50)
    lam0 = getattr(out, 'lambda')
    assert 0.0 <= lam0 < 1.0
    assert out.limited == 1
    # energy above convergence -> allow overshoot up to referee+100
    inp.supercap_energy_pct = 100.
    power_lib.PowerLimit_Evaluate(ct.byref(inp), ct.byref(out))
    assert out.p_max == pytest.approx(200.)
    # energy low -> floor at 0.7*referee
    inp.supercap_energy_pct = 0.
    power_lib.PowerLimit_Evaluate(ct.byref(inp), ct.byref(out))
    assert out.p_max == pytest.approx(70.)
    # gyro mode tightens max overshoot to +70
    inp.supercap_energy_pct = 100.
    inp.mode = 2
    power_lib.PowerLimit_Evaluate(ct.byref(inp), ct.byref(out))
    assert out.p_max == pytest.approx(170.)
    # accel mode raises max overshoot to +150
    inp.mode = 1
    power_lib.PowerLimit_Evaluate(ct.byref(inp), ct.byref(out))
    assert out.p_max == pytest.approx(225.)
    # dangerous buffer energy -> Pmax zero and lambda zero
    inp.mode = 0
    inp.buffer_energy_j = 4.0
    power_lib.PowerLimit_Evaluate(ct.byref(inp), ct.byref(out))
    assert out.danger_zero == 1
    assert out.p_max == 0.0
    assert getattr(out, 'lambda') == 0.0


def test_allow_derate_false_keeps_lambda_one_and_step_last(power_lib):
    power_lib.PowerLimit_Init()
    m = make_model()
    assert power_lib.PowerModel_Set6(ct.byref(m)) == 0
    inp = PowerLimitInput(v=3., omega=1., power_limit_w=100.,
                          supercap_energy_pct=50., buffer_energy_j=20.,
                          energy_valid=1, buffer_energy_valid=1,
                          mode=0, allow_derate=0)
    out = PowerLimitOutput()
    power_lib.PowerLimit_Step(ct.byref(inp), ct.byref(out))
    assert getattr(out, 'lambda') == 1.0
    assert out.limited == 0
    inp.allow_derate = 1
    power_lib.PowerLimit_Step(ct.byref(inp), ct.byref(out))
    assert getattr(out, 'lambda') < 1.0
    last = PowerLimitOutput()
    power_lib.PowerLimit_GetLast(ct.byref(last))
    assert getattr(last, 'lambda') == pytest.approx(getattr(out, 'lambda'))
    assert last.p_pred == pytest.approx(out.p_pred)


def test_invalid_model_rejected(power_lib):
    power_lib.PowerLimit_Init()
    good = make_model()
    assert power_lib.PowerModel_Set6(ct.byref(good)) == 0
    bad = make_model(c0=-1.)
    assert power_lib.PowerModel_Set6(ct.byref(bad)) == -1
    got = PowerModel6()
    power_lib.PowerModel_Get6(ct.byref(got))
    assert got.c0 == pytest.approx(good.c0)


def test_rk_model_watchdog_and_invalid_fallback(power_lib):
    power_lib.PowerLimit_Init()
    default = PowerModel6()
    power_lib.PowerModel_Get6(ct.byref(default))
    rk = make_model(c0=20., c5=30., c6=15., c7=6., c8=3., c11=4.)
    assert power_lib.PowerLimit_SetModelFromRk(ct.byref(rk), 1000) == 0
    got = PowerModel6()
    power_lib.PowerModel_Get6(ct.byref(got))
    assert got.c0 == pytest.approx(20.)
    # Within timeout keeps RK model.
    power_lib.PowerLimit_Tick(4000)
    power_lib.PowerModel_Get6(ct.byref(got))
    assert got.c0 == pytest.approx(20.)
    assert power_lib.PowerLimit_IsModelFallback() == 0
    # After timeout reverts to local default model.
    power_lib.PowerLimit_Tick(1000 + 5001)
    power_lib.PowerModel_Get6(ct.byref(got))
    assert got.c0 == pytest.approx(default.c0)
    assert power_lib.PowerLimit_IsModelFallback() == 1

    # Invalid RK model is rejected and immediately falls back to default.
    power_lib.PowerLimit_UseDefaultModel()
    assert power_lib.PowerLimit_IsModelFallback() == 0
    assert power_lib.PowerLimit_SetModelFromRk(ct.byref(rk), 1000) == 0
    bad = make_model(c5=-1.)
    assert power_lib.PowerLimit_SetModelFromRk(ct.byref(bad), 2000) == -1
    power_lib.PowerModel_Get6(ct.byref(got))
    assert got.c0 == pytest.approx(default.c0)
    assert power_lib.PowerLimit_IsModelFallback() == 1

    # Output reports current source/fallback status.
    inp = PowerLimitInput(v=3., omega=1., power_limit_w=100.,
                          supercap_energy_pct=50., buffer_energy_j=20.,
                          energy_valid=1, buffer_energy_valid=1,
                          mode=0, allow_derate=1)
    out = PowerLimitOutput()
    power_lib.PowerLimit_SetModelFromRk(ct.byref(rk), 3000)
    power_lib.PowerLimit_Evaluate(ct.byref(inp), ct.byref(out))
    assert out.model_from_rk == 1
    assert out.model_fallback == 0
