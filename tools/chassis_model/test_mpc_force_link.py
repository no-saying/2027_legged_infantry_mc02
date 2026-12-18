"""Host tests for MPC force reply-window watchdog and leg-loop fallback."""
import ctypes as ct
import subprocess
import tempfile
from pathlib import Path

import pytest


class MpcForceLink(ct.Structure):
    _fields_ = [
        ('force', ct.c_float * 2),
        ('last_rx_ms', ct.c_uint32), ('last_request_ms', ct.c_uint32),
        ('seq', ct.c_uint32), ('last_flags', ct.c_uint16),
        ('have_valid', ct.c_uint8), ('request_pending', ct.c_uint8),
        ('window_missed', ct.c_uint8), ('active', ct.c_uint8),
        ('fallback', ct.c_uint8), ('initialized', ct.c_uint8),
        ('miss_count', ct.c_uint32), ('timeout_count', ct.c_uint32),
        ('error_count', ct.c_uint32), ('fallback_count', ct.c_uint32),
    ]


@pytest.fixture(scope='module')
def link_lib():
    root = Path(__file__).resolve().parents[2]
    chassis = root / 'application/chassis'
    with tempfile.TemporaryDirectory(prefix='mpc_link_test_') as tmp:
        so = Path(tmp) / 'libmpclink.so'
        subprocess.run([
            'cc', '-std=c99', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
            '-I', str(chassis), '-I', str(chassis / 'balance_task/mpc_force_link'),
            str(chassis / 'balance_task/mpc_force_link/mpc_force_link.c'),
            '-o', str(so), '-lm'], check=True)
        lib = ct.CDLL(str(so))
    lib.MpcForceLink_Init.argtypes = []
    lib.MpcForceLink_GetState.restype = ct.POINTER(MpcForceLink)
    lib.MpcForceLink_OnRequest.argtypes = [ct.c_uint32]
    lib.MpcForceLink_OnForce.argtypes = [ct.c_float, ct.c_float,
                                         ct.c_uint16, ct.c_uint8, ct.c_uint32]
    lib.MpcForceLink_OnForce.restype = ct.c_int
    lib.MpcForceLink_Update.argtypes = [ct.c_uint32]
    lib.MpcForceLink_IsActive.restype = ct.c_uint8
    lib.MpcForceLink_GetForce.argtypes = [ct.POINTER(ct.c_float)]
    lib.MpcForceLink_GetForce.restype = ct.c_uint8
    return lib


def test_initial_state_falls_back_to_leg_loop(link_lib):
    link_lib.MpcForceLink_Init()
    assert link_lib.MpcForceLink_IsActive() == 0
    out = (ct.c_float * 2)()
    assert link_lib.MpcForceLink_GetForce(out) == 0
    state = link_lib.MpcForceLink_GetState().contents
    assert state.fallback == 1


def test_valid_frame_enables_mpc_and_reply_window_miss_falls_back(link_lib):
    link_lib.MpcForceLink_Init()
    link_lib.MpcForceLink_OnRequest(1000)
    assert link_lib.MpcForceLink_OnForce(100.0, 105.0, 0x0003, 7, 1005) == 0
    assert link_lib.MpcForceLink_IsActive() == 1
    out = (ct.c_float * 2)()
    assert link_lib.MpcForceLink_GetForce(out) == 1
    assert out[0] == pytest.approx(100.0)
    assert out[1] == pytest.approx(105.0)

    # New request, no reply before 8 ms: still holds previous within window.
    link_lib.MpcForceLink_OnRequest(1010)
    link_lib.MpcForceLink_Update(1017)
    assert link_lib.MpcForceLink_IsActive() == 1
    # Past reply window: fallback to leg-length loop immediately.
    link_lib.MpcForceLink_Update(1019)
    assert link_lib.MpcForceLink_IsActive() == 0
    state = link_lib.MpcForceLink_GetState().contents
    assert state.fallback == 1
    assert state.miss_count == 1
    # A new valid reply re-enables MPC.
    link_lib.MpcForceLink_OnForce(90.0, 95.0, 0x0003, 8, 1025)
    assert link_lib.MpcForceLink_IsActive() == 1


def test_invalid_frame_and_link_timeout_fall_back(link_lib):
    link_lib.MpcForceLink_Init()
    # Missing valid/converged or NaN/range fails and stays in fallback.
    assert link_lib.MpcForceLink_OnForce(100.0, 100.0, 0x0000, 1, 1000) == -1
    assert link_lib.MpcForceLink_OnForce(float('nan'), 100.0, 0x0003, 1, 1000) == -1
    assert link_lib.MpcForceLink_OnForce(-1.0, 100.0, 0x0003, 1, 1000) == -1
    assert link_lib.MpcForceLink_OnForce(100.0, 100.0, 0x000B, 1, 1000) == -1
    assert link_lib.MpcForceLink_IsActive() == 0
    assert link_lib.MpcForceLink_GetState().contents.error_count == 4

    assert link_lib.MpcForceLink_OnForce(100.0, 100.0, 0x0003, 2, 2000) == 0
    link_lib.MpcForceLink_Update(2030)
    assert link_lib.MpcForceLink_IsActive() == 1
    link_lib.MpcForceLink_Update(2031)
    assert link_lib.MpcForceLink_IsActive() == 0
    state = link_lib.MpcForceLink_GetState().contents
    assert state.timeout_count == 1
    assert state.fallback == 1
