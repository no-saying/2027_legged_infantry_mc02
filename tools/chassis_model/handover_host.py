"""Host binding for the actual C handover; keeps its state/ramp logic out of the Python port."""
import ctypes as ct
import hashlib
from functools import lru_cache
from pathlib import Path
import subprocess
import tempfile


Pair = ct.c_float * 2
Quad = ct.c_float * 4


class Observation(ct.Structure):
    _fields_ = [(name, Pair) for name in ('length', 'swing', 'swing_rate', 'support')] + [
        (name, ct.c_float) for name in ('pitch', 'pitch_rate', 'roll', 'speed')] + [
        ('support_valid', ct.c_uint8), ('on_ground', ct.c_uint8 * 2)]


class Handover(ct.Structure):
    _fields_ = [('support_filtered', Pair), ('loaded_time', ct.c_float),
                ('still_time', ct.c_float)] + [
        (name, ct.c_float) for name in ('elapsed', 'alpha', 'torque_elapsed')] + [
        (name, Pair) for name in ('height_ref', 'height_rate')] + [('height_target', ct.c_float)] + [
        (name, Quad) for name in ('last_startup', 'offset')] + [
        (name, ct.c_uint8) for name in ('started', 'offset_valid')]


@lru_cache(maxsize=None)
def load_handover(duration_s=None, rise_mps=None, torque_duration_s=None):
    src = Path(__file__).resolve().parents[2] / 'application/chassis/balance_task/standup_handover/standup_handover.c'
    options = []
    if duration_s is not None:
        options += ['-DSTANDUP_HANDOVER_DURATION_S=%0.6ff' % float(duration_s)]
    if rise_mps is not None:
        options += ['-DSTANDUP_HANDOVER_RISE_MPS=%0.6ff' % float(rise_mps)]
    if torque_duration_s is not None:
        if not 0.001 <= torque_duration_s <= (duration_s or .300):
            raise ValueError('torque transition must be within 1 ms and the handover duration')
        options += ['-DSTANDUP_HANDOVER_TORQUE_DURATION_S=%0.6ff' % float(torque_duration_s)]
    digest = hashlib.sha256(src.read_bytes() + src.with_suffix('.h').read_bytes()
                            + repr(options).encode()).hexdigest()[:16]
    directory = Path(tempfile.mkdtemp(prefix=f'standup_handover_{digest}_'))
    library = directory / 'handover.so'
    root = Path(__file__).resolve().parents[2]
    inc = root/'application/chassis/common'
    subprocess.run(['cc', '-std=c99', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
                    *options, '-I', str(inc), str(src), '-o', str(library), '-lm'], check=True)
    lib = ct.CDLL(str(library))
    lib.StandupHandover_Reset.argtypes = [ct.POINTER(Handover)]
    lib.StandupHandover_SetHeightTarget.argtypes = [ct.POINTER(Handover), ct.c_float]
    lib.StandupHandover_Observe.argtypes = [ct.POINTER(Handover), ct.POINTER(Observation),
                                         ct.c_float, ct.c_float]
    lib.StandupHandover_Ready.argtypes = [ct.POINTER(Handover), ct.POINTER(Observation)]
    lib.StandupHandover_Ready.restype = ct.c_uint8
    lib.StandupHandover_Start.argtypes = [ct.POINTER(Handover), ct.POINTER(Observation), Quad]
    lib.StandupHandover_Update.argtypes = [ct.POINTER(Handover), ct.POINTER(Observation), ct.c_float]
    lib.StandupHandover_Blend.argtypes = [ct.POINTER(Handover), Quad]
    return lib
