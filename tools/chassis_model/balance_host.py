"""Execute the firmware balance controller, gain scheduling and model on host."""
import ctypes as ct
from functools import lru_cache
from pathlib import Path
import subprocess
import tempfile

Pair=ct.c_float*2
Quad=ct.c_float*4
Ten=ct.c_float*10


class State(ct.Structure):
    _fields_=[(n,ct.c_float) for n in ('s','s_dot','phi','phi_dot')]+[
        ('theta_l',Pair),('theta_l_dot',Pair),
        ('theta_b',ct.c_float),('theta_b_dot',ct.c_float)]


class Reference(ct.Structure):
    _fields_=[('position_ref',ct.c_float)]+[
        (n,Pair) for n in ('leg_len','leg_len_dot','leg_swing','leg_swing_dot')]+[
        (n,ct.c_float) for n in ('pitch','pitch_dot','speed_ref','yaw_ref','yaw_rate_ref')]+[
        ('gain_mask',ct.c_uint16)]


class Controller(ct.Structure):
    _fields_=[('K',Ten*4),('x_err',Ten),('u_d',Quad),('u',Quad),
        ('i_sd',ct.c_float),('i_thb',ct.c_float),('int_hold',ct.c_uint16),
        ('int_on',ct.c_uint8),('valid',ct.c_uint8),('int_inhibit',ct.c_uint8)]


@lru_cache(maxsize=1)
def load_balance():
    root=Path(__file__).resolve().parents[2]
    chassis=root/'application/chassis'
    sources=[chassis/'balance_task/balance_control.c']+[
        chassis/'model'/n for n in ('lqr_gain.c','lqr_ident_table.c',
                                    'chassis_model.c','leg_geometry.c','model_generated.c')]
    directory=Path(tempfile.mkdtemp(prefix='balance_host_'))
    library=directory/'balance.so'
    layout=directory/'layout.c'
    layout.write_text('#include "balance_control.h"\n#include <stddef.h>\n'
        'size_t host_controller_size(void) { return sizeof(BalanceControl_t); }\n'
        'size_t host_state_size(void) { return sizeof(ChassisState_t); }\n'
        'size_t host_reference_size(void) { return sizeof(ChassisRef_t); }\n')
    command=['cc','-std=c99','-Wall','-Wextra','-Werror','-shared','-fPIC']
    for path in (chassis,chassis/'model',chassis/'balance_task'):
        command+=['-I',str(path)]
    subprocess.run(command+[str(p) for p in sources]+[str(layout),'-o',str(library),'-lm'],check=True)
    lib=ct.CDLL(str(library))
    for name,structure in (('controller',Controller),('state',State),('reference',Reference)):
        size=getattr(lib,f'host_{name}_size')
        size.restype=ct.c_size_t
        assert size()==ct.sizeof(structure),(name,size(),ct.sizeof(structure))
    lib.BalanceControl_Init.argtypes=[ct.POINTER(Controller)]
    lib.BalanceControl_SetIntegralEnabled.argtypes=[ct.POINTER(Controller),ct.c_uint8]
    lib.BalanceControl_Update.argtypes=[ct.POINTER(Controller),ct.POINTER(State),
                                      ct.POINTER(Reference),Pair,Quad]
    lib.BalanceControl_Update.restype=ct.c_int
    lib.ChassisModel_Init()
    lib.LegGeometry_Init()
    lib.LQRGain_Init()
    return lib


class FirmwareBalance:
    def __init__(self):
        self.lib=load_balance()
        self.controller=Controller()
        self.lib.BalanceControl_Init(ct.byref(self.controller))

    def command(self,st,position_ref,pitch_ref,swing_ref,integral_enabled=True):
        state=State(st['s'],st['s_d'],st['phi'],st['phi_d'],
            Pair(st['thL'],st['thR']),Pair(st['thLd'],st['thRd']),st['th_b'],st['pr'])
        ref=Reference()
        ref.position_ref=position_ref
        ref.pitch=pitch_ref
        ref.leg_swing=Pair(*swing_ref)
        ref.gain_mask=0x3ff
        output=Quad()
        self.lib.BalanceControl_SetIntegralEnabled(ct.byref(self.controller),integral_enabled)
        ret=self.lib.BalanceControl_Update(ct.byref(self.controller),ct.byref(state),
                                          ct.byref(ref),Pair(st['lL'],st['lR']),output)
        if ret:
            raise RuntimeError(f'Firmware balance model rejected state: {ret}')
        return list(output)
