"""Execute the firmware balance controller, gain scheduling and model on host."""
import ctypes as ct
from functools import lru_cache
from pathlib import Path
import subprocess
import tempfile
import shutil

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
        ('int_on',ct.c_uint8),('valid',ct.c_uint8),('int_inhibit',ct.c_uint8),
        ('speed_err_limit',ct.c_float),
        ('wheel_limit',ct.c_float),
        ('track_scale',ct.c_float),
        ('leso_x',Ten),('leso_d',Quad),('leso_com',Quad),
        ('leso_enabled',ct.c_uint8),('leso_init',ct.c_uint8)]


@lru_cache(maxsize=None)
def load_balance(gain_table_c=None,gain_table_h=None,include_task=False,position_error_limit=None):
    root=Path(__file__).resolve().parents[2]
    chassis=root/'application/chassis'
    directory=Path(tempfile.mkdtemp(prefix='balance_host_'))
    library=directory/'balance.so'
    sources=[chassis/'balance_task/balance_control/balance_control.c']
    if gain_table_c is not None or gain_table_h is not None:
        if gain_table_c is None or gain_table_h is None:
            raise ValueError('both candidate gain table C and header are required')
        candidate_c=Path(gain_table_c).resolve()
        candidate_h=Path(gain_table_h).resolve()
        if not candidate_c.is_file() or not candidate_h.is_file():
            raise FileNotFoundError('candidate gain table is incomplete')
        shutil.copy2(candidate_c,directory/'lqr_ident_table.c')
        shutil.copy2(candidate_h,directory/'lqr_ident_table.h')
        shutil.copy2(chassis/'model/lqr_gain/lqr_gain.c',directory/'lqr_gain.c')
        sources += [directory/'lqr_gain.c',directory/'lqr_ident_table.c']
    else:
        sources += [chassis/'model/lqr_gain/lqr_gain.c',chassis/'model/lqr_ident_table/lqr_ident_table.c']
    sources += [chassis/'model/chassis_model/chassis_model.c',
                chassis/'model/leg_geometry/leg_geometry.c',
                chassis/'model/model_generated/model_generated.c']
    if include_task:
        from task_host import write_task_adapter
        sources.append(write_task_adapter(directory,chassis))
        sources.append(chassis/'balance_task/standup_handover/standup_handover.c')
    layout=directory/'layout.c'
    layout.write_text('#include "balance_control.h"\n#include <stddef.h>\n'
        'size_t host_controller_size(void) { return sizeof(BalanceControl_t); }\n'
        'size_t host_state_size(void) { return sizeof(ChassisState_t); }\n'
        'size_t host_reference_size(void) { return sizeof(ChassisRef_t); }\n')
    # 默认按台架路径编译 (speed_err_limit=0.12); 倒地恢复路径由调用方显式覆盖
    command=['cc','-std=c99','-Wall','-Wextra','-Werror','-shared','-fPIC',
             '-DCHASSIS_RECOVERY_FALL_SEQ=0']
    import os
    if os.environ.get('CHASSIS_LESO_DISABLE') == '1':
        command.append('-DLQR_IDENT_USE_LESO=0')
    if os.environ.get('CHASSIS_LESO_WHEEL_MAX'):
        command.append(f"-DLQR_LESO_D_MAX_WHEEL={float(os.environ['CHASSIS_LESO_WHEEL_MAX'])}f")
    if os.environ.get('CHASSIS_LESO_LEG_MAX'):
        command.append(f"-DLQR_LESO_D_MAX_LEG={float(os.environ['CHASSIS_LESO_LEG_MAX'])}f")
    if os.environ.get('CHASSIS_LQR_LEG_YAW_SCALE'):
        command.append(f"-DLQR_LEG_YAW_GAIN_SCALE={float(os.environ['CHASSIS_LQR_LEG_YAW_SCALE'])}f")
    if position_error_limit is not None:
        import math
        if not math.isfinite(position_error_limit) or position_error_limit <= 0.:
            raise ValueError('position_error_limit must be finite and positive')
        command.append(f'-DLQR_POSITION_ERROR_LIMIT={float(position_error_limit)}f')
    inc_dirs = sorted({p.parent for p in chassis.rglob('*.h') if 'rk3568' not in p.parts})
    for path in [directory] + inc_dirs:
        command+=['-I',str(path)]
    subprocess.run(command+[str(p) for p in sources]+[str(layout),'-o',str(library),'-lm'],check=True)
    lib=ct.CDLL(str(library))
    for name,structure in (('controller',Controller),('state',State),('reference',Reference)):
        size=getattr(lib,f'host_{name}_size')
        size.restype=ct.c_size_t
        assert size()==ct.sizeof(structure),(name,size(),ct.sizeof(structure))
    lib.BalanceControl_Init.argtypes=[ct.POINTER(Controller)]
    lib.BalanceControl_SetIntegralEnabled.argtypes=[ct.POINTER(Controller),ct.c_uint8]
    lib.BalanceControl_SetLesoEnabled.argtypes=[ct.POINTER(Controller),ct.c_uint8]
    lib.BalanceControl_Update.argtypes=[ct.POINTER(Controller),ct.POINTER(State),
                                      ct.POINTER(Reference),Pair,Quad]
    lib.BalanceControl_Update.restype=ct.c_int
    lib.ChassisModel_Init()
    lib.LegGeometry_Init()
    lib.LQRGain_Init()
    return lib


class FirmwareBalance:
    def __init__(self,gain_table_c=None,gain_table_h=None,include_task=False):
        self.lib=load_balance(gain_table_c,gain_table_h,include_task)
        self.controller=Controller()
        self.lib.BalanceControl_Init(ct.byref(self.controller))

    def set_leso_enabled(self,enabled=True):
        self.lib.BalanceControl_SetLesoEnabled(ct.byref(self.controller),int(bool(enabled)))

    def command(self,st,position_ref,pitch_ref,swing_ref,integral_enabled=True,
                speed_err_limit=1.0,speed_ref=0.0,leso_enabled=None):
        ref=Reference()
        ref.position_ref=position_ref
        ref.pitch=pitch_ref
        ref.speed_ref=speed_ref
        ref.leg_swing=Pair(*swing_ref)
        ref.gain_mask=0x3ff
        if leso_enabled is not None:
            self.set_leso_enabled(leso_enabled)
        return self.command_reference(st,ref,integral_enabled,speed_err_limit)

    def command_reference(self,st,ref,integral_enabled=True,speed_err_limit=1.0,
                          leso_enabled=None):
        state=State(st['s'],st['s_d'],st['phi'],st['phi_d'],
            Pair(st['thL'],st['thR']),Pair(st['thLd'],st['thRd']),st['th_b'],st['pr'])
        output=Quad()
        self.controller.speed_err_limit=speed_err_limit
        self.lib.BalanceControl_SetIntegralEnabled(ct.byref(self.controller),integral_enabled)
        if leso_enabled is not None:
            self.set_leso_enabled(leso_enabled)
        ret=self.lib.BalanceControl_Update(ct.byref(self.controller),ct.byref(state),
                                          ct.byref(ref),Pair(st['lL'],st['lR']),output)
        if ret:
            raise RuntimeError(f'Firmware balance model rejected state: {ret}')
        return list(output)
