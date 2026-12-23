"""Run actual FsmCore + all child FSMs, tracking, leg PID and LQR in C.

This boundary supplies ideal sensors/clock. It does not execute ChassisTask's
hardware communication, estimator or contact/fault detectors. No control block
is copied or translated. Use output_host to execute the final hardware map.
"""
import ctypes as ct
from functools import lru_cache
from pathlib import Path
import subprocess
import tempfile
import weakref

from balance_host import State, Reference, Pair, Quad, load_balance
from output_host import load_output

MODES = dict(dead=0, mature=2, recovery=3, jump=4, flight=5, step=6)
WORK_MODES = dict(depart=0, follow=1, gyro=2)


class Result(ct.Structure):
    _fields_ = [('reference', Reference), ('output', Quad), ('force', Pair), ('gas_force', Pair),
                ('raw_output', Quad), ('command', Pair), ('recovery_start_length', Pair),
                ('recovery_time', ct.c_float), ('feedback_authority', ct.c_float),
                ('handover_alpha', ct.c_float), ('liftoff_conf', ct.c_float),
        ('liftoff', ct.c_uint32)] + [
        (name, ct.c_uint32) for name in ('mode', 'recovery_phase', 'recovery_t0',
                                       'armed_mask', 'output_valid', 'hard_stop', 'overtime')] + [
        ('joint_tau', ct.c_float*4), ('joint_tau_valid', ct.c_int),
        ('exit_bits', ct.c_uint32), ('slip_trust', ct.c_float),
        ('slip_track_scale', ct.c_float), ('slip_active', ct.c_uint32),
        ('com_mass', ct.c_float), ('com_x', ct.c_float), ('com_y', ct.c_float),
        ('com_pitch_trim', ct.c_float), ('com_swing_trim', ct.c_float),
        ('com_force_diff', ct.c_float), ('com_confidence', ct.c_float),
        ('com_valid', ct.c_uint32)]


@lru_cache(maxsize=None)
def load_fsm(gain_table_c=None, gain_table_h=None, position_error_limit=None, fall_seq=False,
             recovery_length=None, liftoff_knn=True, mature_advanced=None):
    root = Path(__file__).resolve().parents[2]
    chassis = root/'application/chassis'
    output = load_output()
    balance = load_balance(gain_table_c, gain_table_h, position_error_limit=position_error_limit)
    directory = Path(tempfile.mkdtemp(prefix='fsm_host_'))
    output_directory = Path(output._name).parent
    balance_directory = Path(balance._name).parent
    library = directory/'fsm.so'
    command = ['cc', '-std=c99', '-Wall', '-Wextra', '-shared', '-fPIC', '-O2',
               '-DHOST_SIM=1', '-DLIFTOFF_KNN_SIM_MODEL=1',
               '-DCHASSIS_STANDUP_IN_RECOVERY=1', '-DSTANDUP_SWING_ONLY=0',
               '-DCHASSIS_RECOVERY_FALL_SEQ='+str(int(fall_seq))]
    if recovery_length is not None:
        if not .1 <= recovery_length <= .33:
            raise ValueError('recovery handover length must be in [.1, .33] m')
        command += ['-DRECOVERY_HANDOVER_LENGTH_M=%0.6ff' % recovery_length]
    if not liftoff_knn:
        command += ['-DLIFTOFF_KNN_DISABLE=1']
    if mature_advanced is not None:
        command += ['-DCHASSIS_MATURE_ADVANCED_ENABLE=' + ('1' if mature_advanced else '0')]
    if not fall_seq:
        # Tracking tests explicitly exercise the optional advanced features.
        # Ground recovery instead uses the current firmware defaults.
        command += ['-DCHASSIS_MATURE_ADVANCED_ENABLE=1', '-DCHASSIS_FSM_SPECIAL_ACTIONS=1']
    inc_dirs = sorted({p.parent for p in chassis.rglob('*.h') if 'rk3568' not in p.parts})
    for path in [balance_directory, output_directory, root/'modules/algorithm'] + inc_dirs:
        command += ['-I', str(path)]
    sources = [Path(__file__).with_suffix('.c')]
    sources += sorted((chassis/'state_machine').rglob('*.c'))
    sources += [chassis/'balance_task'/name for name in
                ('swing_feedforward/swing_feedforward.c', 'anti_flip/anti_flip.c',
                 'standup_handover/standup_handover.c')]
    sources += [chassis/'sense_algorithm'/name for name in
                ('fault_detect/fault_detect.c','chassis_estimator/chassis_estimator.c',
                 'speed_kf/speed_kf.c','slip_observer/slip_observer.c',
                 'wheel_odometry/wheel_odometry.c','support_force/support_force.c',
                 'com_observer/com_observer.c',
                 'liftoff_knn/liftoff_knn.c','step_detect/step_detect.c',
                 'cross_bank/cross_bank.c')]
    subprocess.run(command + [str(p) for p in sources] + [output._name, balance._name,
        '-Wl,-rpath,'+str(output_directory), '-Wl,-rpath,'+str(balance_directory),
        '-lm', '-o', str(library)], check=True)
    lib = ct.CDLL(str(library))
    lib.HostFsmRecoveryHandoverLength.restype = ct.c_float
    lib.HostFsmFallStopReason.argtypes = [ct.c_void_p]
    lib.HostFsmFallStopReason.restype = ct.c_int
    lib.HostFsmResultSize.restype = ct.c_size_t
    lib.HostFsmStepPhase.argtypes = [ct.c_void_p]
    lib.HostFsmStepPhase.restype = ct.c_int
    lib.HostFsmStepTime.argtypes = [ct.c_void_p]
    lib.HostFsmStepTime.restype = ct.c_float
    lib.HostFsmJumpPhase.argtypes = [ct.c_void_p]
    lib.HostFsmJumpPhase.restype = ct.c_int
    lib.HostFsmJumpTime.argtypes = [ct.c_void_p]
    lib.HostFsmJumpTime.restype = ct.c_float
    lib.HostFsmSetAutoStep.argtypes = [ct.c_void_p, ct.c_int]
    lib.HostFsmSetCrossBankDetect.argtypes = [ct.c_void_p, ct.c_int]
    lib.HostFsmSetLegTargetMm.argtypes = [ct.c_void_p, ct.c_int]
    lib.HostFsmSetOffsetAngle.argtypes = [ct.c_void_p, ct.c_float]
    lib.HostFsmRequestStep.argtypes = [ct.c_void_p]
    lib.HostFsmSetSlipOverride.argtypes = [ct.c_void_p, ct.c_int, ct.c_float, ct.c_float]
    lib.HostFsmSetBodySupport.argtypes = [ct.c_void_p, ct.c_int]
    lib.HostFsmBalanceDebug.argtypes = [ct.c_void_p,ct.POINTER(ct.c_float),ct.POINTER(ct.c_float),ct.POINTER(ct.c_float),ct.POINTER(ct.c_float)]
    lib.HostFsmLesoDebug.argtypes = [ct.c_void_p,ct.POINTER(ct.c_float),ct.POINTER(ct.c_float),ct.POINTER(ct.c_int),ct.POINTER(ct.c_float)]
    lib.HostFsmMotionDebug.argtypes = [ct.c_void_p,ct.POINTER(ct.c_float)]
    lib.HostFsmRecoveryReturnSeed.argtypes = [ct.c_void_p,ct.c_float,ct.c_float,
                                               ct.POINTER(ct.c_float)]
    lib.HostFsmSeedMotionHistory.argtypes = [ct.c_void_p]
    lib.HostFsmMatureDebug.argtypes = [ct.c_void_p,ct.POINTER(ct.c_float)]
    lib.HostFsmPrepareReturn.argtypes = [ct.c_void_p,ct.c_int,ct.c_float]
    lib.HostFsmMatureEvents.argtypes = [ct.c_void_p,ct.c_int,ct.c_int,ct.c_int]
    lib.HostFsmPositionReference.argtypes = [ct.c_void_p,ct.c_float]
    assert lib.HostFsmResultSize() == ct.sizeof(Result)
    lib.HostFsmCreate.argtypes = [ct.c_int]
    lib.HostFsmCreate.restype = ct.c_void_p
    lib.HostFsmDestroy.argtypes = [ct.c_void_p]
    lib.HostFsmObserve.argtypes = [ct.c_void_p, ct.POINTER(State), Pair, Quad, Quad]
    lib.HostFsmStartHandover.argtypes = [ct.c_void_p, Quad]
    lib.HostFsmHeight.argtypes = [ct.c_void_p, ct.c_float, ct.c_int]
    lib.HostFsmSupport.argtypes = [ct.c_void_p, Pair]
    lib.HostFsmFeedCom.argtypes = [ct.c_void_p, Pair, Pair, ct.c_float*3, ct.c_float]
    lib.HostFsmAttitude.argtypes = [ct.c_void_p,ct.c_float*7,Pair]
    lib.HostFsmTiltValid.argtypes = [ct.c_void_p,ct.c_int]
    lib.HostFsmUp.argtypes = [ct.c_void_p,ct.c_float*3]
    lib.HostFsmUseFaultDetect.argtypes = [ct.c_void_p,ct.c_int]
    lib.HostFsmEvents.argtypes = [ct.c_void_p] + [ct.c_int]*7
    lib.HostFsmStep.argtypes = [ct.c_void_p, ct.c_float, ct.c_float, ct.c_int,
                              ct.c_int, ct.c_float, ct.POINTER(Result)]
    return lib


class FirmwareFsm:
    def up(self, up):
        self.lib.HostFsmUp(self.pointer, (ct.c_float*3)(*up))

    def use_fault_detect(self, enabled=True):
        self.lib.HostFsmUseFaultDetect(self.pointer, enabled)

    def attitude(self, roll, gyro, accel, wheel):
        self.lib.HostFsmAttitude(self.pointer,(ct.c_float*7)(roll,*gyro,*accel),Pair(*wheel))

    def __init__(self, mode='mature', gain_table=None, position_error_limit=None, fall_seq=False,
                 recovery_length=None, liftoff_knn=True, mature_advanced=None):
        table = Path(gain_table).resolve() if gain_table is not None else None
        self.lib = load_fsm(str(table/'lqr_ident_table.c') if table else None,
                            str(table/'lqr_ident_table.h') if table else None,
                            position_error_limit, fall_seq, recovery_length, liftoff_knn,
                            mature_advanced)
        self.recovery_handover_length = float(self.lib.HostFsmRecoveryHandoverLength())
        self.pointer = self.lib.HostFsmCreate(MODES[mode])
        self.mode = MODES[mode]
        if not self.pointer:
            raise MemoryError('cannot allocate host FSM')
        self._finalizer = weakref.finalize(self, self.lib.HostFsmDestroy, self.pointer)

    def observe(self, st, q, qd=(0.,)*4):
        state = State(st['s'], st['s_d'], st['phi'], st['phi_d'],
                      Pair(st['thL'], st['thR']), Pair(st['thLd'], st['thRd']),
                      st['th_b'], st['pr'])
        self.lib.HostFsmObserve(self.pointer, ct.byref(state), Pair(st['lL'], st['lR']),
                               Quad(*q), Quad(*qd))

    def start_handover(self, startup):
        self.lib.HostFsmStartHandover(self.pointer, Quad(*startup))

    def height(self, height, initialize=False):
        self.lib.HostFsmHeight(self.pointer, height, initialize)

    def support(self, force):
        self.lib.HostFsmSupport(self.pointer, Pair(*force))

    def feed_com(self, force_l, moment, accel_n, trust=0.95):
        self.lib.HostFsmFeedCom(self.pointer, Pair(*force_l), Pair(*moment),
                               (ct.c_float*3)(*accel_n), float(trust))

    def events(self, ground=(True, True), flight=False, step=False, recovery=False, estop=False, jump=False):
        self.lib.HostFsmEvents(self.pointer, *ground, flight, step, recovery, estop, jump)

    def set_auto_step(self, enabled=True):
        self.lib.HostFsmSetAutoStep(self.pointer, int(bool(enabled)))

    def set_cross_bank_detect(self, enabled=True):
        self.lib.HostFsmSetCrossBankDetect(self.pointer, int(bool(enabled)))

    def set_leg_target_mm(self, mm):
        self.lib.HostFsmSetLegTargetMm(self.pointer, int(mm))

    def set_offset_angle(self, angle):
        self.lib.HostFsmSetOffsetAngle(self.pointer, float(angle))

    def request_step(self):
        self.lib.HostFsmRequestStep(self.pointer)

    def set_slip_override(self, enabled, trust=1.0, warmup=0.2):
        self.lib.HostFsmSetSlipOverride(self.pointer, int(bool(enabled)), trust, warmup)

    def set_body_support(self, supported):
        self.lib.HostFsmSetBodySupport(self.pointer, int(bool(supported)))

    def jump_debug(self):
        return (self.lib.HostFsmJumpPhase(self.pointer),
                float(self.lib.HostFsmJumpTime(self.pointer)))

    def step_debug(self):
        return (self.lib.HostFsmStepPhase(self.pointer),
                float(self.lib.HostFsmStepTime(self.pointer)))

    def leso_debug(self):
        d, com = (ct.c_float*4)(), (ct.c_float*4)()
        xhat = (ct.c_float*10)()
        flags = (ct.c_int*2)()
        self.lib.HostFsmLesoDebug(self.pointer, d, com, flags, xhat)
        return list(d), list(com), list(flags), list(xhat)

    def step(self, speed=0., yaw_rate=0., work_mode='depart', enabled=True, dt=.001):
        result = Result()
        self.lib.HostFsmStep(self.pointer, speed, yaw_rate, WORK_MODES[work_mode],
                            enabled, dt, ct.byref(result))
        self.mode = result.mode
        return result
