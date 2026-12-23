"""Run the actual firmware gimbal LQR controller on the host.

Only INS quaternion / HAL tick are stubbed; gimbal_control.c, gravity_ff.c,
gimbal_lqr_ident_table.c and gimbal_lqr_gain.c are compiled unchanged.
"""
import ctypes as ct
import subprocess
import tempfile
from pathlib import Path

_LIB = None


def load_gimbal():
    global _LIB
    if _LIB is not None:
        return _LIB
    root = Path(__file__).resolve().parents[2]
    d = Path(tempfile.mkdtemp(prefix='gimbal_host_'))
    (d / 'robot_def.h').write_text('''
#ifndef HOST_ROBOT_DEF_H
#define HOST_ROBOT_DEF_H
#include <stdint.h>
#include <stddef.h>
typedef int gimbal_mode_e;
typedef struct { int dummy[16]; } Gimbal_Ctrl_Cmd_s;
typedef struct { int dummy[16]; } Shoot_Ctrl_Cmd_s;
typedef struct { int dummy[16]; } Gimbal_Upload_Data_s;
typedef struct { int dummy[16]; } Chassis_Upload_Data_s;
typedef struct { int dummy[16]; } attitude_t;
#endif
''')
    (d / 'dmmotor.h').write_text('typedef struct { int dummy; } DMMotorInstance;\n')
    (d / 'message_center.h').write_text(
        'typedef struct { int dummy; } Publisher_t;\n'
        'typedef struct { int dummy; } Subscriber_t;\n')
    (d / 'ins_task.h').write_text(
        '#ifndef HOST_INS_H\n#define HOST_INS_H\n'
        'const float *INS_GetQuaternion(void);\n#endif\n')
    (d / 'main.h').write_text(
        '#include <stdint.h>\n#include <stddef.h>\nuint32_t HAL_GetTick(void);\n')
    (d / 'bsp_dwt.h').write_text(
        '#ifndef HOST_BSP_DWT_H\n#define HOST_BSP_DWT_H\n'
        '#include <stdint.h>\n'
        'typedef struct { volatile uint32_t CYCCNT; } DWT_Type;\n'
        'extern DWT_Type g_host_dwt;\n'
        '#define DWT (&g_host_dwt)\n'
        'void DWT_Ensure(void);\n'
        'float DWT_GetDeltaT(uint32_t *cnt_last);\n'
        '#endif\n')
    (d / 'wrap.c').write_text(r'''
#include "gimbal_control.h"
#include "bsp_dwt.h"
#include <string.h>
static float s_q[4] = {1, 0, 0, 0};
static uint32_t s_ms = 0;
DWT_Type g_host_dwt = {0};
void DWT_Ensure(void) {}
float DWT_GetDeltaT(uint32_t *cnt_last) {
    uint32_t now = g_host_dwt.CYCCNT + 1000U;
    uint32_t last = cnt_last ? *cnt_last : now;
    g_host_dwt.CYCCNT = now;
    if (cnt_last) *cnt_last = now;
    return (float)(now - last) / 1000000.0f;
}
const float *INS_GetQuaternion(void) { return s_q; }
uint32_t HAL_GetTick(void) { return s_ms; }
void HostGimbalReset(void) { GimbalControl_Reset(); }
void HostGimbalStep(float yaw, float yaw_dot, float pitch, float pitch_dot,
                    float ref_yaw, float ref_yaw_dot, float ref_yaw_acc,
                    float ref_pitch, float ref_pitch_dot, float ref_pitch_acc,
                    float base_yaw_dot, float base_pitch_dot,
                    const float quat[4], uint32_t now_ms,
                    float *tau_yaw, float *tau_pitch)
{
    static GimbalContext ctx;
    static uint8_t init = 0;
    if (!init) { memset(&ctx, 0, sizeof(ctx)); init = 1; }
    ctx.state.yaw = yaw; ctx.state.yaw_dot = yaw_dot;
    ctx.state.pitch = pitch; ctx.state.pitch_dot = pitch_dot;
    ctx.ref.yaw.pos = ref_yaw; ctx.ref.yaw.vel = ref_yaw_dot;
    ctx.ref.yaw.acc = ref_yaw_acc;
    ctx.ref.pitch.pos = ref_pitch; ctx.ref.pitch.vel = ref_pitch_dot;
    ctx.ref.pitch.acc = ref_pitch_acc;
    ctx.ref.source = REF_SOURCE_AUTO_AIM;
    ctx.base.yaw_dot = base_yaw_dot; ctx.base.pitch_dot = base_pitch_dot;
    for (int i = 0; i < 4; i++) s_q[i] = quat[i];
    s_ms = now_ms;
    GimbalControl_Update(&ctx);
    *tau_yaw = ctx.torque_cmd.yaw;
    *tau_pitch = ctx.torque_cmd.pitch;
}
''')
    incdirs = [root / 'application/gimbal', root / 'application/gimbal/control',
               root / 'application/gimbal/model']
    sources = [root / 'application/gimbal/control/gimbal_control.c',
               root / 'application/gimbal/control/gravity_ff.c',
               root / 'application/gimbal/model/gimbal_lqr_gain.c',
               root / 'application/gimbal/model/gimbal_lqr_ident_table.c',
               d / 'wrap.c']
    cmd = ['cc', '-std=c99', '-Wall', '-Wextra', '-shared', '-fPIC', '-O2',
           '-include', 'stddef.h', '-I', str(d)]
    for p in incdirs:
        cmd += ['-I', str(p)]
    libpath = d / 'gimbal.so'
    subprocess.run(cmd + [str(s) for s in sources] + ['-o', str(libpath), '-lm'], check=True)
    lib = ct.CDLL(str(libpath))
    lib.HostGimbalStep.argtypes = [ct.c_float] * 12 + [
        ct.POINTER(ct.c_float), ct.c_uint32,
        ct.POINTER(ct.c_float), ct.POINTER(ct.c_float)]
    lib.HostGimbalReset.argtypes = []
    _LIB = lib
    return lib


class GimbalHost:
    def __init__(self):
        self.lib = load_gimbal()
        # The compiled wrapper owns one static GimbalContext plus controller
        # filters; reset them so a new scene cannot inherit the previous
        # scene's integrators/velocity filters.
        self.lib.HostGimbalReset()
        self.tau_yaw = ct.c_float()
        self.tau_pitch = ct.c_float()
        self._qbuf = (ct.c_float * 4)(1, 0, 0, 0)

    def reset(self):
        self.lib.HostGimbalReset()

    def step(self, yaw, yaw_dot, pitch, pitch_dot,
             ref_yaw, ref_yaw_dot, ref_yaw_acc,
             ref_pitch, ref_pitch_dot, ref_pitch_acc,
             base_yaw_dot, base_pitch_dot, quat_wxyz, now_ms):
        for i in range(4):
            self._qbuf[i] = float(quat_wxyz[i])
        self.lib.HostGimbalStep(
            float(yaw), float(yaw_dot), float(pitch), float(pitch_dot),
            float(ref_yaw), float(ref_yaw_dot), float(ref_yaw_acc),
            float(ref_pitch), float(ref_pitch_dot), float(ref_pitch_acc),
            float(base_yaw_dot), float(base_pitch_dot),
            self._qbuf, int(now_ms),
            ct.byref(self.tau_yaw), ct.byref(self.tau_pitch))
        return float(self.tau_yaw.value), float(self.tau_pitch.value)
