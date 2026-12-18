#!/usr/bin/env python3
"""MuJoCo 里仿真腿长环调参 (架空, 无重力前馈, 解析雅可比)."""
import numpy as np, mujoco, math, sys, re
sys.path.insert(0, '.')
from generate_model import build_kinematics, leg_stats

MJCF = '/home/yeht/ZZU_LEG_CODE/model/mjcf/urdf总装_mujoco.xml'
model = mujoco.MjModel.from_xml_path(MJCF)
data = mujoco.MjData(model)
active, passive, wheels, aq, pq, forward, close = build_kinematics(model, data)

q_ref = np.array([3.83288538, 2.28721236, -2.45030296, 2.24642859])
q0 = close(q_ref.copy(), np.zeros(len(pq)))

# 本脚本按 generate_model.py 当前约定使用 LEFT 对应的 active[2:4]；
# generate_model.py 与固件文档的物理侧映射尚未统一, 此结果不能作侧别验收。
def load_coeff(name):
    source = open('application/chassis/model/model_generated/model_generated.c', encoding='utf-8').read()
    match = re.search(rf'const float {name}\[21\] = \{{([^}}]+)\}};', source)
    if not match:
        raise RuntimeError(f'cannot find generated coefficients: {name}')
    return np.fromstring(match.group(1), sep=',')

# 使用当前生成器标作 LEFT 的关节组拟合系数及其解析雅可比；实体侧别待验证。
cl = load_coeff('model_kin_l_left')
ct = load_coeff('model_kin_theta_left')
def poly2d_jac(c, a, b):
    a2=a*a; a3=a2*a; a4=a3*a; b2=b*b; b3=b2*b; b4=b3*b
    da = (c[1]+2*c[3]*a+c[4]*b+3*c[6]*a2+2*c[7]*a*b+c[8]*b2
          +4*c[10]*a3+3*c[11]*a2*b+2*c[12]*a*b2+c[13]*b3
          +5*c[15]*a4+4*c[16]*a3*b+3*c[17]*a2*b2+2*c[18]*a*b3+c[19]*b4)
    db = (c[2]+c[4]*a+2*c[5]*b+c[7]*a2+2*c[8]*a*b+3*c[9]*b2
          +c[11]*a3+2*c[12]*a2*b+3*c[13]*a*b2+4*c[14]*b3
          +c[16]*a4+2*c[17]*a3*b+3*c[18]*a2*b2+4*c[19]*a*b3+5*c[20]*b4)
    return da, db

def left_len():
    st = leg_stats(model, data, data.qpos, 'LEFT')
    return st['l'], st['theta']

def simulate(Kp, Ki, Kd, l_ref, t_end=4.0, dt=0.001):
    data.qpos[:] = q0
    data.qvel[:] = 0; data.qacc[:] = 0
    data.qfrc_applied[:] = 0; data.ctrl[:] = 0
    mujoco.mj_forward(model, data)
    I = 0.0; prev = 0.0
    ts, ls = [], []
    for step in range(int(t_end/dt)):
        l, th = left_len()
        a = data.qpos[aq[2]]; b = data.qpos[aq[3]]
        dl_df, dl_dr = poly2d_jac(cl, a, b)
        dth_df, dth_dr = poly2d_jac(ct, a, b)
        err = l_ref - l
        P = Kp*err
        I += Ki*err*dt
        if abs(I) > 40: I = 40*np.sign(I)
        D = Kd*(err-prev)/dt
        F_l = np.clip(P+I+D, -100, 400)
        prev = err
        # tau = J^T * [F_l, 0] -> tau_front=dl_df*F_l, tau_rear=dl_dr*F_l
        data.qfrc_applied[aq[2]] = dl_df*F_l + dth_df*0.0
        data.qfrc_applied[aq[3]] = dl_dr*F_l + dth_dr*0.0
        mujoco.mj_step(model, data)
        ts.append(step*dt); ls.append(l)
    return np.array(ts), np.array(ls)

if __name__ == '__main__':
    data.qpos[:] = q0; mujoco.mj_forward(model, data)
    l0, t0 = left_len()
    print('初始 l=%.4f m theta=%.2f°' % (l0, math.degrees(t0)))
    for Kp, Ki, Kd in [(400,20,0),(600,50,0),(800,100,0),(1000,100,10),(1500,150,20),(2000,200,30)]:
        ts, ls = simulate(Kp, Ki, Kd, 0.25)
        final = ls[-1]
        over = max(ls.max()-0.25, 0)
        settle = np.where(np.abs(ls-0.25)<0.002)[0]
        st = ts[settle[0]] if len(settle) else -1
        print('Kp=%4d Ki=%3d Kd=%3d -> final=%.4f over=%.4f settle(2mm)=%.2fs'
              % (Kp,Ki,Kd,final,over,st))
