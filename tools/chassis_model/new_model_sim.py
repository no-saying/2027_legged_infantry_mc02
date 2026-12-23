#!/usr/bin/env python3
"""Standing/gimbal demo on the luntui v0.1 CAD model with current firmware C code.

Chassis: actual FsmCore + child FSMs + leg-length controller + balance/LQR +
output map on host, adapted to the new model's virtual leg geometry/Jacobian.
Gimbal : actual gimbal_control.c LQR/feedforward controller on host.
"""
import ctypes as ct
import itertools
import os
import re
import sys
import time
import math
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import mujoco
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))

from fsm_host import FirmwareFsm, MODES
from output_host import FirmwareOutput, Pair, Quad
from gimbal_host import GimbalHost

NEW_MODEL = Path(os.environ.get(
    'NEW_MODEL_XML',
    str(REPO / 'tools/chassis_model/assets/model/mjcf/urdf总装_mujoco.xml')))
NEW_MESH_DIR = NEW_MODEL.parent.parent / 'meshes'
DT = 0.001
# Physics substep strictly below 0.1 ms so high-frequency (0.5/1/2/3 Hz)
# motion response is not limited by integration timestep.
PHYSICS_DT = float(os.environ.get('NEW_PHYSICS_DT', '0.00005'))
SUBSTEPS = max(1, int(round(DT / PHYSICS_DT)))
# Low-speed-only wheel damping: suppresses the ~12.9 Hz standing leg/force
# limit cycle while leaving gyro/step high wheel-speed torque untouched.
WHEEL_LOW_DAMP_B = float(os.environ.get('NEW_WHEEL_LOW_DAMP_B', '0.4'))
WHEEL_LOW_DAMP_WLO = float(os.environ.get('NEW_WHEEL_LOW_DAMP_WLO', '0.5'))
WHEEL_LOW_DAMP_WHI = float(os.environ.get('NEW_WHEEL_LOW_DAMP_WHI', '1.5'))
WHEEL_LOW_DAMP_TMAX = float(os.environ.get('NEW_WHEEL_LOW_DAMP_TMAX', '0.25'))
WHEEL_LOW_DAMP_ENABLE = os.environ.get('NEW_WHEEL_LOW_DAMP', '1') != '0'
RIDE_LENGTH = 0.20

# Firmware old-model kinematic polynomial (used only to express virtual (l,theta)
# in the coordinate system expected by the current chassis C code).
def _load_coeffs(name):
    src = (REPO / 'application/chassis/model/model_generated/model_generated.c').read_text(encoding='utf-8')
    m = re.search(rf'const float {name}\[21\] = \{{([^}}]+)\}};', src)
    if not m:
        raise RuntimeError(f'missing coeffs {name}')
    return np.fromstring(m.group(1), sep=',')

KLR = _load_coeffs('model_kin_l_right')
KTR = _load_coeffs('model_kin_theta_right')
KLL = _load_coeffs('model_kin_l_left')
KTL = _load_coeffs('model_kin_theta_left')

def p2(c, a, b):
    """Value + derivatives of the firmware 2-variable polynomial."""
    a2 = a*a; a3 = a2*a; a4 = a3*a; a5 = a4*a
    b2 = b*b; b3 = b2*b; b4 = b3*b; b5 = b4*b
    v = (c[0] + c[1]*a + c[2]*b + c[3]*a2 + c[4]*a*b + c[5]*b2
         + c[6]*a3 + c[7]*a2*b + c[8]*a*b2 + c[9]*b3
         + c[10]*a4 + c[11]*a3*b + c[12]*a2*b2 + c[13]*a*b3 + c[14]*b4
         + c[15]*a5 + c[16]*a4*b + c[17]*a3*b2 + c[18]*a2*b3 + c[19]*a*b4 + c[20]*b5)
    da = (c[1] + 2*c[3]*a + c[4]*b + 3*c[6]*a2 + 2*c[7]*a*b + c[8]*b2
          + 4*c[10]*a3 + 3*c[11]*a2*b + 2*c[12]*a*b2 + c[13]*b3
          + 5*c[15]*a4 + 4*c[16]*a3*b + 3*c[17]*a2*b2 + 2*c[18]*a*b3 + c[19]*b4)
    db = (c[2] + c[4]*a + 2*c[5]*b + c[7]*a2 + 2*c[8]*a*b + 3*c[9]*b2
          + c[11]*a3 + 2*c[12]*a2*b + 3*c[13]*a*b2 + 4*c[14]*b3
          + c[16]*a4 + 2*c[17]*a3*b + 3*c[18]*a2*b2 + 4*c[19]*a*b3 + 5*c[20]*b4)
    return v, da, db

# Gas spring table (same data as firmware gas_spring.c)
def _load_gas_table():
    src = (REPO / 'application/chassis/balance_task/gas_spring/gas_spring.c').read_text(encoding='utf-8')
    def arr(name):
        m = re.search(rf'{name}\[\]\s*=\s*\{{([^}}]+)\}};', src, re.S)
        return np.array([float(t.strip().rstrip('f')) for t in m.group(1).split(',') if t.strip()])
    lens, forces = arr('gs_len_m'), arr('gs_force_l_n')
    order = np.argsort(lens)
    return lens[order], forces[order]

GAS_LEN, GAS_FORCE = _load_gas_table()
def gas_force_for_length(l):
    return float(np.interp(l, GAS_LEN, GAS_FORCE))

# Old-model active joints at l=0.20, theta=0 (used as IK Newtone seed)
OLD_SEED_R = np.array([5.854946369852505, 1.8575948328151421])
OLD_SEED_L = np.array([-0.42825717922041534, 1.8129433393357148])

def inv_old_kinematics(side, length, swing, seed):
    cl, ct_ = (KLR, KTR) if side == 'R' else (KLL, KTL)
    v = np.array(seed, dtype=float)
    for _ in range(6):
        lv, la, lb = p2(cl, v[0], v[1])
        tv, ta, tb = p2(ct_, v[0], v[1])
        f = np.array([lv - length, tv - swing])
        J = np.array([[la, lb], [ta, tb]])
        try:
            dv = np.linalg.solve(J, f)
        except np.linalg.LinAlgError:
            dv = np.linalg.lstsq(J, f, rcond=None)[0]
        v -= dv
        if np.linalg.norm(dv) < 1e-10:
            break
    lv = p2(cl, v[0], v[1])[0]
    tv = p2(ct_, v[0], v[1])[0]
    if abs(lv - length) > 3e-4 or abs(tv - swing) > 3e-3:
        r = least_squares(lambda z: np.array([p2(cl, z[0], z[1])[0] - length,
                                              p2(ct_, z[0], z[1])[0] - swing]),
                          v, xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=100)
        v = r.x
    return v



# ---- controller-compatible orientation / side / inertial mapping ----
# The new luntui CAD assembly is exported 180 deg yawed and with its left/right
# body names opposite the validated controller model (gimbal faces +Y only
# after rotating; chassis mesh/front faces -Y otherwise).  Rotate the rigid
# geometry 180 deg about base Z, swap L/R names, then map the validated old
# model's mass/inertia/CoM, gimbal lumping, joint friction and contact
# envelope onto the new closed chain.  Geometry/meshes stay the new CAD model.
_COMPAT_BASE_MASS = 16.2047989918
_COMPAT_BASE_POS = '0.0019581 0.012798 -0.011626'
_COMPAT_BASE_INERTIA = ('0.032925 0.022341 0.039573 '
                        '6.89519e-06 -1.59777e-09 2.97498e-06')
_COMPAT_LEG_INERTIAL = {
 'thigh_R': ('0.135018688', '0.000423283066 0.000766397218 0.000348309608 -5.80928419e-07 -0.000326363628 -8.79319819e-07', '-0.0645558424 0.00820705042 -0.0729782014'),
 'shin_R': ('0.339994991', '0.00194992809 0.00290655945 0.000975332607 -1.33555947e-06 0.00126638378 1.13275247e-06', '0.0579407233 0.00192055212 -0.0619668937'),
 'wheel_R': ('0.736239631', '0.00100346128 0.00190436634 0.00100346128 -6.78969206e-09 5.22074933e-14 -6.92726562e-09', '-2.60386816e-05 0.00451139188 -5.07643951e-05'),
 'rocker_R1': ('0.0672447392', '5.19077074e-05 0.000106920952 5.59861363e-05 -2.32612822e-07 -4.10418212e-05 -2.21361343e-07', '-0.0257419835 -0.00589587564 -0.0244947008'),
 'coupler_R1': ('0.0391459505', '1.62967698e-05 3.15042475e-05 1.98774722e-05 -2.30010433e-11 -1.43694672e-05 -1.52637163e-11', '-0.0667980846 0.0228115156 -0.0724791368'),
 'rocker_R2': ('0.0802586132', '0.000210648802 0.000240585053 3.49309338e-05 1.01296174e-06 6.63817828e-05 -3.07073811e-06', '0.00715162538 0.00910172387 -0.00401839059'),
 'coupler_R2': ('0.0496980714', '7.99825782e-05 0.00013725769 5.79208829e-05 -1.31244393e-10 -6.47743496e-05 -1.6915596e-10', '-0.0471136764 0.0259999923 -0.0539345391'),
 'thigh_L': ('0.135018688', '0.000423293822 0.000766397215 0.000348298854 -5.82037879e-07 -0.000326362389 -8.80254507e-07', '-0.0645547041 0.0182668544 -0.0729792755'),
 'shin_L': ('0.339994631', '0.00194986395 0.00290655187 0.000975352204 1.33341653e-06 0.00126637923 -1.13043216e-06', '0.0579415051 -0.00192152335 -0.061969531'),
 'wheel_L': ('0.736239631', '0.00100346128 0.00190436634 0.00100346128 -3.15912133e-09 -3.45514637e-15 9.85299489e-10', '-2.34020483e-05 -0.00451211641 -5.20826769e-05'),
 'rocker_L1': ('0.0672447392', '5.55753891e-05 0.000106920956 5.23184513e-05 2.22153214e-07 -4.10601718e-05 2.31195349e-07', '-0.0246232201 0.00589569538 -0.025619121'),
 'coupler_L1  ': ('0.0391459505', '1.79802515e-05 3.15042475e-05 1.81939904e-05 -7.07595344e-11 -1.44801769e-05 -7.13235364e-11', '-0.0655219487 -0.0228118886 -0.0738368411'),
 'rocker_L2': ('0.0802586132', '0.000210643755 0.000240585055 3.49359788e-05 -1.01309492e-06 6.63884627e-05 3.07061253e-06', '0.00715178138 -0.00910202349 -0.00401918921'),
 'coupler_L2 ': ('0.0496980714', '7.99862303e-05 0.00013725769 5.79172308e-05 -3.09029673e-10 -6.47737276e-05 -3.62382652e-10', '-0.0471125569 -0.0260006071 -0.0539387536'),
}

def _qm4(a, b):
    aw, ax, ay, az = a; bw, bx, by, bz = b
    return [aw*bw-ax*bx-ay*by-az*bz, aw*bx+ax*bw+ay*bz-az*by,
            aw*by-ax*bz+ay*bw+az*bx, aw*bz+ax*by-ay*bx+az*bw]

def _apply_luntui_compat(root):
    qR = [0.0, 0.0, 0.0, 1.0]  # 180 deg yaw
    def rotq(s):
        if not s: return '0 0 0 1'
        q = [float(x) for x in s.split()]
        r = _qm4(qR, q)
        return ' '.join(f'{x:.12g}' for x in r)
    def rotp(s):
        if not s: return s
        p = [float(x) for x in s.split()]
        return f'{-p[0]:.12g} {-p[1]:.12g} {p[2]:.12g}'
    base = next(b for b in root.iter('body') if b.get('name') == 'base_link')
    for g in base.findall('geom'):
        if g.get('pos') is not None: g.set('pos', rotp(g.get('pos')))
        g.set('quat', rotq(g.get('quat')) if g.get('quat') else '0 0 0 1')
    bi = base.find('inertial')
    if bi is not None:
        if bi.get('pos'): bi.set('pos', rotp(bi.get('pos')))
        if bi.get('quat'): bi.set('quat', rotq(bi.get('quat')))
    for c in base.findall('body'):
        if c.get('pos') is not None: c.set('pos', rotp(c.get('pos')))
        c.set('quat', rotq(c.get('quat')) if c.get('quat') else '0 0 0 1')
    body_map = {
     'thigh_L':'thigh_R','thigh_R':'thigh_L','shin_L':'shin_R','shin_R':'shin_L',
     'wheel_L':'wheel_R','wheel_R':'wheel_L','rocker_L1':'rocker_R1','rocker_R1':'rocker_L1',
     'rocker_L2':'rocker_R2','rocker_R2':'rocker_L2','coupler_L1  ':'coupler_R1',
     'coupler_R1':'coupler_L1  ','coupler_L2 ':'coupler_R2','coupler_R2':'coupler_L2 '}
    joint_map = {
     'thigh_L':'thigh_R','thigh_R':'thigh_L','knee_L':'knee_R','knee_R':'knee_L',
     'wheel_L':'wheel_R','wheel_R':'wheel_L','rocker_L1_joint':'rocker_R1_joint ',
     'rocker_R1_joint ':'rocker_L1_joint','coupler_L1_join':'coupler_R1_joint',
     'coupler_R1_joint':'coupler_L1_join','rocker_L2_joint':'rocker_R2_joint',
     'rocker_R2_joint':'rocker_L2_joint','coupler_L2_joint':'coupler_R2_joint',
     'coupler_R2_joint':'coupler_L2_joint'}
    act_map = {'thigh_L_motor':'thigh_R_motor','thigh_R_motor':'thigh_L_motor',
     'rocker_L1_joint_motor':'rocker_R1_joint_motor','rocker_R1_joint_motor':'rocker_L1_joint_motor',
     'wheel_L_motor':'wheel_R_motor','wheel_R_motor':'wheel_L_motor'}
    eq_map = {'coupler_L1_to_rocker_L2':'coupler_R1_to_rocker_R2',
     'coupler_R1_to_rocker_R2':'coupler_L1_to_rocker_L2',
     'coupler_L2_to_shin_L':'coupler_R2_to_shin_R',
     'coupler_R2_to_shin_R':'coupler_L2_to_shin_L'}
    for b in root.iter('body'):
        n = b.get('name')
        if n in body_map: b.set('name', body_map[n])
    for j in root.iter('joint'):
        n = j.get('name')
        if n in joint_map: j.set('name', joint_map[n])
    for a in root.iter('motor'):
        n = a.get('name'); jn = a.get('joint')
        if n in act_map: a.set('name', act_map[n])
        if jn in joint_map: a.set('joint', joint_map[jn])
    for e in root.iter('connect'):
        n = e.get('name'); b1 = e.get('body1'); b2 = e.get('body2')
        if n in eq_map: e.set('name', eq_map[n])
        if b1 in body_map: e.set('body1', body_map[b1])
        if b2 in body_map: e.set('body2', body_map[b2])
    for ex in root.iter('exclude'):
        for k in ('body1','body2'):
            n = ex.get(k)
            if n in body_map: ex.set(k, body_map[n])
    base = next(b for b in root.iter('body') if b.get('name') == 'base_link')
    bi = base.find('inertial')
    bi.set('mass', f'{_COMPAT_BASE_MASS:.12g}')
    bi.set('pos', _COMPAT_BASE_POS)
    bi.set('fullinertia', _COMPAT_BASE_INERTIA)
    for name in ('yuntai_link','qiangguan_link','zhudongyaobi_link','congdongyaobi_link'):
        b = next(x for x in root.iter('body') if x.get('name') == name)
        i = b.find('inertial')
        if i is not None: i.set('mass', '0.000001')
    for name, (m, inert, pos) in _COMPAT_LEG_INERTIAL.items():
        b = next((x for x in root.iter('body') if x.get('name') == name), None)
        if b is None:
            b = next(x for x in root.iter('body') if (x.get('name') or '').strip() == name.strip())
        i = b.find('inertial')
        i.set('mass', m); i.set('fullinertia', inert); i.set('pos', pos)
    fr = {'thigh_L':(1.454,0.0),'thigh_R':(0.677,1.406),
          'rocker_L1_joint':(1.623,0.848),'rocker_R1_joint':(0.0,2.431)}
    for j in root.iter('joint'):
        n = j.get('name'); key = n.strip() if n else None
        if key in fr:
            cf, bf = fr[key]; j.set('frictionloss', f'{cf:.6f}'); j.set('damping', f'{bf:.6f}')
        if n == 'yuntai_joint': j.set('armature', '0.0239')
        if n == 'qiangguan_joint': j.set('armature', '0.0224')
    gnames = {'yuntai_link','qiangguan_link','zhudongyaobi_link','congdongyaobi_link'}
    def walk(elem, cur):
        if elem.tag == 'body': cur = elem.get('name')
        if elem.tag == 'geom' and cur in gnames:
            elem.set('contype','0'); elem.set('conaffinity','0')
        for c in elem: walk(c, cur)
    walk(root, None)
    ET.SubElement(base, 'geom', {'name':'gimbal_mock','type':'cylinder',
        'size':'0.05 0.09','pos':'0 0 0.171','friction':'1 0.01 0.001',
        'contype':'1','conaffinity':'1','solref':'0.003 1','solimp':'0.95 0.99 0.001'})
    names = {b.get('name') for b in root.iter('body')}
    cont = root.find('contact')
    if cont is None: cont = ET.SubElement(root, 'contact')
    existing = {(e.get('body1'), e.get('body2')) for e in cont}
    for side in ('L','R'):
        cands = [n for n in names if n and n.strip().startswith(
            ('thigh_'+side,'shin_'+side,'wheel_'+side,'rocker_'+side+'1',
             'coupler_'+side+'1','rocker_'+side+'2','coupler_'+side+'2'))]
        for a, b in itertools.combinations(sorted(cands), 2):
            if (a,b) not in existing:
                ET.SubElement(cont, 'exclude', {'body1':a, 'body2':b})


def _make_xml(floor_z, path, free_base=False, step_up_height=0.0,
              step_up_front_y=0.55, step_up_depth=0.8, step_up_half_x=0.6,
              platform_height=0.0, platform_front_y=0.4,
              platform_half_x=0.6, platform_half_y=0.8,
              bump_height=0.0, bump_width=0.15,
              bump_front_y=0.65, bump_half_x=0.6):
    tree = ET.parse(NEW_MODEL)
    root = tree.getroot()
    if os.environ.get('NEW_MODEL_COMPAT', '1') != '0':
        _apply_luntui_compat(root)
    opt = root.find('option')
    opt.set('timestep', f'{PHYSICS_DT:.8g}')
    opt.set('gravity', '0 0 -9.81')
    opt.set('integrator', 'implicitfast')
    comp = root.find('compiler')
    comp.set('meshdir', str(NEW_MESH_DIR))
    comp.set('balanceinertia', 'false')
    base = next(b for b in root.iter('body') if b.get('name') == 'base_link')
    if free_base:
        base.insert(0, ET.Element('freejoint', {'name': 'base_free'}))
    else:
        inserted = [
            {'name': 'base_y', 'type': 'slide', 'axis': '0 1 0', 'limited': 'false'},
            {'name': 'base_z', 'type': 'slide', 'axis': '0 0 1', 'limited': 'false'},
            {'name': 'base_pitch', 'type': 'hinge', 'axis': '1 0 0', 'limited': 'false'},
            {'name': 'base_yaw', 'type': 'hinge', 'axis': '0 0 1', 'limited': 'false'},
        ]
        for i, attrs in enumerate(inserted):
            base.insert(i, ET.Element('joint', attrs))
    # Wheel mesh hull -> centered tire cylinder. New wheel axis is local Y.
    wheel_yoff = {'wheel_L': 0.01315, 'wheel_R': -0.01315}
    for name, yoff in wheel_yoff.items():
        body = next(b for b in root.iter('body') if b.get('name') == name)
        for g in body.findall('geom'):
            g.set('contype', '0')
            g.set('conaffinity', '0')
        ET.SubElement(body, 'geom', {
            'type': 'cylinder', 'size': '0.0735 0.01425',
            'pos': f'0 {yoff:.5f} 0',
            'quat': '0.7071067811865476 0.7071067811865476 0 0',
            'contype': '1', 'conaffinity': '1',
            'friction': '0.7 0.01 0.001', 'priority': '1',
            'solref': '0.003 1', 'solimp': '0.95 0.99 0.001'})
    wb = root.find('worldbody')
    ET.SubElement(wb, 'geom', {
        'name': 'floor', 'type': 'plane', 'size': '10 10 0.1',
        'pos': f'0 0 {floor_z:.6f}', 'friction': '1 0.01 0.001',
        'contype': '1', 'conaffinity': '1',
        'solref': '0.003 1', 'solimp': '0.95 0.99 0.001'})
    if step_up_height > 0.0:
        half_h = 0.5 * step_up_height
        cy = step_up_front_y + 0.5 * step_up_depth
        ET.SubElement(wb, 'geom', {
            'name': 'step_up', 'type': 'box',
            'size': f'{step_up_half_x:.6f} {0.5*step_up_depth:.6f} {half_h:.6f}',
            'pos': f'0 {cy:.6f} {floor_z + half_h:.6f}',
            'friction': '1 0.01 0.001', 'contype': '1', 'conaffinity': '1',
            'solref': '0.003 1', 'solimp': '0.95 0.99 0.001',
            'rgba': '0.45 0.5 0.55 0.8'})
    if platform_height > 0.0:
        half_h = 0.5 * platform_height
        cy = platform_front_y - platform_half_y
        ET.SubElement(wb, 'geom', {
            'name': 'platform', 'type': 'box',
            'size': f'{platform_half_x:.6f} {platform_half_y:.6f} {half_h:.6f}',
            'pos': f'0 {cy:.6f} {floor_z + half_h:.6f}',
            'friction': '1 0.01 0.001', 'contype': '1', 'conaffinity': '1',
            'solref': '0.003 1', 'solimp': '0.95 0.99 0.001',
            'rgba': '0.62 0.70 0.82 1'})
        # bright strip along the drop edge so the 20 cm step is obvious
        ET.SubElement(wb, 'geom', {
            'name': 'platform_edge_strip', 'type': 'box',
            'size': f'{platform_half_x:.6f} 0.015 0.004',
            'pos': f'0 {platform_front_y - 0.015:.6f} {floor_z + platform_height + 0.004:.6f}',
            'contype': '0', 'conaffinity': '0',
            'rgba': '1.0 0.55 0.10 1'})
    if bump_height > 0.0:
        # 5 cm high x 15 cm wide ramp bump (two sloped boxes).
        import math as _m
        y0 = bump_front_y; y2 = bump_front_y + bump_width
        th = _m.atan2(bump_height, 0.5 * bump_width)
        L = _m.hypot(bump_height, 0.5 * bump_width)
        thick = 0.002
        cy_up = y0 + 0.25 * bump_width + _m.sin(th) * thick
        cz_up = floor_z + 0.5 * bump_height - _m.cos(th) * thick
        cy_dn = y0 + 0.75 * bump_width - _m.sin(th) * thick
        cz_dn = floor_z + 0.5 * bump_height - _m.cos(th) * thick
        q_up = (_m.cos(0.5*th), _m.sin(0.5*th), 0.0, 0.0)
        q_dn = (_m.cos(0.5*th), -_m.sin(0.5*th), 0.0, 0.0)
        for nm_, cy, cz, q in (('bump_up', cy_up, cz_up, q_up),
                               ('bump_dn', cy_dn, cz_dn, q_dn)):
            ET.SubElement(wb, 'geom', {
                'name': nm_, 'type': 'box',
                'size': f'{bump_half_x:.6f} {0.5*L:.6f} {thick:.6f}',
                'pos': f'0 {cy:.6f} {cz:.6f}',
                'quat': ' '.join(f'{v:.12g}' for v in q),
                'friction': '1 0.01 0.001', 'contype': '1', 'conaffinity': '1',
                'solref': '0.003 1', 'solimp': '0.95 0.99 0.001',
                'rgba': '0.95 0.62 0.12 1'})
    ET.indent(tree, space='  ')
    tree.write(path, encoding='utf-8', xml_declaration=True)


def _jid(m, n):
    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
    if j < 0: raise KeyError(n)
    return j
def _jq(m, n): return m.jnt_qposadr[_jid(m, n)]
def _jd(m, n): return m.jnt_dofadr[_jid(m, n)]
def _bid(m, n):
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
    if b < 0: raise KeyError(n)
    return b
def _aid(m, n): return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)


def solve_stand_leg(m, side, length):
    if side == 'L':
        names = ['thigh_L', 'knee_L', 'rocker_L1_joint', 'coupler_L1_join',
                 'rocker_L2_joint', 'coupler_L2_joint']
        eqnames = ['coupler_L1_to_rocker_L2', 'coupler_L2_to_shin_L']
    else:
        names = ['thigh_R', 'knee_R', 'rocker_R1_joint ', 'coupler_R1_joint',
                 'rocker_R2_joint', 'coupler_R2_joint']
        eqnames = ['coupler_R1_to_rocker_R2', 'coupler_R2_to_shin_R']
    eqids = [i for i in range(m.neq) if
             mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_EQUALITY, i) in eqnames]
    qa = [_jq(m, n) for n in names]
    d = mujoco.MjData(m)
    q = np.zeros(m.nq)
    def res(v):
        q[:] = 0; q[qa] = v; d.qpos[:] = q; mujoco.mj_kinematics(m, d)
        out = []
        for i in eqids:
            b1, b2 = m.eq_obj1id[i], m.eq_obj2id[i]
            p1 = d.xpos[b1] + d.xmat[b1].reshape(3, 3) @ m.eq_data[i][:3]
            p2_ = d.xpos[b2] + d.xmat[b2].reshape(3, 3) @ m.eq_data[i][3:6]
            out.extend(p1 - p2_)
        hip = d.xanchor[_jid(m, 'thigh_' + side)]
        wheel = d.xanchor[_jid(m, 'wheel_' + side)]
        delta = wheel - hip
        out.extend([delta[1], delta[2] + length])
        return np.array(out)
    r = least_squares(res, np.zeros(6), xtol=1e-13, ftol=1e-13, gtol=1e-13,
                      max_nfev=500)
    if np.max(np.abs(res(r.x))) > 1e-8:
        raise RuntimeError(f'stand IK failed {side}')
    return dict(zip(names, r.x))


def _low_speed_wheel_damp_torque(omega):
    if not WHEEL_LOW_DAMP_ENABLE or not np.isfinite(omega):
        return 0.0
    a = abs(float(omega))
    if a <= 1.0e-9 or a >= WHEEL_LOW_DAMP_WHI:
        return 0.0
    mag = min(WHEEL_LOW_DAMP_B * a, WHEEL_LOW_DAMP_TMAX)
    if a > WHEEL_LOW_DAMP_WLO:
        s = (WHEEL_LOW_DAMP_WHI - a) / (WHEEL_LOW_DAMP_WHI - WHEEL_LOW_DAMP_WLO)
        if s < 0.0: s = 0.0
        mag *= s
    return -math.copysign(mag, omega)


def _inject_payload_xml(path, mass, pos):
    """Add a point load fixed to base_link (pos in base frame, metres)."""
    if mass <= 0.0:
        return
    tree = ET.parse(path)
    root = tree.getroot()
    base = next(b for b in root.iter('body') if b.get('name') == 'base_link')
    if any(b.get('name') == 'payload' for b in base.findall('body')):
        return
    pb = ET.SubElement(base, 'body', {
        'name': 'payload',
        'pos': f'{float(pos[0]):.9f} {float(pos[1]):.9f} {float(pos[2]):.9f}'})
    ET.SubElement(pb, 'inertial', {
        'mass': f'{float(mass):.9f}',
        'diaginertia': '0.001 0.001 0.001',
        'pos': '0 0 0'})
    ET.indent(tree, space='  ')
    tree.write(path, encoding='utf-8', xml_declaration=True)


class NewModelScene:
    def __init__(self, ride_length=RIDE_LENGTH, free_base=False,
                 step_up_height=0.0, step_up_front_y=0.55,
                 step_up_depth=0.8, step_up_half_x=0.6,
                 platform_height=0.0, platform_front_y=0.4,
                 platform_half_x=0.6, platform_half_y=0.8,
                 bump_height=0.0, bump_width=0.15,
                 bump_front_y=0.65, bump_half_x=0.6,
                 fsm_mode='mature', pose_roll=0.0, pose_pitch=0.0,
                 pose_yaw=0.0, contact_debounce=False, settle_ticks=0,
                 payload_mass=0.0, payload_pos=(0.0, 0.0, 0.0)):
        self.xml_path = '/tmp/luntui_new_scene.xml'
        self.ride_length = ride_length
        self.payload_mass = float(payload_mass)
        self.payload_pos = tuple(float(v) for v in payload_pos)
        self.platform_height = float(platform_height)
        self.free_base = free_base
        self.contact_debounce = bool(contact_debounce)
        self._make_probe()
        m0 = mujoco.MjModel.from_xml_path('/tmp/luntui_new_scene_probe.xml')
        d0 = mujoco.MjData(m0)
        self.stand = solve_stand_leg(m0, 'L', ride_length)
        self.stand.update(solve_stand_leg(m0, 'R', ride_length))
        q = np.zeros(m0.nq)
        for n, v in self.stand.items():
            q[_jq(m0, n)] = v
        d0.qpos[:] = q
        mujoco.mj_kinematics(m0, d0)
        wheel_g = []
        for name in ('wheel_L', 'wheel_R'):
            b = _bid(m0, name)
            wheel_g.append(next(i for i in range(m0.ngeom)
                                if m0.geom_bodyid[i] == b and
                                m0.geom_type[i] == mujoco.mjtGeom.mjGEOM_CYLINDER))
        bottoms = []
        for g in wheel_g:
            R = d0.geom_xmat[g].reshape(3, 3)
            r, h = m0.geom_size[g, :2]
            bottoms.append(d0.geom_xpos[g, 2] - r * math.sqrt(max(0, 1 - R[2, 2]**2))
                           - h * abs(R[2, 2]))
        self.floor = min(bottoms) + 0.0005
        self._make_probe(self.floor, free_base, step_up_height, step_up_front_y,
                         step_up_depth, step_up_half_x, self.xml_path,
                         platform_height, platform_front_y,
                         platform_half_x, platform_half_y,
                         bump_height, bump_width, bump_front_y, bump_half_x)
        self.m = mujoco.MjModel.from_xml_path(self.xml_path)
        self.d = mujoco.MjData(self.m)
        if self.m.opt.timestep != PHYSICS_DT:
            self.m.opt.timestep = PHYSICS_DT
        self.base = _bid(self.m, 'base_link')
        self.qiangguan = _bid(self.m, 'qiangguan_link')
        self.floor_gid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
        self.world_geoms = {g for g in range(self.m.ngeom)
                            if self.m.geom_bodyid[g] == 0}
        self.wheel_g = [next(i for i in range(self.m.ngeom)
                             if self.m.geom_bodyid[i] == _bid(self.m, n) and
                             self.m.geom_type[i] == mujoco.mjtGeom.mjGEOM_CYLINDER)
                        for n in ('wheel_L', 'wheel_R')]
        self.act = {n: _aid(self.m, n) for n in (
            'thigh_L_motor', 'rocker_L1_joint_motor', 'thigh_R_motor',
            'rocker_R1_joint_motor', 'wheel_L_motor', 'wheel_R_motor',
            'yuntai_joint_motor', 'qiangguan_joint_motor')}
        q = np.zeros(self.m.nq)
        for n, v in self.stand.items():
            q[_jq(self.m, n)] = v
        if free_base:
            from scipy.spatial.transform import Rotation
            fj = _jid(self.m, 'base_free')
            qadr = self.m.jnt_qposadr[fj]
            rot = (Rotation.from_rotvec([0., 0., pose_yaw]) *
                   Rotation.from_rotvec([pose_pitch, 0., 0.]) *
                   Rotation.from_rotvec([0., pose_roll, 0.]))
            quat = rot.as_quat()[[3, 0, 1, 2]]
            q[qadr:qadr+7] = [0.0, 0.0, 0.0, *quat]
            self.d.qpos[:] = q
            mujoco.mj_kinematics(self.m, self.d)
            bottoms = []
            for g in range(self.m.ngeom):
                if self.m.geom_contype[g] == 0 or self.m.geom_bodyid[g] == 0:
                    continue
                Rg = self.d.geom_xmat[g].reshape(3, 3)
                if self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                    mid = self.m.geom_dataid[g]
                    a, n = self.m.mesh_vertadr[mid], self.m.mesh_vertnum[mid]
                    pts = self.m.mesh_vert[a:a+n] @ Rg.T + self.d.geom_xpos[g]
                    bottoms.append(float(pts[:, 2].min()))
                elif self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
                    r, hh = self.m.geom_size[g, :2]
                    bottoms.append(float(self.d.geom_xpos[g, 2]
                        - r * math.sqrt(max(0., 1. - Rg[2, 2]**2))
                        - hh * abs(Rg[2, 2])))
            q[qadr+2] += self.floor + 0.0005 - min(bottoms) + self.platform_height
            self.d.qpos[:] = q
        else:
            self.d.qpos[:] = q
            if self.platform_height > 0.0:
                try:
                    bz = self.m.jnt_qposadr[_jid(self.m, 'base_z')]
                    self.d.qpos[bz] += self.platform_height
                except Exception:
                    pass
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)
        # old-firmware coordinate seeds
        self.seed_R = OLD_SEED_R.copy()
        self.seed_L = OLD_SEED_L.copy()
        self.fsm = FirmwareFsm(fsm_mode, fall_seq=True)
        self.fsm.set_auto_step(True)
        self.fsm.set_cross_bank_detect(True)
        if fsm_mode == 'recovery':
            self.fsm.use_fault_detect()
        self.output = FirmwareOutput()
        self.gimbal = GimbalHost()
        self.gz0, self.gp0 = self._gimbal_raw_angles()
        self.prev_gangles = None
        self.prev_legs = None
        self._swing_cont = {}
        self._recovery_gimbal_lock = None
        self.s = 0.0
        self.sim_t = 0.0
        self.gimbal_tgt = (0.0, 0.0)
        self.gimbal_meas = (0.0, 0.0)
        self.gimbal_tau = (0.0, 0.0)
        self.last_res = None
        self.last_st = None
        self.last_cmd = None
        self.last_support = [0.0, 0.0]
        self._last_tau_active = np.zeros(4)
        self._gdeb = [True, True]
        self._goff = [0.0, 0.0]
        self._gcon = [0.0, 0.0]
        self._peak = [0.0, 0.0]
        # Align the CAD gimbal's initial yaw-joint zero so its pitch axis is
        # left-right and its head faces -Y (yaw = ±180 deg relative robot +Y).
        jy = _jid(self.m, 'yuntai_joint') if self.m.njnt else -1
        try:
            qa = self.m.jnt_qposadr[jy]
            self.d.qpos[qa] = -0.20248
            mujoco.mj_forward(self.m, self.d)
        except Exception:
            pass
        Rb = self.d.xmat[self.base].reshape(3, 3)
        self.forward_heading0 = float(np.arctan2(Rb[1, 1], Rb[0, 1]))
        self.gz0, self.gp0 = self._gimbal_raw_angles()
        self.prev_gangles = None
        for _ in range(int(settle_ticks)):
            self.step(gimbal_ref=(0.0,)*6)

    def _make_probe(self, floor_z=-10.0, free_base=False, step_up_height=0.0,
                    step_up_front_y=0.55, step_up_depth=0.8, step_up_half_x=0.6,
                    path='/tmp/luntui_new_scene_probe.xml',
                    platform_height=0.0, platform_front_y=0.4,
                    platform_half_x=0.6, platform_half_y=0.8,
                    bump_height=0.0, bump_width=0.15,
                    bump_front_y=0.65, bump_half_x=0.6):
        _make_xml(floor_z, path, free_base=free_base,
                  step_up_height=step_up_height,
                  step_up_front_y=step_up_front_y,
                  step_up_depth=step_up_depth,
                  step_up_half_x=step_up_half_x,
                  platform_height=platform_height,
                  platform_front_y=platform_front_y,
                  platform_half_x=platform_half_x,
                  platform_half_y=platform_half_y,
                  bump_height=bump_height, bump_width=bump_width,
                  bump_front_y=bump_front_y, bump_half_x=bump_half_x)
        if getattr(self, 'payload_mass', 0.0) > 0.0:
            _inject_payload_xml(path, self.payload_mass, self.payload_pos)
        return path

    # ---- sensors ----
    def _gimbal_raw_angles(self):
        R = self.d.xmat[self.qiangguan].reshape(3, 3)
        Rb = self.d.xmat[self.base].reshape(3, 3)
        dx = R[:, 0]
        # world heading/elevation of the qiangguan (barrel) local X axis
        heading = math.atan2(dx[1], dx[0])
        elev = math.asin(np.clip(dx[2] / max(np.linalg.norm(dx), 1e-9), -1, 1))
        pitch = -elev
        return heading, pitch

    def _leg_state(self):
        d, m = self.d, self.m
        R = d.xmat[self.base].reshape(3, 3)
        res = {}
        for side in ('L', 'R'):
            hip = d.xanchor[_jid(m, 'thigh_' + side)]
            wheel = d.xanchor[_jid(m, 'wheel_' + side)]
            delta = R.T @ (wheel - hip)
            if side == 'L':
                # same sagittal formula as firmware virtual leg swing
                pass
            l = math.hypot(delta[1], delta[2])
            th = math.atan2(-delta[1], -delta[2])
            res[side] = (l, th)
        return res

    def _leg_jacobian(self, side):
        m, d = self.m, self.d
        if side == 'L':
            act_names = ['thigh_L', 'rocker_L1_joint']
            pas_names = ['knee_L', 'coupler_L1_join', 'rocker_L2_joint', 'coupler_L2_joint']
            eqnames = ['coupler_L1_to_rocker_L2', 'coupler_L2_to_shin_L']
        else:
            act_names = ['thigh_R', 'rocker_R1_joint ']
            pas_names = ['knee_R', 'coupler_R1_joint', 'rocker_R2_joint', 'coupler_R2_joint']
            eqnames = ['coupler_R1_to_rocker_R2', 'coupler_R2_to_shin_R']
        act_dofs = [_jd(m, n) for n in act_names]
        pas_dofs = [_jd(m, n) for n in pas_names]
        eq_ids = [i for i in range(m.neq) if
                  mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_EQUALITY, i) in eqnames]
        Je = d.efc_J.reshape(d.nefc, m.nv)
        rows = []
        for ei in eq_ids:
            rr = np.where((d.efc_type == 0) & (d.efc_id == ei))[0]
            rows.extend(rr.tolist())
        Jc = Je[np.array(rows), :]
        P = -np.linalg.pinv(Jc[:, pas_dofs]) @ Jc[:, act_dofs]
        R = d.xmat[self.base].reshape(3, 3)
        hip = d.xanchor[_jid(m, 'thigh_' + side)]
        wheel = d.xanchor[_jid(m, 'wheel_' + side)]
        jw = np.zeros((3, m.nv)); jh = np.zeros((3, m.nv)); zero = np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jw, zero, wheel, _bid(m, 'wheel_' + side))
        mujoco.mj_jac(m, d, jh, zero, hip, _bid(m, 'thigh_' + side))
        dloc = R.T @ (jw - jh)
        delta = R.T @ (wheel - hip)
        y, z = delta[1], delta[2]
        l = max(math.hypot(y, z), 1e-9)
        lth = np.zeros((2, m.nv))
        for k in range(m.nv):
            dy, dz = dloc[1, k], dloc[2, k]
            lth[0, k] = (y * dy + z * dz) / l
            lth[1, k] = (-y * dz + z * dy) / (l * l)
        B = np.zeros((m.nv, 2))
        B[act_dofs[0], 0] = 1.0
        B[act_dofs[1], 1] = 1.0
        B[pas_dofs, 0] = P[:, 0]
        B[pas_dofs, 1] = P[:, 1]
        return lth @ B

    def step(self, speed=0.0, yaw_rate=0.0, work_mode='depart', enabled=True,
             gimbal_ref=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
             jump=False, step=False, recovery=False, estop=False):
        """gimbal_ref = (yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc) in rad."""
        m, d = self.m, self.d
        dt = DT
        # chassis sensors
        R = d.xmat[self.base].reshape(3, 3)
        pitch_b = math.atan2(R[2, 1], R[2, 2])
        roll = math.atan2(-R[2, 0], R[2, 2])
        yaw = math.atan2(-R[0, 1], R[1, 1])
        local = np.zeros(6)
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_XBODY, self.base, local, 1)
        v = np.zeros(6)
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_XBODY, self.base, v, 0)
        s_d = float(v[3:] @ np.array([-math.sin(yaw), math.cos(yaw), 0.0]))
        phi_d = local[2]
        legs = self._leg_state()
        # The firmware's Recovery TurnOver uses the arithmetic average of the
        # two wrapped leg swings.  If one leg crosses +-pi a millisecond
        # before the other, raw atan2 values land on opposite branches
        # (+178 and -178 deg) and their average collapses to ~0 deg, which
        # commands both legs back toward zero.  Put both legs on the same
        # branch around their circular mean so the average stays continuous
        # like the validated model's synchronous crossing.
        lL, thL = legs['L']
        lR, thR = legs['R']
        dth = math.atan2(math.sin(thR - thL), math.cos(thR - thL))
        avg_th = thL + 0.5 * dth
        avg_th = math.atan2(math.sin(avg_th), math.cos(avg_th))
        legs['L'] = (lL, avg_th - 0.5 * dth)
        legs['R'] = (lR, avg_th + 0.5 * dth)
        if self.prev_legs is None:
            self.prev_legs = {k: (x[0], x[1]) for k, x in legs.items()}
        ldots = {}; thdots = {}
        for side in ('L', 'R'):
            l, th = legs[side]
            pl, pth = self.prev_legs[side]
            ldots[side] = (l - pl) / dt
            thdots[side] = (th - pth) / dt
        self.prev_legs = {k: (x[0], x[1]) for k, x in legs.items()}
        st = {'s': self.s, 's_d': s_d, 'th_b': pitch_b, 'pr': local[0],
              'phi': yaw, 'phi_d': phi_d}
        for side in ('L', 'R'):
            l, th = legs[side]
            st['l' + side] = l; st['th' + side] = th
            st['l' + side + 'd'] = ldots[side]
            st['th' + side + 'd'] = thdots[side]
        # old coordinates for host FSM/OutputMap
        qR = inv_old_kinematics('R', st['lR'], st['thR'], self.seed_R)
        qL = inv_old_kinematics('L', st['lL'], st['thL'], self.seed_L)
        self.seed_R, self.seed_L = qR, qL
        q_old = np.array([qR[0], qR[1], qL[0], qL[1]])
        qd_old = []
        for side, qv in (('R', qR), ('L', qL)):
            cl, ct_ = (KLR, KTR) if side == 'R' else (KLL, KTL)
            lv, la, lb = p2(cl, qv[0], qv[1])
            tv, ta, tb = p2(ct_, qv[0], qv[1])
            J = np.array([[la, lb], [ta, tb]])
            qd_old.extend(np.linalg.solve(J, [ldots[side], thdots[side]]))
        qd_old = np.array(qd_old)
        # world contacts / wheel support
        support = [0.0, 0.0]; ground = [False, False]
        body_support = False
        for c in range(d.ncon):
            con = d.contact[c]
            g1, g2 = con.geom1, con.geom2
            w1, w2 = g1 in self.world_geoms, g2 in self.world_geoms
            if not (w1 or w2):
                continue
            if w1 and w2:
                continue
            wg = g2 if w1 else g1
            if wg in self.wheel_g:
                i = self.wheel_g.index(wg)
                ground[i] = True
                f = np.zeros(6)
                mujoco.mj_contactForce(m, d, c, f)
                support[i] += abs(float(con.frame.reshape(3, 3).T[2] @ f[:3]))
            else:
                body_support = True
        # simple contact debounce mirroring RecoveryScene
        ground_used = tuple(ground)
        flight_flag = False
        if self.contact_debounce:
            static_load = float(m.body_mass.sum()) * 9.81 * 0.5
            low = 0.2 * static_load
            hi = 0.5 * static_load
            ldot = (st['lLd'], st['lRd'])
            llen = (st['lL'], st['lR'])
            for i in range(2):
                if self._gdeb[i]:
                    if support[i] < low:
                        self._goff[i] += dt
                        if self._goff[i] >= 0.020:
                            self._gdeb[i] = False
                            self._goff[i] = 0.0
                            self._gcon[i] = 0.0
                            self._peak[i] = 0.0
                    else:
                        self._goff[i] = 0.0
                else:
                    judge_a = ldot[i] < -0.05
                    judge_b = (llen[i] < 0.34 - 0.03) and (self._peak[i] > 0.10) and (self._peak[i] - ldot[i] > 0.15)
                    judge_c = support[i] > hi
                    self._peak[i] = max(self._peak[i], ldot[i])
                    if judge_a or judge_b or judge_c:
                        self._gcon[i] += dt
                        if self._gcon[i] >= 0.010:
                            self._gdeb[i] = True
                            self._gcon[i] = 0.0
                            self._goff[i] = 0.0
                            self._peak[i] = 0.0
                    else:
                        self._gcon[i] = 0.0
            ground_used = tuple(self._gdeb)
            flight_flag = (not (ground_used[0] and ground_used[1])) and not body_support
        self.last_support = support
        wL = d.qvel[_jd(m, 'wheel_L')]
        wR = d.qvel[_jd(m, 'wheel_R')]
        wheel = [-wL, -wR]
        mujoco.mj_rnePostConstraint(m, d)
        acc = np.zeros(6)
        mujoco.mj_objectAcceleration(m, d, mujoco.mjtObj.mjOBJ_XBODY, self.base, acc, 0)
        specific = R.T @ acc[3:]
        accel_imu = np.array([specific[1], -specific[0], specific[2]])
        gyro = [local[1], -local[0], local[2]]
        # FSM
        self.fsm.observe(st, q_old, qd_old)
        self.fsm.set_body_support(body_support)
        self.fsm.events(ground=ground_used, flight=flight_flag, step=step,
                        recovery=recovery, estop=estop, jump=jump)
        self.fsm.attitude(roll, gyro, accel_imu, wheel)
        grow = R[2]
        self.fsm.up((grow[1], -grow[0], grow[2]))
        self.fsm.lib.HostFsmTiltValid(self.fsm.pointer, 1)
        self.fsm.support(support)
        res = self.fsm.step(speed=speed, yaw_rate=yaw_rate,
                            work_mode=work_mode, enabled=enabled)
        # gas spring virtual axial force (same table as firmware)
        gf = Pair(gas_force_for_length(st['lL']), gas_force_for_length(st['lR']))
        direct_joint_tau = bool(res.joint_tau_valid)
        if direct_joint_tau:
            # Real firmware still routes Recovery/Jump joint torques through
            # OutputMap_ApplyJointTorque: active->motor uses the calibrated
            # coupling matrix A^T, each motor is clamped to +-30 N*m, and the
            # physical motor torques map back through A^-T.  That clamp is
            # not identity-composable with the coupling, so bypassing it (the
            # old direct assignment) changes the apparent active torque.
            active_out, motor_out, wheel_out = (Quad(), Quad(), Pair())
            wheel_in = Pair(float(res.output[0]), float(res.output[1]))
            ret = self.output.lib.HostJointOutputWheel(
                Quad(*q_old), Quad(*qd_old), Quad(*res.joint_tau), wheel_in,
                active_out, motor_out, wheel_out)
            if ret:
                raise RuntimeError(f'HostJointOutputWheel returned {ret}')
            act = np.array(list(active_out), dtype=float)
            wh = np.array(list(wheel_out), dtype=float)
            cmd = {'active': act, 'wheel': wh, 'direct': True,
                   'raw_joint_tau': np.array(list(res.joint_tau), dtype=float),
                   'motor': np.array(list(motor_out), dtype=float)}
        else:
            # Match RecoveryScene/HybridScene's output.apply(): even on the
            # first no-output tick force/output are zeroed by HostFsm, but the
            # gas-spring decoupling map still runs (it gave the initial leg
            # extension kick that Recovery TurnOver depends on).
            cmd = self.output.command(
                q_old, qd_old, res.force, res.output,
                enable=bool(enabled and not res.hard_stop),
                gas_force=gf)
            act = cmd['active']; wh = cmd['wheel']
        # refresh equality Jacobian at current state for torque / spring map
        mujoco.mj_forward(m, d)
        JnL = self._leg_jacobian('L')
        JnR = self._leg_jacobian('R')
        _, la, lb = p2(KLR, q_old[0], q_old[1]); _, ta, tb = p2(KTR, q_old[0], q_old[1])
        JoR = np.array([[la, lb], [ta, tb]])
        _, la, lb = p2(KLL, q_old[2], q_old[3]); _, ta, tb = p2(KTL, q_old[2], q_old[3])
        JoL = np.array([[la, lb], [ta, tb]])
        tauR = JnR.T @ np.linalg.solve(JoR.T, np.array([act[0], act[1]]))
        tauL = JnL.T @ np.linalg.solve(JoL.T, np.array([act[2], act[3]]))
        # OutputMap's old-model active torques are clamped to +-JOINT_TORQUE_MAX
        # (30 N*m).  Mapping the equivalent virtual wrench through the new
        # closed-chain Jacobian can amplify the rocker component; a real new
        # joint motor still cannot exceed the same 30 N*m limit.
        clip_env = os.environ.get('NEW_TORQUE_CLIP', '1')
        if clip_env != '0':
            clip_lim = 30.0 if clip_env == '1' else float(clip_env)
            # New CAD linkage has lower rocker mechanical advantage than the
            # old validated leg (Jn/Jold ~1.3).  During STEP Hook1 retraction
            # old controller asks for full rocker torque; allow the equivalent
            # mapped torque up to 37 N*m only there so the legs can fold; keep
            # the normal 30 N*m motor-space clamp elsewhere.
            if res.mode == 6:
                try:
                    ph = self.fsm.step_debug()[0]
                except Exception:
                    ph = -1
                if ph == 6:
                    clip_lim = max(clip_lim, float(os.environ.get('NEW_STEP_HOOK1_CLIP', '30')))
            tauR = np.clip(tauR, -clip_lim, clip_lim)
            tauL = np.clip(tauL, -clip_lim, clip_lim)
        # gimbal current firmware control
        d.qpos[:] = d.qpos  # no-op; keep data current
        raw_h, raw_p = self._gimbal_raw_angles()
        yaw_g = math.atan2(math.sin(raw_h - self.forward_heading0),
                           math.cos(raw_h - self.forward_heading0))
        pitch_g = raw_p
        if self.prev_gangles is None:
            self.prev_gangles = (yaw_g, pitch_g)
        yd = (yaw_g - self.prev_gangles[0]) / dt
        pd = (pitch_g - self.prev_gangles[1]) / dt
        yd = math.atan2(math.sin(yd * dt), math.cos(yd * dt)) / dt if abs(yd * dt) > math.pi else yd
        self.prev_gangles = (yaw_g, pitch_g)
        qw = np.zeros(4)
        mujoco.mju_mat2Quat(qw, d.xmat[self.qiangguan].reshape(9))
        if self.free_base:
            byaw = phi_d
            bpitch = local[0]
        else:
            byaw = d.qvel[_jd(m, 'base_yaw')]
            bpitch = d.qvel[_jd(m, 'base_pitch')]
        gY, gV, gA, gP, gPV, gPA = gimbal_ref
        # Keep the yaw measurement on the same +-2pi branch as the target;
        # a head held near +-180 deg must not produce a 2pi error spin.
        yaw_ctrl = gY + math.atan2(math.sin(yaw_g - gY), math.cos(yaw_g - gY))
        ty, tp = self.gimbal.step(
            yaw_ctrl, yd, pitch_g, pd,
            gY, gV, gA, gP, gPV, gPA,
            byaw, bpitch, qw, int(self.sim_t * 1000.0 + 1))
        self.gimbal_tgt = (gY, gP)
        self.gimbal_meas = (yaw_g, pitch_g)
        self.gimbal_tau = (ty, tp)
        # write actuator commands
        d.ctrl[:] = 0.0
        d.ctrl[self.act['thigh_R_motor']] = tauR[0]
        d.ctrl[self.act['rocker_R1_joint_motor']] = tauR[1]
        d.ctrl[self.act['thigh_L_motor']] = tauL[0]
        d.ctrl[self.act['rocker_L1_joint_motor']] = tauL[1]
        d.ctrl[self.act['wheel_L_motor']] = wh[0]
        d.ctrl[self.act['wheel_R_motor']] = -wh[1]
        # physical gas spring axial force mapped through new leg Jacobian
        fl, fr = float(gf[0]), float(gf[1])
        d.ctrl[self.act['thigh_L_motor']] += JnL[0, 0] * fl
        d.ctrl[self.act['rocker_L1_joint_motor']] += JnL[0, 1] * fl
        d.ctrl[self.act['thigh_R_motor']] += JnR[0, 0] * fr
        d.ctrl[self.act['rocker_R1_joint_motor']] += JnR[0, 1] * fr
        # gimbal torque: firmware yaw CCW+, pitch head-down+; CAD gears 1, axes inverted
        d.ctrl[self.act['yuntai_joint_motor']] = -ty
        d.ctrl[self.act['qiangguan_joint_motor']] = -tp
        if res.mode == MODES['recovery']:
            # Recovery keeps the gimbal rigidly locked to the chassis (as on
            # the validated old chassis where the gimbal was fixed).  Ignore
            # aiming and hold both gimbal joint angles at their entry pose so
            # gimbal torque/reaction cannot perturb the roll-over sequence.
            jy = _jid(m, 'yuntai_joint')
            jp = _jid(m, 'qiangguan_joint')
            qy = d.qpos[m.jnt_qposadr[jy]]
            qp = d.qpos[m.jnt_qposadr[jp]]
            vy = d.qvel[m.jnt_dofadr[jy]]
            vp = d.qvel[m.jnt_dofadr[jp]]
            if self._recovery_gimbal_lock is None:
                self._recovery_gimbal_lock = (float(qy), float(qp))
            ry, rp = self._recovery_gimbal_lock
            ky = 300.0 * (ry - qy) - 15.0 * vy
            kp_ = 300.0 * (rp - qp) - 15.0 * vp
            d.ctrl[self.act['yuntai_joint_motor']] = float(np.clip(ky, -40.0, 40.0))
            d.ctrl[self.act['qiangguan_joint_motor']] = float(np.clip(kp_, -40.0, 40.0))
            self.gimbal_tau = (0.0, 0.0)
        else:
            self._recovery_gimbal_lock = None
        self.last_st, self.last_res, self.last_cmd = st, res, cmd
        # low-speed wheel damping in joint DOF space (sign-independent)
        if WHEEL_LOW_DAMP_ENABLE:
            dL = _jd(m, 'wheel_L'); dR = _jd(m, 'wheel_R')
            d.qfrc_applied[dL] = _low_speed_wheel_damp_torque(d.qvel[dL])
            d.qfrc_applied[dR] = _low_speed_wheel_damp_torque(d.qvel[dR])
        # integrate physics
        for _ in range(SUBSTEPS):
            mujoco.mj_step(m, d)
        self.s += st['s_d'] * dt
        self.sim_t += dt
        return st, res, cmd


def gimbal_sweep_ref(t, yaw_amp_deg=15.0, pitch_amp_deg=4.0, freq=0.28):
    w = 2 * math.pi * freq
    ya = math.radians(yaw_amp_deg)
    pa = math.radians(pitch_amp_deg)
    y = ya * math.sin(w * t)
    yv = ya * w * math.cos(w * t)
    yacc = -ya * w * w * math.sin(w * t)
    p = pa * math.sin(w * t)
    pv = pa * w * math.cos(w * t)
    pacc = -pa * w * w * math.sin(w * t)
    return y, yv, yacc, p, pv, pacc


def run_gui(args):
    os.environ.setdefault('MUJOCO_GL', 'egl')
    import tkinter as tk
    from PIL import Image, ImageDraw, ImageFont, ImageTk

    scene = NewModelScene(payload_mass=args.payload_kg,
                          payload_pos=(args.payload_x, args.payload_y,
                                       args.payload_z))
    width, height = args.width, args.height
    scene.m.vis.global_.offwidth = width
    scene.m.vis.global_.offheight = height
    renderer = mujoco.Renderer(scene.m, height, width)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance = args.camera_distance
    cam.elevation = args.elevation
    cam.azimuth = args.azimuth
    cam.lookat[:] = [0.0, 0.0, -0.06]

    root = tk.Tk()
    root.title('Luntui v0.1 - Current Chassis + Gimbal Firmware')
    canvas = tk.Canvas(root, width=width, height=height, highlightthickness=0,
                       background='black')
    canvas.pack(fill='both', expand=True)
    image_item = canvas.create_image(0, 0, anchor='nw')
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 14)
        font_small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 12)
    except OSError:
        font = font_small = ImageFont.load_default()
    running = {'value': True}
    def on_close():
        running['value'] = False
        try: root.destroy()
        except tk.TclError: pass
    root.protocol('WM_DELETE_WINDOW', on_close)
    # WASD manual drive: W/S forward/back, A/D yaw left/right.
    pressed = set()
    release_jobs = {}
    def _key_name(ev):
        return (ev.keysym or '').lower()
    def on_key_press(ev):
        k = _key_name(ev)
        if k in release_jobs:
            try: root.after_cancel(release_jobs.pop(k))
            except Exception: pass
        pressed.add(k)
    def on_key_release(ev):
        k = _key_name(ev)
        if k in release_jobs:
            try: root.after_cancel(release_jobs[k])
            except Exception: pass
        def _drop(kk=k):
            pressed.discard(kk)
            release_jobs.pop(kk, None)
        release_jobs[k] = root.after(35, _drop)
    root.bind_all('<KeyPress>', on_key_press)
    root.bind_all('<KeyRelease>', on_key_release)
    root.update()
    try: root.focus_force()
    except tk.TclError: pass
    print('window ready; WASD control enabled (W/S speed, A/D yaw)', flush=True)

    # initial render
    cam.lookat[:] = [0.0, 0.0, -0.06]
    renderer.update_scene(scene.d, camera=cam)
    img = Image.fromarray(renderer.render())
    photo = ImageTk.PhotoImage(img)
    canvas.itemconfigure(image_item, image=photo)
    root.update()

    tick = 0
    last_wall = time.monotonic()
    accum = 0.0
    last_log = 0.0
    t_start = time.monotonic()
    saved = False
    speed_cmd = 0.0
    yaw_cmd = 0.0
    try:
        while running['value']:
            frame_start = time.monotonic()
            try:
                root.update()
            except tk.TclError:
                break
            now = time.monotonic()
            dt_wall = min(now - last_wall, 0.05)
            last_wall = now
            accum += dt_wall * args.speed_scale
            steps = 0
            target_v = (0.30 if 'w' in pressed else 0.0) + \
                       (-0.30 if 's' in pressed else 0.0)
            target_w = (0.70 if 'a' in pressed else 0.0) + \
                       (-0.70 if 'd' in pressed else 0.0)
            while accum >= DT and steps < 60:
                t_sim = scene.sim_t
                ref = gimbal_sweep_ref(t_sim, args.yaw_amp, args.pitch_amp, args.freq)
                dv = max(-2.0 * DT, min(2.0 * DT, target_v - speed_cmd))
                dw = max(-4.0 * DT, min(4.0 * DT, target_w - yaw_cmd))
                speed_cmd += dv
                yaw_cmd += dw
                scene.step(speed=speed_cmd, yaw_rate=yaw_cmd, work_mode='depart',
                           enabled=True, gimbal_ref=ref)
                tick += 1
                accum -= DT
                steps += 1
                if args.duration > 0 and scene.sim_t >= args.duration:
                    running['value'] = False
                    break
            st = scene.last_st; res = scene.last_res
            # follow base so slow drift keeps the robot centered
            bp = scene.d.xpos[scene.base]
            cam.lookat[:] = [bp[0], bp[1], bp[2] - 0.06]
            renderer.update_scene(scene.d, camera=cam)
            img = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(img)
            mode_names = {0: 'DEAD', 2: 'MATURE', 3: 'RECOVERY', 4: 'JUMP', 5: 'FLIGHT', 6: 'STEP'}
            if st is not None and res is not None:
                gy_t, gp_t = scene.gimbal_tgt
                gy_m, gp_m = scene.gimbal_meas
                gty, gtp = scene.gimbal_tau
                lines = [
                    'LUNTUI v0.1  |  current firmware C: chassis FSM/balance + gimbal LQR',
                    f't={scene.sim_t:5.2f}s  FSM={mode_names.get(res.mode, res.mode)}  '
                    f'chassis_out={int(res.output_valid)}  hard_stop={int(res.hard_stop)}',
                    f'legs l={st["lL"]*1000:5.1f}/{st["lR"]*1000:5.1f}mm  '
                    f'swing={math.degrees(st["thL"]):+5.1f}/{math.degrees(st["thR"]):+5.1f}deg  '
                    f'pitch={math.degrees(st["th_b"]):+5.1f}deg',
                    f'gimbal yaw  {math.degrees(gy_m):+6.1f} deg (ref {math.degrees(gy_t):+6.1f})  '
                    f'pitch {math.degrees(gp_m):+5.1f} deg (ref {math.degrees(gp_t):+5.1f})',
                    f'gimbal tau  yaw={gty:+.2f} N*m  pitch={gtp:+.2f} N*m  '
                    f'leg force={res.force[0]:+.0f}/{res.force[1]:+.0f} N',
                    f's={st["s"]:+.3f}m  v={st["s_d"]:+.2f}m/s  '
                    f'contact={scene.last_support[0]:.0f}/{scene.last_support[1]:.0f} N',
                    f'payload={args.payload_kg:.1f}kg at ({args.payload_x:+.2f},{args.payload_y:+.2f},{args.payload_z:+.2f})m  '
                    f'cmd_v={speed_cmd:+.2f}m/s cmd_w={yaw_cmd:+.2f}rad/s  '
                    f'W/S=move A/D=turn',
                ]
                draw.multiline_text((10, 8), '\n'.join(lines), font=font,
                                    fill=(255, 255, 255), stroke_width=2,
                                    stroke_fill=(0, 0, 0), spacing=4)
            photo = ImageTk.PhotoImage(img)
            canvas.itemconfigure(image_item, image=photo)
            try:
                root.update_idletasks()
                root.update()
            except tk.TclError:
                break
            if args.screenshot and (time.monotonic() - last_log > 0.25):
                try:
                    img.save(args.screenshot)
                    saved = True
                except Exception:
                    pass
                last_log = time.monotonic()
            if args.log_every > 0 and scene.sim_t - getattr(run_gui, '_last_log_t', -1) >= args.log_every:
                run_gui._last_log_t = scene.sim_t
                if st is not None and res is not None:
                    print(f't={scene.sim_t:.2f} mode={res.mode} l={st["lL"]*1000:.1f}/'
                          f'{st["lR"]*1000:.1f} pitch={math.degrees(st["th_b"]):+.1f} '
                          f'gimbal y={math.degrees(scene.gimbal_meas[0]):+.1f}/'
                          f'{math.degrees(scene.gimbal_tgt[0]):+.1f} '
                          f'p={math.degrees(scene.gimbal_meas[1]):+.1f}/'
                          f'{math.degrees(scene.gimbal_tgt[1]):+.1f} '
                          f'tau={scene.gimbal_tau[0]:+.2f}/{scene.gimbal_tau[1]:+.2f}', flush=True)
            elapsed = time.monotonic() - frame_start
            if elapsed < 1.0 / 60.0:
                time.sleep(1.0 / 60.0 - elapsed)
    finally:
        try: renderer.close()
        except Exception: pass
        try: root.destroy()
        except tk.TclError: pass
    if args.screenshot and not saved:
        try:
            renderer2 = mujoco.Renderer(scene.m, height, width)
            renderer2.update_scene(scene.d, camera=cam)
            Image.fromarray(renderer2.render()).save(args.screenshot)
        except Exception:
            pass


def run_headless(args):
    scene = NewModelScene(payload_mass=args.payload_kg,
                          payload_pos=(args.payload_x, args.payload_y,
                                       args.payload_z))
    n = int(args.duration / DT) if args.duration > 0 else 2000
    t0 = time.monotonic()
    for i in range(n):
        ref = gimbal_sweep_ref(scene.sim_t, args.yaw_amp, args.pitch_amp, args.freq)
        scene.step(speed=args.speed_cmd, gimbal_ref=ref)
        if args.log_every > 0 and i % max(1, int(args.log_every / DT)) == 0:
            st, res = scene.last_st, scene.last_res
            print(f't={scene.sim_t:.2f} mode={res.mode} l={st["lL"]*1000:.1f}/'
                  f'{st["lR"]*1000:.1f} th={math.degrees(st["thL"]):+.1f}/'
                  f'{math.degrees(st["thR"]):+.1f} pitch={math.degrees(st["th_b"]):+.2f} '
                  f's={st["s"]:+.3f} v={st["s_d"]:+.3f} '
                  f'gimbal y={math.degrees(scene.gimbal_meas[0]):+.1f}/'
                  f'{math.degrees(scene.gimbal_tgt[0]):+.1f} '
                  f'p={math.degrees(scene.gimbal_meas[1]):+.1f}/'
                  f'{math.degrees(scene.gimbal_tgt[1]):+.1f} '
                  f'tau={scene.gimbal_tau[0]:+.2f}/{scene.gimbal_tau[1]:+.2f}', flush=True)
    if args.screenshot:
        os.environ.setdefault('MUJOCO_GL', 'egl')
        width, height = args.width, args.height
        scene.m.vis.global_.offwidth = width
        scene.m.vis.global_.offheight = height
        renderer = mujoco.Renderer(scene.m, height, width)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.distance = args.camera_distance
        cam.elevation = args.elevation
        cam.azimuth = args.azimuth
        cam.lookat[:] = [0.0, 0.0, -0.06]
        renderer.update_scene(scene.d, camera=cam)
        from PIL import Image
        Image.fromarray(renderer.render()).save(args.screenshot)
    print(f'wall={time.monotonic()-t0:.2f}s  steps={n}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--no-gui', action='store_true')
    ap.add_argument('--duration', type=float, default=0.0,
                    help='simulated seconds; <=0 keeps GUI open (headless default 2s)')
    ap.add_argument('--speed-scale', type=float, default=1.0)
    ap.add_argument('--speed-cmd', type=float, default=0.0)
    ap.add_argument('--yaw-amp', type=float, default=15.0)
    ap.add_argument('--pitch-amp', type=float, default=4.0)
    ap.add_argument('--freq', type=float, default=0.28)
    ap.add_argument('--width', type=int, default=1000)
    ap.add_argument('--height', type=int, default=640)
    ap.add_argument('--azimuth', type=float, default=110.0)
    ap.add_argument('--elevation', type=float, default=-12.0)
    ap.add_argument('--camera-distance', type=float, default=1.45)
    ap.add_argument('--screenshot', type=str, default=None)
    ap.add_argument('--log-every', type=float, default=0.5)
    ap.add_argument('--payload-kg', type=float, default=0.0,
                    help='point payload mass fixed to base_link (kg)')
    ap.add_argument('--payload-x', type=float, default=0.0)
    ap.add_argument('--payload-y', type=float, default=0.0,
                    help='base-frame Y offset; negative = rear')
    ap.add_argument('--payload-z', type=float, default=0.04)
    args = ap.parse_args()
    if args.no_gui:
        run_headless(args)
    else:
        run_gui(args)


if __name__ == '__main__':
    main()
