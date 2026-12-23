"""Old validated chassis/legs + real luntui v0.1 gimbal model.

The old CAD chassis/legs keep their original inertial/kinematics so current
chassis firmware behaves as validated; the new gimbal links/joints/constraints
from luntui v0.1 are grafted onto base_link. Actual gimbal firmware runs on the
new gimbal links via gimbal_host.py.
"""
import os
import sys
import copy
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import sim_balance as sim
from recovery_scene import RecoveryScene
from gimbal_host import GimbalHost

NEW_ROOT = Path('/home/yeht/luntuiurdfv0.1/luntuiv0.1.SLDASM')
NEW_MJCF = NEW_ROOT / 'mjcf' / 'urdf总装_mujoco.xml'
OLD_MESH_DIR = HERE / 'assets' / 'model' / 'meshes'

MESH_DIR = Path('/tmp/luntui_hybrid_meshes')
if not MESH_DIR.exists():
    MESH_DIR.mkdir(parents=True)
    for p in OLD_MESH_DIR.iterdir():
        if p.is_file():
            dst = MESH_DIR / p.name
            if not dst.exists():
                os.symlink(p, dst)
    for n in ('yuntai_link.STL', 'qiangguan_link.STL',
              'zhudongyaobi_link.STL', 'congdongyaobi_link.STL'):
        dst = MESH_DIR / n
        if not dst.exists():
            os.symlink(NEW_ROOT / 'meshes' / n, dst)

NEW_TO_HYB = {
    'mesh_15': 'gimbal_mesh_yuntai',
    'mesh_16': 'gimbal_mesh_qiangguan',
    'mesh_17': 'gimbal_mesh_zhudong',
    'mesh_18': 'gimbal_mesh_congdong',
}
HYB_FILE = {
    'gimbal_mesh_yuntai': 'yuntai_link.STL',
    'gimbal_mesh_qiangguan': 'qiangguan_link.STL',
    'gimbal_mesh_zhudong': 'zhudongyaobi_link.STL',
    'gimbal_mesh_congdong': 'congdongyaobi_link.STL',
}


def _inject_gimbal(xml_path):
    tree = ET.parse(xml_path)
    root = tree.getroot()
    comp = root.find('compiler')
    comp.set('meshdir', str(MESH_DIR))
    base = next(b for b in root.iter('body') if b.get('name') == 'base_link')
    for g in list(base.findall('geom')):
        if g.get('name') == 'gimbal_mock':
            base.remove(g)
    # Restore chassis-only base inertial from the original URDF (remove the
    # 3 kg mock gimbal that was baked into base_link).
    ine = base.find('inertial')
    if ine is not None:
        ine.set('mass', '13.481')
        ine.set('pos', '0.0019581 0.012798 -0.031626')
        ine.set('fullinertia', '0.033486 0.022722 0.040247 7.0127e-06 -1.625e-09 3.0257e-06')
    nroot = ET.parse(NEW_MJCF).getroot()
    n_yuntai = next(b for b in nroot.iter('body') if b.get('name') == 'yuntai_link')
    gy = copy.deepcopy(n_yuntai)
    for el in gy.iter():
        if el.tag == 'geom' and el.get('mesh') in NEW_TO_HYB:
            el.set('mesh', NEW_TO_HYB[el.get('mesh')])
    base.append(gy)
    asset = root.find('asset')
    for name, fn in HYB_FILE.items():
        ET.SubElement(asset, 'mesh', {'name': name, 'file': fn})
    eq = root.find('equality')
    neq = next(e for e in nroot.find('equality')
               if e.get('name') == 'congdongyaobi_to_yuntai')
    eq.append(copy.deepcopy(neq))
    contact = root.find('contact')
    if contact is None:
        contact = ET.SubElement(root, 'contact')
    for b1, b2 in [('base_link', 'yuntai_link'),
                   ('yuntai_link', 'qiangguan_link'),
                   ('yuntai_link', 'zhudongyaobi_link'),
                   ('yuntai_link', 'congdongyaobi_link'),
                   ('qiangguan_link', 'zhudongyaobi_link'),
                   ('zhudongyaobi_link', 'congdongyaobi_link')]:
        ET.SubElement(contact, 'exclude', {'body1': b1, 'body2': b2})
    act = root.find('actuator')
    if act is None:
        act = ET.SubElement(root, 'actuator')
    ET.SubElement(act, 'motor', {'name': 'yuntai_joint_motor', 'joint': 'yuntai_joint', 'gear': '1'})
    ET.SubElement(act, 'motor', {'name': 'qiangguan_joint_motor', 'joint': 'qiangguan_joint', 'gear': '1'})
    ET.indent(tree, space='  ')
    tree.write(xml_path, encoding='utf-8', xml_declaration=True)


_orig_build = sim.build_xml


def _patched_build(floor_z, xml_path='/tmp/bal_scene.xml', **kwargs):
    ret = _orig_build(floor_z, xml_path=xml_path, **kwargs)
    _inject_gimbal(xml_path)
    return ret


class HybridScene(RecoveryScene):
    def __init__(self, *args, **kwargs):
        old_build = sim.build_xml
        sim.build_xml = _patched_build
        try:
            super().__init__(*args, **kwargs)
        finally:
            sim.build_xml = old_build
        self.gimbal = GimbalHost()
        self.g_qg = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'qiangguan_link')
        self.g_yuntai_act = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'yuntai_joint_motor')
        self.g_qg_act = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, 'qiangguan_joint_motor')
        # Align the gimbal's initial yaw-joint zero so its pitch axis is
        # horizontal left-right; in this CAD pose the head initially faces -Y,
        # i.e. yaw = ±180 deg relative to robot forward (+Y).
        jy = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, 'yuntai_joint')
        if jy >= 0:
            self.data.qpos[self.model.jnt_qposadr[jy]] = -0.20248
            mujoco.mj_forward(self.model, self.data)
        Rb = self.data.xmat[self.base].reshape(3, 3)
        self.forward_heading0 = float(np.arctan2(Rb[1, 1], Rb[0, 1]))
        self.gz0, self.gp0 = self._gimbal_raw_angles()
        self.prev_gangles = None
        self.sim_t = 0.0
        self.gimbal_ref = (0.0,) * 6
        self.gimbal_tgt = (0.0, 0.0)
        self.gimbal_meas = (0.0, 0.0)
        self.gimbal_tau = (0.0, 0.0)
        orig_apply = self.output.apply

        def wrapped_apply(model, data, force, u, **kw):
            result = orig_apply(model, data, force, u, **kw)
            self._gimbal_control(model, data)
            return result

        self.output.apply = wrapped_apply

    def _gimbal_raw_angles(self):
        R = self.data.xmat[self.g_qg].reshape(3, 3)
        dx = R[:, 0]
        heading = np.arctan2(dx[1], dx[0])
        elev = np.arcsin(np.clip(dx[2] / max(np.linalg.norm(dx), 1e-9), -1, 1))
        return float(heading), float(-elev)

    def gimbal_yaw_meas(self):
        """Gimbal head yaw feedback in the host controller convention, rad."""
        raw_h, _ = self._gimbal_raw_angles()
        return float(np.arctan2(np.sin(raw_h - self.forward_heading0),
                                np.cos(raw_h - self.forward_heading0)))

    def gimbal_offset_angle(self):
        """Gimbal head yaw relative to current chassis forward (+Y), rad."""
        raw_h, _ = self._gimbal_raw_angles()
        Rb = self.data.xmat[self.base].reshape(3, 3)
        base_h = float(np.arctan2(Rb[1, 1], Rb[0, 1]))
        return float(np.arctan2(np.sin(raw_h - base_h), np.cos(raw_h - base_h)))

    def step(self, fsm=None, *args, **kwargs):
        if fsm is not None:
            fsm.set_offset_angle(self.gimbal_offset_angle())
        return super().step(fsm, *args, **kwargs)

    def _gimbal_control(self, model, data):
        dt = 0.001
        raw_h, raw_p = self._gimbal_raw_angles()
        # Firmware yaw zero = robot forward (+Y), not the initial head pose.
        # With the CAD head initially facing back this starts at ±180 deg;
        # target 0 deg means looking forward.
        yaw = np.arctan2(np.sin(raw_h - self.forward_heading0),
                         np.cos(raw_h - self.forward_heading0))
        pitch = raw_p
        if self.prev_gangles is None:
            self.prev_gangles = (yaw, pitch)
        yd = (yaw - self.prev_gangles[0]) / dt
        pd = (pitch - self.prev_gangles[1]) / dt
        self.prev_gangles = (yaw, pitch)
        qw = np.zeros(4)
        mujoco.mju_mat2Quat(qw, data.xmat[self.g_qg].reshape(9))
        local = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY,
                                 self.base, local, 1)
        byaw = local[2]
        bpitch = local[0]
        gY, gV, gA, gP, gPV, gPA = self.gimbal_ref
        ty, tp = self.gimbal.step(yaw, yd, pitch, pd, gY, gV, gA, gP, gPV, gPA,
                                  byaw, bpitch, qw, int(self.sim_t * 1000.0 + 1))
        self.gimbal_tgt = (gY, gP)
        self.gimbal_meas = (yaw, pitch)
        self.gimbal_tau = (ty, tp)
        data.ctrl[self.g_yuntai_act] = -ty
        data.ctrl[self.g_qg_act] = -tp
        self.sim_t += dt
