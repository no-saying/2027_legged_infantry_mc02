"""Six-DOF CAD recovery fixture; control is linked firmware C, never Python PD.

CAD axes X right, Y forward, Z up. Initial rotations use Rz Rx Ry. Sensors
apply the firmware's atan2 attitude formulas after the CAD-to-IMU axis mapping.
"""
from pathlib import Path
import tempfile
import ctypes as ct
import weakref

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

import sim_balance as sim
from output_host import FirmwareOutput, active_state, Quad


class RecoveryScene:
    def __init__(self, pitch=0., roll=0., yaw=0., lengths=(.115, .115),
                 swings=(0., 0.), platform_height=0.0,
                 platform_half_x=0.6, platform_half_y=0.8, platform_front_y=0.4,
                 step_up_height=0.0, step_up_front_y=0.55,
                 step_up_depth=0.8, step_up_half_x=0.6,
                 contact_debounce=False, rmul_map=None,
                 map_spawn=(1.25, 6.75), map_floor_friction=0.8,
                 payload_mass=0.0, payload_offset=(0.0, 0.0, 0.0)):
        with tempfile.TemporaryDirectory(prefix='recovery_scene_') as temp:
            path = str(Path(temp)/'scene.xml')
            sim.build_xml(0., xml_path=path, free_base=True, rotary_front=True)
            if platform_height > 0.0 or step_up_height > 0.0:
                text = Path(path).read_text()
                geoms = ''
                if platform_height > 0.0:
                    half_h = 0.5 * platform_height
                    center_y = platform_front_y - platform_half_y
                    geoms += (f'\n    <geom name="step_platform" type="box" '
                              f'size="{platform_half_x:.6f} {platform_half_y:.6f} {half_h:.6f}" '
                              f'pos="0 {center_y:.6f} {half_h:.6f}" friction="1 0.01 0.001" '
                              f'contype="1" conaffinity="1" solref="0.003 1" solimp="0.95 0.99 0.001" '
                              f'rgba="0.45 0.5 0.55 0.8" />')
                if step_up_height > 0.0:
                    half_h = 0.5 * step_up_height
                    center_y = step_up_front_y + 0.5 * step_up_depth
                    geoms += (f'\n    <geom name="step_up" type="box" '
                              f'size="{step_up_half_x:.6f} {0.5*step_up_depth:.6f} {half_h:.6f}" '
                              f'pos="0 {center_y:.6f} {half_h:.6f}" friction="1 0.01 0.001" '
                              f'contype="5" conaffinity="5" solref="0.003 1" solimp="0.95 0.99 0.001" '
                              f'rgba="0.45 0.5 0.55 0.8" />')
                text = text.replace('</worldbody>', geoms + '\n  </worldbody>', 1)
                Path(path).write_text(text)
            if rmul_map:
                if platform_height > 0.0 or step_up_height > 0.0:
                    raise ValueError('rmul_map cannot be combined with platform/step_up')
                from rmul2027_map import find_map_root, inject_into_xml
                root = find_map_root(rmul_map)
                if root is None:
                    raise FileNotFoundError(
                        'RMUL2027 map package not found; set RMUL2027_MAP or pass rmul_map=<path>')
                text = inject_into_xml(
                    Path(path).read_text(encoding='utf-8'), Path(temp), root,
                    spawn=map_spawn, floor_friction=map_floor_friction)
                Path(path).write_text(text, encoding='utf-8')
            if payload_mass > 0.0:
                text = Path(path).read_text()
                tag = '<body name="base_link">'
                body = (f'\n<body name="payload" pos="{payload_offset[0]:.9f} '
                        f'{payload_offset[1]:.9f} {payload_offset[2]:.9f}">'
                        f'<inertial mass="{payload_mass:.9f}" '
                        f'diaginertia="0.001 0.001 0.001" pos="0 0 0"/></body>')
                if tag not in text:
                    raise ValueError('base_link marker missing for payload')
                Path(path).write_text(text.replace(tag, tag + body, 1))
            self.model = mujoco.MjModel.from_xml_path(path)
        self.data = mujoco.MjData(self.model)
        self.contact_debounce = bool(contact_debounce)
        self._gdeb = [True, True]
        self._goff = [0.0, 0.0]
        self._gcon = [0.0, 0.0]
        self.output = FirmwareOutput()
        self.tracker = self.output.lib.HostRotaryCreate()
        if not self.tracker:
            raise MemoryError('rotary tracker')
        self._cleanup = weakref.finalize(self, self.output.lib.HostLegDestroy, self.tracker)
        self.base = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
        self.payload_mass = float(payload_mass)
        self.payload_offset = np.asarray(payload_offset, dtype=float)
        self.payload_id = (mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'payload')
                           if payload_mass > 0.0 else -1)
        self._last_active_tau = np.zeros(4)
        self._leg_force_l = np.zeros(2)
        self._leg_moment = np.zeros(2)
        self.output.lib.LegKinematics_JointToVirtual.argtypes = [
            ct.c_int, ct.c_float, ct.c_float, ct.c_float, ct.c_float,
            ct.POINTER(ct.c_float), ct.POINTER(ct.c_float)]
        self.output.lib.LegKinematics_JointToVirtual.restype = None
        self.s = 0.
        q = sim.Q_STAND.copy()
        for side, length, swing in zip(('L', 'R'), lengths, swings):
            names = ('thigh_L','rocker_L1_joint ') if side == 'L' else ('thigh_R','rocker_R1_joint')
            q[[sim.jq(n) for n in names]] = sim.ik(side, length, swing,
                                                 q[[sim.jq(n) for n in names]])
        q = sim.close(q)
        for j in range(self.model.njnt):
            if self.model.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
                continue
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)
            # Additional attached mechanism (e.g. real gimbal) is not in sim.m.
            if mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_JOINT, name) < 0:
                continue
            self.data.qpos[self.model.jnt_qposadr[j]] = q[sim.jq(name)]
        rotation = (Rotation.from_rotvec([0.,0.,yaw]) *
                    Rotation.from_rotvec([pitch,0.,0.]) *
                    Rotation.from_rotvec([0.,roll,0.]))
        self.data.qpos[3:7] = rotation.as_quat()[[3,0,1,2]]
        mujoco.mj_forward(self.model, self.data)
        # Place every physical collider above the floor (mesh vertices are in
        # MuJoCo's recentered geom frame). No body or leg starts inside ground.
        bottoms = []
        for g in range(self.model.ngeom):
            if not self.model.geom_contype[g] or self.model.geom_bodyid[g] == 0:
                continue
            R = self.data.geom_xmat[g].reshape(3,3)
            z = self.data.geom_xpos[g,2]
            if self.model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                mesh = self.model.geom_dataid[g]
                a, n = self.model.mesh_vertadr[mesh], self.model.mesh_vertnum[mesh]
                bottoms.append(z + np.min(self.model.mesh_vert[a:a+n] @ R[2]))
            elif self.model.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
                r, h = self.model.geom_size[g,:2]
                bottoms.append(z-r*np.sqrt(max(0.,1.-R[2,2]**2))-h*abs(R[2,2]))
            else:
                raise ValueError('unhandled recovery contact geometry')
        self.data.qpos[2] += .0005-min(bottoms) + platform_height
        mujoco.mj_forward(self.model, self.data)
        self.wheels = [self.joint('wheel_'+s) for s in ('L','R')]
        self.wheel_geoms = [next(g for g in range(self.model.ngeom)
            if self.model.geom_bodyid[g] == mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, 'wheel_'+s)
            and self.model.geom_contype[g]) for s in ('L','R')]

    def joint(self, name):
        j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if j < 0:
            raise ValueError(name)
        return j

    def sensors(self, rotary=False):
        m, d = self.model, self.data
        R = d.xmat[self.base].reshape(3,3)
        # INS uses atan2 (ins_task.c). IMU X = CAD Y, IMU Y = -CAD X;
        # the chassis estimator negates INS.Pitch. asin folds over on inversion.
        pitch = np.arctan2(R[2,1], R[2,2])
        roll = np.arctan2(-R[2,0],R[2,2])
        yaw = np.arctan2(-R[0,1], R[1,1])
        local = np.zeros(6)
        # BODY uses the CAD inertial principal axes (ximat), which need not
        # coincide with chassis axes. XBODY reports the actual body frame.
        mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_XBODY,self.base,local,1)
        st = dict(s=self.s, s_d=float(d.qvel[:3] @ np.array([-np.sin(yaw),np.cos(yaw),0.])),
                  th_b=pitch, pr=local[0], phi=yaw, phi_d=local[2])
        q_actual, qd = active_state(m,d)
        if rotary:
            sensed, continuous = (ct.c_float*8)(), Quad()
            if self.output.lib.HostRotaryObserve(self.tracker, Quad(*q_actual), Quad(*qd),
                                                 sensed, continuous) != 0:
                raise RuntimeError('rotary feedback invalid or outside shape domain')
            q = np.asarray(continuous, dtype=float)
            for i,side in enumerate(('L','R')):
                l,th,ld,thd = sensed[4*i:4*i+4]
                st.update({'l'+side:l,'th'+side:th,'l'+side+'d':ld,'th'+side+'d':thd})
        else:
            encoder, wrapped = Quad(), Quad()
            self.output.lib.JointCalibration_ActiveToMotor(Quad(*q_actual), encoder)
            self.output.lib.JointCalibration_MotorToActive(encoder, wrapped)
            q = np.asarray(wrapped, dtype=float)
            for side, f, cl, coef in (('L',2,sim.KLL,sim.KTL),('R',0,sim.KLR,sim.KTR)):
                l,a,b = sim.p2(cl,*q[f:f+2])
                th,c,e = sim.p2(coef,*q[f:f+2])
                st.update({'l'+side:l,'th'+side:th,'l'+side+'d':a*qd[f]+b*qd[f+1],
                           'th'+side+'d':c*qd[f]+e*qd[f+1]})
        # 实际主动关节力矩 -> 虚拟腿广义力/摆矩, 供在线 CoM 观测器
        fl = np.zeros(2)
        mt = np.zeros(2)
        for i, f in ((0, 2), (1, 0)):
            F = ct.c_float()
            M = ct.c_float()
            self.output.lib.LegKinematics_JointToVirtual(
                i, float(q_actual[f]), float(q_actual[f + 1]),
                float(self._last_active_tau[f]), float(self._last_active_tau[f + 1]),
                ct.byref(F), ct.byref(M))
            fl[i] = F.value
            mt[i] = M.value
        self._leg_force_l = fl
        self._leg_moment = mt
        touching = {g for c in d.contact for g in (c.geom1,c.geom2)
                    if m.geom_bodyid[c.geom1] == 0 or m.geom_bodyid[c.geom2] == 0}
        ground = [g in touching for g in self.wheel_geoms]
        # Ideal vertical contact forces, not the commanded axial force. Using
        # commands would falsely declare load bearing while lying on the body.
        support = [0.,0.]
        for c in range(d.ncon):
            contact = d.contact[c]
            # Wheel/body contact is an internal force, not floor support.
            if not (m.geom_bodyid[contact.geom1] == 0 or
                    m.geom_bodyid[contact.geom2] == 0):
                continue
            for i,g in enumerate(self.wheel_geoms):
                if g not in (contact.geom1,contact.geom2):
                    continue
                f = np.zeros(6)
                mujoco.mj_contactForce(m,d,c,f)
                support[i] += abs(float(contact.frame.reshape(3,3).T[2] @ f[:3]))
        wheel = d.qvel[m.jnt_dofadr[self.wheels]] * [-1.,1.]
        # Populate post-constraint acceleration, including contact reactions.
        # MuJoCo's cacc already includes the -gravity term: subtracting gravity
        # again would report 2g at rest and 1g in free fall.
        mujoco.mj_rnePostConstraint(m,d)
        acc = np.zeros(6)
        mujoco.mj_objectAcceleration(m,d,mujoco.mjtObj.mjOBJ_XBODY,self.base,acc,0)
        specific = R.T @ acc[3:]
        specific_imu = np.array([specific[1], -specific[0], specific[2]])
        return st, q, qd, roll, [local[1],-local[0],local[2]], specific_imu, wheel, ground, support

    def step(self, fsm=None, speed=0., yaw_rate=0., work_mode="depart", step=False, jump=False,
             recovery=False, estop=False, enabled=True):
        rotary = fsm is not None and fsm.mode == 3
        if rotary and not getattr(self, 'rotary_mode', False):
            # Match ChassisEstimator_Update: unwrap from the fresh entry pose,
            # never reuse a tracker last observed before the power-on delay.
            self.output.lib.HostRotaryReset(self.tracker)
        values = self.sensors(rotary=rotary)
        self.rotary_mode = rotary
        st,q,qd,roll,gyro,acc,wheel,ground,support = values
        ground_used = ground
        flight_flag = False
        # A robot resting on legs/body/highland is NOT airborne even if both
        # wheels are off the floor (wheel support force low). Suppress both
        # contact-debounce Flight and KNN liftoff in that case.
        body_support = False
        m = self.model
        for c in self.data.contact:
            b1 = m.geom_bodyid[c.geom1]
            b2 = m.geom_bodyid[c.geom2]
            if (b1 == 0) != (b2 == 0):
                robot_geom = c.geom2 if b1 == 0 else c.geom1
                if robot_geom not in self.wheel_geoms:
                    body_support = True
                    break
        if self.contact_debounce:
            dt = sim.CONTROL_DT
            static_load = (sim.mll + sim.mw + 0.5 * sim.mb) * sim.g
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
                            self._peak = [0.0, 0.0]
                    else:
                        self._goff[i] = 0.0
                else:
                    peak = getattr(self, '_peak', [0.0, 0.0])
                    judge_a = ldot[i] < -0.05
                    judge_b = (llen[i] < 0.34 - 0.03) and (peak[i] > 0.10) and (peak[i] - ldot[i] > 0.15)
                    judge_c = support[i] > hi
                    peak[i] = max(peak[i], ldot[i])
                    self._peak = peak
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
            flight_flag = (not (ground_used[0] and ground_used[1])
                           and not body_support)
        result = None
        if fsm is not None:
            fsm.set_body_support(body_support)
            fsm.events(ground=ground_used, flight=flight_flag, step=step,
                       recovery=recovery, estop=estop, jump=jump)
            fsm.observe(st,q,qd)
            fsm.attitude(roll,gyro,acc,wheel)
            gravity_row = self.data.xmat[self.base].reshape(3,3)[2]
            fsm.up((gravity_row[1], -gravity_row[0], gravity_row[2]))
            fsm.lib.HostFsmTiltValid(fsm.pointer, int(gravity_row[0]**2+gravity_row[2]**2 > .01 and
                                                      gravity_row[1]**2+gravity_row[2]**2 > .01))
            fsm.support(support)
            if self.payload_mass > 0.0 and hasattr(fsm, 'feed_com'):
                az = float(self.data.qacc[2]) if self.data.qacc.shape[0] > 2 else 0.0
                fsm.feed_com(self._leg_force_l, self._leg_moment, (0.0, 0.0, az), 0.95)
            result = fsm.step(speed=speed, yaw_rate=yaw_rate, work_mode=work_mode,
                              enabled=enabled)
            # The estimate was sampled before the FSM changed mode. Keep the
            # continuous-angle map on the first Mature tick, as chassis/chassis.c does.
            output_rotary = result.mode == 3 or rotary
            applied = self.output.apply(
                self.model, self.data, result.force, result.output,
                rotary=output_rotary, q=q, qd=qd,
                joint_tau=result.joint_tau if result.joint_tau_valid else None,
                joint_wheel=result.output[:2] if result.joint_tau_valid else None,
                gas_force=sim.gas_spring_forces(self.model, self.data))
            self._last_active_tau = applied['active']
        else:
            self.data.ctrl[:] = 0.
        sim.step_control_period(self.model,self.data)
        self.s += st['s_d']*sim.CONTROL_DT
        return values, result
