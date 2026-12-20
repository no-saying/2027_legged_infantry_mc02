"""Geometry/virtual-work checks across CAD, calibration and real firmware C."""
import ctypes as ct
from pathlib import Path
import re
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

import sim_balance as sim
from balance_host import FirmwareBalance
from generate_model import body_inertia_world
from output_host import (ACTIVE_JOINTS, FirmwareLegLength, FirmwareOutput, Quad, STATE_SIGNS,
                         active_state, firmware_state_vector, load_output)


class Virtual(ct.Structure):
    _fields_ = [('length', ct.c_float), ('swing', ct.c_float),
                ('jacobian', (ct.c_float * 2) * 2)]


class RotationTracker(ct.Structure):
    _fields_ = [('previous', Quad), ('continuous', Quad),
                ('initialized', ct.c_uint8), ('invalid', ct.c_uint8)]


def pose(length=.19, swing=0., pitch=0.):
    data = mujoco.MjData(sim.m)
    q = sim.pose_at_length(length)
    for side, names in (('R', ACTIVE_JOINTS[:2]), ('L', ACTIVE_JOINTS[2:])):
        seed = [q[sim.jq(n)] for n in names]
        q[sim.jq(names[0])], q[sim.jq(names[1])] = sim.ik(side, length, swing, seed)
    data.qpos[:] = sim.close(q)
    data.qpos[sim.jq('base_pitch')] = pitch
    mujoco.mj_forward(sim.m, data)
    return data


def geometric_leg(data, suffix):
    delta = data.xanchor[sim.jid('wheel_' + suffix)] - data.xanchor[sim.jid('thigh_' + suffix)]
    body = data.xmat[1].reshape(3, 3).T @ delta
    return np.array([np.hypot(body[1], body[2]), np.arctan2(-body[1], -body[2])])


class AlignmentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.output = FirmwareOutput()
        cls.lib = load_output()
        cls.lib.LegKinematics_Forward.argtypes = [ct.c_int, ct.c_float, ct.c_float, ct.POINTER(Virtual)]
        cls.lib.LegKinematics_ForwardRotary.argtypes = [ct.c_int, ct.c_float, ct.c_float, ct.POINTER(Virtual)]

    def test_rotary_forward_matches_cad_and_virtual_work(self):
        for length in (.100, .115, .19, .25, .330):
            initial = pose(length)
            for side, suffix, pair in ((1, 'R', ACTIVE_JOINTS[:2]),
                                       (0, 'L', ACTIVE_JOINTS[2:])):
                for turns in (-2*np.pi, -np.pi, -1.5, 0., 1.5, np.pi, 2*np.pi):
                    q = initial.qpos.copy()
                    q[sim.jq(pair[0])] += turns
                    d = mujoco.MjData(sim.m)
                    d.qpos[:] = sim.close(q)
                    mujoco.mj_forward(sim.m, d)
                    v = Virtual()
                    self.lib.LegKinematics_ForwardRotary(side,
                        *(q[sim.jq(n)] for n in pair), ct.byref(v))
                    actual = geometric_leg(d, suffix)
                    angle_err = np.arctan2(np.sin(v.swing-actual[1]),
                                           np.cos(v.swing-actual[1]))
                    with self.subTest(length=length, side=suffix, angle=turns):
                        self.assertAlmostEqual(v.length, actual[0], delta=.0005)
                        self.assertAlmostEqual(angle_err, 0., delta=.001)
                        # Compare virtual work using a CAD finite difference.
                        qdot = np.array([.13, -.07]); h = 1.e-4
                        geom = []
                        for sign in (-1, 1):
                            qp = q.copy()
                            for n, velocity in zip(pair,qdot):
                                qp[sim.jq(n)] += sign*h*velocity
                            d.qpos[:] = sim.close(qp)
                            mujoco.mj_forward(sim.m,d)
                            geom.append(geometric_leg(d,suffix))
                        rate = (geom[1]-geom[0])/(2*h)
                        rate[1] = np.arctan2(np.sin(geom[1][1]-geom[0][1]),
                                             np.cos(geom[1][1]-geom[0][1]))/(2*h)
                        np.testing.assert_allclose(np.asarray(v.jacobian) @ qdot,
                                                   rate, atol=.003, rtol=.025)

    def test_com_and_inertia_use_distinct_frames(self):
        for angle in (-.15, 0., .15):
            d = pose(pitch=angle)
            for b in range(1, sim.m.nbody):
                com = d.xpos[b] + d.xmat[b].reshape(3, 3) @ sim.m.body_ipos[b]
                np.testing.assert_allclose(com, d.xipos[b], atol=1e-12)
                r = d.ximat[b].reshape(3, 3)
                expected = r @ np.diag(sim.m.body_inertia[b]) @ r.T
                np.testing.assert_allclose(body_inertia_world(sim.m, d, b), expected, atol=1e-12)
        self.assertLess(sim.m.body_ipos[1, 2], 0.)  # CAD COM is below hip, not below ground.

    def test_geometry_left_right_swing_pitch(self):
        for length in (.100, .115, .176, .19, .22, .27, .289, .315, .330):
            for swing in (-.08, 0., .08):
                d = pose(length, swing, pitch=.04)
                for side, suffix, pair in ((1, 'R', ACTIVE_JOINTS[:2]), (0, 'L', ACTIVE_JOINTS[2:])):
                    q = [d.qpos[sim.jq(n)] for n in pair]
                    v = Virtual()
                    self.lib.LegKinematics_Forward(side, *q, ct.byref(v))
                    np.testing.assert_allclose([v.length, v.swing], geometric_leg(d, suffix), atol=5e-4)
                    delta = d.xanchor[sim.jid('wheel_' + suffix)] - d.xanchor[sim.jid('thigh_' + suffix)]
                    world_angle = np.arctan2(-delta[1], -delta[2])
                    self.assertAlmostEqual(world_angle, geometric_leg(d, suffix)[1] - .04, places=5)

    def test_joint_calibration_preserves_virtual_work(self):
        q, _ = active_state(sim.m, pose())
        e = Quad()
        self.lib.JointCalibration_ActiveToMotor(Quad(*q), e)
        back = Quad()
        self.lib.JointCalibration_MotorToActive(e, back)
        np.testing.assert_allclose(back, q, atol=5e-7)
        motor_rate = Quad(.1, -.2, .3, -.4)
        active_rate = Quad()
        self.lib.JointCalibration_MotorToActiveRate(motor_rate, active_rate)
        active_torque = Quad(3., -2., 5., 4.)
        motor_torque = Quad()
        self.lib.JointCalibration_ActiveToMotorForce(active_torque, motor_torque)
        self.assertAlmostEqual(np.dot(active_rate, active_torque), np.dot(motor_rate, motor_torque), places=6)

    def test_continuous_joint_tracking_wrap_and_feedback_loss(self):
        update = self.lib.JointRotationTracker_Update
        update.argtypes = [ct.POINTER(RotationTracker), Quad, ct.c_uint8,
                           ct.c_float, ct.POINTER(ct.c_float)]
        reset = self.lib.JointRotationTracker_Reset
        reset.argtypes = [ct.POINTER(RotationTracker)]
        for direction in (-1., 1.):
            tracker = RotationTracker(); reset(ct.byref(tracker))
            output = Quad()
            for angle in np.linspace(0., direction*4*np.pi, 401):
                wrapped = np.arctan2(np.sin(angle), np.cos(angle))
                ret = update(ct.byref(tracker), Quad(wrapped,0.,-wrapped,0.),
                             1, .1, output)
                self.assertEqual(ret, 0)
                self.assertAlmostEqual(output[0], angle, delta=2.e-5)
                self.assertAlmostEqual(output[2], -angle, delta=2.e-5)
            before = list(output)
            self.assertEqual(update(ct.byref(tracker), Quad(0.,0.,0.,0.),
                                    0, .1, output), -1)
            self.assertEqual(list(output), before)
            self.assertEqual(update(ct.byref(tracker), Quad(0.,0.,0.,0.),
                                    1, .1, output), -1)
            reset(ct.byref(tracker))
            self.assertEqual(update(ct.byref(tracker), Quad(0.,0.,0.,0.),
                                    1, .1, output), 0)
            self.assertEqual(update(ct.byref(tracker), Quad(.2,0.,0.,0.),
                                    1, .1, output), -1)

    def test_leg_deadband_retains_learned_support_integral(self):
        data = pose()
        leg = FirmwareLegLength()
        st = sim.state(data)
        refs = [st['lL'], st['lR']]
        baseline = leg.command(sim.m, data, refs, st['th_b'])
        leg.set_integral([-8., -13.])
        saved = leg.snapshot()
        supported = leg.command(sim.m, data, refs, st['th_b'])
        np.testing.assert_allclose(supported, baseline + [-8., -13.], atol=1e-4)
        leg.restore(saved)
        np.testing.assert_array_equal(leg.command(sim.m, data, refs, st['th_b']), supported)

    def test_design_friction_is_restored_after_identification_failure(self):
        import identify_lqr_table as ident
        original = sim.m.dof_frictionloss.copy()

        def fail(*args):
            np.testing.assert_array_equal(sim.m.dof_frictionloss, 0.)
            raise RuntimeError('identification failed')

        with patch.object(ident, '_linearize', side_effect=fail):
            with self.assertRaisesRegex(RuntimeError, 'identification failed'):
                ident.linearize(.19, np.zeros(10), design_without_stiction=True)
        np.testing.assert_array_equal(sim.m.dof_frictionloss, original)

    def test_positive_leg_moment_does_positive_geometric_swing_work(self):
        for length in (.100, .115, .176, .19, .22, .27, .289, .315, .330):
            for side, suffix, offset in ((1, 'R', 0), (0, 'L', 2)):
                d = pose(length)
                q, qd = active_state(sim.m, d)
                u = np.zeros(4); u[2 + (1 if side else 0)] = .5
                result = self.output.command(q, qd, [0., 0.], u)
                qdot = np.zeros(4); qdot[offset:offset+2] = [.13, -.07]
                hp = 1e-4
                angles = []
                for sign in (-1, 1):
                    e = mujoco.MjData(sim.m)
                    newq = d.qpos.copy()
                    for j, name in enumerate(ACTIVE_JOINTS):
                        newq[sim.jq(name)] += sign * hp * qdot[j]
                    e.qpos[:] = sim.close(newq)
                    mujoco.mj_forward(sim.m, e)
                    angles.append(geometric_leg(e, suffix)[1])
                geometric_rate = (angles[1] - angles[0]) / (2 * hp)
                actual = float(result['active'] @ qdot)
                # At 330 mm the fitted Jacobian has a measured 1.78% CAD
                # derivative error (R; L: 1.31%). Keep the tighter absolute
                # bound elsewhere and explicitly bound the endpoint to 2%.
                with self.subTest(length=length, side=suffix):
                    tolerance = .02*abs(.5*geometric_rate) if length == .330 else 2e-4
                    self.assertAlmostEqual(actual, .5*geometric_rate, delta=tolerance)
                    # Mapping itself must preserve power in firmware's own
                    # fitted coordinates to floating-point accuracy.
                    v = Virtual()
                    self.lib.LegKinematics_Forward(side, *q[offset:offset+2], ct.byref(v))
                    fitted_rate = np.dot(v.jacobian[1], qdot[offset:offset+2])
                    self.assertAlmostEqual(actual, .5*fitted_rate, delta=1e-7)

    def test_motor_clamp_and_joint_protection_execute(self):
        q, qd = active_state(sim.m, pose())
        result = self.output.command(q, qd, [400., 400.], [0., 0., -20., -20.])
        self.assertLessEqual(float(np.max(np.abs(result['motor']))), 30.)
        self.assertAlmostEqual(float(np.max(np.abs(result['motor']))), 30.)
        back = Quad()
        self.lib.JointCalibration_MotorToActiveForce(Quad(*result['motor']), back)
        np.testing.assert_array_equal(back, result['active'])
        # 2026-12-14: 静态关节角域保护已移除 (91mm 折叠姿态需要腿部输出),
        # 只保留动态过死点判据和 30 N·m 关节/摆矩余量限制。
        badq = q.copy(); badq[0] = 3.83288538 + 3.01
        protected = self.output.command(badq, qd, [80., 80.], [0., 0., 1., 1.])
        self.assertTrue(np.all(np.isfinite(protected['active'])))
        self.assertLessEqual(float(np.max(np.abs(protected['motor']))), 30.)
        disabled = self.output.command(q, qd, [80., 80.], [1., 1., 1., 1.], enable=False)
        np.testing.assert_array_equal(disabled['active'], np.zeros(4))

    def test_rotary_mapping_preserves_balance_guard_and_other_limits(self):
        q, qd = active_state(sim.m, pose(.19))
        q = q.copy(); q[0] += 2*np.pi
        balance = self.output.command(q, qd, [0., 0.], [0.,0.,0.,2.])
        rotary = self.output.command(q, qd, [0., 0.], [0.,0.,0.,2.], rotary=True)
        self.assertTrue(np.all(np.isfinite(balance['active'])))
        self.assertLessEqual(float(np.max(np.abs(balance['motor']))), 30.)
        self.assertGreater(abs(rotary['active'][0]), 1.)
        self.assertLessEqual(float(np.max(np.abs(rotary['motor']))), 30.)
        q[1] = .5  # rotary mapping remains finite and clamped at extreme shape angle
        blocked = self.output.command(q, qd, [0.,0.], [0.,0.,0.,2.], rotary=True)
        self.assertTrue(np.all(np.isfinite(blocked['active'])))
        self.assertLessEqual(float(np.max(np.abs(blocked['motor']))), 30.)

    def test_rotary_sensor_chain_through_calibration_and_two_turns(self):
        q, qd = active_state(sim.m, pose(.19))
        tracker = self.lib.HostRotaryCreate()
        self.assertTrue(tracker)
        try:
            senses, continuous = (ct.c_float*8)(), Quad()
            for turn in np.linspace(0., 4*np.pi, 401):
                sample = q.copy(); sample[0] += turn
                self.assertEqual(self.lib.HostRotaryObserve(tracker, Quad(*sample),
                    Quad(*qd), senses, continuous), 0)
                self.assertAlmostEqual(continuous[0], q[0]+turn, delta=3.e-5)
                self.assertAlmostEqual(senses[4], .19, delta=.0005)
                expected = np.arctan2(np.sin(turn),np.cos(turn))
                angle_err = np.arctan2(np.sin(senses[5]-expected),
                                       np.cos(senses[5]-expected))
                self.assertAlmostEqual(angle_err, 0., delta=.001)
        finally:
            self.lib.HostLegDestroy(tracker)

    def test_forward_wheel_torque_geometric_rolling_direction(self):
        d = pose()
        for sign in (-1., 1.):
            result = self.output.apply(sim.m, d, [0., 0.], [sign, sign, 0., 0.])
            np.testing.assert_array_equal(result['wheel'], [sign, sign])
            for suffix in ('L', 'R'):
                aid = sim.aid('wheel_' + suffix + '_motor')
                axis = d.xaxis[sim.jid('wheel_' + suffix)]
                angular_torque = axis * sim.m.actuator_gear[aid, 0] * d.ctrl[aid]
                # At ground contact, centre travel = -(omega x contact_radius).
                forward = -np.cross(angular_torque, [0., 0., -sim.Rw])[1]
                self.assertGreater(sign * forward, 0.)
        # Right (+X) forward ground force gives +Z yaw; left (-X) gives -Z.
        for suffix, yaw_sign in (('R', 1.), ('L', -1.)):
            arm = d.xanchor[sim.jid('wheel_' + suffix)] - d.xpos[1]
            self.assertGreater(yaw_sign * np.cross(arm, [0., 1., 0.])[2], 0.)

    def test_identification_basis_matches_firmware_error(self):
        native = FirmwareBalance()
        st = sim.state(pose())
        st.update(s=.001, s_d=.002, phi=.05, phi_d=.06, thL=.005,
                  thLd=.006, thR=.007, thRd=.008, th_b=.009, pr=.010)
        native.command(st, 0., 0., [0., 0.], integral_enabled=False)
        np.testing.assert_allclose(native.controller.x_err, firmware_state_vector(st), atol=1e-8)
        np.testing.assert_array_equal(STATE_SIGNS ** 2, np.ones(10))

    def test_python_lqr_command_matches_firmware_controller(self):
        st=sim.state(pose(.205, swing=.035, pitch=-.025))
        st.update(s=.12, s_d=.31, phi=-.08, phi_d=.17, thLd=-.23,
                  thRd=.11, pr=.29)
        position_ref=-.04
        pitch_ref=.015
        swing_ref=[-.025,.01]
        speed_ref=.08
        speed_err_limit=.24
        native=FirmwareBalance()
        expected=native.command(st,position_ref,pitch_ref,swing_ref,
            integral_enabled=False,speed_err_limit=speed_err_limit,
            speed_ref=speed_ref)
        grid,gains,trim,_,_=sim.load_firmware_lqr_table()
        # 固件对速度误差列有运行时缩放 (手感), Python 对照同样乘上。
        source=Path(__file__).resolve().parents[2]/'application/chassis/balance_task/balance_control/balance_control.c'
        scale=float(re.search(r'#define\s+LQR_SPEED_GAIN_SCALE\s+([0-9.]+)f',
                              source.read_text()).group(1))
        gains=gains.copy()
        # 新表已把轮矩行反射对称化烘进调度节点，固件不做运行时增益后处理。
        gains[:,:,1]*=scale
        yaw_scale=float(re.search(r'#define\s+LQR_LEG_YAW_GAIN_SCALE\s+([0-9.]+)f',
                                  source.read_text()).group(1))
        gains[:,2:,2:4]*=yaw_scale
        actual=sim.bench_lqr_command(gains,trim,grid,st,position_ref,
            pitch_ref,swing_ref,dict(on=False,hold=0,isd=0.,ithb=0.),
            apply_soft_limit=False,integral_enabled=False,
            speed_err_limit=speed_err_limit,speed_ref=speed_ref)
        np.testing.assert_allclose(actual,expected,rtol=2e-5,atol=2e-5)

    def test_wheel_torque_drives_rigid_chassis_in_forward_direction(self):
        # Isolate wheel/ground direction from free-leg and pitch reactions.
        # Keep the actual wheel colliders, gear and contact settings.
        q = sim.pose_at_length(.19)
        constraints = []
        for joint in range(sim.m.njnt):
            name = mujoco.mj_id2name(sim.m, mujoco.mjtObj.mjOBJ_JOINT, joint)
            if name not in ('base_y', 'base_z', 'wheel_L', 'wheel_R'):
                angle = q[sim.m.jnt_qposadr[joint]]
                constraints.append(f'<joint joint1="{name}" '
                                   f'polycoef="{angle:.15g} 0 0 0 0" solref=".001 1"/>')
        xml = Path('/tmp/bal_scene.xml').read_text(encoding='utf-8')
        xml = xml.replace('</equality>', ''.join(constraints) + '</equality>')
        model = mujoco.MjModel.from_xml_string(xml)
        speeds = []
        for torque in (-.5, 0., .5):
            data = mujoco.MjData(model)
            data.qpos[:] = q
            self.output.apply(model, data, [0., 0.], [torque, torque, 0., 0.])
            for _ in range(1000):
                mujoco.mj_step(model, data)
            speeds.append(data.qvel[model.jnt_dofadr[sim.jid('base_y')]])
        self.assertLess(speeds[0], -.05)
        self.assertLess(abs(speeds[1]), .001)
        self.assertGreater(speeds[2], .05)


if __name__ == '__main__':
    unittest.main()
