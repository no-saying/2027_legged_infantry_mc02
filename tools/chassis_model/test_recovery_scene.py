"""Verify the six-DOF fixture exposes the firmware's attitude convention."""
import unittest
import numpy as np
import mujoco
from recovery_scene import RecoveryScene


class RecoverySceneTests(unittest.TestCase):
    def test_specific_acceleration_includes_contact_and_gravity_once(self):
        scene = RecoveryScene(pitch=.2, roll=.1, lengths=(.25,.25))
        for lift in (0.,2.):
            scene.data.qpos[2] += lift
            scene.data.qvel[:] = 0.
            mujoco.mj_forward(scene.model, scene.data)
            r = scene.data.xmat[scene.base].reshape(3,3)
            # With zero angular velocity, the free root's translational
            # acceleration is the acceleration of the chassis origin.
            body_specific = r.T @ (scene.data.qacc[:3] - scene.model.opt.gravity)
            expected = body_specific[[1,0,2]] * [1.,-1.,1.]
            np.testing.assert_allclose(scene.sensors()[5], expected, atol=1e-8)
            if lift:
                np.testing.assert_allclose(expected, 0., atol=1e-7)

    def test_gyro_uses_chassis_axes_instead_of_cad_inertia_axes(self):
        scene = RecoveryScene(pitch=.2, roll=.1, yaw=.8, lengths=(.25,.25))
        # Free-joint angular rates are expressed in the chassis frame. CAD
        # principal inertia axes are rotated and must not rotate this sensor.
        for rate, expected in (((1.,0.,0.), (0.,-1.,0.)),
                               ((0.,1.,0.), (1.,0.,0.)),
                               ((0.,0.,1.), (0.,0.,1.))):
            scene.data.qvel[:] = 0.
            scene.data.qvel[3:6] = rate
            mujoco.mj_forward(scene.model, scene.data)
            st,_,_,_,gyro,*_ = scene.sensors()
            np.testing.assert_allclose(gyro, expected, atol=1e-12)
            self.assertAlmostEqual(st['pr'], rate[0], places=12)
            self.assertAlmostEqual(st['phi_d'], rate[2], places=12)

    def test_pitch_is_invariant_to_yaw(self):
        for yaw in (0., np.pi / 2, np.pi):
            scene = RecoveryScene(pitch=.2, yaw=yaw, lengths=(.25,.25))
            self.assertAlmostEqual(scene.sensors()[0]['th_b'], .2, places=6)

    def test_wheel_base_contact_not_excluded(self):
        # Deliberately overlapping at the minimum tests real pair admission;
        # the selected 150 mm target must be clear (separate regression).
        scene = RecoveryScene(lengths=(.100,.100))
        base_geoms = {i for i in range(scene.model.ngeom)
                      if scene.model.geom_bodyid[i] == scene.base and scene.model.geom_contype[i]}
        pairs = {(c.geom1,c.geom2) for c in scene.data.contact}
        for wheel in scene.wheel_geoms:
            self.assertTrue(any((wheel,g) in pairs or (g,wheel) in pairs for g in base_geoms))

    def test_short_legs_have_no_false_wheel_base_contact(self):
        scene = RecoveryScene(lengths=(.150,.150))
        scene.data.qpos[2] += 1.
        mujoco.mj_forward(scene.model, scene.data)
        for c in scene.data.contact:
            self.assertFalse(scene.base in (scene.model.geom_bodyid[c.geom1],
                                            scene.model.geom_bodyid[c.geom2]) and
                             any(g in scene.wheel_geoms for g in (c.geom1,c.geom2)))

    def test_short_leg_wheel_base_contact_is_left_right_symmetric(self):
        def wheel_base_hits(length):
            scene = RecoveryScene(lengths=(length,length), swings=(-.2,-.2))
            scene.data.qpos[2] += 1.
            mujoco.mj_forward(scene.model, scene.data)
            hits = []
            for wheel in scene.wheel_geoms:
                hits.append(any(
                    wheel in (c.geom1,c.geom2) and
                    scene.base == scene.model.geom_bodyid[
                        c.geom2 if c.geom1 == wheel else c.geom1]
                    for c in scene.data.contact))
            return hits
        # At 110 mm the exact CAD is clear both sides; by 100 mm both wheels
        # reach the chassis. A false left convex hull used to contact at 120 mm.
        self.assertEqual(wheel_base_hits(.110), [False, False])
        self.assertEqual(wheel_base_hits(.100), [True, True])

    def test_wheel_body_collision_is_not_reported_as_floor_support(self):
        scene = RecoveryScene(lengths=(.100,.100))
        # Retain the overlapping wheel/body contacts but lift the whole robot.
        scene.data.qpos[2] += 1.
        mujoco.mj_forward(scene.model, scene.data)
        self.assertGreater(scene.data.ncon, 0)
        values = scene.sensors()
        self.assertEqual(values[-2], [False, False])
        np.testing.assert_array_equal(values[-1], [0., 0.])

    def test_attitude_matches_firmware_matrix_form_even_when_inverted(self):
        # IMU axes: X forward (CAD Y), Y left (CAD -X), Z up.
        axes = np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
        for pitch, roll, yaw in ((0.,0.,0.), (.4,.7,.8),
                                 (-1.2,2.2,-.5), (0.,np.pi,0.)):
            scene = RecoveryScene(pitch=pitch, roll=roll, yaw=yaw)
            st,_,_,measured_roll,*_ = scene.sensors()
            r = scene.data.xmat[scene.base].reshape(3,3)
            imu = axes.T @ r @ axes
            expected_pitch = -np.arctan2(-imu[2,0],imu[2,2])
            expected_roll = np.arctan2(imu[2,1],imu[2,2])
            self.assertAlmostEqual(st['th_b'], expected_pitch, places=7)
            self.assertAlmostEqual(measured_roll, expected_roll, places=7)


if __name__ == '__main__':
    unittest.main()
