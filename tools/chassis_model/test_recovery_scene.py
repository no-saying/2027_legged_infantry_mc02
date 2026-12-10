"""Verify the six-DOF fixture exposes the firmware's attitude convention."""
import unittest
import numpy as np
import mujoco
from recovery_scene import RecoveryScene


class RecoverySceneTests(unittest.TestCase):
    def test_pitch_is_invariant_to_yaw(self):
        for yaw in (0., np.pi / 2, np.pi):
            scene = RecoveryScene(pitch=.2, yaw=yaw, lengths=(.25,.25))
            self.assertAlmostEqual(scene.sensors()[0]['th_b'], .2, places=6)

    def test_wheel_base_contact_not_excluded(self):
        scene = RecoveryScene(lengths=(.115,.115))
        body = scene.base
        base_geom = next(i for i in range(scene.model.ngeom)
                         if scene.model.geom_bodyid[i] == body and scene.model.geom_contype[i])
        pairs = {(scene.data.contact[i].geom1, scene.data.contact[i].geom2)
                 for i in range(scene.data.ncon)}
        for wheel in scene.wheel_geoms:
            self.assertTrue((wheel,base_geom) in pairs or (base_geom,wheel) in pairs)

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
