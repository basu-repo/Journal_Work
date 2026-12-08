import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from localization.geometry import base_pose, rebase_pose, start_base_origin


def matrix(xyz, quat):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = Rotation.from_quat(quat).as_matrix(), xyz
    return out


MOUNT_T = [-0.23, 0.05, -0.18]
MOUNT_Q = Rotation.from_euler('zyx', [0.4, -0.2, 0.1]).as_quat()


class AdapterGeometryTests(unittest.TestCase):
    def test_body_offset_rotates_with_heading(self):
        xyz, q, cov = base_pose([1,2,0], [0,0,2**-.5,2**-.5], np.eye(6).ravel(),
                                [1,0,0], [0,0,0,1])
        np.testing.assert_allclose(xyz, [1,3,0], atol=1e-12)
        self.assertAlmostEqual(sum(q*q), 1.)
        self.assertGreater(np.asarray(cov).reshape(6,6)[0,0], 1.)

    def test_identity_calibration_preserves_pose_covariance(self):
        xyz, q, cov = base_pose([1,2,3], [0,0,0,1], np.eye(6).ravel(),
                                [0,0,0], [0,0,0,1])
        np.testing.assert_allclose(xyz, [1,2,3])
        np.testing.assert_allclose(q, [0,0,0,1])
        np.testing.assert_allclose(cov, np.eye(6).ravel())

    def start_frame_pose(self, position, quaternion, covariance):
        origin = start_base_origin(MOUNT_T, MOUNT_Q)
        return origin, rebase_pose(*base_pose(position, quaternion, covariance,
                                              MOUNT_T, MOUNT_Q), *origin)

    def test_base_link_starts_at_origin_for_nontrivial_mount(self):
        _, (xyz, q, _) = self.start_frame_pose([0,0,0], [0,0,0,1], np.eye(6).ravel())
        np.testing.assert_allclose(xyz, [0,0,0], atol=1e-12)
        np.testing.assert_allclose(np.abs(q), [0,0,0,1], atol=1e-12)

    def test_later_pose_is_mount_inverse_times_body_pose_times_mount(self):
        p, r = [3., -1., .5], Rotation.from_euler('zyx', [1.1, .3, -.2]).as_quat()
        origin, (xyz, q, _) = self.start_frame_pose(p, r, np.eye(6).ravel())
        mount = matrix(MOUNT_T, MOUNT_Q)
        np.testing.assert_allclose(matrix(*origin), np.linalg.inv(mount), atol=1e-12)
        expected = np.linalg.inv(mount) @ matrix(p, r) @ mount
        np.testing.assert_allclose(matrix(xyz, q), expected, atol=1e-12)

    def test_rebase_rotates_covariance_blocks(self):
        cov = np.diag([1., 2., 3., 4., 5., 6.])
        turn = Rotation.from_euler('z', np.pi/2)
        _, _, out = rebase_pose([1,0,0], [0,0,0,1], cov.ravel(), [0,0,0], turn.as_quat())
        np.testing.assert_allclose(np.diag(np.asarray(out).reshape(6,6)),
                                   [2., 1., 3., 5., 4., 6.], atol=1e-12)
