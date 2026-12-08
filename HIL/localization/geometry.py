"""Rigid body pose conversion independent of ROS; quaternions are x,y,z,w."""
import numpy as np
from scipy.spatial.transform import Rotation


def base_pose(position, quaternion, covariance, translation, rotation):
    body = Rotation.from_quat(quaternion)
    lever = body.apply(translation)
    xyz = np.asarray(position) + lever
    quat = (body * Rotation.from_quat(rotation)).as_quat()
    # ROS pose orientation covariance is expressed about fixed/world axes.
    x, y, z = lever
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    jacobian = np.eye(6)
    jacobian[:3, 3:] = -skew
    cov = jacobian @ np.asarray(covariance).reshape(6, 6) @ jacobian.T
    return xyz, quat, cov.ravel().tolist()


def start_base_origin(translation, rotation):
    """Pose of the body frame in base_link: the inverse of the body-to-base mount.

    With the body at its initial pose this is also the pose of FAST-LIO's
    world frame expressed in the base_link frame at startup.
    """
    inverse = Rotation.from_quat(rotation).inv()
    return -inverse.apply(translation), inverse.as_quat()


def rebase_pose(position, quaternion, covariance, origin_translation, origin_rotation):
    """Express a pose and its covariance in a frame in which the pose's
    current parent frame sits at the given origin translation/rotation."""
    origin = Rotation.from_quat(origin_rotation)
    xyz = origin.apply(position) + np.asarray(origin_translation)
    quat = (origin * Rotation.from_quat(quaternion)).as_quat()
    block = np.zeros((6, 6))
    block[:3, :3] = block[3:, 3:] = origin.as_matrix()
    cov = block @ np.asarray(covariance).reshape(6, 6) @ block.T
    return xyz, quat, cov.ravel().tolist()
