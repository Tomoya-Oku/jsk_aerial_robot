"""Rotation conversions shared by the Dracomancer controllers (pure numpy).

RPY follows the ROS convention: R = Rz(yaw) * Ry(pitch) * Rx(roll).
Quaternions are ordered [x, y, z, w] as in geometry_msgs.
"""

import numpy as np


def _finite(value, size, name):
    result = np.asarray(value, dtype=float).reshape(-1)
    if result.shape != (size,) or not np.all(np.isfinite(result)):
        raise ValueError("expected %d finite values for %s" % (size, name))
    return result


def rotation(axis, angle):
    """Axis-angle rotation matrix (Rodrigues); the axis need not be unit length."""
    axis = _finite(axis, 3, "axis")
    norm = np.linalg.norm(axis)
    if not np.isfinite(angle) or norm < 1e-12:
        raise ValueError("invalid axis or angle")
    x, y, z = axis / norm
    k = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + np.sin(angle) * k + (1. - np.cos(angle)) * k.dot(k)


def quat_from_euler(roll, pitch, yaw):
    """RPY to an [x, y, z, w] quaternion."""
    roll, pitch, yaw = _finite([roll, pitch, yaw], 3, "rpy")
    cr, sr = np.cos(roll / 2.), np.sin(roll / 2.)
    cp, sp = np.cos(pitch / 2.), np.sin(pitch / 2.)
    cy, sy = np.cos(yaw / 2.), np.sin(yaw / 2.)
    return np.array([sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy,
                     cr * cp * cy + sr * sp * sy])


def quaternion_matrix(xyzw):
    """Rotation matrix of an [x, y, z, w] quaternion (normalized first)."""
    q = _finite(xyzw, 4, "quaternion")
    norm = np.linalg.norm(q)
    if norm < 1e-9:
        raise ValueError("invalid orientation")
    x, y, z, w = q / norm
    return np.array([
        [1. - 2. * (y * y + z * z), 2. * (x * y - z * w), 2. * (x * z + y * w)],
        [2. * (x * y + z * w), 1. - 2. * (x * x + z * z), 2. * (y * z - x * w)],
        [2. * (x * z - y * w), 2. * (y * z + x * w), 1. - 2. * (x * x + y * y)]])


def rpy_matrix(rpy):
    """RPY to a rotation matrix."""
    return quaternion_matrix(quat_from_euler(*_finite(rpy, 3, "rpy")))


def matrix_rpy(r):
    """Rotation matrix to RPY; at gimbal lock roll is set to zero."""
    r = np.asarray(r, dtype=float)
    if r.shape != (3, 3):
        raise ValueError("expected a 3x3 rotation matrix")
    horizontal = np.hypot(r[0, 0], r[1, 0])
    pitch = np.arctan2(-r[2, 0], horizontal)
    if horizontal < 1e-9:
        return np.array([0., pitch, np.arctan2(-r[0, 1], r[1, 1])])
    return np.array([np.arctan2(r[2, 1], r[2, 2]), pitch, np.arctan2(r[1, 0], r[0, 0])])
