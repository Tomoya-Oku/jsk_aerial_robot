"""Rotation conversions shared by the DRAGON pose controllers."""

import numpy as np

from . import _shape_kernel


def quat_from_euler(roll, pitch, yaw):
    return np.asarray(_shape_kernel.euler_quaternion(np.asarray([roll, pitch, yaw], dtype=float)))


def quaternion_matrix(xyzw):
    return np.asarray(_shape_kernel.quaternion_matrix(np.ascontiguousarray(xyzw, dtype=float))).reshape(3, 3)


def matrix_rpy(r):
    return np.asarray(_shape_kernel.matrix_rpy(np.ascontiguousarray(r, dtype=float)))
