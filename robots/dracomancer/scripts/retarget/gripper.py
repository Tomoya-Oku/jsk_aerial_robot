"""Joystick axis calibration and fresh world-frame gripper attitude."""

import time

import numpy as np
import rospy
import tf2_ros

from retarget.pose import quaternion_matrix

# Same future-stamp allowance as observe.cpp's servo state filter.
FUTURE_SKEW = 0.1


def joystick_axes(axes):
    axes = np.asarray(axes, dtype=float)
    if axes.shape != (2, 3) or not np.allclose(axes @ axes.T, np.eye(2), atol=1e-6):
        raise ValueError('gripper joystick axes must be orthonormal')
    return axes.T


class GripperTF:
    def __init__(self, frame, timeout):
        self.frame = frame
        self.timeout = float(timeout)
        if not np.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('gripper_tf_timeout must be positive')
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)

    def orientation(self, now):
        try:
            transform = self.buffer.lookup_transform('world', self.frame, rospy.Time(0))
        except tf2_ros.TransformException as error:
            raise ValueError(str(error)) from error
        stamp = transform.header.stamp
        # Spinal servo stamps jitter about +-0.1 s around Gazebo time, and observe
        # already accepts samples up to 0.1 s ahead. Rejecting every future stamp
        # here drops about half of the arm TF, so allow the same skew.
        fresh = -FUTURE_SKEW <= (now - stamp).to_sec() <= self.timeout
        # The physical arm can publish wall-time TF alongside a Gazebo DRAGON.
        if not rospy.rostime.is_wallclock():
            fresh = fresh or -FUTURE_SKEW <= time.time() - stamp.to_sec() <= self.timeout
        if not stamp or not now or not fresh:
            raise ValueError('stale gripper transform for ' + self.frame)
        q = transform.transform.rotation
        return quaternion_matrix([q.x, q.y, q.z, q.w])
