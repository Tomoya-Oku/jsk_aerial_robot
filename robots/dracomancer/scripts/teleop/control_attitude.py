#!/usr/bin/env python3
"""Integrate stick tilt (and, outside tps, both stick buttons for yaw) into a DRAGON CoG target.

gripper/legacy: the left stick tilts and the stick presses rotate yaw.
tps: the right stick tilts toward its direction seen from the camera while it is
switched to attitude control; the left stick and presses belong to the camera.
"""

import time
from threading import Lock

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, UInt8

from retarget.gripper import GripperTF, joystick_axes
from retarget.pose import matrix_rpy, quat_from_euler, quaternion_matrix
from retarget.shape import rotation, rpy_matrix, vector


class ControlAttitude:
    def __init__(self):
        rospy.init_node('control_attitude')
        robot = '/' + rospy.get_param('~robot_name', 'dragon')
        device = rospy.get_param('~device_ns', '/dracomancer').rstrip('/')
        self.enabled = rospy.get_param('~enabled', False)
        self.rate_hz = float(rospy.get_param('~rate', 40.))
        self.joy_timeout = float(rospy.get_param('~joy_timeout', .1))
        self.deadzone = float(rospy.get_param('~deadzone', .05))
        self.wait_after_hover = float(rospy.get_param('~wait_after_hover', 3.))
        cfg = rospy.get_param('~navigation', {})
        default_mode = rospy.get_param('~default_attitude_mode', 'legacy')
        attitude_mode = rospy.get_param('~attitude_mode', default_mode)
        if attitude_mode not in ('gripper', 'tps', 'legacy'):
            raise ValueError('attitude_mode must be gripper, tps or legacy')
        self.tps = attitude_mode == 'tps'
        self.gripper_tf = self.camera_tf = None
        if self.tps:
            self.camera_tf = GripperTF(rospy.get_param('~tps_frame', 'tps_camera'),
                                       rospy.get_param('~gripper_tf_timeout', .25))
        elif attitude_mode == 'gripper':
            left = cfg['gripper']['left']
            self.rotation_axes = joystick_axes(left['rotation_axes'])
            self.gripper_tf = GripperTF(left['frame'], rospy.get_param('~gripper_tf_timeout', .25))
        angular_speed = rospy.get_param('~angular_speed', '')
        if angular_speed == '':
            self.scale = vector(cfg.get('angular_scale', [.3, .3]), 2)
            self.maximum = float(cfg.get('max_angular_speed', self.scale.max()))
        else:
            self.maximum = float(angular_speed)
            if not np.isfinite(self.maximum) or self.maximum <= 0.:
                raise ValueError('angular_speed must be positive and finite')
            self.scale = np.full(2, self.maximum)
        limits = np.asarray(cfg.get('attitude_limits', [[-.5, .5], [-.5, .5], [-np.pi, np.pi]]),
                            dtype=float)
        if (limits.shape != (3, 2) or not np.all(np.isfinite(limits))
                or np.any(limits[:, 0] >= limits[:, 1])):
            raise ValueError('invalid attitude limits')
        if (not np.isfinite(self.maximum) or self.maximum <= 0 or np.any(self.scale <= 0)
                or not 0 <= self.deadzone < 1):
            raise ValueError('invalid joystick attitude scales or deadzone')
        self.low, self.high = limits.T
        self.hovering = False
        self.ready_at = None
        self.odom = None
        self.left_input = None, None
        self.right_input = None, None
        self.right_press = None
        # Set by control_position.py when the right stick press switches to attitude control.
        self.stick_attitude = False
        self.last_step = self.target = None
        self.state_lock = Lock()

        self.publisher = rospy.Publisher(robot + '/target_rotation_motion', Odometry, queue_size=1)
        rospy.Subscriber(robot + '/flight_state', UInt8, self.flight_state, queue_size=1)
        rospy.Subscriber(robot + '/uav/cog/odom', Odometry, self.cog_odom, queue_size=1)
        joy_topic = rospy.get_param('~joy_topic', device + '/joystick/scaled/left')
        right_joy_topic = rospy.get_param('~right_joy_topic', device + '/joystick/scaled/right')
        rospy.Subscriber(joy_topic, Joy, self.joystick, queue_size=1)
        rospy.Subscriber(right_joy_topic, Joy, self.right_joystick, queue_size=1)
        rospy.Subscriber(device + '/enabled', Bool, self.set_enabled, queue_size=1)
        if self.tps:
            rospy.Subscriber(device + '/right_stick_attitude', Bool, self.set_stick_attitude, queue_size=1)

    def set_enabled(self, msg):
        enabled = bool(msg.data)
        with self.state_lock:
            if enabled != self.enabled:
                self.enabled = enabled
                self.ready_at = None

    def set_stick_attitude(self, msg):
        with self.state_lock:
            self.stick_attitude = bool(msg.data)
            # Restart from the measured attitude when the stick is handed over.
            self.target = None

    def flight_state(self, msg):
        hovering = msg.data == 5
        with self.state_lock:
            if hovering != self.hovering:
                self.hovering = hovering
                self.ready_at = None

    def stick(self, msg):
        """Return ((axes, receipt) or None, press receipt or None) for a Joy message."""
        received = time.monotonic()
        pressed = received if msg.buttons and msg.buttons[0] == 1 else None
        try:
            axes = np.clip(vector(msg.axes[:2], 2), -1., 1.)
        except ValueError:
            return None, pressed
        axes[np.abs(axes) < self.deadzone] = 0.
        return (axes, received), pressed

    def joystick(self, msg):
        self.left_input = self.stick(msg)

    def right_joystick(self, msg):
        self.right_input = self.stick(msg)
        self.right_press = self.right_input[1]

    def pressed(self, sample, received):
        return int(sample is not None and 0. <= received - sample <= self.joy_timeout)

    def cog_odom(self, msg):
        self.odom = msg, time.monotonic()

    @staticmethod
    def fresh(sample, now, received, timeout):
        if sample is None:
            return False
        msg, receipt = sample
        return (msg.header.stamp != rospy.Time(0) and received - receipt <= timeout
                and 0 <= (now - msg.header.stamp).to_sec() <= timeout)

    @staticmethod
    def orientation(q):
        return quaternion_matrix([q.x, q.y, q.z, q.w])

    def tilt_rate(self, joy, now, received):
        if joy is None or not 0. <= received - joy[1] <= self.joy_timeout:
            return np.zeros(3)
        x, y = self.scale * joy[0]
        if not (x or y):
            return np.zeros(3)
        if self.camera_tf is not None:
            # Tilt toward the stick direction seen from the camera: forward (+y) rotates about
            # the camera's left axis, right (-x) about its forward axis, both kept horizontal.
            view = self.camera_tf.orientation(now)
            yaw = np.arctan2(view[1, 0], view[0, 0])
            c, s = np.cos(yaw), np.sin(yaw)
            return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]) @ [-x, y, 0.]
        if self.gripper_tf is not None:
            return self.gripper_tf.orientation(now) @ self.rotation_axes @ [x, y]
        return np.array([-y, x, 0.])

    def command(self, now, received):
        if not self.enabled or not self.hovering:
            self.ready_at = self.last_step = self.target = None
            return None
        if self.ready_at is None:
            self.ready_at = received + self.wait_after_hover
            self.last_step = self.target = None
        if received < self.ready_at:
            return None

        odom = self.odom
        joy, left_press = self.left_input
        if self.tps:
            # The left stick and both presses steer the camera; only the right stick tilts.
            joy = self.right_input[0] if self.stick_attitude else None
            left_press = None
        if not self.fresh(odom, now, received, .25):
            self.last_step = None
            return None

        dt = 0. if self.last_step is None else max(0., min((now - self.last_step).to_sec(), 1. / self.rate_hz))
        self.last_step = now
        if not dt:
            return None
        # Presses rotate about world Z. Opposite simultaneous inputs cancel.
        yaw = 0. if self.tps else self.maximum * (self.pressed(left_press, received)
                                                  - self.pressed(self.right_press, received))
        try:
            omega = self.tilt_rate(joy, now, received)
        except ValueError as error:
            # An unavailable gripper TF only prevents the tilt input.
            rospy.logwarn_throttle(3., 'attitude tilt held: %s', error)
            omega = np.zeros(3)
        # A tilted gripper can introduce a vertical component of the tilt direction.
        omega[2] = 0.
        tilt_speed = np.linalg.norm(omega)
        speed = np.hypot(tilt_speed, yaw)
        if speed < 1e-12:
            return None
        step = min(1., self.maximum / speed) * dt
        if self.target is None:
            self.target = self.orientation(odom[0].pose.pose.orientation)
        previous = matrix_rpy(self.target)
        angles = previous.copy()
        if tilt_speed >= 1e-12:
            angles[:2] = matrix_rpy(rotation(omega, tilt_speed * step) @ self.target)[:2]
        # Only the buttons change heading, independently of the tilt decomposition.
        if yaw:
            angles[2] = (previous[2] + yaw * step + np.pi) % (2. * np.pi) - np.pi
        # A measured attitude outside the limits may move toward them without a jump.
        angles = np.clip(angles, np.minimum(self.low, previous), np.maximum(self.high, previous))
        self.target = rpy_matrix(angles)

        msg = Odometry()
        msg.header.stamp, msg.header.frame_id = now, 'cog'
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = quat_from_euler(*angles)
        return msg

    def main(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            # Serialize publishing with enable and flight-state transitions.
            with self.state_lock:
                try:
                    msg = self.command(rospy.Time.now(), time.monotonic())
                except ValueError as error:
                    self.last_step = None
                    rospy.logwarn_throttle(3., 'attitude input held: %s', error)
                    msg = None
                if msg is not None:
                    self.publisher.publish(msg)
            rate.sleep()


if __name__ == '__main__':
    try:
        ControlAttitude().main()
    except rospy.ROSInterruptException:
        pass
