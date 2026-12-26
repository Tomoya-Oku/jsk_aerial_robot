#!/usr/bin/env python3
"""Combine stick tilt and optional operator heading into a DRAGON CoG target.

gripper/legacy: the left stick controls roll and pitch.
tps: the right stick tilts toward its direction seen from the camera while it is
switched to attitude control; the left stick and presses belong to the camera.
"""

import time
from threading import Lock

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from spinal.msg import Imu
from std_msgs.msg import Bool, Float64, UInt8

from retarget.gripper import GripperTF, joystick_axes
from retarget.pose import matrix_rpy, quat_from_euler, quaternion_matrix
from retarget.shape import rotation, rpy_matrix, vector


class ControlAttitude:
    YAW_RESET_HOLD = 1.0  # seconds of continuous overlap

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
        self.enable_imu_yaw = not self.tps and rospy.get_param('~enable_imu_yaw', True) is True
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
        self.joy = None
        # Capture the first valid samples independently, even before HOVER.
        self.imu = self.initial_imu = self.initial_yaw = None
        self.pressed_at = {}
        self.both_since = None
        self.resetting_yaw = False
        # Set by control_position.py when the right stick press switches to attitude control.
        self.stick_attitude = False
        self.last_step = self.target = None
        self.state_lock = Lock()

        self.publisher = rospy.Publisher(robot + '/target_rotation_motion', Odometry, queue_size=1)
        rospy.Subscriber(robot + '/flight_state', UInt8, self.flight_state, queue_size=1)
        rospy.Subscriber(robot + '/uav/cog/odom', Odometry, self.cog_odom, queue_size=1)
        right_topic = rospy.get_param('~right_joy_topic', device + '/joystick/scaled/right')
        joy_topic = right_topic if self.tps else rospy.get_param('~joy_topic', device + '/joystick/scaled/left')
        if self.enable_imu_yaw:
            self.imu_yaw_pub = rospy.Publisher(device + '/imu/yaw', Float64, queue_size=1)
            rospy.Subscriber(rospy.get_param('~imu_topic', device + '/imu'), Imu, self.imu_cb, queue_size=1)
            rospy.Subscriber(right_topic, Joy, self.joystick, callback_args='right', queue_size=1)
        rospy.Subscriber(joy_topic, Joy, self.joystick, callback_args='right' if self.tps else 'left', queue_size=1)
        rospy.Subscriber(device + '/enabled', Bool, self.set_enabled, queue_size=1)
        if self.tps:
            rospy.Subscriber(device + '/right_stick_attitude', Bool, self.set_stick_attitude, queue_size=1)

    def set_enabled(self, msg):
        enabled = bool(msg.data)
        with self.state_lock:
            if enabled != self.enabled:
                self.enabled = enabled
                self.ready_at = None
                self.pressed_at.clear()
                self.both_since = None
                self.resetting_yaw = False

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

    def joystick(self, msg, side='left'):
        try:
            axes = np.clip(vector(msg.axes[:2], 2), -1., 1.)
            axes[np.abs(axes) < self.deadzone] = 0.
        except ValueError:
            axes = None
        with self.state_lock:
            receipt = time.monotonic()
            if self.tps or side == 'left':
                self.joy = None if axes is None else (axes, receipt)
            if not self.enable_imu_yaw or not self.enabled:
                return
            # A gap in either stream breaks the hold, even if the next sample is pressed.
            was_pressed = self.both_pressed(receipt)
            if (axes is not None and msg.buttons and msg.buttons[0] == 1
                    and self.sensor_fresh(msg.header.stamp, rospy.Time.now(), self.joy_timeout)):
                self.pressed_at[side] = receipt
            else:
                self.pressed_at.pop(side, None)
            pressed = self.both_pressed(receipt)
            if not (was_pressed and pressed):
                self.both_since = receipt if pressed else None
                self.resetting_yaw = False

    def both_pressed(self, receipt):
        return len(self.pressed_at) == 2 and receipt - min(self.pressed_at.values()) <= self.joy_timeout

    def cog_odom(self, msg):
        receipt = time.monotonic()
        sample = msg, receipt
        with self.state_lock:
            self.odom = sample
            if self.enable_imu_yaw and self.initial_yaw is None and self.fresh(sample, rospy.Time.now(), receipt, .25):
                try:
                    self.initial_yaw = matrix_rpy(self.orientation(msg.pose.pose.orientation))[2]
                except ValueError:
                    return

    def imu_cb(self, msg):
        with self.state_lock:
            receipt = time.monotonic()
            now = rospy.Time.now()
            self.imu = msg, receipt
            orientation = self.imu_orientation(now, receipt)
            if orientation is None:
                return
            if self.initial_imu is None:
                self.initial_imu = orientation
                rospy.loginfo('Captured operator IMU yaw reference')
            self.update_yaw_reference(orientation, now, receipt)
            yaw = self.relative_imu_yaw(orientation)
        # Record operator input even before HOVER and while the target is stationary.
        if yaw is not None:
            self.imu_yaw_pub.publish(Float64(data=yaw))

    def update_yaw_reference(self, orientation, now, receipt):
        if (self.both_since is None or receipt - self.both_since < self.YAW_RESET_HOLD
                or not self.both_pressed(receipt) or not self.fresh(self.odom, now, receipt, .25)):
            return
        # Hold the commanded heading while the operator turns back. Using
        # measured yaw during tracking would pull the target backwards.
        if not self.resetting_yaw:
            reference = self.target
            if reference is None:
                try:
                    reference = self.orientation(self.odom[0].pose.pose.orientation)
                except ValueError:
                    return
            self.initial_yaw = matrix_rpy(reference)[2]
            self.resetting_yaw = True
            rospy.loginfo('IMU yaw reset: holding heading until stick release')
        self.initial_imu = orientation

    @staticmethod
    def sensor_fresh(stamp, now, timeout):
        # Spinal may use wall time alongside Gazebo. Allow small clock skew.
        if not stamp:
            return False
        if -.05 <= (now - stamp).to_sec() <= timeout:
            return True
        return not rospy.rostime.is_wallclock() and -.05 <= time.time() - stamp.to_sec() <= timeout

    def imu_orientation(self, now, received):
        sample = self.imu
        if sample is None:
            return None
        msg, receipt = sample
        if not self.sensor_fresh(msg.stamp, now, .25) or received - receipt > .25:
            return None
        try:
            return quaternion_matrix(msg.quaternion)
        except ValueError:
            return None

    def relative_imu_yaw(self, orientation):
        # Cancel the fixed IMU mounting rotation before extracting the
        # vertical twist. Even a vertically mounted board can track yaw.
        delta = orientation @ self.initial_imu.T
        sine, cosine = delta[1, 0] - delta[0, 1], delta[0, 0] + delta[1, 1]
        if np.hypot(sine, cosine) < 1e-6:
            return None
        return np.arctan2(sine, cosine)

    def yaw_rate(self, now, received, heading, dt):
        """Track world-Z rotation from the current reference with a bounded rate."""
        if not dt or self.initial_imu is None or self.initial_yaw is None:
            return 0.
        orientation = self.imu_orientation(now, received)
        if orientation is None:
            return 0.
        yaw = self.relative_imu_yaw(orientation)
        if yaw is None:
            return 0.
        error = (self.initial_yaw + yaw - heading + np.pi) % (2. * np.pi) - np.pi
        return np.clip(error / dt, -self.maximum, self.maximum)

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
        joy = self.joy if not self.tps or self.stick_attitude else None
        if not self.fresh(odom, now, received, .25):
            self.last_step = None
            return None

        dt = 0. if self.last_step is None else max(0., min((now - self.last_step).to_sec(), 1. / self.rate_hz))
        self.last_step = now
        target = self.target if self.target is not None else self.orientation(odom[0].pose.pose.orientation)
        previous = matrix_rpy(target)
        yaw = self.yaw_rate(now, received, previous[2], dt) if self.enable_imu_yaw else 0.
        if self.initial_imu is not None and self.initial_yaw is not None:
            # Use the same starting attitude even if odometry fluctuates before the first turn.
            self.target = target
        if not dt:
            return None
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
        angles = previous.copy()
        if tilt_speed >= 1e-12:
            angles[:2] = matrix_rpy(rotation(omega, tilt_speed * step) @ target)[:2]
        # Tilt must not change the commanded heading.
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
