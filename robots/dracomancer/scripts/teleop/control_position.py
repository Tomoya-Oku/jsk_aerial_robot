#!/usr/bin/env python3
"""DRAGON position and reference-point compensation."""
import json
import math
import time
from pathlib import Path
from threading import Thread

import numpy as np
import roslib.packages
import rospy
import yaml
from aerial_robot_msgs.msg import FlightNav
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String, UInt8

from retarget.contacts import ContactModel, anchor_position
from retarget.gripper import GripperTF, joystick_axes
from retarget.pose import quaternion_matrix
from retarget.shape import DRAGON_JOINTS, vector


class GripperControl:
    def __init__(self, axes, linear, maximum, max_vertical):
        self.axes = joystick_axes(axes)
        self.linear = vector(linear, 2)
        self.maximum = self.linear.max() if maximum is None else float(maximum)
        self.max_vertical = float(max_vertical)
        if (np.any(self.linear <= 0) or not np.all(np.isfinite([self.maximum, self.max_vertical]))
                or min(self.maximum, self.max_vertical) <= 0):
            raise ValueError('positive gripper translation scales and speed limits required')

    def velocity(self, orientation, axes, vertical=None, *, allow_stick_z=True):
        velocity = orientation @ self.axes @ (self.linear * np.clip(axes, -1., 1.))
        velocity[np.abs(velocity) < 1e-9] = 0.
        if not allow_stick_z:
            # Remove tilt only after transforming into world coordinates. Reserve
            # the button speed first so diagonal input cannot slow an ascent.
            limit = min(self.maximum, self.max_vertical)
            velocity[2] = np.clip(vertical if vertical is not None else 0., -limit, limit)
            xy_limit = math.sqrt(max(0., self.maximum**2 - velocity[2]**2))
            xy_speed = np.linalg.norm(velocity[:2])
            if xy_speed > xy_limit:
                velocity[:2] *= xy_limit / xy_speed
            return velocity
        # A tilted gripper must never reverse a requested ascent or descent.
        if vertical is not None:
            velocity[2] = vertical
        # Uniform scaling keeps the command parallel to the stick direction.
        ratio = max(1., np.linalg.norm(velocity) / self.maximum, abs(velocity[2]) / self.max_vertical)
        return velocity / ratio


class ControlPose:
    """Convert the right stick and both buttons into a DRAGON FlightNav velocity command.

    navigation_mode:
        gripper : stick directions follow the right gripper frame (TF).
        tps     : stick directions follow the third-person camera (TF frame tps_camera);
                  forward moves along the view. The stick press toggles the stick
                  between position and attitude control.
        legacy  : joystick axes are used directly as world-frame velocity.
    """

    def __init__(self):
        rospy.init_node("control_position")

        self.robot_name = rospy.get_param("~robot_name", "dragon")
        self.device_ns = rospy.get_param("~device_ns", "/dracomancer").rstrip("/")
        self.joy_topic = rospy.get_param("~joy_topic", self.device_ns + "/joystick/scaled/right")
        self.rate_hz = rospy.get_param("~rate", 40.0)
        self.wait_after_hover = rospy.get_param("~wait_after_hover", 3.0)
        # Stop on stale joystick input by default, matching control_attitude.py.
        self.joy_timeout = float(rospy.get_param("~joy_timeout", 0.1))
        self.right_input = None
        self.left_press = None

        self.enabled = self.parse_bool_param(rospy.get_param("~enabled", False), False)
        self.mode_topic = rospy.get_param("~mode_topic", self.device_ns + "/enabled")

        # ----- navigation target: COG or BASELINK -----
        nav_target = str(rospy.get_param("~nav_target", "cog")).lower()
        self.nav_target = FlightNav.BASELINK if nav_target == "baselink" else FlightNav.COG

        # Msgs
        self.flight_nav = FlightNav()
        self.flight_nav.control_frame = FlightNav.WORLD_FRAME
        self.flight_nav.target = self.nav_target
        self.flight_nav.pos_xy_nav_mode = FlightNav.POS_VEL_MODE
        self.flight_nav.pos_z_nav_mode = FlightNav.POS_VEL_MODE
        self.flight_nav.yaw_nav_mode = FlightNav.NO_NAVIGATION
        self.flight_nav.roll_nav_mode = FlightNav.NO_NAVIGATION
        self.flight_nav.pitch_nav_mode = FlightNav.NO_NAVIGATION
        # Velocity-only navigation is the standard teleoperation mode.
        if rospy.get_param("~velocity_only", True):
            # VEL_MODE integrates velocity into the existing hover target in
            # FlightNavigator. POS_VEL_MODE would overwrite position with zero.
            self.flight_nav.pos_xy_nav_mode = FlightNav.VEL_MODE
            self.flight_nav.pos_z_nav_mode = FlightNav.VEL_MODE

        # The physical input device can control a simulated DRAGON.
        self.simulation_param = '/' + self.robot_name.strip('/') + '/is_simulation'
        self.pos_limit = rospy.get_param("~pos_limit", True)
        ## Position in Room-0066
        self.LIMIT_X = [-1.3, 2.0]
        self.LIMIT_Y = [-1.6, 1.6]
        self.LIMIT_Z = [0.3, 1.2]

        # Joystick
        ## Scaling for Joystick (negative means inverted)
        self.scale_x = rospy.get_param("~scale_x", 1.0)
        self.scale_y = rospy.get_param("~scale_y", 1.0)
        self.scale_z = rospy.get_param("~scale_z", 1.0)
        self.axis_x = rospy.get_param("~axis_x", 0)
        self.axis_y = rospy.get_param("~axis_y", 1)
        self.axis_z = rospy.get_param("~axis_z", 2)
        self.xy_vel = rospy.get_param("~xy_vel", 0.3)
        self.z_vel = rospy.get_param("~z_vel", 0.2)
        linear_speed = rospy.get_param('~linear_speed', '')
        self.linear_speed = None
        if linear_speed != '':
            self.linear_speed = float(linear_speed)
            if not math.isfinite(self.linear_speed) or self.linear_speed <= 0.:
                raise ValueError('linear_speed must be positive and finite')
            self.xy_vel = self.z_vel = self.linear_speed
        ## Deadzone for Joystick
        self.deadzone = rospy.get_param("~deadzone", 0.05)
        self.warned_missing_z_axis = False
        self.robot_pose = None
        self.robot_hovering = False
        self.robot_landing = False
        self.wait_flag = False
        self.pose_active_prev = False

        # Publishers
        self.nav_pub = rospy.Publisher('/'+self.robot_name + "/uav/nav", FlightNav, queue_size=1)

        # Subscribers
        self.robot_flight_state_sub = rospy.Subscriber('/'+self.robot_name+'/flight_state', UInt8, self.robot_flight_state_cb)
        self.robot_pos_sub = rospy.Subscriber('/'+self.robot_name+'/mocap/pose', PoseStamped, self.robot_pos_cb)
        self.mode_sub = rospy.Subscriber(self.mode_topic, Bool, self.enabled_cb, queue_size=1)
        self.init_anchor()
        default_mode = rospy.get_param('~default_navigation_mode', 'gripper')
        self.navigation_mode = rospy.get_param('~navigation_mode', default_mode)
        self.allow_stick_z = rospy.get_param('~allow_stick_z', True)
        if self.navigation_mode not in ('gripper', 'tps', 'legacy'):
            raise ValueError('navigation_mode must be gripper, tps or legacy')
        self.navigation_config = rospy.get_param('~navigation', {})
        if self.linear_speed is None:
            self.linear_scale = self.navigation_config.get('linear_scale', [.3, .3])
            self.max_linear_speed = self.navigation_config.get('max_linear_speed')
        else:
            self.linear_scale = [self.linear_speed, self.linear_speed]
            self.max_linear_speed = self.linear_speed
        # The right stick press switches it to attitude control (tps only); control_attitude.py follows.
        self.stick_attitude = False
        self.stick_pressed = False
        # Tilting the stick can trigger its button, so count presses only near the center.
        self.press_tilt = rospy.get_param('~press_tilt', .25)
        self.stick_mode_pub = rospy.Publisher(self.device_ns + '/right_stick_attitude', Bool,
                                              queue_size=1, latch=True)
        if self.navigation_mode == 'gripper':
            gripper = self.navigation_config.get('gripper')
            if gripper is None:
                # rosrun has no launch file to load the device's calibrated axes.
                path = Path(roslib.packages.get_pkg_dir('dracomancer')) / 'config/device/gripper.yaml'
                gripper = yaml.safe_load(path.read_text(encoding='utf-8'))
            self.gripper = GripperControl(gripper['axes'], self.linear_scale, self.max_linear_speed, self.z_vel)
            self.gripper_tf = GripperTF(gripper['frame'], rospy.get_param('~gripper_tf_timeout', .25))
        elif self.navigation_mode == 'tps':
            # Camera frame: +X along the view, +Y to the left. Left deflection (positive
            # axis 0) moves left; forward deflection (positive axis 1) moves along the view.
            self.gripper = GripperControl([[0., 1., 0.], [1., 0., 0.]], self.linear_scale,
                                          self.max_linear_speed, self.z_vel)
            self.gripper_tf = GripperTF(rospy.get_param('~tps_frame', 'tps_camera'),
                                        rospy.get_param('~gripper_tf_timeout', .25))
            self.stick_mode_pub.publish(Bool(False))
        # Track reception separately from stick commands, which are cleared outside HOVER.
        self.joy_received = {'right': None, 'left': None}
        self.js_calibrated_sub = rospy.Subscriber(self.joy_topic, Joy, self.joystick_calib_cb, queue_size=1)
        if self.allow_joystick:
            left_topic = rospy.get_param('~left_joy_topic', self.device_ns + '/joystick/scaled/left')
            self.left_sub = rospy.Subscriber(left_topic, Joy, self.left_joystick, queue_size=1)

        # Logger
        rospy.loginfo("robot_name: %s", self.robot_name)
        rospy.loginfo("enabled: %s, mode_topic: %s", self.enabled, self.mode_topic)
        rospy.loginfo("navigation_mode: %s", self.navigation_mode)
        rospy.loginfo("joy_topic: %s", self.joy_topic)
        rospy.loginfo("nav_target: %s", "baselink" if self.nav_target == FlightNav.BASELINK else "cog")

    @staticmethod
    def parse_bool_param(value, default=False):
        if isinstance(value, bool):
            return value
        if isinstance(value, (int, float)):
            return bool(value)
        text = str(value).strip().lower()
        if text == "true":
            return True
        if text == "false":
            return False
        rospy.logwarn("invalid enabled value '%s', use %s", value, default)
        return default

    def enabled_cb(self, msg):
        enabled = bool(msg.data)
        if enabled != self.enabled:
            rospy.loginfo("enabled: %s -> %s", self.enabled, enabled)
            self.enabled = enabled
            if not enabled:
                self.publish_zero_nav()
            self.right_input = self.left_press = None

    def robot_flight_state_cb(self, msg):
        # Only HOVER permits joystick motion; landing must not accept motion.
        self.robot_hovering = int(msg.data) == 5
        self.robot_landing = int(msg.data) == 6
        if not self.robot_hovering:
            self.wait_flag = False
            self.anchor_reference = self.anchor_last = None

    def robot_pos_cb(self, msg):
        self.robot_pose = msg

    def get_axis(self, data, idx):
        if idx < 0 or idx >= len(data):
            if idx == self.axis_z and not self.warned_missing_z_axis:
                rospy.logwarn("joystick z axis index %d is not available; z command is fixed to zero", idx)
                self.warned_missing_z_axis = True
            return 0.0
        v = float(data[idx])
        if not math.isfinite(v):
            return 0.0
        if idx == 0:
            v *= self.scale_x
        elif idx == 1:
            v *= self.scale_y
        elif idx == 2:
            v *= self.scale_z
        return 0.0 if abs(v) < self.deadzone else v

    def monitor_joysticks(self):
        # Wall time also detects a missing bridge before Gazebo starts publishing /clock.
        started = time.monotonic()
        missing = set()
        while not rospy.is_shutdown():
            now = time.monotonic()
            for side, sub in (('right', self.js_calibrated_sub), ('left', self.left_sub)):
                last = self.joy_received[side]
                stale = now - started >= 3. if last is None else now - last >= 1.
                if stale and side not in missing:
                    missing.add(side)
                    reason = 'no connected publisher' if not sub.get_num_connections() else 'no valid Joy data'
                    rospy.logerr('%s joystick unavailable on %s (%s). Check the joystick, Spinal bridge and calibration.',
                                 side, sub.resolved_name, reason)
                elif not stale and side in missing:
                    missing.remove(side)
                    rospy.loginfo('%s joystick input restored on %s', side, sub.resolved_name)
            time.sleep(.1)

    def joystick_calib_cb(self, msg):
        if len(msg.axes) >= 2 and all(math.isfinite(v) for v in msg.axes[:2]):
            self.joy_received['right'] = time.monotonic()
        pressed = bool(msg.buttons) and msg.buttons[0] == 1
        self.right_input = msg.axes, pressed, time.monotonic()
        if self.navigation_mode == 'tps':
            # Toggle on the rising edge so that holding the press switches only once.
            centered = all(math.isfinite(v) and abs(v) < self.press_tilt for v in msg.axes[:2])
            if pressed and not self.stick_pressed and centered:
                self.stick_attitude = not self.stick_attitude
                self.stick_mode_pub.publish(Bool(self.stick_attitude))
                rospy.loginfo("right stick: %s control", "attitude" if self.stick_attitude else "position")
            self.stick_pressed = pressed

    def left_joystick(self, msg):
        if len(msg.axes) >= 2 and all(math.isfinite(v) for v in msg.axes[:2]):
            self.joy_received['left'] = time.monotonic()
        if self.navigation_mode != 'tps':
            self.left_press = time.monotonic() if msg.buttons and msg.buttons[0] == 1 else None

    def gripper_velocity(self, axes, vertical=None):
        zero = np.zeros(3)
        indices = [self.axis_x, self.axis_y]
        if any(index < 0 or index >= len(axes) or not math.isfinite(axes[index]) for index in indices):
            return zero
        command = [self.get_axis(axes, index) for index in indices]
        now = rospy.Time.now()
        # The buttons always move along world Z, independent of gripper TF.
        orientation = np.eye(3)
        if any(command):
            try:
                orientation = self.gripper_tf.orientation(now)
            except ValueError as error:
                rospy.logwarn_throttle(3., '%s input held: %s', self.navigation_mode, str(error))
                command = [0., 0.]
        if not any(command) and not vertical:
            return zero
        velocity = self.gripper.velocity(orientation, command, vertical, allow_stick_z=self.allow_stick_z)

        if self.pos_limit:
            odom = self.anchor_odom
            if (odom is None or odom.header.frame_id.lstrip('/') != 'world'
                    or not odom.header.stamp or not 0 <= (now - odom.header.stamp).to_sec() <= .25
                    or time.monotonic() - self.odom_received > .25):
                return zero
            p = odom.pose.pose.position
            position = [p.x, p.y, p.z]
            bounds = [self.LIMIT_X, self.LIMIT_Y, self.LIMIT_Z]
            # At a boundary, hold instead of redirecting a blocked command sideways.
            if not np.all(np.isfinite(position)):
                return zero
            if self.room_limits_active() and any(
                self.limit_velocity_axis(pos, speed, limits) != speed
                for pos, speed, limits in zip(position, velocity, bounds)
            ):
                return zero
        return velocity

    def make_nav_msg(self):
        right, left_press = self.right_input, self.left_press
        now = time.monotonic()
        # Each stick expires independently so a lost right stream cannot latch
        # ascent or prevent a fresh left press from commanding descent.
        right_fresh = right is not None and (self.joy_timeout <= 0 or now - right[2] <= self.joy_timeout)
        down = left_press is not None and (self.joy_timeout <= 0 or now - left_press <= self.joy_timeout)
        # In attitude mode the right stick belongs to control_attitude.py.
        if not self.allow_joystick or self.stick_attitude or not (right_fresh or down):
            self.flight_nav.target_vel_x = 0.0
            self.flight_nav.target_vel_y = 0.0
            self.flight_nav.target_vel_z = 0.0
            return self.flight_nav

        axes = right[0] if right_fresh else (0., 0.)
        up = right_fresh and right[1]
        vertical = None
        if self.navigation_mode != 'tps' and (up or down):
            vertical = self.z_vel * (int(up) - int(down))
        if self.navigation_mode in ('gripper', 'tps'):
            world_vec = self.gripper_velocity(axes, vertical)
        else:
            if vertical is None:
                vertical = self.get_axis(axes, self.axis_z) * self.z_vel
            body_vec = np.array([self.get_axis(axes, self.axis_x) * self.xy_vel,
                                 self.get_axis(axes, self.axis_y) * self.xy_vel,
                                 vertical])
            # Use the same total speed limit for diagonal commands in every mode.
            if self.linear_speed is not None:
                speed = np.linalg.norm(body_vec)
                if speed > self.linear_speed:
                    body_vec *= self.linear_speed / speed
            world_vec = self.limit_velocity_by_position(body_vec)

        self.flight_nav.target_vel_x = float(world_vec[0])
        self.flight_nav.target_vel_y = float(world_vec[1])
        self.flight_nav.target_vel_z = float(world_vec[2])
        return self.flight_nav

    def publish_zero_nav(self):
        self.flight_nav.target_vel_x = 0.0
        self.flight_nav.target_vel_y = 0.0
        self.flight_nav.target_vel_z = 0.0
        self.nav_pub.publish(self.flight_nav)

    def room_limits_active(self):
        # DRAGON can start after this node. Unknown targets retain the room limits.
        return self.pos_limit and rospy.get_param_cached(self.simulation_param, False) is not True

    def limit_velocity_axis(self, pos, vel, bounds):
        if pos <= bounds[0] and vel < 0.0:
            return 0.0
        if pos >= bounds[1] and vel > 0.0:
            return 0.0
        return vel

    def limit_velocity_by_position(self, vel):
        if self.robot_pose is None or not self.room_limits_active():
            return vel

        pos = self.robot_pose.pose.position
        limited = np.array(vel)
        limited[0] = self.limit_velocity_axis(pos.x, limited[0], self.LIMIT_X)
        limited[1] = self.limit_velocity_axis(pos.y, limited[1], self.LIMIT_Y)
        limited[2] = self.limit_velocity_axis(pos.z, limited[2], self.LIMIT_Z)
        return limited

    def main(self):
        if self.allow_joystick:
            Thread(target=self.monitor_joysticks, daemon=True).start()
        rate = rospy.Rate(self.rate_hz)

        while not rospy.is_shutdown():
            pose_active = self.enabled and self.robot_hovering and not self.robot_landing
            if pose_active:
                if not self.wait_flag:
                    rospy.sleep(self.wait_after_hover)
                    if not self.enabled or not self.robot_hovering or self.robot_landing:
                        continue
                    self.wait_flag = True

                self.make_nav_msg()
                if self.anchor_navigation(self.flight_nav):
                    self.nav_pub.publish(self.flight_nav)
            else:
                self.anchor_reference = self.anchor_last = None
                if self.pose_active_prev:
                    self.publish_zero_nav()
                self.right_input = self.left_press = None
                if not self.enabled:
                    self.wait_flag = False
            self.pose_active_prev = pose_active

            rate.sleep()

    def init_anchor(self):
        self.anchor_mode = rospy.get_param('~anchor_mode','none')
        if self.anchor_mode not in ('none','tail','mid'):
            raise ValueError('anchor_mode must be none, tail, or mid')
        self.anchor_data = self.anchor_odom = None
        self.anchor_base_odom=None
        self.base_received=0.
        self.anchor_received = self.odom_received = 0.
        self.anchor_reference = None
        self.anchor_last = None
        self.anchor_model = None
        self.anchor_tail = rospy.get_param('~dragon_tail',[.474,0,0])
        self.allow_joystick = bool(rospy.get_param('~allow_joystick',True))
        if self.anchor_mode != 'none':
            rospy.Subscriber(self.device_ns+'/shape/diagnostics',String,self.anchor_state,queue_size=1)
        rospy.Subscriber('/'+self.robot_name+'/uav/cog/odom',Odometry,self.anchor_pose,queue_size=1)
        if self.anchor_mode!='none':
            rospy.Subscriber('/'+self.robot_name+'/uav/baselink/odom',Odometry,self.anchor_base_pose,queue_size=1)

    def anchor_state(self,msg):
        try:
            self.anchor_data = json.loads(msg.data)
            self.anchor_received = time.monotonic()
        except ValueError:
            self.anchor_data = None

    def anchor_pose(self,msg):
        self.anchor_odom, self.odom_received = msg,time.monotonic()

    def anchor_base_pose(self,msg):
        self.anchor_base_odom,self.base_received=msg,time.monotonic()

    def anchor_navigation(self,nav):
        if self.anchor_mode == 'none': return True
        data, odom = self.anchor_data,self.anchor_odom
        base=self.anchor_base_odom
        now = rospy.Time.now().to_sec()
        if (not data or odom is None or base is None or not data.get('active')
                or time.monotonic()-self.anchor_received>.25 or time.monotonic()-self.odom_received>.25
                or time.monotonic()-self.base_received>.25 or not 0<=now-base.header.stamp.to_sec()<=.25
                or not 0 <= now-data['stamp'] <= .25
                or not 0 <= now-odom.header.stamp.to_sec() <= .25):
            self.anchor_last = None
            return False
        try:
            pose = odom.pose.pose
            quat=base.pose.pose.orientation
            rotation=quaternion_matrix([quat.x,quat.y,quat.z,quat.w])
            actual = np.array([pose.position.x,pose.position.y,pose.position.z])
            if not np.all(np.isfinite(actual)): raise ValueError('invalid CoG position')
            if self.anchor_model is None:
                self.anchor_model = ContactModel(rospy.get_param('/'+self.robot_name+'/robot_description'))
            link,point = ('inter_joint2',[0,0,0]) if self.anchor_mode=='mid' else ('link4',self.anchor_tail)
            positions = dict(data['robot'])
            if not self.anchor_model.required_joints.issubset(positions): raise ValueError('incomplete robot state')
            frames=self.anchor_model.transforms(positions)
            base_link=next((parent for _,kind,parent,child,_,_ in self.anchor_model.joints if child=='fc' and kind=='fixed'),None)
            if base_link is None:raise ValueError('a fixed FC mounting frame is required')
            # Use the physical baselink orientation and its fixed URDF FC
            # transform. A planning model's virtual CoG axes can differ from
            # the estimator CoG axes; multiplying those would rotate twice.
            rotation=rotation @ frames[base_link][:3,:3].T @ frames['fc'][:3,:3]
            if self.anchor_reference is None:
                relative = self.anchor_model.point_pose(positions,link,point)[:3,3]
                self.anchor_reference = actual + rotation @ relative
            dt = 0. if self.anchor_last is None else max(0.,min(now-self.anchor_last,1./self.rate_hz))
            velocity = np.array([nav.target_vel_x,nav.target_vel_y,nav.target_vel_z])
            reference = self.anchor_reference + velocity*dt
            positions.update(zip(DRAGON_JOINTS,data['q_command']))
            for i,angle in enumerate(data.get('evaluation_gimbals',[])):
                positions[f'gimbal{i//2+1}_{"roll" if i%2==0 else "pitch"}']=angle
            relative = self.anchor_model.point_pose(positions,link,point)[:3,3]
            command = anchor_position(reference,rotation,relative)
            if not np.all(np.isfinite(command)) or (self.room_limits_active() and any(
                    not low <= v <= high for v, (low, high) in
                    zip(command, [self.LIMIT_X, self.LIMIT_Y, self.LIMIT_Z]))):
                self.anchor_last = now
                return False
            self.anchor_reference,self.anchor_last = reference,now
            nav.target = nav.COG
            nav.pos_xy_nav_mode = nav.pos_z_nav_mode = nav.POS_MODE
            nav.target_pos_x,nav.target_pos_y,nav.target_pos_z = command.tolist()
            nav.target_vel_x = nav.target_vel_y = nav.target_vel_z = 0.
            return True
        except (ValueError,KeyError,np.linalg.LinAlgError) as error:
            rospy.logwarn_throttle(3.,'anchor command held: %s',str(error))
            self.anchor_last = None
            return False


if __name__ == "__main__":
    try:
        node = ControlPose()
        node.main()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(str(e))
