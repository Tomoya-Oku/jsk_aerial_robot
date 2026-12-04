// Third-person (TPS) camera for the Gazebo GUI.
// Keeps the user camera aimed at the robot, orbits it with a joystick, and
// broadcasts the camera pose as TF so that teleoperation can move along the view.
#include <algorithm>
#include <cmath>
#include <vector>

#include <gazebo/gazebo_client.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/transport/transport.hh>
#include <ignition/math/Pose3.hh>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/Joy.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_datatypes.h>

class TpsCamera
{
public:
  TpsCamera(ros::NodeHandle& nh, ros::NodeHandle& pnh, gazebo::transport::PublisherPtr camera)
    : camera_(camera)
  {
    // Defaults are the standard behaviour; launch files only select the joystick and robot.
    distance_ = pnh.param("distance", 4.0);
    default_pitch_ = pnh.param("default_pitch", 0.35);  // look-down angle after a reset [rad]
    min_pitch_ = pnh.param("min_pitch", -0.35);
    max_pitch_ = pnh.param("max_pitch", 1.3);
    yaw_rate_ = pnh.param("yaw_rate", 1.5);    // [rad/s] at full stick
    pitch_rate_ = pnh.param("pitch_rate", 1.0);
    deadzone_ = pnh.param("deadzone", 0.05);
    invert_pitch_ = pnh.param("invert_pitch", false);
    min_height_ = pnh.param("min_height", 0.1);
    joy_timeout_ = pnh.param("joy_timeout", 0.2);
    frame_ = pnh.param<std::string>("frame", "tps_camera");
    if (!(distance_ > 0) || !(min_pitch_ < max_pitch_) || default_pitch_ < min_pitch_ || default_pitch_ > max_pitch_)
      throw std::invalid_argument("tps_camera: invalid distance or pitch range");

    joy_sub_ = nh.subscribe("joy", 1, &TpsCamera::joyCallback, this);
    odom_sub_ = nh.subscribe("odom", 1, &TpsCamera::odomCallback, this);
    // Wall timer: the view must stay responsive even while simulation time is paused.
    timer_ = nh.createWallTimer(ros::WallDuration(1.0 / pnh.param("rate", 50.0)), &TpsCamera::update, this);
  }

private:
  void joyCallback(const sensor_msgs::Joy::ConstPtr& msg)
  {
    axes_ = msg->axes;
    joy_received_ = ros::WallTime::now();
    // The stick press (button 0) resets the view behind the robot on its rising edge.
    const bool pressed = !msg->buttons.empty() && msg->buttons[0] == 1;
    if (pressed && !pressed_)
      reset_ = true;
    pressed_ = pressed;
  }

  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
  {
    const auto& p = msg->pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      return;
    target_ = ignition::math::Vector3d(p.x, p.y, p.z);
    robot_yaw_ = tf::getYaw(msg->pose.pose.orientation);
    has_target_ = true;
  }

  double axis(std::size_t index) const
  {
    if (index >= axes_.size() || !std::isfinite(axes_[index]))
      return 0.0;
    const double value = std::max(-1.0, std::min(1.0, static_cast<double>(axes_[index])));
    return std::abs(value) < deadzone_ ? 0.0 : value;
  }

  void update(const ros::WallTimerEvent& event)
  {
    if (!has_target_)
      return;
    const double dt = std::min(event.current_real.toSec() - event.last_real.toSec(), 0.1);
    if (!initialized_ || reset_)
    {
      // Reset: look along the robot heading from behind it.
      yaw_ = robot_yaw_;
      pitch_ = default_pitch_;
      reset_ = false;
      initialized_ = true;
    }
    else if (dt > 0 && (ros::WallTime::now() - joy_received_).toSec() <= joy_timeout_)
    {
      // Right deflection is negative axis 0 and turns the view to the right (clockwise from above).
      yaw_ = std::remainder(yaw_ + yaw_rate_ * axis(0) * dt, 2.0 * M_PI);
      // Forward deflection (positive axis 1) looks up unless inverted.
      const double sign = invert_pitch_ ? 1.0 : -1.0;
      pitch_ = std::max(min_pitch_, std::min(max_pitch_, pitch_ + sign * pitch_rate_ * axis(1) * dt));
    }

    // Camera +X looks at the robot; positive pitch looks down.
    const ignition::math::Vector3d forward(std::cos(pitch_) * std::cos(yaw_), std::cos(pitch_) * std::sin(yaw_),
                                           -std::sin(pitch_));
    ignition::math::Vector3d eye = target_ - distance_ * forward;
    eye.Z(std::max(eye.Z(), min_height_));  // never look from below the ground
    const ignition::math::Quaterniond rotation(0.0, pitch_, yaw_);

    gazebo::msgs::Pose pose;
    gazebo::msgs::Set(&pose, ignition::math::Pose3d(eye, rotation));
    camera_->Publish(pose);

    tf::Transform transform(tf::Quaternion(rotation.X(), rotation.Y(), rotation.Z(), rotation.W()),
                            tf::Vector3(eye.X(), eye.Y(), eye.Z()));
    broadcaster_.sendTransform(tf::StampedTransform(transform, ros::Time::now(), "world", frame_));
  }

  gazebo::transport::PublisherPtr camera_;
  ros::Subscriber joy_sub_, odom_sub_;
  ros::WallTimer timer_;
  tf::TransformBroadcaster broadcaster_;
  std::string frame_;
  double distance_, default_pitch_, min_pitch_, max_pitch_, yaw_rate_, pitch_rate_, deadzone_, min_height_,
      joy_timeout_;
  bool invert_pitch_;

  std::vector<float> axes_;
  ros::WallTime joy_received_;
  bool pressed_{false}, reset_{false}, initialized_{false}, has_target_{false};
  ignition::math::Vector3d target_;
  double robot_yaw_{0.0}, yaw_{0.0}, pitch_{0.0};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "tps_camera");
  ros::NodeHandle nh, pnh("~");

  // Gazebo can start after this node; retry until its master accepts the client.
  while (ros::ok() && !gazebo::client::setup(argc, argv))
  {
    ROS_WARN_THROTTLE(5.0, "tps_camera: waiting for the Gazebo master");
    ros::WallDuration(1.0).sleep();
  }
  if (!ros::ok())
    return 0;
  gazebo::transport::NodePtr node(new gazebo::transport::Node());
  node->Init();
  // gzclient's user camera follows poses on this topic.
  auto camera = node->Advertise<gazebo::msgs::Pose>("~/user_camera/joy_pose");

  int status = 0;
  try
  {
    TpsCamera tps(nh, pnh, camera);
    ros::spin();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM(error.what());
    status = 1;
  }
  gazebo::client::shutdown();
  return status;
}
