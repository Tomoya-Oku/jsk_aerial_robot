#include "../control/joints.h"

#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <spinal/GetBoardInfo.h>
#include <spinal/ServoStates.h>
#include <std_msgs/String.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
constexpr std::size_t kAxes = 7;
constexpr double kTimeout = 0.5;

struct Arm
{
  std::string name, topic;
  std::array<int, kAxes> ids{}, indexes{}, directions{}, previous{};
  // Raw tick at URDF zero: actuators/<joint>/zero_tick, or the servo calibration reference.
  std::array<std::int64_t, kAxes> ticks{};
  std::array<double, kAxes> zeros{};
  std::array<std::string, kAxes> joints;
  ros::Time stamp;
  ros::SteadyTime last_received{ros::SteadyTime::now()};
  bool received{false};
  std::map<int, int> errors;
  ros::Subscriber subscriber;
};

class Observer
{
public:
  Observer(ros::NodeHandle& nh, ros::NodeHandle& params)
  {
    // Simulated time is allowed: the preview may run beside a Gazebo DRAGON.
    // Staleness uses the steady clock; stamps are compared on the same ROS clock.
    if (!nh.getParam("joints", names_))
      throw std::invalid_argument("Missing model joints");
    const bool dual = params.param("dual_spinal", false);
    const auto selection = params.param<std::string>("arm", dual ? "both" : "right");
    if (selection != "both" && selection != "right" && selection != "left")
      throw std::invalid_argument("arm must be both, right, or left");
    if (selection == "both" && !dual)
      throw std::invalid_argument("arm:=both requires dual_spinal:=true");
    std::vector<std::string> arms = selection == "both" ? std::vector<std::string>{"right", "left"} :
                                                        std::vector<std::string>{selection};
    auto prefix = params.param<std::string>("spinal_ns", dual ? "/dracomancer" : "/");
    prefix.erase(prefix.find_last_not_of('/') + 1);
    const auto ids = servoIds(params, arms);
    for (std::size_t i = 0; i < arms.size(); ++i)
    {
      Arm arm;
      arm.name = arms[i];
      std::copy_n(ids.begin() + i * kAxes, kAxes, arm.ids.begin());
      const std::string suffix = dual ? "/" + arm.name : "";
      arm.topic = prefix + "/servo/states" + suffix;
      if (!configure(nh, arm, prefix + "/get_board_info" + suffix))
        return;
      zeroTicks(params, arm);
      arms_.push_back(std::move(arm));
    }
    state_ = nh.advertise<sensor_msgs::JointState>("joint_states", 1);
    if (params.param("publish_measured", false))
      measured_ = nh.advertise<sensor_msgs::JointState>(prefix + "/measured_joint_states", 1);
    status_ = nh.advertise<std_msgs::String>("preview/status", 1, true);
    publishStatus();
    for (auto& arm : arms_)
    {
      arm.subscriber = nh.subscribe<spinal::ServoStates>(arm.topic, 1,
          [this, &arm](const spinal::ServoStates::ConstPtr& message) { update(arm, *message); });
      ROS_WARN_STREAM("UNCALIBRATED read-only preview: " << arm.name << ", servo angles");
    }
    // Wall timer: the watchdog must keep running even if simulated time pauses.
    watchdog_ = nh.createWallTimer(ros::WallDuration(kTimeout), &Observer::watchdog, this);
  }

private:
  std::vector<int> servoIds(ros::NodeHandle& params, const std::vector<std::string>& arms)
  {
    XmlRpc::XmlRpcValue input;
    std::vector<int> ids;
    if (!params.getParam("servo_ids", input))
    {
      for (const auto& arm : arms)
      {
        const int first = arm == "right" ? 1 : 11;
        for (int id = first; id < first + static_cast<int>(kAxes); ++id)
          ids.push_back(id);
      }
      return ids;
    }
    if (input.getType() == XmlRpc::XmlRpcValue::TypeStruct)
    {
      // Same {joint: id} table as the hardware YAML used by the direct driver.
      for (const auto& arm : arms)
        for (std::size_t axis = 1; axis <= kAxes; ++axis)
        {
          const auto joint = arm + "_joint_" + std::to_string(axis);
          if (!input.hasMember(joint) || input[joint].getType() != XmlRpc::XmlRpcValue::TypeInt ||
              static_cast<int>(input[joint]) < 0 || static_cast<int>(input[joint]) > 252)
            throw std::invalid_argument("Invalid physical servo ID for " + joint);
          ids.push_back(static_cast<int>(input[joint]));
        }
      return ids;
    }
    if (input.getType() != XmlRpc::XmlRpcValue::TypeArray ||
        input.size() != static_cast<int>(arms.size() * kAxes))
      throw std::invalid_argument("servo_ids must contain seven physical IDs per selected arm");
    for (int i = 0; i < input.size(); ++i)
    {
      if (input[i].getType() != XmlRpc::XmlRpcValue::TypeInt ||
          static_cast<int>(input[i]) < 0 || static_cast<int>(input[i]) > 252)
        throw std::invalid_argument("Invalid physical servo ID");
      ids.push_back(static_cast<int>(input[i]));
    }
    return ids;
  }

  // A software zero avoids moving the servo horn when the Homing Offset range is too small.
  void zeroTicks(ros::NodeHandle& params, Arm& arm)
  {
    XmlRpc::XmlRpcValue actuators;
    const bool has_actuators = params.getParam("actuators", actuators);
    if (has_actuators && actuators.getType() != XmlRpc::XmlRpcValue::TypeStruct)
      throw std::invalid_argument("actuators must be a map of joint settings");
    for (std::size_t i = 0; i < kAxes; ++i)
    {
      arm.zeros[i] = dracomancer::kServoReferenceTick;
      if (!has_actuators || !actuators.hasMember(arm.joints[i]))
        continue;
      auto& values = actuators[arm.joints[i]];
      if (values.getType() != XmlRpc::XmlRpcValue::TypeStruct || !values.hasMember("zero_tick"))
        continue;
      auto& zero = values["zero_tick"];
      double tick;
      if (zero.getType() == XmlRpc::XmlRpcValue::TypeInt)
        tick = static_cast<int>(zero);
      else if (zero.getType() == XmlRpc::XmlRpcValue::TypeDouble)
        tick = static_cast<double>(zero);
      else
        throw std::invalid_argument("zero_tick must be a number for " + arm.joints[i]);
      if (!std::isfinite(tick) || tick != std::nearbyint(tick))
        throw std::invalid_argument("zero_tick must be an integer for " + arm.joints[i]);
      arm.zeros[i] = tick;
    }
  }

  bool configure(ros::NodeHandle& nh, Arm& arm, const std::string& path)
  {
    if (std::set<int>(arm.ids.begin(), arm.ids.end()).size() != kAxes)
      throw std::invalid_argument(arm.name + ": servo_ids must contain seven unique bus IDs");
    auto client = nh.serviceClient<spinal::GetBoardInfo>(path);
    spinal::GetBoardInfo board;
    // Transport can come up after roslaunch starts the preview. Only validate the bus once it replies.
    while (ros::ok())
    {
      if (!client.exists())
        ROS_WARN_STREAM_THROTTLE(5., "Waiting for Spinal service " << path);
      else if (client.call(board))
        break;
      else
        ROS_WARN_STREAM_THROTTLE(5., "No reply from Spinal service " << path << "; retrying");
      ros::WallDuration(1.).sleep();
    }
    if (!ros::ok())
      return false;
    if (board.response.boards.size() != 1 || board.response.boards.front().slave_id != 0)
      throw std::runtime_error(path + ": preview requires one direct-UART board (slave_id=0)");
    const auto& servos = board.response.boards.front().servos;
    std::map<int, std::size_t> scans;
    for (std::size_t index = 0; index < servos.size(); ++index)
      if (!scans.emplace(servos[index].id, index).second)
        throw std::invalid_argument(arm.name + ": duplicate detected servo IDs");
    for (std::size_t index = 0; index < kAxes; ++index)
    {
      arm.joints[index] = arm.name + "_joint_" + std::to_string(index + 1);
      if (std::find(names_.begin(), names_.end(), arm.joints[index]) == names_.end())
        throw std::invalid_argument(arm.name + ": observed joints must exist in the model");
      const auto scan = scans.find(arm.ids[index]);
      if (scan == scans.end())
        throw std::invalid_argument(arm.name + ": requested servo ID " + std::to_string(arm.ids[index]) +
                                    " was not detected");
      arm.indexes[index] = scan->second;
      const auto& servo = servos[scan->second];
      if (servo.external_encoder_flag || servo.joint_resolution != servo.servo_resolution)
        throw std::invalid_argument(arm.name + ": preview requires direct shaft drive without an external encoder");
      arm.directions[index] = dracomancer::defaultServoDirection(arm.name == "right", arm.ids[index]);
    }
    return true;
  }

  void update(Arm& arm, const spinal::ServoStates& message)
  {
    const double age = (ros::Time::now() - message.stamp).toSec();
    if (message.stamp <= arm.stamp || age < -0.1 || age > kTimeout)
      return;
    std::array<const spinal::ServoState*, 256> indexed{};
    for (const auto& servo : message.servos)
    {
      if (indexed[servo.index])
        return;
      indexed[servo.index] = &servo;
    }
    for (int index : arm.indexes)
      if (!indexed[index])
        return;
    arm.errors.clear();
    for (std::size_t i = 0; i < kAxes; ++i)
    {
      const auto& servo = *indexed[arm.indexes[i]];
      arm.ticks[i] = arm.received ? dracomancer::unwrapServoTick(arm.ticks[i], arm.previous[i], servo.angle) :
                                    servo.angle;
      if (!arm.received)
        arm.zeros[i] = dracomancer::nearestTurnZero(arm.ticks[i], arm.zeros[i]);
      arm.previous[i] = servo.angle;
      if (servo.error)
        arm.errors.emplace(arm.ids[i], servo.error);
    }
    arm.received = true;
    arm.last_received = ros::SteadyTime::now();
    arm.stamp = message.stamp;
    publishStatus();
    // Selected arms all need an initial position before displaying the model.
    if (std::any_of(arms_.begin(), arms_.end(), [](const Arm& state) { return !state.received; }))
      return;
    sensor_msgs::JointState state;
    std::map<std::string, double> positions;
    ros::Time oldest = arm.stamp;
    for (const auto& observed : arms_)
    {
      state.header.stamp = std::max(observed.stamp, state.header.stamp);
      oldest = std::min(observed.stamp, oldest);
      for (std::size_t i = 0; i < kAxes; ++i)
      {
        // The configured zero tick corresponds to zero in the URDF joint coordinates.
        const auto displacement = observed.ticks[i] - observed.zeros[i];
        positions[observed.joints[i]] = observed.directions[i] * displacement * dracomancer::kServoAnglePerCount;
      }
    }
    if (measured_ && (ros::Time::now() - oldest).toSec() <= kTimeout &&
        std::none_of(arms_.begin(), arms_.end(), [this](const Arm& observed) {
          return stale(observed) || !observed.errors.empty();
        }))
    {
      sensor_msgs::JointState measured;
      // Stamp the combined measurement with the older sample and omit model-only joints.
      measured.header.stamp = oldest;
      for (const auto& observed : arms_)
        for (const auto& joint : observed.joints)
        {
          measured.name.push_back(joint);
          measured.position.push_back(positions.at(joint));
        }
      measured_.publish(measured);
    }
    // A delayed update from the other arm can leave the maximum stamp unchanged.
    // Keep its angles for the next preview, but never send TF the same stamp twice.
    if (state.header.stamp <= last_preview_stamp_)
      return;
    last_preview_stamp_ = state.header.stamp;
    state.name = names_;
    for (const auto& joint : names_)
      state.position.push_back(positions[joint]);
    state_.publish(state);
  }

  bool stale(const Arm& arm) const { return (ros::SteadyTime::now() - arm.last_received).toSec() > kTimeout; }

  void publishStatus()
  {
    std::ostringstream text;
    text << "UNCALIBRATED: ";
    bool first = true;
    for (const auto& arm : arms_)
    {
      if (!first)
        text << "; ";
      first = false;
      text << arm.name << ": " << (stale(arm) ? "stale servo data, display frozen" :
          arm.received ? "showing servo angles" : "waiting for the initial arm pose");
      if (!arm.errors.empty())
      {
        text << ", servo errors {";
        const char* separator = "";
        for (const auto& [id, error] : arm.errors)
        {
          text << separator << id << ": " << error;
          separator = ", ";
        }
        text << "}";
      }
    }
    std_msgs::String message;
    message.data = text.str();
    status_.publish(message);
  }

  void watchdog(const ros::WallTimerEvent&)
  {
    publishStatus();
    for (const auto& arm : arms_)
    {
      if (stale(arm))
        ROS_WARN_STREAM_THROTTLE(3., "No fresh complete servo sample for " << arm.name << "; preview is frozen");
      if (!arm.errors.empty())
        ROS_WARN_STREAM_THROTTLE(3., "Preview servo error on " << arm.name << "; see preview/status");
    }
  }

  std::vector<std::string> names_;
  std::vector<Arm> arms_;
  ros::Time last_preview_stamp_;
  ros::Publisher state_, measured_, status_;
  ros::WallTimer watchdog_;
};
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "observe");
  ros::NodeHandle nh, params("~");
  try
  {
    Observer observer(nh, params);
    ros::spin();
    return 0;
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
}
