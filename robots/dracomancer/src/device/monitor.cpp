#include <ros/ros.h>
#include <spinal/GetBoardInfo.h>
#include <spinal/ServoStates.h>
#include <spinal/ServoTorqueStates.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace
{
// Pair each sample with a fresh sample from the other arm, even when ROS time is paused.
template <typename Message>
struct ArmSamples
{
  std::array<typename Message::ConstPtr, 2> messages;
  std::array<ros::SteadyTime, 2> received;

  bool update(std::size_t arm, const typename Message::ConstPtr& message, double max_age)
  {
    messages[arm] = message;
    received[arm] = ros::SteadyTime::now();
    const auto other = 1 - arm;
    return messages[other] && (received[arm] - received[other]).toSec() <= max_age;
  }
};

class Monitor
{
public:
  explicit Monitor(ros::NodeHandle& nh)
  {
    states_pub_ = nh.advertise<spinal::ServoStates>("servo/states", 1);
    torque_pub_ = nh.advertise<spinal::ServoTorqueStates>("servo/torque_states", 1);
    for (std::size_t arm = 0; arm < 2; ++arm)
    {
      const std::string suffix = arm == 0 ? "/right" : "/left";
      boards_[arm] = nh.serviceClient<spinal::GetBoardInfo>("get_board_info" + suffix);
      states_sub_[arm] = nh.subscribe<spinal::ServoStates>("servo/states" + suffix, 1,
          [this, arm](const spinal::ServoStates::ConstPtr& message) { publishStates(arm, message); });
      torque_sub_[arm] = nh.subscribe<spinal::ServoTorqueStates>("servo/torque_states" + suffix, 1,
          [this, arm](const spinal::ServoTorqueStates::ConstPtr& message) { publishTorque(arm, message); });
    }
    board_service_ = nh.advertiseService("get_board_info", &Monitor::getBoardInfo, this);
    // Initialize indexes even if a subscriber never queries the aggregate service.
    discovery_ = nh.createWallTimer(ros::WallDuration(1.), [this](const ros::WallTimerEvent&) {
      spinal::GetBoardInfo info;
      getBoardInfo(info.request, info.response);
    });
  }

private:
  bool getBoardInfo(spinal::GetBoardInfo::Request&, spinal::GetBoardInfo::Response& response)
  {
    std::array<std::vector<std::uint8_t>, 2> ids;
    for (std::size_t arm = 0; arm < boards_.size(); ++arm)
    {
      spinal::GetBoardInfo info;
      if (!boards_[arm].call(info) || info.response.boards.size() != 1)
        return false;
      const auto& board = info.response.boards.front();
      response.boards.push_back(board);
      for (const auto& servo : board.servos)
        ids[arm].push_back(servo.id);
    }
    if (ids[0].size() + ids[1].size() > std::numeric_limits<std::uint8_t>::max() + 1u)
      return false;

    if (ids != ids_)
    {
      // Samples queued against the previous scan order must not carry new indexes.
      states_.messages = {};
      torque_.messages = {};
      ids_.swap(ids);
    }
    ready_ = true;
    discovery_.stop();
    return true;
  }

  void publishStates(std::size_t arm, const spinal::ServoStates::ConstPtr& message)
  {
    if (!ready_ || !states_.update(arm, message, 0.5))
      return;
    spinal::ServoStates combined;
    combined.stamp = std::min(states_.messages[0]->stamp, states_.messages[1]->stamp);
    std::size_t offset = 0;
    for (std::size_t side = 0; side < ids_.size(); ++side)
    {
      for (auto servo : states_.messages[side]->servos)
      {
        if (servo.index >= ids_[side].size())
          continue;
        // rqt uses the response's row order, with the left bus after the right bus.
        servo.index += offset;
        combined.servos.push_back(servo);
      }
      offset += ids_[side].size();
    }
    states_.messages = {};
    states_pub_.publish(combined);
  }

  void publishTorque(std::size_t arm, const spinal::ServoTorqueStates::ConstPtr& message)
  {
    // The firmware publishes torque flags at 1 Hz. Their indexes are implicit.
    if (!ready_ || message->torque_enable.size() != ids_[arm].size() ||
        !torque_.update(arm, message, 2.))
      return;
    spinal::ServoTorqueStates combined = *torque_.messages[0];
    const auto& left = torque_.messages[1]->torque_enable;
    combined.torque_enable.insert(combined.torque_enable.end(), left.begin(), left.end());
    torque_.messages = {};
    torque_pub_.publish(combined);
  }

  std::array<ros::ServiceClient, 2> boards_;
  std::array<ros::Subscriber, 2> states_sub_, torque_sub_;
  std::array<std::vector<std::uint8_t>, 2> ids_;
  ArmSamples<spinal::ServoStates> states_;
  ArmSamples<spinal::ServoTorqueStates> torque_;
  ros::Publisher states_pub_, torque_pub_;
  ros::ServiceServer board_service_;
  ros::WallTimer discovery_;
  bool ready_{false};
};
}  // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "servo_monitor");
  ros::NodeHandle nh;
  Monitor monitor(nh);
  ros::spin();
  return 0;
}
