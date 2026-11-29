#include "../control/joints.h"
#include "../control/shutdown.h"

#include <controller_manager_msgs/ListControllers.h>
#include <controller_manager_msgs/LoadController.h>
#include <controller_manager_msgs/SwitchController.h>
#include <json/json.h>
#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>

#include <chrono>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
using Clock = std::chrono::steady_clock;
using JointState = sensor_msgs::JointState;
using Switch = controller_manager_msgs::SwitchController;

void publish(const ros::Publisher& publisher, double value)
{
  std_msgs::Float64 message;
  message.data = value;
  publisher.publish(message);
}

class Backend
{
public:
  Backend(ros::NodeHandle& nh, ros::NodeHandle& params)
    : backend_(params.param<std::string>("backend", "viewer")),
      gazebo_(backend_ == "gazebo"), limit_(nh.param("max_torque", 2.)),
      timeout_(nh.param("command_timeout", 0.35))
  {
    if ((!gazebo_ && backend_ != "viewer") || !nh.getParam("joints", names_))
      throw std::invalid_argument("backend must be viewer or gazebo and joints must be configured");
    if (!std::isfinite(limit_) || limit_ <= 0. || !(timeout_ >= 0.05 && timeout_ <= 2.))
      throw std::invalid_argument("invalid torque limit or command timeout");
    for (const auto& name : names_)
    {
      auto& joint = joints_[name];
      if (gazebo_)
      {
        joint.position_pub = nh.advertise<std_msgs::Float64>(name + "_position/command", 1);
        joint.effort_pub = nh.advertise<std_msgs::Float64>(name + "_effort/command", 1);
      }
      mode_services_.push_back(nh.advertiseService<std_srvs::SetBool::Request, std_srvs::SetBool::Response>(
          "control/" + name + "/torque_mode", [this, name](auto& request, auto& response)
      {
        changeMode(name, request.data, response);
        return true;
      }));
    }
    status_pub_ = nh.advertise<std_msgs::String>("control/status", 1, true);
    measured_pub_ = nh.advertise<JointState>("measured_joint_states", 1);
    if (gazebo_)
    {
      initialize(nh);
      state_sub_ = nh.subscribe("joint_states", 1, &Backend::states, this);
    }
    else
      state_pub_ = nh.advertise<JointState>("joint_states", 1);
    angle_sub_ = nh.subscribe("joint_cmd", 1, &Backend::angles, this);
    torque_sub_ = nh.subscribe("torque_cmd", 1, &Backend::torques, this);
    stop_service_ = nh.advertiseService("control/stop", &Backend::stop, this);
    // Wall timer keeps expiring effort while the simulation clock is paused.
    watchdog_ = nh.createWallTimer(ros::WallDuration(0.025), &Backend::watchdog, this);
  }

  void shutdown() { zeroEffort(); }

private:
  struct Joint
  {
    double position{0.}, effort{0.};
    bool torque_mode{false};
    Clock::time_point feedback{}, command{}, release{};
    ros::Publisher position_pub, effort_pub;
  };

  void initialize(ros::NodeHandle& nh)
  {
    auto load = nh.serviceClient<controller_manager_msgs::LoadController>("controller_manager/load_controller");
    if (!load.waitForExistence(ros::Duration(90.)))
      throw std::runtime_error("controller manager did not start");
    auto list = nh.serviceClient<controller_manager_msgs::ListControllers>("controller_manager/list_controllers");
    switch_ = nh.serviceClient<Switch>("controller_manager/switch_controller");
    controller_manager_msgs::ListControllers current;
    if (!list.call(current))
      throw std::runtime_error("failed to list controllers");
    std::vector<std::string> requested{"joint_state_controller"}, start{"joint_state_controller"};
    for (const auto& name : names_)
    {
      requested.push_back(name + "_position");
      requested.push_back(name + "_effort");
      start.push_back(name + "_position");
    }
    for (const auto& existing : current.response.controller)
      if (std::find(requested.begin(), requested.end(), existing.name) != requested.end())
        throw std::runtime_error("controllers already loaded: " + existing.name);
    for (const auto& name : requested)
    {
      controller_manager_msgs::LoadController service;
      service.request.name = name;
      if (!load.call(service) || !service.response.ok)
        throw std::runtime_error("failed to load " + name);
    }
    if (!switchControllers(start, {}, 3.))
      throw std::runtime_error("could not start position controllers");
  }

  bool switchControllers(const std::vector<std::string>& start, const std::vector<std::string>& stop, double timeout)
  {
    Switch service;
    service.request.start_controllers = start;
    service.request.stop_controllers = stop;
    service.request.strictness = Switch::Request::STRICT;
    service.request.timeout = timeout;
    return switch_.call(service) && service.response.ok;
  }

  double age(Clock::time_point point) const
  {
    return std::chrono::duration<double>(Clock::now() - point).count();
  }

  bool valid(const JointState& message, const std::vector<double>& values) const
  {
    return dracomancer::validJointValues(message, values) &&
           std::all_of(message.name.begin(), message.name.end(),
                      [this](const auto& name) { return joints_.count(name); });
  }

  void states(const JointState::ConstPtr& message)
  {
    if (!dracomancer::validJointValues(*message, message->position))
      return;
    for (std::size_t i = 0; i < message->name.size(); ++i)
    {
      auto joint = joints_.find(message->name[i]);
      if (joint != joints_.end())
      {
        joint->second.position = message->position[i];
        joint->second.feedback = Clock::now();
      }
    }
    // Preserve the original measurement stamp when forwarding simulation feedback.
    measured_pub_.publish(message);
  }

  void angles(const JointState::ConstPtr& message)
  {
    if (!valid(*message, message->position))
    {
      ROS_WARN_THROTTLE(2., "Rejected malformed angle command");
      return;
    }
    for (std::size_t i = 0; i < message->name.size(); ++i)
    {
      auto& joint = joints_.at(message->name[i]);
      if (joint.torque_mode || Clock::now() < joint.release)
        continue;
      if (gazebo_)
        publish(joint.position_pub, message->position[i]);
      else
        joint.position = message->position[i];
    }
  }

  void torques(const JointState::ConstPtr& message)
  {
    if (!valid(*message, message->effort) || std::any_of(message->effort.begin(), message->effort.end(),
          [this](double value) { return std::abs(value) > limit_; }))
    {
      ROS_WARN_THROTTLE(2., "Rejected torque command: names, finite values, or Nm limit");
      zeroEffort();
      return;
    }
    for (std::size_t i = 0; i < message->name.size(); ++i)
    {
      auto& joint = joints_.at(message->name[i]);
      if (gazebo_ && joint.torque_mode && age(joint.feedback) < timeout_)
      {
        joint.effort = message->effort[i];
        joint.command = Clock::now();
        publish(joint.effort_pub, joint.effort);
      }
    }
  }

  void changeMode(const std::string& name, bool enabled, std_srvs::SetBool::Response& response)
  {
    auto& joint = joints_.at(name);
    if (!gazebo_)
      response.message = "RViz viewer has no torque physics";
    else if (age(joint.feedback) > timeout_)
      response.message = "Joint feedback is stale or missing";
    else if (joint.torque_mode == enabled)
    {
      response.success = true;
      response.message = "Already in requested mode";
    }
    else
    {
      publish(joint.effort_pub, 0.);
      const auto start = name + (enabled ? "_effort" : "_position");
      const auto stop = name + (enabled ? "_position" : "_effort");
      if (!switchControllers({start}, {stop}, 2.))
      {
        response.message = "Strict controller switch failed";
        return;
      }
      joint.torque_mode = enabled;
      joint.effort = 0.;
      joint.command = Clock::now();
      if (!enabled)
      {
        publish(joint.position_pub, joint.position);
        joint.release = Clock::now() + std::chrono::milliseconds(400);
      }
      publishStatus();
      response.success = true;
      response.message = enabled ? "torque" : "position";
    }
  }

  void zeroEffort()
  {
    if (!gazebo_)
      return;
    for (auto& [name, joint] : joints_)
    {
      if (joint.effort_pub)
        publish(joint.effort_pub, 0.);
      joint.effort = 0.;
    }
  }

  bool stop(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    zeroEffort();
    response.success = true;
    response.message = "Zero torque sent; effort mode remains free under gravity";
    return true;
  }

  void publishStatus() const
  {
    Json::Value status;
    status["backend"] = backend_;
    status["max_torque"] = limit_;
    for (const auto& [name, joint] : joints_)
    {
      status["torque_mode"][name] = joint.torque_mode;
      status["position"][name] = joint.position;
      status["commanded_torque"][name] = joint.effort;
    }
    std_msgs::String message;
    message.data = Json::FastWriter().write(status);
    status_pub_.publish(message);
  }

  void watchdog(const ros::WallTimerEvent&)
  {
    if (gazebo_)
    {
      for (auto& [name, joint] : joints_)
        if (joint.torque_mode && (age(joint.command) > timeout_ || age(joint.feedback) > timeout_))
        {
          publish(joint.effort_pub, 0.);
          joint.effort = 0.;
        }
    }
    else
    {
      JointState state;
      state.header.stamp = ros::Time::now();
      state.name = names_;
      for (const auto& name : names_)
        state.position.push_back(joints_.at(name).position);
      state_pub_.publish(state);
      measured_pub_.publish(state);
    }
    publishStatus();
  }

  std::string backend_;
  bool gazebo_;
  double limit_, timeout_;
  std::vector<std::string> names_;
  std::map<std::string, Joint> joints_;
  ros::ServiceClient switch_;
  std::vector<ros::ServiceServer> mode_services_;
  ros::ServiceServer stop_service_;
  ros::Publisher status_pub_, measured_pub_, state_pub_;
  ros::Subscriber state_sub_, angle_sub_, torque_sub_;
  ros::WallTimer watchdog_;
};
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "control", ros::init_options::NoSigintHandler);
  dracomancer::watchSignals();
  ros::NodeHandle nh, params("~");
  try
  {
    Backend node(nh, params);
    while (ros::ok() && !dracomancer::interrupted)
    {
      ros::spinOnce();
      ros::WallDuration(0.005).sleep();
    }
    node.shutdown();
    ros::shutdown();
    return 0;
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
}
