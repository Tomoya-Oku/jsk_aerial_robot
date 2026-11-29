#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/Joy.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Int16MultiArray.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using Raw = std_msgs::Int16MultiArray;

std::optional<bool> pressed(const Raw& message)
{
  if (message.data.size() <= 2 || (message.data[2] != 0 && message.data[2] != 1))
    return std::nullopt;
  return message.data[2] == 0;  // Joystick2's button is active-low.
}

void decode(ros::NodeHandle& nh)
{
  const auto output = nh.advertise<sensor_msgs::Joy>("scaled", 1);
  const auto input = nh.subscribe<Raw>("raw", 1, [output](const Raw::ConstPtr& raw)
  {
    const auto button = pressed(*raw);
    if (raw->data.size() != 3 || !button)
    {
      ROS_WARN_THROTTLE(5., "Expected three Joystick2 values and a 0/1 button level");
      return;
    }
    sensor_msgs::Joy message;
    message.header.stamp = ros::Time::now();
    for (int count : {raw->data[0], raw->data[1]})
      message.axes.push_back(count / (count < 0 ? 32768.f : 32767.f));
    message.buttons = {static_cast<int>(*button)};
    output.publish(message);
  });
  ros::spin();
}

class Calibration
{
public:
  Calibration(ros::NodeHandle& nh, ros::NodeHandle& params)
    : raw_topic_(params.param<std::string>("js_raw_topic", "/dracomancer/joystick/raw/right")),
      calibrated_topic_(params.param<std::string>("js_calibrated_topic", "/dracomancer/right/joystick/calibrated")),
      path_(params.param<std::string>("yaml_path",
            ros::package::getPath("dracomancer") + "/config/device/joystick_calibration.yaml")),
      rate_(params.param("rate", 40.)), timeout_(params.param("raw_timeout", 0.)),
      center_duration_(params.param("center_duration", 2.)), range_duration_(params.param("range_duration", 5.)),
      save_(params.param("save_yaml", true)),
      load_(params.param("use_saved_calibration", true) && !params.param("force_calibration", false))
  {
    if (!std::isfinite(rate_) || rate_ <= 0. || !std::isfinite(center_duration_) || !std::isfinite(range_duration_))
      throw std::invalid_argument("invalid calibration rate/duration");
    data_.axes = params.param("axis_indices", std::vector<int>{0, 1});
    data_.invert = params.param("invert_axes", std::vector<int>{});
    data_.deadzone = params.param("deadzone", 0.05);
    output_ = nh.advertise<std_msgs::Float32MultiArray>(calibrated_topic_, 10);
    button_ = nh.advertise<std_msgs::Bool>(calibrated_topic_ + "/pressed", 1);
    input_ = nh.subscribe<Raw>(raw_topic_, 10, [this](const Raw::ConstPtr& message)
    {
      raw_ = message;
      received_ = ros::SteadyTime::now();
    });
  }

  void run()
  {
    if (!loadCalibration())
      calibrate();
    ROS_INFO_STREAM("Publishing calibrated joystick to " << calibrated_topic_);
    ros::Rate rate(rate_);
    while (ros::ok())
    {
      ros::spinOnce();
      if (raw_ && (timeout_ <= 0. || (ros::SteadyTime::now() - received_).toSec() <= timeout_))
        publish();
      rate.sleep();
    }
  }

private:
  struct Data
  {
    std::vector<int> axes, invert;
    std::vector<double> center, low, high;
    double deadzone{};
  };

  bool loadCalibration()
  {
    if (!load_ || path_.empty() || !std::filesystem::exists(path_))
      return false;
    try
    {
      const auto yaml = YAML::LoadFile(path_);
      Data loaded = data_;
      if (yaml["axis_indices"])
        loaded.axes = yaml["axis_indices"].as<std::vector<int>>();
      loaded.center = yaml["center"].as<std::vector<double>>();
      loaded.low = yaml["min"].as<std::vector<double>>();
      loaded.high = yaml["max"].as<std::vector<double>>();
      if (yaml["deadzone"])
        loaded.deadzone = yaml["deadzone"].as<double>();
      if (yaml["invert_axes"])
        loaded.invert = yaml["invert_axes"].as<std::vector<int>>();
      if (loaded.axes.size() != loaded.center.size() || loaded.axes.size() != loaded.low.size() ||
          loaded.axes.size() != loaded.high.size())
        throw std::invalid_argument("axis/calibration length mismatch");
      data_ = std::move(loaded);
      ROS_INFO_STREAM("Loaded joystick calibration yaml: " << path_);
      return true;
    }
    catch (const std::exception& error)
    {
      ROS_WARN_STREAM("Failed to load joystick calibration from " << path_ << ": " << error.what());
      return false;
    }
  }

  std::optional<std::vector<double>> axes() const
  {
    if (!raw_)
      return std::nullopt;
    std::vector<double> result;
    result.reserve(data_.axes.size());
    for (int index : data_.axes)
    {
      const auto length = static_cast<int>(raw_->data.size());
      if (index < 0)
        index += length;  // Keep compatibility with saved Python axis indices.
      if (index < 0 || index >= length)
      {
        ROS_ERROR_THROTTLE(1., "Failed to extract axes: raw index out of range");
        return std::nullopt;
      }
      result.push_back(raw_->data[index]);
    }
    return result;
  }

  template <typename Sample>
  int sample(double duration, Sample consume)
  {
    ros::Rate rate(rate_);
    int count = 0;
    for (int i = 0, n = std::max(1, static_cast<int>(duration * rate_)); ros::ok() && i < n; ++i)
    {
      ros::spinOnce();
      if (const auto values = axes())
      {
        consume(*values);
        ++count;
      }
      rate.sleep();
    }
    if (count == 0)
      throw std::runtime_error("No valid samples for joystick calibration");
    return count;
  }

  void calibrate()
  {
    ros::Rate rate(rate_);
    const auto start = ros::Time::now();
    while (ros::ok() && !raw_ && (ros::Time::now() - start).toSec() <= 5.)
    {
      ros::spinOnce();
      if (!raw_)
        rate.sleep();
    }
    if (!raw_)
      throw std::runtime_error("No joystick messages received.");
    const auto size = data_.axes.size();
    std::string line;
    std::cout << "Keep the joystick at neutral for " << center_duration_
              << " seconds. Press enter to start. " << std::flush;
    if (!std::getline(std::cin, line))
      throw std::runtime_error("Interactive joystick calibration requires a terminal");
    data_.center.assign(size, 0.);
    const int count = sample(center_duration_, [&](const auto& values)
    {
      for (std::size_t i = 0; i < size; ++i)
        data_.center[i] += values[i];
    });
    for (auto& center : data_.center)
      center /= count;
    std::cout << "Press enter and move each axis through its full range for " << range_duration_
              << " seconds. " << std::flush;
    if (!std::getline(std::cin, line))
      throw std::runtime_error("Interactive joystick calibration requires a terminal");
    data_.low.assign(size, std::numeric_limits<double>::infinity());
    data_.high.assign(size, -std::numeric_limits<double>::infinity());
    sample(range_duration_, [&](const auto& values)
    {
      for (std::size_t i = 0; i < size; ++i)
      {
        data_.low[i] = std::min(data_.low[i], values[i]);
        data_.high[i] = std::max(data_.high[i], values[i]);
      }
    });
    if (save_)
      saveCalibration();
  }

  void saveCalibration() const
  {
    const auto parent = std::filesystem::path(path_).parent_path();
    if (!parent.empty())
      std::filesystem::create_directories(parent);
    YAML::Node yaml;
    yaml["topic"] = raw_topic_;
    yaml["axis_indices"] = data_.axes;
    yaml["center"] = data_.center;
    yaml["min"] = data_.low;
    yaml["max"] = data_.high;
    yaml["deadzone"] = data_.deadzone;
    yaml["invert_axes"] = data_.invert;
    std::ofstream file(path_);
    file << yaml << '\n';
    if (!file)
      throw std::runtime_error("Failed to write joystick calibration " + path_);
    ROS_INFO_STREAM("Saved calibration yaml: " << path_);
  }

  void publish() const
  {
    const auto values = axes();
    if (!values)
      return;
    std_msgs::Float32MultiArray message;
    for (std::size_t i = 0; i < values->size(); ++i)
    {
      const double delta = (*values)[i] - data_.center[i];
      const double range = delta >= 0. ? data_.high[i] - data_.center[i] : data_.center[i] - data_.low[i];
      double value = delta / std::max(range, 1e-6);
      if (std::find(data_.invert.begin(), data_.invert.end(), static_cast<int>(i)) != data_.invert.end())
        value = -value;
      message.data.push_back(std::abs(value) < data_.deadzone ? 0. : std::clamp(value, -1., 1.));
    }
    output_.publish(message);
    if (const auto contact = pressed(*raw_))
    {
      std_msgs::Bool message;
      message.data = *contact;
      button_.publish(message);
    }
  }

  std::string raw_topic_, calibrated_topic_, path_;
  double rate_, timeout_, center_duration_, range_duration_;
  bool save_, load_;
  Data data_;
  Raw::ConstPtr raw_;
  ros::SteadyTime received_;
  ros::Publisher output_, button_;
  ros::Subscriber input_;
};
}

int main(int argc, char** argv)
{
  std::vector<std::string> arguments;
  ros::removeROSArgs(argc, argv, arguments);
  const bool calibrate = arguments.size() == 2 && arguments[1] == "--calibrate";
  if (arguments.size() > 1 && !calibrate)
    return 2;
  ros::init(argc, argv, calibrate ? "calibrate_joystick" : "joystick");
  ros::NodeHandle nh, params("~");
  try
  {
    if (calibrate)
    {
      Calibration node(nh, params);
      node.run();
    }
    else
      decode(nh);
    return 0;
  }
  catch (const std::exception& error)
  {
    ROS_ERROR_STREAM(error.what());
    return 1;
  }
}
