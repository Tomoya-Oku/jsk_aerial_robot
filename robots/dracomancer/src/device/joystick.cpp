#include <dracomancer/CalibrateStick.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/Joy.h>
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

class Calibration
{
public:
  Calibration(ros::NodeHandle& nh, ros::NodeHandle& params)
    : raw_topic_(params.param<std::string>("js_raw_topic", "/dracomancer/joystick/raw/right")),
      scaled_topic_(params.param<std::string>("js_calibrated_topic", "/dracomancer/joystick/scaled/right")),
      path_(params.param<std::string>("yaml_path",
            ros::package::getPath("dracomancer") + "/config/device/joystick_calibration.yaml")),
      rate_(params.param("rate", 40.)), timeout_(params.param("raw_timeout", 0.1)),
      center_duration_(params.param("center_duration", 2.)), range_duration_(params.param("range_duration", 5.)),
      // A button level must persist this long [s]; tilting the stick can blip the button for 10-25 ms.
      debounce_(params.param("button_debounce", 0.05)),
      save_(params.param("save_yaml", true)),
      load_(params.param("use_saved_calibration", true) && !params.param("force_calibration", false))
  {
    if (!std::isfinite(rate_) || rate_ <= 0. || !std::isfinite(center_duration_) || !std::isfinite(range_duration_) ||
        !std::isfinite(debounce_) || debounce_ < 0.)
      throw std::invalid_argument("invalid calibration rate/duration/button_debounce");
    data_.axes = params.param("axis_indices", std::vector<int>{0, 1});
    data_.invert = params.param("invert_axes", std::vector<int>{});
    data_.deadzone = params.param("deadzone", 0.05);
    input_ = nh.subscribe<Raw>(raw_topic_, 1, [this](const Raw::ConstPtr& message)
    {
      if (message->data.size() != 3 || !pressed(*message))
      {
        ROS_WARN_THROTTLE(5., "Expected two joystick axes and a 0/1 button level");
        return;
      }
      raw_ = message;
      stamp_ = ros::Time::now();
      received_ = ros::SteadyTime::now();
      // Track when the raw level last changed for the debounced button.
      if (*pressed(*message) != level_)
      {
        level_ = *pressed(*message);
        level_since_ = received_;
      }
    });
  }

  void run(ros::NodeHandle& nh, bool interactive)
  {
    if (interactive)
    {
      if (!load_ || !loadCalibration())
        calibrate();
      return;
    }
    // Bind to the resolved input so a remote GUI can address either decoder,
    // including during first-time setup when there is no YAML yet.
    const auto service = nh.advertiseService(nh.resolveName(raw_topic_) + "/calibrate",
                                             &Calibration::configure, this);
    while (ros::ok() && !loadCalibration())
    {
      ROS_WARN_STREAM_THROTTLE(5., "Waiting for joystick calibration: " << path_);
      ros::spinOnce();
      ros::WallDuration(.025).sleep();
    }
    if (!ros::ok())
      return;
    const auto output = nh.advertise<sensor_msgs::Joy>(scaled_topic_, 1);
    ROS_INFO_STREAM("Publishing calibrated joystick to " << output.getTopic());
    ros::Rate rate(rate_);
    while (ros::ok())
    {
      ros::spinOnce();
      if (raw_ && (timeout_ <= 0. || (ros::SteadyTime::now() - received_).toSec() <= timeout_))
        publish(output);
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
    if (path_.empty() || !std::filesystem::exists(path_))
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
      validateCalibration(loaded);
      data_ = std::move(loaded);
      ROS_INFO_STREAM("Loaded joystick calibration yaml: " << path_);
      return true;
    }
    catch (const std::exception& error)
    {
      ROS_WARN_STREAM_THROTTLE(5., "Failed to load joystick calibration from " << path_ << ": " << error.what());
      return false;
    }
  }

  static void validateCalibration(const Data& data)
  {
    if (data.axes.empty() || !std::isfinite(data.deadzone) || data.deadzone < 0. || data.deadzone >= 1.)
      throw std::invalid_argument("invalid joystick axes or dead zone");
    for (std::size_t i = 0; i < data.axes.size(); ++i)
    {
      if (data.axes[i] < -3 || data.axes[i] >= 3 || !std::isfinite(data.center[i]) ||
          !std::isfinite(data.low[i]) || !std::isfinite(data.high[i]) ||
          !(data.low[i] < data.center[i] && data.center[i] < data.high[i]))
        throw std::invalid_argument("invalid joystick axis range or center");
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
    validateCalibration(data_);
    if (save_)
      saveCalibration(data_);
  }

  bool configure(dracomancer::CalibrateStick::Request& request, dracomancer::CalibrateStick::Response& reply)
  {
    reply.path = path_;
    reply.deadzone = data_.deadzone;
    try
    {
      if (!save_ || path_.empty())
        throw std::runtime_error("Saving is disabled on this decoder.");
      if (data_.axes != std::vector<int>{0, 1} || !data_.invert.empty())
        throw std::runtime_error("GUI calibration requires the standard Joystick2 XY mapping.");
      if (request.apply)
      {
        if (!raw_ || (ros::SteadyTime::now() - received_).toSec() > .5 || *pressed(*raw_))
          throw std::runtime_error("No fresh input or button pressed. Release the stick.");
        Data next = data_;
        next.center.assign(request.center.begin(), request.center.end());
        next.low.assign(request.low.begin(), request.low.end());
        next.high.assign(request.high.begin(), request.high.end());
        validateCalibration(next);
        for (size_t i = 0; i < 2; ++i)
        {
          const double negative = next.center[i] - next.low[i], positive = next.high[i] - next.center[i];
          if (std::min(negative, positive) < 16000.)
            throw std::runtime_error("Insufficient travel. Move the stick to all four stops.");
          const double delta = raw_->data[i] - next.center[i];
          if (std::abs(delta) > next.deadzone * (delta < 0. ? negative : positive))
            throw std::runtime_error("Return the stick to center before saving.");
        }
        // spinOnce serializes this update with publishing. A failed save leaves
        // both the current in-memory calibration and the previous YAML intact.
        saveCalibration(next);
        data_ = std::move(next);
      }
      reply.success = true;
    }
    catch (const std::exception& error)
    {
      reply.success = false;
      reply.message = error.what();
    }
    return true;
  }

  void saveCalibration(const Data& data) const
  {
    const auto parent = std::filesystem::path(path_).parent_path();
    if (!parent.empty())
      std::filesystem::create_directories(parent);
    YAML::Node yaml;
    yaml["topic"] = raw_topic_;
    yaml["axis_indices"] = data.axes;
    yaml["center"] = data.center;
    yaml["min"] = data.low;
    yaml["max"] = data.high;
    yaml["deadzone"] = data.deadzone;
    yaml["invert_axes"] = data.invert;
    const auto temporary = path_ + ".tmp." + std::to_string(ros::WallTime::now().toNSec());
    try
    {
      std::ofstream file(temporary);
      file << yaml << '\n';
      file.close();
      if (!file)
        throw std::runtime_error("Failed to write joystick calibration " + path_);
      std::filesystem::rename(temporary, path_);
    }
    catch (...)
    {
      std::error_code ignored;
      std::filesystem::remove(temporary, ignored);
      throw;
    }
    ROS_INFO_STREAM("Saved calibration yaml: " << path_);
  }

  void publish(const ros::Publisher& output)
  {
    const auto values = axes();
    if (!values)
      return;
    sensor_msgs::Joy message;
    message.header.stamp = stamp_;
    for (std::size_t i = 0; i < values->size(); ++i)
    {
      const double delta = (*values)[i] - data_.center[i];
      const double range = delta >= 0. ? data_.high[i] - data_.center[i] : data_.center[i] - data_.low[i];
      double value = delta / std::max(range, 1e-6);
      if (std::find(data_.invert.begin(), data_.invert.end(), static_cast<int>(i)) != data_.invert.end())
        value = -value;
      message.axes.push_back(std::abs(value) < data_.deadzone ? 0. : std::clamp(value, -1., 1.));
    }
    if (level_ != button_ && (ros::SteadyTime::now() - level_since_).toSec() >= debounce_)
      button_ = level_;
    message.buttons = {static_cast<int>(button_)};
    output.publish(message);
  }

  std::string raw_topic_, scaled_topic_, path_;
  double rate_, timeout_, center_duration_, range_duration_, debounce_;
  bool save_, load_;
  bool level_{false}, button_{false};  // latest raw level and debounced published level
  ros::SteadyTime level_since_;
  Data data_;
  Raw::ConstPtr raw_;
  ros::Time stamp_;
  ros::SteadyTime received_;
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
    Calibration node(nh, params);
    node.run(nh, calibrate);
    return 0;
  }
  catch (const std::exception& error)
  {
    ROS_ERROR_STREAM(error.what());
    return 1;
  }
}
