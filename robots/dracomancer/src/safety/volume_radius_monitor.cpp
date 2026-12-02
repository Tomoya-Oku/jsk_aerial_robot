#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using Scalar = std_msgs::Float64;
using Thresholds = std_msgs::Float64MultiArray;

class LowPass
{
public:
  LowPass(double cutoff, double reset) : rc_(cutoff > 0. ? 1. / (2. * std::acos(-1.) * cutoff) : 0.),
                                         reset_(reset) {}

  double update(double value, ros::Time now)
  {
    const double dt = (now - stamp_).toSec();
    stamp_ = now;
    if (!value_ || dt <= 0. || (reset_ > 0. && dt > reset_) || rc_ <= 0.)
      value_ = value;
    else
      *value_ += dt / (rc_ + dt) * (value - *value_);
    return *value_;
  }

private:
  double rc_, reset_;
  ros::Time stamp_;
  std::optional<double> value_;
};

void filter(ros::NodeHandle& nh, ros::NodeHandle& params)
{
  const auto robot = params.param<std::string>("robot_name", "dragon");
  const double cutoff = params.param("cutoff_hz", 2.);
  const double reset = params.param("reset_dt", 0.5);
  const auto prefix = "/" + robot + "/debug/";
  LowPass force(cutoff, reset), torque(cutoff, reset);
  auto connect = [&](const std::string& label, const std::string& suffix, LowPass& low_pass)
  {
    const auto topic = params.param(label + "_inradius_topic", prefix + suffix);
    const auto output = params.param(label + "_inradius_filtered_topic", prefix + suffix + "_filtered");
    auto publisher = nh.advertise<Scalar>(output, 1);
    ROS_INFO_STREAM("fc_min_lowpass: " << topic << " -> " << output);
    return nh.subscribe<Scalar>(topic, 1, [publisher, &low_pass](const Scalar::ConstPtr& input)
    {
      Scalar result;
      result.data = low_pass.update(input->data, ros::Time::now());
      publisher.publish(result);
    });
  };
  const auto force_sub = connect("force", "fc_f_min", force);
  const auto torque_sub = connect("torque", "fc_t_min", torque);
  ros::spin();
}

class Monitor
{
public:
  Monitor(ros::NodeHandle& nh, ros::NodeHandle& params)
    : timeout_(params.param("inradius_timeout", 0.5)), enabled_(params.param("enable_shape_safety", true)),
      missing_scale_(params.param("missing_inradius_scale", 1.)), min_scale_(params.param("min_safety_scale", 0.)),
      log_period_(params.param("safety_log_period", 1.))
  {
    auto device = params.param<std::string>("device_ns", "/dracomancer");
    device.erase(device.find_last_not_of('/') + 1);
    const auto robot = params.param<std::string>("robot_name", "dragon");
    const auto prefix = "/" + robot + "/debug/";
    scale_pub_ = nh.advertise<Scalar>(params.param("safety_scale_topic", device + "/dragon_shape_safety_scale"), 1);
    // Fallbacks match config/control/safety.yaml and control_shape.py.
    configure(nh, params, force_, "force", prefix + "fc_f_min", device, 0.108990, 0.249220);
    configure(nh, params, torque_, "torque", prefix + "fc_t_min", device, 0.015400, 0.278159);
    const double rate = params.param("rate", 40.);
    if (!std::isfinite(rate) || rate <= 0.)
      throw std::invalid_argument("monitor rate must be positive");
    timer_ = nh.createTimer(ros::Duration(1. / rate), &Monitor::update, this);
  }

private:
  struct Margin
  {
    std::optional<double> value;
    double hard{}, soft{};
    ros::Subscriber input, command;
    ros::Publisher output;

    double scale() const { return (*value - hard) / std::max(soft - hard, 1e-6); }
    void publish() const
    {
      Thresholds message;
      message.data = {hard, soft};
      output.publish(message);
    }
  };

  void configure(ros::NodeHandle& nh, ros::NodeHandle& params, Margin& margin,
                 const std::string& label, const std::string& source, const std::string& device,
                 double hard, double soft)
  {
    margin.hard = params.param(label + "_inradius_hard_min", hard);
    margin.soft = params.param(label + "_inradius_min", soft);
    const auto threshold = label + "_volume_radius_threshold";
    margin.output = nh.advertise<Thresholds>(params.param(threshold + "_topic", device + "/" + threshold), 1);
    margin.input = nh.subscribe<Scalar>(params.param(label + "_inradius_topic", source), 1,
        [this, &margin](const Scalar::ConstPtr& message)
    {
      if (std::isfinite(message->data))
      {
        margin.value = message->data;
        last_input_ = ros::Time::now();
      }
      else
        margin.value.reset();
    });
    margin.command = nh.subscribe<Thresholds>(params.param(threshold + "_cmd_topic", device + "/" + threshold + "_cmd"),
        1, [&margin, label](const Thresholds::ConstPtr& message)
    {
      const auto& values = message->data;
      if (values.size() < 2 || !std::isfinite(values[0]) || !std::isfinite(values[1]) || values[0] > values[1])
      {
        ROS_WARN_STREAM("Ignored " << label << " threshold command: expected finite [hard_min, min]");
        return;
      }
      margin.hard = values[0];
      margin.soft = values[1];
      ROS_INFO_STREAM(label << " volume radius thresholds: " << margin.hard << " / " << margin.soft);
    });
  }

  void update(const ros::TimerEvent&)
  {
    const auto now = ros::Time::now();
    const bool missing_inradius = enabled_ && (!force_.value || !torque_.value ||
                                               (now - last_input_).toSec() > timeout_);
    Scalar scale;
    scale.data = 1.;
    const char* state = "disabled";
    if (enabled_)
    {
      if (missing_inradius)
      {
        state = "missing_inradius";
        scale.data = std::clamp(missing_scale_, 0., 1.);
      }
      else if (*force_.value <= force_.hard || *torque_.value <= torque_.hard)
      {
        state = "danger";
        scale.data = std::clamp(min_scale_, 0., 1.);
      }
      else
      {
        scale.data = std::max(min_scale_, std::min({1., force_.scale(), torque_.scale()}));
        state = scale.data < 1. ? "warning" : "safe";
      }
    }
    scale_pub_.publish(scale);
    force_.publish();
    torque_.publish();
    // Waiting for the first pair is normal. Warn once when an available pair is lost.
    const bool lost_inradius = missing_inradius && had_inradius_;
    had_inradius_ = enabled_ && !missing_inradius;
    if (!lost_inradius && (missing_inradius || (log_period_ > 0. && (now - last_log_).toSec() < log_period_)))
      return;
    last_log_ = now;
    ROS_LOG((std::string(state) == "danger" || lost_inradius) ?
            ros::console::levels::Warn : ros::console::levels::Info, ROSCONSOLE_DEFAULT_NAME,
            "shape_safety state=%s force_volume_radius=%.4f torque_volume_radius=%.4f safety_scale=%.3f "
            "thresholds force(hard/min)=%.4f/%.4f torque(hard/min)=%.4f/%.4f",
            state, force_.value.value_or(-1.), torque_.value.value_or(-1.), scale.data,
            force_.hard, force_.soft, torque_.hard, torque_.soft);
  }

  double timeout_;
  bool enabled_;
  bool had_inradius_{false};
  double missing_scale_, min_scale_, log_period_;
  Margin force_, torque_;
  ros::Time last_input_, last_log_;
  ros::Publisher scale_pub_;
  ros::Timer timer_;
};
}

int main(int argc, char** argv)
{
  std::vector<std::string> arguments;
  ros::removeROSArgs(argc, argv, arguments);
  const bool use_filter = arguments.size() == 2 && arguments[1] == "--filter";
  if (arguments.size() > 1 && !use_filter)
    return 2;
  ros::init(argc, argv, use_filter ? "fc_min_lowpass" : "volume_radius_monitor");
  ros::NodeHandle nh, params("~");
  try
  {
    if (use_filter)
      filter(nh, params);
    else
    {
      Monitor monitor(nh, params);
      ros::spin();
    }
    return 0;
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
}
