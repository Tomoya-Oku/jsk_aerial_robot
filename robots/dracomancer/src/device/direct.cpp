#include "../control/joints.h"
#include "../control/output_lock.h"
#include "../control/shutdown.h"

#include <json/json.h>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <spinal/DirectServoCurrent.h>
#include <spinal/DirectServoMode.h>
#include <spinal/GetBoardInfo.h>
#include <spinal/ServoStates.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

namespace
{
using Clock = std::chrono::steady_clock;
using Mode = spinal::DirectServoMode;
using JointState = sensor_msgs::JointState;
using Xml = XmlRpc::XmlRpcValue;
using dracomancer::defaultServoDirection;
using dracomancer::kServoAnglePerCount;
using dracomancer::kServoReferenceTick;
using dracomancer::nearestTurnZero;
using dracomancer::unwrapServoTick;
constexpr double kCurrentUnit = 0.00269;
constexpr double kTimeout = 0.15;
constexpr double kArmSkew = 0.05;
constexpr int kMaxServoCount = 10;
constexpr auto kRpcTimeout = std::chrono::seconds(2);

double age(Clock::time_point time)
{
  return std::chrono::duration<double>(Clock::now() - time).count();
}

class RpcQueue
{
  struct Task
  {
    Mode service;
    std::promise<Mode::Response> result;
    std::atomic<bool> canceled{false};
  };

  struct State
  {
    ros::ServiceClient client;
    std::shared_ptr<dracomancer::OutputLock> owner;
    std::mutex mutex;
    std::condition_variable wake;
    std::deque<std::shared_ptr<Task>> pending;
    bool stopping{false};
  };

public:
  struct Ticket
  {
    std::future<Mode::Response> result;
    std::shared_ptr<Task> task;
    Clock::time_point started{Clock::now()};
    void cancel() const { task->canceled = true; }
  };

  RpcQueue(ros::ServiceClient client, std::shared_ptr<dracomancer::OutputLock> owner)
    : state_(std::make_shared<State>())
  {
    state_->client = std::move(client);
    state_->owner = std::move(owner);
    // This worker only owns its own state. A stalled rosserial call cannot
    // block the wall-clock watchdog or keep the driver alive at shutdown.
    std::thread([state = state_] { run(*state); }).detach();
  }

  ~RpcQueue()
  {
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->stopping = true;
    }
    state_->wake.notify_one();
  }

  Ticket submit(Mode::Request request)
  {
    auto task = std::make_shared<Task>();
    task->service.request = request;
    Ticket ticket{task->result.get_future(), task};
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      auto& queue = state_->pending;
      queue.erase(std::remove_if(queue.begin(), queue.end(), [](const auto& entry) { return entry->canceled.load(); }),
                  queue.end());
      if (queue.size() >= 32)
      {
        if (request.action != Mode::Request::STOP)
        {
          task->result.set_exception(std::make_exception_ptr(std::runtime_error("Spinal RPC queue is full")));
          return ticket;
        }
        // Retain OFF requests even when inactive requests have filled the queue.
        auto replace = std::find_if(queue.rbegin(), queue.rend(), [](const auto& entry)
        {
          return entry->service.request.action != Mode::Request::STOP;
        });
        if (replace == queue.rend())
        {
          task->result.set_exception(std::make_exception_ptr(std::runtime_error("Spinal STOP queue is full")));
          return ticket;
        }
        queue.erase(std::next(replace).base());
      }
      queue.push_back(task);
    }
    state_->wake.notify_one();
    return ticket;
  }

private:
  static void run(State& state)
  {
    while (true)
    {
      std::shared_ptr<Task> task;
      {
        std::unique_lock<std::mutex> lock(state.mutex);
        state.wake.wait(lock, [&] { return state.stopping || !state.pending.empty(); });
        if (state.pending.empty())
          return;
        task = std::move(state.pending.front());
        state.pending.pop_front();
      }
      if (task->canceled)
        continue;
      try
      {
        if (!state.client.call(task->service))
          throw std::runtime_error("Spinal service timeout/error");
        task->result.set_value(task->service.response);
      }
      catch (...)
      {
        task->result.set_exception(std::current_exception());
      }
    }
  }

  std::shared_ptr<State> state_;
};

struct Joint
{
  bool mapped{false};
  std::string bus;
  int index{}, id{}, direction{};
  double zero{}, radians_per_tick{}, nm_per_amp{}, configured_torque{}, torque_limit{};
  int current_limit{}, device_limit{};

  // Read-only joints publish measured angles from zero_tick without torque calibration.
  bool observed{false}, received{false};
  std::int64_t ticks{};
  int previous{};

  double position{}, commanded{};
  int raw{}, error{255};
  ros::Time stamp;
  Clock::time_point feedback{}, command{};
  bool prepared{false}, armed{false}, preparing{false};
  uint32_t session{}, sequence{};
  uint64_t generation{};
  std::optional<RpcQueue::Ticket> arm_request;

  bool fresh() const
  {
    const double sample_age = (ros::Time::now() - stamp).toSec();
    return error == 0 && age(feedback) < kTimeout && sample_age >= -0.1 && sample_age < kTimeout;
  }

  int toRaw(double torque) const
  {
    if (std::abs(torque) > torque_limit)
      throw std::invalid_argument("Torque exceeds calibrated limit");
    const int limit = std::min(current_limit, device_limit);
    const double value = torque / nm_per_amp / kCurrentUnit * direction;
    if (limit < 1 || limit > 1193 || std::abs(value) > limit)
      throw std::invalid_argument("Invalid current limit or torque exceeds device limit");
    return static_cast<int>(std::nearbyint(value));  // Python round() likewise uses ties-to-even.
  }
};

struct Bus
{
  std::vector<std::string> joints, observed;
  // Physical IDs expected on this bus, from the servo_ids table in the hardware YAML.
  std::set<int> expected_ids;
  std::unique_ptr<RpcQueue> queue;
  ros::Publisher current;
  ros::Subscriber states;
};

double number(const Xml& values, const std::string& key)
{
  if (!values.hasMember(key))
    throw std::invalid_argument("Missing actuator parameter " + key);
  auto value = values[key];
  double result;
  if (value.getType() == Xml::TypeInt)
    result = static_cast<int>(value);
  else if (value.getType() == Xml::TypeDouble)
    result = static_cast<double>(value);
  else
    throw std::invalid_argument("Expected numeric actuator parameter " + key);
  if (!std::isfinite(result))
    throw std::invalid_argument("Non-finite actuator parameter " + key);
  return result;
}

int integer(const Xml& values, const std::string& key)
{
  if (!values.hasMember(key))
    throw std::invalid_argument("Missing actuator parameter " + key);
  auto value = values[key];
  if (value.getType() != Xml::TypeInt)
    throw std::invalid_argument("Expected integer actuator parameter " + key);
  return static_cast<int>(value);
}

class Direct
{
public:
  Direct(ros::NodeHandle& nh, ros::NodeHandle& params, ros::NodeHandle& timers)
    : calibrated_(params.param("calibrated", false)), dual_(params.param("dual_spinal", false)),
      // Device-level haptic mode (set by haptics.launch); the private value remains as a fallback.
      haptics_(nh.param("haptic_feedback", params.param("haptic_feedback", false))), nh_(nh)
  {
    // Simulated time is allowed: the real device may run beside a Gazebo DRAGON.
    // Output timing uses wall timers and freshness compares stamps on the same clock.
    if (!nh.getParam("joints", names_))
      throw std::invalid_argument("Missing joints");
    for (const auto& name : names_)
      joints_.try_emplace(name);
    readConfig(params);
    connect(nh, params);
    state_pub_ = nh.advertise<JointState>("joint_states", 1);
    measured_pub_ = nh.advertise<JointState>("measured_joint_states", 1);
    status_pub_ = nh.advertise<std_msgs::String>("control/status", 1, true);
    // Both sources stay subscribed; torques() accepts only the one that matches the current mode,
    // which follows haptic_feedback at runtime (manual panel torque or haptic torque with HOLD).
    torque_sub_ = nh.subscribe<JointState>("torque_cmd", 1, [this](const JointState::ConstPtr& message)
    {
      torques(message, false);
    });
    haptic_sub_ = nh.subscribe<JointState>("haptic_torque", 1, [this](const JointState::ConstPtr& message)
    {
      torques(message, true);
    });
    hold_sub_ = nh.subscribe<std_msgs::Bool>("control/haptics_hold", 1, [this](const std_msgs::Bool::ConstPtr& message)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      held_ = message->data ? Clock::now() : Clock::time_point{};
    });
    for (const auto& name : names_)
    {
      mode_services_.push_back(nh.advertiseService<std_srvs::SetBool::Request, std_srvs::SetBool::Response>(
          "control/" + name + "/torque_mode", [this, name](auto& request, auto& response)
      {
        prepare(name, request.data, response);
        return true;
      }));
      if (joints_.at(name).mapped)
        restore_services_.push_back(nh.advertiseService<std_srvs::Trigger::Request, std_srvs::Trigger::Response>(
            "control/" + name + "/restore_position", [this, name](auto&, auto& response)
        {
          restore(name, response);
          return true;
        }));
    }
    stop_ = nh.advertiseService("control/stop", &Direct::stopService, this);
    watchdog_ = timers.createWallTimer(ros::WallDuration(0.025), &Direct::update, this);
    monitor_ = timers.createWallTimer(ros::WallDuration(0.2), &Direct::monitor, this);
  }

  void shutdown()
  {
    watchdog_.stop();
    monitor_.stop();
    std::lock_guard<std::mutex> lock(mutex_);
    shutting_down_ = true;
    stopJoints(mapped_);
  }

private:
  void readConfig(ros::NodeHandle& params)
  {
    if (dual_)
    {
      buses_.try_emplace("right");
      buses_.try_emplace("left");
    }
    else
      buses_.try_emplace("legacy");
    Xml config, ids;
    const bool has_config = params.getParam("actuators", config);
    const bool has_ids = params.getParam("servo_ids", ids);
    if ((has_config && config.getType() != Xml::TypeStruct) || (has_ids && ids.getType() != Xml::TypeStruct) ||
        (has_config && !dual_ && config.size() > kMaxServoCount))
      throw std::invalid_argument("Invalid actuators or physical servo ID table");
    if (dual_)
      expectIds(has_ids ? &ids : nullptr);
    if (dual_)
      for (const auto& name : names_)
      {
        // Physical IDs for read-only measurement: servo_ids, or right 1-7 and left 11-17.
        const auto split = name.find("_joint_");
        if (has_ids && ids.hasMember(name))
          ids_[name] = integer(ids, name);
        else if (!has_ids && split != std::string::npos)
          ids_[name] = std::stoi(name.substr(split + 7)) + (name.rfind("left_", 0) == 0 ? 10 : 0);
      }
    if (!has_config)
      return;
    std::set<std::pair<std::string, int>> indexes, physical_ids;
    for (auto it = config.begin(); it != config.end(); ++it)
    {
      const auto& name = it->first;
      const auto& values = it->second;
      if (!joints_.count(name) || values.getType() != Xml::TypeStruct)
        throw std::invalid_argument("Invalid actuator: " + name);
      // A zero_tick-only entry is a read-only measured zero; the joint is never actuated.
      if (values.size() == 1 && values.hasMember("zero_tick"))
      {
        zero_ticks_[name] = number(values, "zero_tick");
        continue;
      }
      auto& joint = joints_.at(name);
      joint.bus = dual_ ? name.substr(0, name.find('_')) : "legacy";
      joint.index = integer(values, "index");
      joint.id = values.hasMember("id") ? integer(values, "id") : integer(ids, name);
      if (!buses_.count(joint.bus) || joint.index < 0 || joint.index >= (dual_ ? 7 : kMaxServoCount) ||
          joint.id < 0 || joint.id > 252 || (dual_ && joint.id != integer(ids, name)) ||
          !indexes.emplace(joint.bus, joint.index).second || !physical_ids.emplace(joint.bus, joint.id).second)
        throw std::invalid_argument("Invalid or duplicate servo index/ID for " + name);
      joint.zero = number(values, "zero_tick");
      joint.radians_per_tick = number(values, "radians_per_tick");
      joint.configured_torque = number(values, "max_torque_nm");
      joint.nm_per_amp = number(values, "joint_nm_per_amp");
      joint.direction = integer(values, "direction");
      const double current = number(values, "max_current_amp");
      if (joint.radians_per_tick <= 0. || joint.configured_torque <= 0. || joint.nm_per_amp <= 0. ||
          (joint.direction != 1 && joint.direction != -1) || current < kCurrentUnit)
        throw std::invalid_argument("Invalid encoder, torque conversion or limits for " + name);
      joint.current_limit = joint.device_limit = static_cast<int>(std::min(1193., std::floor(current / kCurrentUnit)));
      joint.torque_limit = std::min(joint.configured_torque, joint.current_limit * kCurrentUnit * joint.nm_per_amp);
      joint.mapped = true;
      mapped_.push_back(name);
      buses_.at(joint.bus).joints.push_back(name);
    }
  }

  // Keep servo_ids as the single source of the physical IDs on each dual-Spinal bus.
  void expectIds(Xml* ids)
  {
    if (!ids)
    {
      // Backward-compatible default: right 1-7 and left 11-17.
      for (int id = 1; id <= 7; ++id)
      {
        buses_.at("right").expected_ids.insert(id);
        buses_.at("left").expected_ids.insert(id + 10);
      }
      return;
    }
    for (auto it = ids->begin(); it != ids->end(); ++it)
    {
      const auto bus = it->first.substr(0, it->first.find('_'));
      if (!buses_.count(bus) || !joints_.count(it->first) ||
          !buses_.at(bus).expected_ids.insert(integer(*ids, it->first)).second)
        throw std::invalid_argument("Invalid or duplicate physical servo ID for " + it->first);
    }
  }

  std::vector<spinal::ServoInfo> verifyBoard(ros::NodeHandle& nh, const std::string& service, const std::string& bus)
  {
    auto client = nh.serviceClient<spinal::GetBoardInfo>(service);
    spinal::GetBoardInfo board;
    if (!client.waitForExistence(ros::Duration(10.)) || !client.call(board) ||
        board.response.boards.size() != 1 || board.response.boards.front().slave_id != 0)
      throw std::runtime_error("Expected one direct-UART board on " + bus);
    const auto& servos = board.response.boards.front().servos;
    std::set<int> ids;
    for (const auto& servo : servos)
      ids.insert(servo.id);
    // Only buses that are actually driven must have a complete ID table.
    if (buses_.at(bus).expected_ids.size() != 7)
      throw std::invalid_argument("servo_ids must list seven physical IDs on the " + bus + " bus");
    if (servos.size() != 7 || ids != buses_.at(bus).expected_ids)
      throw std::runtime_error("Unexpected DYNAMIXEL IDs on " + bus);
    for (const auto& name : buses_.at(bus).joints)
    {
      const auto& joint = joints_.at(name);
      if (servos.at(joint.index).id != joint.id)
        throw std::runtime_error("Spinal scan index and physical ID disagree for " + name);
    }
    return servos;
  }

  // Measure the unactuated joints on a bus with the same conversion as the preview.
  void observeJoints(const std::string& bus_name, Bus& bus, const std::vector<spinal::ServoInfo>& servos)
  {
    std::map<int, std::size_t> scans;
    for (std::size_t index = 0; index < servos.size(); ++index)
      scans.emplace(servos[index].id, index);
    for (const auto& name : names_)
    {
      auto& joint = joints_.at(name);
      const auto id = ids_.find(name);
      if (joint.mapped || name.rfind(bus_name + "_", 0) != 0 || id == ids_.end())
        continue;
      const auto scan = scans.find(id->second);
      if (scan == scans.end() || servos[scan->second].external_encoder_flag ||
          servos[scan->second].joint_resolution != servos[scan->second].servo_resolution)
      {
        ROS_WARN_STREAM("Servo ID " << id->second << " for " << name << " is not a detected direct-drive servo");
        continue;
      }
      joint.bus = bus_name;
      joint.index = static_cast<int>(scan->second);
      joint.id = id->second;
      joint.direction = defaultServoDirection(bus_name == "right", joint.id);
      joint.radians_per_tick = kServoAnglePerCount;
      const auto zero = zero_ticks_.find(name);
      joint.zero = zero == zero_ticks_.end() ? kServoReferenceTick : zero->second;
      joint.observed = true;
      bus.observed.push_back(name);
    }
  }

  // A bus without actuated joints only needs its board info and servo states.
  void observeBus(ros::NodeHandle& nh, const std::string& prefix, const std::string& name, Bus& bus)
  {
    auto client = nh.serviceClient<spinal::GetBoardInfo>(prefix + "/get_board_info/" + name);
    spinal::GetBoardInfo board;
    if (!client.waitForExistence(ros::Duration(10.)) || !client.call(board) ||
        board.response.boards.size() != 1 || board.response.boards.front().slave_id != 0)
    {
      ROS_WARN_STREAM("No direct-UART board on " << name << "; its joints stay unmeasured");
      return;
    }
    observeJoints(name, bus, board.response.boards.front().servos);
    if (!bus.observed.empty())
      bus.states = nh.subscribe<spinal::ServoStates>(prefix + "/servo/states/" + name, 1,
          [this, name](const spinal::ServoStates::ConstPtr& message) { states(*message, name); });
  }

  void connect(ros::NodeHandle& nh, ros::NodeHandle& params)
  {
    auto prefix = params.param<std::string>("spinal_ns", "/dracomancer");
    prefix.erase(prefix.find_last_not_of('/') + 1);
    std::vector<std::string> paths;
    for (const auto& [name, bus] : buses_)
    {
      if (dual_ && bus.joints.empty())
        continue;
      paths.push_back(nh.resolveName(modePath(params, prefix, name)));
      paths.push_back(nh.resolveName(currentPath(params, prefix, name)));
    }
    if (calibrated_ && !mapped_.empty())
    {
      const char* master = std::getenv("ROS_MASTER_URI");
      output_lock_ = std::make_shared<dracomancer::OutputLock>(
          paths, master ? master : "http://localhost:11311", std::filesystem::temp_directory_path());
    }
    for (auto& [name, bus] : buses_)
    {
      if (dual_ && bus.joints.empty())
      {
        observeBus(nh, prefix, name, bus);
        continue;
      }
      if (dual_)
        observeJoints(name, bus, verifyBoard(nh, prefix + "/get_board_info/" + name, name));
      auto client = nh.serviceClient<Mode>(modePath(params, prefix, name));
      if (!client.waitForExistence(ros::Duration(30.)))
        throw std::runtime_error("Spinal mode service is unavailable for " + name);
      bus.queue = std::make_unique<RpcQueue>(std::move(client), output_lock_);
      bus.current = nh.advertise<spinal::DirectServoCurrent>(currentPath(params, prefix, name), 1);
      const auto state = dual_ ? prefix + "/servo/states/" + name :
          params.param<std::string>("state_topic", "/dracomancer/servo/states");
      bus.states = nh.subscribe<spinal::ServoStates>(state, 1,
          [this, name](const spinal::ServoStates::ConstPtr& message) { states(*message, name); });
    }
  }

  std::string modePath(ros::NodeHandle& params, const std::string& prefix, const std::string& bus) const
  {
    return dual_ ? prefix + "/direct_servo_mode/" + bus :
        params.param<std::string>("mode_service", "/dracomancer/direct_servo_mode");
  }

  std::string currentPath(ros::NodeHandle& params, const std::string& prefix, const std::string& bus) const
  {
    return dual_ ? prefix + "/servo/direct_current/" + bus :
        params.param<std::string>("current_topic", "/dracomancer/servo/direct_current");
  }

  void states(const spinal::ServoStates& message, const std::string& bus)
  {
    const double sample_age = (ros::Time::now() - message.stamp).toSec();
    if (message.stamp.isZero() || sample_age < -0.1 || sample_age > 0.5)
      return;
    std::array<const spinal::ServoState*, 256> indexed{};
    for (const auto& servo : message.servos)
    {
      if (indexed[servo.index])
        return;
      indexed[servo.index] = &servo;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    auto names = buses_.at(bus).joints;
    names.insert(names.end(), buses_.at(bus).observed.begin(), buses_.at(bus).observed.end());
    for (const auto& name : names)
    {
      auto& joint = joints_.at(name);
      const auto* servo = indexed[joint.index];
      if (!servo || message.stamp <= joint.stamp)
        continue;
      joint.ticks = joint.received ? unwrapServoTick(joint.ticks, joint.previous, servo->angle) : servo->angle;
      joint.previous = servo->angle;
      // Only a direct-drive joint turns once per servo turn, so only then resolve the boot turn.
      if (!joint.received && std::abs(joint.radians_per_tick / kServoAnglePerCount - 1.) < 1e-6)
        joint.zero = nearestTurnZero(joint.ticks, joint.zero);
      joint.received = true;
      joint.position = (joint.ticks - joint.zero) * joint.radians_per_tick * joint.direction;
      joint.error = servo->error;
      joint.stamp = message.stamp;
      joint.feedback = Clock::now();
    }
  }

  RpcQueue::Ticket submit(const Joint& joint, int action, uint32_t session = 0, int cap = 0)
  {
    Mode::Request request;
    request.index = joint.index;
    request.servo_id = joint.id;
    request.action = action;
    request.session = session;
    request.current_limit = cap;
    return buses_.at(joint.bus).queue->submit(request);
  }

  Mode::Response result(RpcQueue::Ticket& ticket)
  {
    if (ticket.result.wait_until(ticket.started + kRpcTimeout) != std::future_status::ready)
    {
      ticket.cancel();
      throw std::runtime_error("Spinal service timeout/error");
    }
    auto reply = ticket.result.get();
    if (!reply.success || reply.servo_id != ticket.task->service.request.servo_id ||
        reply.model_number != 1020)
      throw std::runtime_error("Spinal refused action " + std::to_string(ticket.task->service.request.action) +
                               ": status " + std::to_string(reply.status));
    return reply;
  }

  bool allowed() const { return !haptics_ || age(held_) < kTimeout; }

  void prepare(const std::string& name, bool enabled, std_srvs::SetBool::Response& response)
  {
    auto& joint = joints_.at(name);
    uint64_t generation;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!joint.mapped)
      {
        response.message = "Unmapped joint (read-only measured angle, never actuated)";
        return;
      }
      if (!enabled)
      {
        stopJoints({name});
        response.success = true;
        response.message = "Stopped; current mode stays selected on the servo, torque OFF";
        return;
      }
      if (shutting_down_ || !calibrated_ || !joint.fresh() || joint.preparing || joint.arm_request)
      {
        response.message = "Calibration, fresh error-free state, and idle service required";
        return;
      }
      if (joint.prepared)
      {
        response.success = true;
        response.message = "Already prepared";
        return;
      }
      generation = ++joint.generation;
      joint.preparing = true;
    }
    try
    {
      auto query = submit(joint, Mode::Request::QUERY);
      const int cap = std::min(joint.current_limit, static_cast<int>(result(query).current_limit));
      auto pending = [&]
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (joint.generation != generation || shutting_down_)
          throw std::runtime_error("Preparation canceled");
        if (cap < 1)
          throw std::runtime_error("Invalid Current Limit readback");
        return submit(joint, Mode::Request::PREPARE, nextSession(), cap);
      }();
      const auto reply = result(pending);
      std::lock_guard<std::mutex> lock(mutex_);
      if (joint.generation != generation || shutting_down_)
        throw std::runtime_error("Preparation canceled");
      if (reply.operating_mode != 0 || reply.torque_enabled || reply.session == 0 ||
          reply.timeout_ms != 250 || reply.firmware_version < 38)
        throw std::runtime_error("Unexpected prepare readback");
      joint.session = reply.session;
      joint.device_limit = cap;
      joint.torque_limit = std::min(joint.configured_torque, cap * kCurrentUnit * joint.nm_per_amp);
      joint.prepared = true;
      joint.preparing = false;
      joint.sequence = 0;
      response.success = true;
      response.message = "Mode 0 verified, torque OFF. Hold the torque button to arm.";
    }
    catch (const std::exception& error)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (joint.generation == generation)
        stopJoints({name});
      response.message = error.what();
    }
  }

  uint32_t nextSession()
  {
    const uint32_t token = random_();
    return token ? token : 1;
  }

  void torques(const JointState::ConstPtr& message, bool haptic)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_ || haptic != haptics_ || !allowed())
      return;
    const double sample_age = (ros::Time::now() - message->header.stamp).toSec();
    if (message->header.stamp.isZero() || sample_age < -0.05 || sample_age >= kTimeout ||
        !dracomancer::validJointValues(*message, message->effort))
    {
      stopJoints(mapped_);
      return;
    }
    std::vector<int> currents;
    try
    {
      for (std::size_t i = 0; i < message->name.size(); ++i)
      {
        const auto& joint = joints_.at(message->name[i]);
        if (!joint.mapped)
          throw std::invalid_argument("Unmapped joint");
        currents.push_back(joint.toRaw(message->effort[i]));
      }
    }
    catch (const std::exception&)
    {
      stopJoints(mapped_);
      return;
    }
    for (std::size_t i = 0; i < message->name.size(); ++i)
    {
      auto& joint = joints_.at(message->name[i]);
      if (!joint.prepared || !joint.fresh())
        continue;
      joint.raw = currents[i];
      joint.commanded = message->effort[i];
      joint.command = Clock::now();
      if (joint.raw != 0 && !joint.armed && !joint.arm_request)
        joint.arm_request.emplace(submit(joint, Mode::Request::ARM, joint.session));
    }
  }

  void publishCurrent(const std::vector<std::string>& names, bool zero)
  {
    for (const auto& [bus, connection] : buses_)
    {
      spinal::DirectServoCurrent message;
      for (const auto& name : names)
      {
        auto& joint = joints_.at(name);
        if (joint.bus != bus || joint.session == 0)
          continue;
        message.index.push_back(joint.index);
        message.session.push_back(joint.session);
        message.sequence.push_back(++joint.sequence);
        message.current.push_back(zero ? 0 : joint.raw);
      }
      if (!message.index.empty() && connection.current)
        connection.current.publish(message);
    }
  }

  // Caller holds mutex_. STOP queues after an in-flight ARM; the Spinal
  // session deadline is independent of this process and its ROS connection.
  void stopJoints(const std::vector<std::string>& names)
  {
    publishCurrent(names, true);
    for (const auto& name : names)
    {
      auto& joint = joints_.at(name);
      if (joint.arm_request)
      {
        joint.arm_request->cancel();
        joint.arm_request.reset();
      }
      joint.preparing = joint.prepared = joint.armed = false;
      joint.session = joint.raw = 0;
      joint.commanded = 0.;
      ++joint.generation;
      submit(joint, Mode::Request::STOP);
    }
  }

  bool stopService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopJoints(mapped_);
    response.success = true;
    response.message = "Zero sent and OFF requested; MCU independently expires old sessions";
    return true;
  }

  void restore(const std::string& name, std_srvs::Trigger::Response& response)
  {
    try
    {
      auto ticket = [&]
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stopJoints({name});
        return submit(joints_.at(name), Mode::Request::RESTORE);
      }();
      result(ticket);
      response.success = true;
      response.message = "Original position setup restored; torque remains OFF";
    }
    catch (const std::exception& error)
    {
      response.message = error.what();
    }
  }

  void finishArming(Joint& joint)
  {
    const auto reply = result(*joint.arm_request);
    if (!joint.prepared || !joint.fresh() || !allowed() || age(joint.command) >= kTimeout ||
        reply.session != joint.session || !reply.torque_enabled || reply.operating_mode != 0)
      throw std::runtime_error("ARM canceled or expired");
    joint.armed = true;
    joint.arm_request.reset();
  }

  void update(const ros::WallTimerEvent&)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_ || !ros::ok())
      return;
    // A mode change stops every torque output; the operator prepares torque mode again.
    bool haptics = haptics_;
    nh_.getParamCached("haptic_feedback", haptics);
    const bool switched = haptics != haptics_;
    if (switched)
    {
      haptics_ = haptics;
      held_ = {};
      ROS_WARN_STREAM("Torque source: " << (haptics_ ? "haptic feedback (HOLD required)" : "manual panel torque"));
    }
    std::vector<std::string> expired, armed;
    for (const auto& name : mapped_)
    {
      auto& joint = joints_.at(name);
      if (switched && (joint.prepared || joint.arm_request || joint.armed))
      {
        expired.push_back(name);
        continue;
      }
      if (joint.arm_request && (joint.arm_request->result.wait_for(std::chrono::seconds(0)) ==
              std::future_status::ready || Clock::now() - joint.arm_request->started >= kRpcTimeout))
      {
        try { finishArming(joint); }
        catch (const std::exception&) { expired.push_back(name); continue; }
      }
      if (joint.prepared && (!joint.fresh() || ((joint.arm_request || joint.armed) &&
                            (!allowed() || age(joint.command) >= kTimeout))))
        expired.push_back(name);
      else if (joint.armed)
        armed.push_back(name);
    }
    stopJoints(expired);
    publishCurrent(armed, false);
    publishState();
  }

  void publishState() const
  {
    JointState state, measured;
    state.name = names_;
    state.header.stamp = ros::Time::now();
    Json::Value status;
    status["backend"] = "spinal_direct";
    status["haptic_feedback"] = haptics_;
    status["max_torque_by_joint"] = Json::objectValue;
    status["measured_joints"] = Json::arrayValue;
    std::set<std::string> fresh_buses;
    ros::Time newest;
    for (const auto& name : mapped_)
    {
      const auto& joint = joints_.at(name);
      status["max_torque_by_joint"][name] = joint.torque_limit;
      status["measured_joints"].append(name);
    }
    // Read-only joints add measured angles, but status keeps describing actuated joints only.
    const auto measurable = [this](const Joint& joint) {
      return joint.fresh() && ((calibrated_ && joint.mapped) || joint.observed);
    };
    for (const auto& name : names_)
    {
      const auto& joint = joints_.at(name);
      if (measurable(joint))
      {
        fresh_buses.insert(joint.bus);
        newest = std::max(newest, joint.stamp);
      }
    }
    for (const auto& name : names_)
    {
      const auto& joint = joints_.at(name);
      const bool available = calibrated_ && joint.mapped && joint.fresh();
      state.position.push_back(joint.position);
      status["torque_mode"][name] = joint.prepared;
      status["position"][name] = joint.position;
      status["commanded_torque"][name] = joint.commanded;
      status["available"][name] = available;
      status["armed"][name] = joint.armed;
      if (!measurable(joint) || (fresh_buses.size() == 2 && (newest - joint.stamp).toSec() > kArmSkew))
        continue;
      measured.name.push_back(name);
      measured.position.push_back(joint.position);
      if (measured.header.stamp.isZero() || joint.stamp < measured.header.stamp)
        measured.header.stamp = joint.stamp;
    }
    state_pub_.publish(state);
    measured_pub_.publish(measured);
    std_msgs::String text;
    text.data = Json::FastWriter().write(status);
    status_pub_.publish(text);
  }

  void monitor(const ros::WallTimerEvent&)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_ || mapped_.empty())
      return;
    if (monitor_request_)
    {
      const auto& name = mapped_.at(monitor_index_);
      auto& joint = joints_.at(name);
      auto& ticket = *monitor_request_;
      if (ticket.result.wait_for(std::chrono::seconds(0)) != std::future_status::ready &&
          Clock::now() - ticket.started < kRpcTimeout)
        return;
      if (joint.generation == monitor_generation_)
      {
        try
        {
          const auto reply = result(ticket);
          if (reply.session != joint.session || reply.operating_mode != 0 ||
              (monitor_armed_ && !reply.torque_enabled))
            stopJoints({name});
        }
        catch (const std::exception&) { stopJoints({name}); }
      }
      monitor_request_.reset();
    }
    const auto& joint = joints_.at(mapped_[monitor_next_]);
    if (joint.prepared && !joint.preparing && !joint.arm_request)
    {
      monitor_request_.emplace(submit(joint, Mode::Request::QUERY));
      monitor_index_ = monitor_next_;
      monitor_generation_ = joint.generation;
      monitor_armed_ = joint.armed;
    }
    monitor_next_ = (monitor_next_ + 1) % mapped_.size();
  }

  bool calibrated_, dual_, haptics_;
  ros::NodeHandle nh_;
  bool shutting_down_{false};
  Clock::time_point held_{};
  std::mutex mutex_;
  std::random_device random_;
  std::vector<std::string> names_, mapped_;
  std::map<std::string, Joint> joints_;
  std::map<std::string, double> zero_ticks_;
  std::map<std::string, int> ids_;
  std::shared_ptr<dracomancer::OutputLock> output_lock_;
  std::map<std::string, Bus> buses_;
  std::optional<RpcQueue::Ticket> monitor_request_;
  std::size_t monitor_index_{}, monitor_next_{};
  uint64_t monitor_generation_{};
  bool monitor_armed_{};
  ros::Publisher state_pub_, measured_pub_, status_pub_;
  ros::Subscriber torque_sub_, haptic_sub_, hold_sub_;
  std::vector<ros::ServiceServer> mode_services_, restore_services_;
  ros::ServiceServer stop_;
  ros::WallTimer watchdog_, monitor_;
};
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "spinal_control", ros::init_options::NoSigintHandler);
  dracomancer::watchSignals();
  ros::NodeHandle nh, params("~"), timers;
  ros::CallbackQueue timer_queue;
  timers.setCallbackQueue(&timer_queue);
  try
  {
    Direct node(nh, params, timers);
    // Slow ROS services never share the watchdog's callback queue.
    ros::AsyncSpinner callbacks(4), watchdog(1, &timer_queue);
    callbacks.start();
    watchdog.start();
    while (ros::ok() && !dracomancer::interrupted)
      ros::WallDuration(0.01).sleep();
    node.shutdown();
    callbacks.stop();
    watchdog.stop();
    ros::shutdown();
    return 0;
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
}
