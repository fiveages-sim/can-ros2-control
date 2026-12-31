#include "can_ros2_control/hands/ruiyan/ry_h2_w0611_can_hardware.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <system_error>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace can_ros2_control
{
namespace
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr std::array<const char*, 3> kCommandInterfaces{"stroke", "max_vel", "max_torqe"};
// H2 has no torque feedback. Keep effort last and zero even without CAN feedback.
constexpr std::array<const char*, 8> kStateInterfaces{
  "stroke", "stroke_rate", "current", "tactile_force", "fault_code", "position", "velocity", "effort"};
constexpr std::array<const char*, 3> kPassiveInterfaces{"position", "velocity", "effort"};
constexpr std::size_t kStrokeStateCount = 5;
constexpr double kRadiansPerDegree = 0.017453292519943295;
const auto kLogger = rclcpp::get_logger("RyH2W0611CanHardware");

template<std::size_t N>
bool has_interfaces(
  const std::vector<hardware_interface::InterfaceInfo>& declared,
  const std::array<const char*, N>& expected, std::size_t count = N)
{
  return declared.size() == count && std::all_of(
    expected.begin(), expected.begin() + count, [&](const char* name) {
      return std::any_of(declared.begin(), declared.end(), [&](const auto& interface) {
        return interface.name == name;
      });
    });
}

int bounded_parameter(const std::string& text, int lower, int upper)
{
  std::size_t end = 0;
  const int value = std::stoi(text, &end, text.rfind("0x", 0) == 0 ? 16 : 10);
  if (end != text.size() || value < lower || value > upper)
  {
    throw std::invalid_argument("parameter out of range: " + text);
  }
  return value;
}
double bounded_real(const std::string& text, double lower, double upper)
{
  std::size_t end = 0;
  const double value = std::stod(text, &end);
  if (end != text.size() || !(value >= lower && value <= upper))
  {
    throw std::invalid_argument("parameter out of range: " + text);
  }
  return value;
}

void configure_classic_can(const std::string& name)
{
  if (name.empty() || name.size() >= IFNAMSIZ || name.front() == '-' ||
      name.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_.:-")
        != std::string::npos)
  {
    throw std::invalid_argument("invalid CAN interface name: " + name);
  }

  const std::string query = "ip -details -oneline link show dev " + name;
  FILE* pipe = popen(query.c_str(), "r");
  if (!pipe)
  {
    throw std::runtime_error("cannot query " + name);
  }
  std::string details;
  char buffer[512];
  while (std::fgets(buffer, sizeof(buffer), pipe))
  {
    details += buffer;
  }
  if (pclose(pipe) != 0 || details.find("link/can ") == std::string::npos)
  {
    throw std::runtime_error("missing or non-CAN interface: " + name);
  }

  const auto start = details.find('<');
  const auto end = details.find('>');
  if (start == std::string::npos || end == std::string::npos || end <= start)
  {
    throw std::runtime_error("cannot read interface flags for " + name);
  }
  const auto flags = "," + details.substr(start + 1, end - start - 1) + ",";
  const bool is_virtual = details.find(" vcan ") != std::string::npos;
  if (flags.find(",UP,") != std::string::npos)
  {
    // Do not cycle a running bus shared with other devices.
    if (is_virtual || (details.find(" mtu 16 ") != std::string::npos &&
        details.find("bitrate 1000000 ") != std::string::npos))
    {
      return;
    }
    throw std::runtime_error(name + " is UP with incompatible settings; bring it DOWN first");
  }

  std::string command = "sudo -n ip link set " + name + " up";
  if (!is_virtual)
  {
    command += " type can bitrate 1000000";
    if (details.find(" mtu 72 ") != std::string::npos)
    {
      command += " fd off";
    }
  }
  if (std::system(command.c_str()) != 0)
  {
    throw std::runtime_error("cannot start " + name + "; check sudo permissions for: " + command);
  }
  std::this_thread::sleep_for(100ms);
}

uint16_t encode_limit(double limit, uint16_t scale)
{
  return static_cast<uint16_t>(std::lround(limit * scale));
}
}  // namespace

RyH2W0611CanHardware::~RyH2W0611CanHardware()
{
  stop_io();
}

CallbackReturn RyH2W0611CanHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams& params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }
  if (info_.joints.size() != kMotorCount && info_.joints.size() != kMotorCount + 5)
  {
    RCLCPP_ERROR(kLogger, "RY-H2-W0611 requires six motors followed by zero or five passive joints");
    return CallbackReturn::ERROR;
  }

  const auto setting = [this](const char* key, const char* fallback) -> std::string {
      const auto it = info_.hardware_parameters.find(key);
      return it == info_.hardware_parameters.end() ? fallback : it->second;
    };
  try
  {
    interface_ = setting("can_interface", "can0");
    poll_hz_ = bounded_parameter(setting("poll_hz", "50"), 1, 50);
    timeout_ = std::chrono::milliseconds{
      bounded_parameter(setting("response_timeout_ms", "3"), 1, 100)};
    initial_max_vel_ = bounded_real(setting("initial_max_vel", "0.9"), 0.0, 1.0);
    initial_max_torqe_ = bounded_real(
      setting("initial_max_torqe", "0.5"), 1.0 / ruiyan::kCurrentScale, 1.0);
    for (std::size_t i = 0; i < kMotorCount; ++i)
    {
      const auto& joint = info_.joints[i];
      const auto calibration = joint.parameters.find("full_stroke_deg");
      if (calibration != joint.parameters.end())
      {
        std::size_t end = 0;
        const double degrees = std::stod(calibration->second, &end);
        if (end != calibration->second.size() || !(degrees > 0.0 && degrees <= 360.0))
        {
          throw std::invalid_argument("invalid full_stroke_deg for " + joint.name);
        }
        full_stroke_rad_[i] = degrees * kRadiansPerDegree;
      }
      auto command_interfaces = kCommandInterfaces;
      position_command_[i] = std::any_of(
        joint.command_interfaces.begin(), joint.command_interfaces.end(), [](const auto& interface) {
          return interface.name == "position";
        });
      if (position_command_[i])
      {
        if (full_stroke_rad_[i] == 0.0)
        {
          throw std::invalid_argument("position command requires full_stroke_deg for " + joint.name);
        }
        command_interfaces[0] = "position";
      }
      const auto state_count = full_stroke_rad_[i] > 0.0 ? kStateInterfaces.size() : kStrokeStateCount;
      if (!has_interfaces(joint.command_interfaces, command_interfaces) ||
          !has_interfaces(joint.state_interfaces, kStateInterfaces, state_count))
      {
        throw std::invalid_argument("invalid interfaces for " + joint.name);
      }
      const auto id = bounded_parameter(joint.parameters.at("motor_id"), 1, 254);
      const auto end = motor_ids_.begin() + i;
      if (std::find(motor_ids_.begin(), end, id) != end)
      {
        throw std::invalid_argument("duplicate motor ID " + std::to_string(id));
      }
      motor_ids_[i] = static_cast<uint8_t>(id);
      // Initialize state interfaces to finite zeros so joint_state_broadcaster /
      // robot_state_publisher never emit NaN transforms before activation or on failure.
      states_[i].fill(0.0);
      commands_[i].fill(std::numeric_limits<double>::quiet_NaN());
    }
    passive_joints_.clear();
    const auto motors_end = info_.joints.begin() + kMotorCount;
    for (auto it = motors_end; it != info_.joints.end(); ++it)
    {
      const auto& source = it->parameters.at("source_joint");
      const auto motor = std::find_if(info_.joints.begin(), motors_end,
        [&](const auto& joint) { return joint.name == source; });
      if (motor == motors_end || !it->command_interfaces.empty() ||
          !has_interfaces(it->state_interfaces, kPassiveInterfaces))
      {
        throw std::invalid_argument("invalid passive joint " + it->name);
      }
      PassiveJoint passive{};
      passive.source = static_cast<std::size_t>(motor - info_.joints.begin());
      if (full_stroke_rad_[passive.source] <= 0.0)
      {
        throw std::invalid_argument("uncalibrated source " + source);
      }
      std::istringstream fit(it->parameters.at("polynomial_deg"));
      for (auto& coefficient : passive.coefficients)
      {
        if (!(fit >> coefficient) || !std::isfinite(coefficient))
        {
          throw std::invalid_argument("invalid polynomial for " + it->name);
        }
      }
      if (!(fit >> std::ws).eof())
      {
        throw std::invalid_argument("extra coefficients for " + it->name);
      }
      passive.state.fill(0.0);
      passive_joints_.push_back(passive);
    }
    configure_classic_can(interface_);
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(kLogger, "Invalid RY-H2-W0611 configuration: %s", error.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface::ConstSharedPtr>
RyH2W0611CanHardware::on_export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> interfaces;
  interfaces.reserve(
    kMotorCount * kStateInterfaces.size() + passive_joints_.size() * kPassiveInterfaces.size());
  for (std::size_t i = 0; i < kMotorCount; ++i)
  {
    const auto count = full_stroke_rad_[i] > 0.0 ? kStateInterfaces.size() : kStrokeStateCount;
    for (std::size_t j = 0; j < count; ++j)
    {
      interfaces.push_back(std::make_shared<hardware_interface::StateInterface>(
        info_.joints[i].name, kStateInterfaces[j], &states_[i][j]));
    }
  }
  for (std::size_t i = 0; i < passive_joints_.size(); ++i)
  {
    for (std::size_t j = 0; j < kPassiveInterfaces.size(); ++j)
    {
      interfaces.push_back(std::make_shared<hardware_interface::StateInterface>(
        info_.joints[kMotorCount + i].name, kPassiveInterfaces[j], &passive_joints_[i].state[j]));
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
RyH2W0611CanHardware::on_export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> interfaces;
  interfaces.reserve(kMotorCount * kCommandInterfaces.size());
  for (std::size_t i = 0; i < kMotorCount; ++i)
  {
    for (std::size_t j = 0; j < kCommandInterfaces.size(); ++j)
    {
      interfaces.push_back(std::make_shared<hardware_interface::CommandInterface>(
        info_.joints[i].name, j == 0 && position_command_[i] ? "position" : kCommandInterfaces[j],
        &commands_[i][j]));
    }
  }
  return interfaces;
}

CallbackReturn RyH2W0611CanHardware::on_activate(const rclcpp_lifecycle::State&)
{
  if (!open_socket())
  {
    RCLCPP_ERROR(kLogger, "Could not open %s: %s", interface_.c_str(), std::strerror(errno));
    stop_io();
    return CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < kMotorCount; ++i)
  {
    feedback_[i] = exchange(motor_ids_[i], std::nullopt, std::max(timeout_, 100ms));
    if (!feedback_[i])
    {
      RCLCPP_ERROR(kLogger, "No valid startup reply from motor %u", motor_ids_[i]);
      stop_io();
      return CallbackReturn::ERROR;
    }
    commands_[i] = {
      feedback_[i]->position / static_cast<double>(ruiyan::kPositionMax) *
      (position_command_[i] ? full_stroke_rad_[i] : 1.0),
      initial_max_vel_, initial_max_torqe_};
  }
  targets_ = {};
  read(rclcpp::Time(0, 0), rclcpp::Duration(0, 0));
  try
  {
    running_ = true;
    io_thread_ = std::thread(&RyH2W0611CanHardware::poll_bus, this);
  }
  catch (const std::system_error& error)
  {
    RCLCPP_ERROR(kLogger, "Could not start CAN polling: %s", error.what());
    stop_io();
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(kLogger, "Reading six motors on %s at %d Hz", interface_.c_str(), poll_hz_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn RyH2W0611CanHardware::on_deactivate(const rclcpp_lifecycle::State&)
{
  stop_io();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RyH2W0611CanHardware::on_shutdown(const rclcpp_lifecycle::State&)
{
  stop_io();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RyH2W0611CanHardware::on_error(const rclcpp_lifecycle::State&)
{
  stop_io();
  return CallbackReturn::SUCCESS;
}

return_type RyH2W0611CanHardware::read(const rclcpp::Time&, const rclcpp::Duration&)
{
  const std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
  if (lock.owns_lock())
  {
    for (std::size_t i = 0; i < kMotorCount; ++i)
    {
      if (const auto& state = feedback_[i])
      {
        const double stroke = state->position / static_cast<double>(ruiyan::kPositionMax);
        const double speed = state->velocity / 1000.0;
        states_[i] = {
          stroke, speed, state->current / 1000.0, state->touch / 100.0,
          static_cast<double>(state->fault), stroke * full_stroke_rad_[i], speed * full_stroke_rad_[i], 0.0};
      }
      else
      {
        // Hold the last valid finite position/stroke on missing CAN reply and zero velocities
        // instead of publishing NaN into /joint_states and breaking TF / RViz.
        states_[i][1] = 0.0;
        states_[i][6] = 0.0;
        states_[i].back() = 0.0;
      }
    }
    for (auto& passive : passive_joints_)
    {
      const auto& motor = states_[passive.source];
      if (!std::isfinite(motor[kStrokeStateCount]) || !std::isfinite(motor[kStrokeStateCount + 1]))
      {
        passive.state[1] = 0.0;
        continue;
      }
      const double x = motor[kStrokeStateCount] / kRadiansPerDegree;
      // Horner evaluation in degrees. The derivative is also valid in rad/rad.
      double angle = passive.coefficients.front();
      double slope = 0.0;
      for (std::size_t j = 1; j < passive.coefficients.size(); ++j)
      {
        slope = slope * x + angle;
        angle = angle * x + passive.coefficients[j];
      }
      const double pos_rad = angle * kRadiansPerDegree;
      const double vel_rad = slope * motor[kStrokeStateCount + 1];
      if (std::isfinite(pos_rad) && std::isfinite(vel_rad))
      {
        passive.state = {pos_rad, vel_rad, 0.0};
      }
      else
      {
        passive.state[1] = 0.0;
      }
    }
  }
  return return_type::OK;
}

return_type RyH2W0611CanHardware::write(const rclcpp::Time&, const rclcpp::Duration&)
{
  Targets next;
  for (std::size_t i = 0; i < kMotorCount; ++i)
  {
    const auto [position, max_vel, max_torqe] = commands_[i];
    const double stroke = position_command_[i] ? position / full_stroke_rad_[i] : position;
    if (stroke >= 0.0 && stroke <= 1.0 && max_vel >= 0.0 && max_vel <= 1.0 &&
        max_torqe >= 1.0 / ruiyan::kCurrentScale && max_torqe <= 1.0)
    {
      next[i] = ruiyan::Target{
        static_cast<uint16_t>(std::lround(stroke * ruiyan::kPositionMax)),
        encode_limit(max_vel, ruiyan::kSpeedScale), encode_limit(max_torqe, ruiyan::kCurrentScale)};
    }
  }
  const std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
  if (lock.owns_lock())
  {
    targets_ = next;
  }
  return return_type::OK;
}

bool RyH2W0611CanHardware::open_socket()
{
  const unsigned if_index = if_nametoindex(interface_.c_str());
  if (if_index == 0)
  {
    return false;
  }
  socket_fd_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (socket_fd_ < 0)
  {
    return false;
  }
  std::array<can_filter, kMotorCount> filters{};
  for (std::size_t i = 0; i < kMotorCount; ++i)
  {
    filters[i] = {motor_ids_[i] + 0x100U, CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_SFF_MASK};
  }
  if (setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), sizeof(filters)) != 0)
  {
    return false;
  }
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = static_cast<int>(if_index);
  return bind(socket_fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0;
}

std::optional<ruiyan::Feedback> RyH2W0611CanHardware::exchange(
  uint8_t id, const std::optional<ruiyan::Target>& target, std::chrono::milliseconds timeout)
{
  // Drain any stale late replies sitting in the socket buffer before issuing the next request.
  can_frame stale{};
  while (recv(socket_fd_, &stale, sizeof(stale), MSG_DONTWAIT) == sizeof(stale))
  {
  }

  can_frame request{};
  request.can_id = id;
  if (target)
  {
    const auto data = ruiyan::encode(*target);
    request.len = data.size();
    std::copy(data.begin(), data.end(), request.data);
  }
  else
  {
    request.len = 1;
    request.data[0] = ruiyan::kRead;
  }
  if (send(socket_fd_, &request, sizeof(request), 0) != sizeof(request))
  {
    return std::nullopt;
  }

  const auto deadline = Clock::now() + timeout;
  while (Clock::now() < deadline)
  {
    pollfd descriptor{socket_fd_, POLLIN, 0};
    const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
    const int ready = poll(&descriptor, 1, static_cast<int>(remaining.count()));
    if (ready < 0 && errno == EINTR)
    {
      continue;
    }
    if (ready <= 0 || !(descriptor.revents & POLLIN))
    {
      break;
    }
    can_frame reply{};
    if (recv(socket_fd_, &reply, sizeof(reply), 0) == sizeof(reply) &&
        reply.can_id == id + 0x100U && reply.len == 8 && reply.data[0] == request.data[0])
    {
      return ruiyan::decode(reply.data);
    }
  }
  return std::nullopt;
}

void RyH2W0611CanHardware::poll_bus()
{
  Targets last_command;
  for (std::size_t i = 0; i < kMotorCount; ++i)
  {
    last_command[i] = ruiyan::Target{
      feedback_[i]->position, encode_limit(initial_max_vel_, ruiyan::kSpeedScale),
      encode_limit(initial_max_torqe_, ruiyan::kCurrentScale)};
  }
  auto deadline = Clock::now();
  const auto period = std::chrono::nanoseconds{1000000000 / poll_hz_};
  bool motion_inhibited = false;
  Feedback latest = feedback_;
  std::array<unsigned, kMotorCount> miss_counts{};
  std::array<Clock::time_point, kMotorCount> last_miss_warn{};
  constexpr unsigned kMaxConsecutiveMisses = 5;
  while (true)
  {
    Targets requested;
    {
      std::unique_lock<std::mutex> lock(io_mutex_);
      if (wake_io_.wait_until(lock, deadline, [this] {return !running_;}))
      {
        return;
      }
      requested = targets_;
    }
    for (std::size_t i = 0; i < kMotorCount; ++i)
    {
      {
        const std::lock_guard<std::mutex> lock(io_mutex_);
        if (!running_)
        {
          return;
        }
      }
      const bool changed = requested[i] && !(requested[i] == last_command[i]);
      if (!motion_inhibited && changed && (!latest[i] || latest[i]->fault != 0))
      {
        RCLCPP_ERROR(kLogger, "Motor %u is not ready; motion inhibited until reactivation", motor_ids_[i]);
        motion_inhibited = true;
      }
      const bool move = !motion_inhibited && changed;
      const auto cmd = move ? requested[i] : std::nullopt;
      auto reply = exchange(motor_ids_[i], cmd, timeout_);
      if (!reply)
      {
        // Retry once on transient USB-CAN jitter before counting a missed frame.
        reply = exchange(motor_ids_[i], cmd, timeout_);
      }
      if (reply)
      {
        miss_counts[i] = 0;
        latest[i] = reply;
      }
      else
      {
        ++miss_counts[i];
        const auto now = Clock::now();
        if (last_miss_warn[i] == Clock::time_point{} || now - last_miss_warn[i] >= 2s)
        {
          RCLCPP_WARN(
            kLogger, "Motor %u missed %u consecutive CAN reply(ies) on %s (holding last position)",
            motor_ids_[i], miss_counts[i], interface_.c_str());
          last_miss_warn[i] = now;
        }
        if (miss_counts[i] >= kMaxConsecutiveMisses)
        {
          latest[i] = std::nullopt;
        }
      }
      if (move)
      {
        if (reply && reply->fault == 0)
        {
          last_command[i] = requested[i];
        }
        else
        {
          RCLCPP_ERROR(
            kLogger, "Motor %u control failed (fault %d, -1=no reply); motion inhibited until reactivation",
            motor_ids_[i], reply ? static_cast<int>(reply->fault) : -1);
          motion_inhibited = true;
        }
      }
    }
    {
      const std::lock_guard<std::mutex> lock(io_mutex_);
      feedback_ = latest;
    }
    deadline += period;
    const auto now = Clock::now();
    if (deadline < now)
    {
      deadline += period * ((now - deadline) / period + 1);
    }
  }
}

void RyH2W0611CanHardware::stop_io()
{
  {
    const std::lock_guard<std::mutex> lock(io_mutex_);
    running_ = false;
  }
  wake_io_.notify_one();
  if (io_thread_.joinable())
  {
    io_thread_.join();
  }
  if (socket_fd_ >= 0)
  {
    close(socket_fd_);
    socket_fd_ = -1;
  }
}
}  // namespace can_ros2_control

PLUGINLIB_EXPORT_CLASS(can_ros2_control::RyH2W0611CanHardware, hardware_interface::SystemInterface)
