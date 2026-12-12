#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>

#include "can_ros2_control/hands/ruiyan/ry_h2_w0611_protocol.h"

namespace can_ros2_control
{
class RyH2W0611CanHardware : public hardware_interface::SystemInterface
{
public:
  ~RyH2W0611CanHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& state) override;

  std::vector<hardware_interface::StateInterface::ConstSharedPtr>
  on_export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface::SharedPtr>
  on_export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration&) override;
  hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override;

private:
  static constexpr std::size_t kMotorCount = 6;
  using Feedback = std::array<std::optional<ruiyan::Feedback>, kMotorCount>;
  using Targets = std::array<std::optional<ruiyan::Target>, kMotorCount>;

  bool open_socket();
  void stop_io();
  void poll_bus();
  std::optional<ruiyan::Feedback> exchange(
    uint8_t id, const std::optional<ruiyan::Target>& target, std::chrono::milliseconds timeout);

  std::string interface_ = "can0";
  std::array<uint8_t, kMotorCount> motor_ids_{};
  int poll_hz_ = 50;
  std::chrono::milliseconds timeout_{3};
  double initial_max_vel_ = 0.9;
  double initial_max_torqe_ = 0.5;

  std::array<double, kMotorCount> full_stroke_rad_{};
  std::array<bool, kMotorCount> position_command_{};
  std::array<std::array<double, 3>, kMotorCount> commands_{};
  std::array<std::array<double, 7>, kMotorCount> states_{};
  struct PassiveJoint
  {
    std::size_t source;
    std::array<double, 6> coefficients;
    std::array<double, 2> state;
  };
  std::vector<PassiveJoint> passive_joints_;
  std::mutex io_mutex_;
  std::condition_variable wake_io_;
  bool running_ = false;
  Feedback feedback_{};
  Targets targets_{};
  int socket_fd_ = -1;
  std::thread io_thread_;
};
}  // namespace can_ros2_control
