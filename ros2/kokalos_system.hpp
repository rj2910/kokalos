// SPDX-License-Identifier: Apache-2.0
//
// ros2_control SystemInterface for the streamlined humanoid's motor buses.
// Thin wrapper: all bus logic, the start-up order and the watchdog live in
// kokalos::HardwareCore (include/kokalos/hardware_core.hpp).
//
// Lifecycle mapping:
//   on_init       parse <ros2_control> parameters, build the core
//   on_configure  open the lines (or the mock), torque off, arm 0xB3, read pose, sync
//   on_activate   re-read pose, check limits, enable with a gain ramp, arm watchdog
//   on_deactivate torque off
//   on_shutdown / on_error  torque off
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "kokalos/buses.hpp"
#include "kokalos/hardware_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace kokalos {

class KokalosSystem : public hardware_interface::SystemInterface {
 public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State& previous) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  // For tests.
  HardwareCore* core() { return core_.get(); }

 private:
  bool OpenBuses(std::string* error);
  // info_.joints index -> HardwareCore index (core keeps motors first).
  size_t CoreIndex(size_t k) const { return kind_[k].first ? kind_[k].second : motors_.size() + kind_[k].second; }

  bool use_mock_ = false;
  bool was_damped_ = false;  // for logging the damp once
  double mock_dt_ = 0.002;
  std::vector<MotorConfig> motors_;
  std::vector<ServoConfig> servos_;
  std::vector<double> mock_initial_;  // per joint, joint frame
  std::vector<std::string> can_lines_;
  std::vector<std::pair<std::string, std::string>> serial_lines_;  // name, device
  uint32_t serial_baud_ = 1000000;
  std::unique_ptr<HardwareCore> core_;
  std::vector<std::unique_ptr<CanBus>> can_owned_;
  std::vector<std::unique_ptr<SerialPort>> serial_owned_;
  std::vector<std::pair<bool, size_t>> kind_;  // per info_.joints: is motor, local index
  rclcpp::Logger logger_ = rclcpp::get_logger("kokalos");
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};
};

}  // namespace kokalos
