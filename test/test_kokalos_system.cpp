// SPDX-License-Identifier: Apache-2.0
// Drives the real plugin class through its lifecycle with use_mock=true, using
// the generated 43-actuator demo URDF. Built only in a ROS 2 workspace.
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>

#include "hardware_interface/component_parser.hpp"
#include "kokalos_system.hpp"
#include "rclcpp_lifecycle/state.hpp"

using kokalos::CoreState;
using kokalos::KokalosSystem;

namespace {
std::string ReadFile(const std::string& path) {
  std::ifstream f(path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}
}  // namespace

TEST(KokalosSystem, MockLifecycle) {
  const auto infos = hardware_interface::parse_control_resources_from_urdf(ReadFile(KOKALOS_TEST_URDF));
  ASSERT_EQ(infos.size(), 1u);
  ASSERT_EQ(infos[0].joints.size(), 43u);

  KokalosSystem sys;
  const rclcpp_lifecycle::State unconfigured(lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  ASSERT_EQ(sys.on_init(infos[0]), hardware_interface::CallbackReturn::SUCCESS);
  auto states = sys.export_state_interfaces();
  auto commands = sys.export_command_interfaces();
  EXPECT_EQ(states.size(), 43u * 4);  // position, velocity, effort, reply_age
  EXPECT_EQ(commands.size(), 23u * 5 + 20u);  // motors: position, velocity, effort, kp, kd

  ASSERT_EQ(sys.on_configure(unconfigured), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(sys.core()->State(), CoreState::kInactive);
  // knee_left starts at 0.3 rad in the mock: state and command both synced to it.
  double knee_state = -1, knee_cmd = -1;
  for (auto& s : states) {
    if (s.get_name() == "knee_left/position") knee_state = s.get_value();
  }
  for (auto& c : commands) {
    if (c.get_name() == "knee_left/position") knee_cmd = c.get_value();
  }
  EXPECT_NEAR(knee_state, 0.3, 1e-3);
  EXPECT_NEAR(knee_cmd, 0.3, 1e-3);

  ASSERT_EQ(sys.on_activate(unconfigured), hardware_interface::CallbackReturn::SUCCESS);
  rclcpp::Time t(0, 0, RCL_STEADY_TIME);
  const rclcpp::Duration dt(0, 2000000);
  for (auto& c : commands) {
    if (c.get_name() == "hip_pitch_left/position") (void)c.set_value(0.2);
  }
  for (int k = 0; k < 1500; ++k, t += dt) {
    ASSERT_EQ(sys.read(t, dt), hardware_interface::return_type::OK);
    ASSERT_EQ(sys.write(t, dt), hardware_interface::return_type::OK);
  }
  double hip = 0;
  for (auto& s : states) {
    if (s.get_name() == "hip_pitch_left/position") hip = s.get_value();
  }
  EXPECT_NEAR(hip, 0.2, 0.02);
  // Every actuator answers every cycle in the mock, so its last reply is this cycle's.
  for (auto& s : states) {
    if (s.get_name() == "hip_pitch_left/reply_age" || s.get_name() == "wrist_roll_left/reply_age") {
      EXPECT_GE(s.get_value(), 0.0) << s.get_name();
      EXPECT_LE(s.get_value(), 0.0021) << s.get_name();
    }
  }

  ASSERT_EQ(sys.on_deactivate(unconfigured), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(sys.core()->State(), CoreState::kInactive);
}

TEST(KokalosSystem, RejectsUnknownInterface) {
  auto infos = hardware_interface::parse_control_resources_from_urdf(ReadFile(KOKALOS_TEST_URDF));
  hardware_interface::InterfaceInfo bad;
  bad.name = "stiffness";  // not an interface kokalos offers (kp and kd are)
  infos[0].joints[0].command_interfaces.push_back(bad);
  KokalosSystem sys;
  EXPECT_EQ(sys.on_init(infos[0]), hardware_interface::CallbackReturn::ERROR);
}
