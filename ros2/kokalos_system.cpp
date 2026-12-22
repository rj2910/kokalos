// SPDX-License-Identifier: Apache-2.0
#include "kokalos_system.hpp"

#include <algorithm>
#include <set>
#include <stdexcept>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "kokalos/mock_buses.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace kokalos {

namespace hi = hardware_interface;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace {

std::string Get(const std::unordered_map<std::string, std::string>& p, const std::string& k,
                const std::string& def) {
  auto it = p.find(k);
  return it == p.end() ? def : it->second;
}
double GetD(const std::unordered_map<std::string, std::string>& p, const std::string& k, double def) {
  auto it = p.find(k);
  return it == p.end() ? def : std::stod(it->second);
}
bool GetB(const std::unordered_map<std::string, std::string>& p, const std::string& k, bool def) {
  auto it = p.find(k);
  if (it == p.end()) return def;
  std::string v = it->second;
  std::transform(v.begin(), v.end(), v.begin(), ::tolower);
  return v == "true" || v == "1" || v == "yes";
}

// kp / kd: per-cycle MIT gains (HardwareCore JointCommand); NaN = the configured ones.
constexpr char kKp[] = "kp";
constexpr char kKd[] = "kd";
const std::set<std::string> kMotorCommands{hi::HW_IF_POSITION, hi::HW_IF_VELOCITY, hi::HW_IF_EFFORT, kKp, kKd};
const std::set<std::string> kServoCommands{hi::HW_IF_POSITION};
// reply_age: seconds since the actuator's last good reply (HardwareCore JointState).
constexpr char kReplyAge[] = "reply_age";
const std::set<std::string> kStates{hi::HW_IF_POSITION, hi::HW_IF_VELOCITY, hi::HW_IF_EFFORT, kReplyAge};

}  // namespace

CallbackReturn KokalosSystem::on_init(const hi::HardwareInfo& info) {
  if (hi::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  const auto& hp = info_.hardware_parameters;
  try {
    use_mock_ = GetB(hp, "use_mock", false);
    mock_dt_ = GetD(hp, "mock_dt", 0.002);
    serial_baud_ = static_cast<uint32_t>(GetD(hp, "serial_baud", 1000000));

    CoreOptions o;
    o.can_rate_hz = GetD(hp, "can_rate_hz", 500.0);
    o.watchdog_timeout = std::chrono::microseconds(static_cast<int64_t>(GetD(hp, "watchdog_timeout_ms", 50) * 1000));
    o.motor_comm_timeout_ms = static_cast<uint32_t>(GetD(hp, "motor_comm_timeout_ms", 100));
    o.enable_ramp_s = GetD(hp, "enable_ramp_s", 1.0);
    o.max_missed_replies = static_cast<int>(GetD(hp, "max_missed_replies", 10));
    o.read_budget = std::chrono::microseconds(static_cast<int64_t>(GetD(hp, "read_budget_us", 500)));
    o.servo_sync_read = GetB(hp, "servo_sync_read", true);
    o.damping_kd = GetD(hp, "damping_kd", 3.0);
    o.stop_lease_path = Get(hp, "stop_lease_path", "");
    o.stop_lease_timeout_s = GetD(hp, "stop_lease_timeout_ms", 50) / 1000.0;

    std::vector<double> motor_init, servo_init;
    std::set<std::string> can_set, serial_set;
    for (const auto& j : info_.joints) {
      const auto& p = j.parameters;
      const std::string type = Get(p, "type", "");
      const std::string bus = Get(p, "bus", "");
      if (bus.empty()) throw std::runtime_error(j.name + ": missing <param name=\"bus\">");
      const auto id = static_cast<uint8_t>(GetD(p, "id", 0));
      const auto& allowed = type == "feetech" ? kServoCommands : kMotorCommands;
      for (const auto& ci : j.command_interfaces) {
        if (!allowed.count(ci.name)) throw std::runtime_error(j.name + ": unsupported command interface " + ci.name);
      }
      for (const auto& si : j.state_interfaces) {
        if (!kStates.count(si.name)) throw std::runtime_error(j.name + ": unsupported state interface " + si.name);
      }
      if (type == "myactuator") {
        MotorConfig m;
        m.name = j.name;
        m.bus = bus;
        m.id = id;
        m.model = Get(p, "model", "");
        m.kp = GetD(p, "kp", 0.0);
        m.kd = GetD(p, "kd", 0.0);
        m.velocity_limit = GetD(p, "velocity_limit", 0.0);
        m.position_min = GetD(p, "position_min", m.position_min);
        m.position_max = GetD(p, "position_max", m.position_max);
        m.direction = GetD(p, "direction", 1.0);
        m.offset = GetD(p, "offset", 0.0);
        // Protocol edition and MIT frame scaling. Defaults are the published ones
        // for that edition; overriding them is a bench decision, see myactuator_mit.hpp.
        const std::string proto = Get(p, "protocol", "v4.3");
        const auto parsed = myactuator::ParseProtocol(proto);
        if (!parsed) throw std::runtime_error(j.name + ": protocol '" + proto + "' is not v3.9, v4.3 or v4.4");
        m.protocol = *parsed;
        m.max_torque = GetD(p, "max_torque", 0.0);
        m.ranges = myactuator::RangesFor(m.protocol, m.max_torque);
        m.ranges.p_max = GetD(p, "mit_p_max", m.ranges.p_max);
        m.ranges.p_min = -m.ranges.p_max;
        m.ranges.v_max = GetD(p, "mit_v_max", m.ranges.v_max);
        m.ranges.v_min = -m.ranges.v_max;
        m.ranges.t_max = GetD(p, "mit_t_max", m.ranges.t_max);
        m.ranges.t_min = -m.ranges.t_max;
        m.ranges.kp_max = GetD(p, "mit_kp_max", m.ranges.kp_max);
        m.ranges.kd_max = GetD(p, "mit_kd_max", m.ranges.kd_max);
        kind_.push_back({true, motors_.size()});
        motors_.push_back(m);
        motor_init.push_back(GetD(p, "mock_initial_position", 0.0));
        can_set.insert(bus);
      } else if (type == "feetech") {
        ServoConfig s;
        s.name = j.name;
        s.bus = bus;
        s.id = id;
        s.zero_counts = static_cast<int>(GetD(p, "zero_counts", 2048));
        s.direction = GetD(p, "direction", 1.0);
        s.min_counts = static_cast<int>(GetD(p, "min_counts", 0));
        s.max_counts = static_cast<int>(GetD(p, "max_counts", 4095));
        s.speed_unit_rpm = GetD(p, "speed_unit_rpm", s.speed_unit_rpm);
        kind_.push_back({false, servos_.size()});
        servos_.push_back(s);
        servo_init.push_back(GetD(p, "mock_initial_position", 0.0));
        serial_set.insert(bus);
      } else {
        throw std::runtime_error(j.name + ": <param name=\"type\"> must be myactuator or feetech");
      }
    }
    can_lines_.assign(can_set.begin(), can_set.end());
    for (const auto& s : serial_set) {
      const std::string dev = Get(hp, "serial." + s + ".device", "");
      if (dev.empty() && !use_mock_) throw std::runtime_error("missing hardware param serial." + s + ".device");
      serial_lines_.push_back({s, dev});
    }
    mock_initial_ = motor_init;
    mock_initial_.insert(mock_initial_.end(), servo_init.begin(), servo_init.end());
    core_ = std::make_unique<HardwareCore>(o, motors_, servos_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger_, "kokalos: %s", e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "kokalos: %zu motors on %zu CAN lines, %zu servos on %zu serial lines%s", motors_.size(),
              can_lines_.size(), servos_.size(), serial_lines_.size(), use_mock_ ? " (MOCK: no hardware)" : "");
  return CallbackReturn::SUCCESS;
}

bool KokalosSystem::OpenBuses(std::string* error) {
  can_owned_.clear();
  serial_owned_.clear();
  for (const auto& line : can_lines_) {
    if (use_mock_) {
      auto bus = std::make_unique<MockCanBus>(line, mock_dt_);
      for (size_t i = 0; i < motors_.size(); ++i) {
        if (motors_[i].bus != line) continue;
        MockMotorParams mp;
        mp.ranges = motors_[i].ranges;
        mp.protocol = motors_[i].protocol;
        if (mp.protocol == myactuator::Protocol::kV44) {
          mp.ranges.t_min = -motors_[i].max_torque;
          mp.ranges.t_max = motors_[i].max_torque;
        }
        mp.initial_position = (mock_initial_[i] - motors_[i].offset) / motors_[i].direction;
        bus->AddMotor(motors_[i].id, mp);
      }
      can_owned_.push_back(std::move(bus));
    } else {
      auto bus = OpenSocketCan(line, error);
      if (!bus) return false;
      can_owned_.push_back(std::move(bus));
    }
    core_->AttachCan(line, can_owned_.back().get());
  }
  for (const auto& [name, device] : serial_lines_) {
    if (use_mock_) {
      auto bus = std::make_unique<MockFeetechBus>(name);
      for (size_t s = 0; s < servos_.size(); ++s) {
        if (servos_[s].bus != name) continue;
        MockServoParams sp;
        const double rad = mock_initial_[motors_.size() + s];
        sp.initial_position_counts =
            servos_[s].zero_counts + static_cast<int>(rad / servos_[s].direction / (2 * 3.14159265358979323846) * 4096);
        bus->AddServo(servos_[s].id, sp);
      }
      serial_owned_.push_back(std::move(bus));
    } else {
      auto port = OpenSerial(device, serial_baud_, error);
      if (!port) return false;
      serial_owned_.push_back(std::move(port));
    }
    core_->AttachSerial(name, serial_owned_.back().get());
  }
  return true;
}

CallbackReturn KokalosSystem::on_configure(const rclcpp_lifecycle::State&) {
  std::string err;
  if (!OpenBuses(&err)) {
    RCLCPP_ERROR(logger_, "kokalos: opening the buses failed: %s", err.c_str());
    return CallbackReturn::ERROR;
  }
  std::vector<std::string> warnings;
  if (!core_->Configure(&err, &warnings)) {
    RCLCPP_ERROR(logger_, "kokalos: configure failed (torque stays off): %s", err.c_str());
    core_->CutTorque();
    return CallbackReturn::ERROR;
  }
  for (const auto& w : warnings) RCLCPP_WARN(logger_, "kokalos: %s", w.c_str());
  RCLCPP_INFO(logger_, "kokalos: torque off, pose read, commands synced");
  return CallbackReturn::SUCCESS;
}

CallbackReturn KokalosSystem::on_cleanup(const rclcpp_lifecycle::State&) {
  core_->CutTorque();
  return CallbackReturn::SUCCESS;
}

CallbackReturn KokalosSystem::on_activate(const rclcpp_lifecycle::State&) {
  std::string err;
  if (!core_->Activate(&err)) {
    RCLCPP_ERROR(logger_, "kokalos: activate refused: %s", err.c_str());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "kokalos: enabled at the measured pose, gains ramping");
  return CallbackReturn::SUCCESS;
}

CallbackReturn KokalosSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  core_->Deactivate();
  return CallbackReturn::SUCCESS;
}

CallbackReturn KokalosSystem::on_shutdown(const rclcpp_lifecycle::State&) {
  if (core_) core_->Deactivate();
  return CallbackReturn::SUCCESS;
}

CallbackReturn KokalosSystem::on_error(const rclcpp_lifecycle::State&) {
  if (core_) core_->CutTorque();
  return CallbackReturn::SUCCESS;
}

std::vector<hi::StateInterface> KokalosSystem::export_state_interfaces() {
  std::vector<hi::StateInterface> out;
  for (size_t k = 0; k < info_.joints.size(); ++k) {
    const auto& jn = info_.joints[k];
    for (const auto& si : jn.state_interfaces) {
      JointState& s = core_->StateOf(CoreIndex(k));
      double* ptr = si.name == hi::HW_IF_POSITION ? &s.position
                    : si.name == hi::HW_IF_VELOCITY ? &s.velocity
                    : si.name == kReplyAge          ? &s.reply_age
                                                    : &s.effort;
      out.emplace_back(jn.name, si.name, ptr);
    }
  }
  return out;
}

std::vector<hi::CommandInterface> KokalosSystem::export_command_interfaces() {
  std::vector<hi::CommandInterface> out;
  for (size_t k = 0; k < info_.joints.size(); ++k) {
    const auto& jn = info_.joints[k];
    for (const auto& ci : jn.command_interfaces) {
      JointCommand& c = core_->CommandOf(CoreIndex(k));
      double* ptr = ci.name == hi::HW_IF_POSITION ? &c.position
                    : ci.name == hi::HW_IF_VELOCITY ? &c.velocity
                    : ci.name == kKp                ? &c.kp
                    : ci.name == kKd                ? &c.kd
                                                    : &c.effort;
      out.emplace_back(jn.name, ci.name, ptr);
    }
  }
  return out;
}

hi::return_type KokalosSystem::read(const rclcpp::Time& time, const rclcpp::Duration&) {
  if (core_->Read(time.seconds())) return hi::return_type::OK;
  RCLCPP_ERROR_THROTTLE(logger_, throttle_clock_, 1000, "kokalos: %s", core_->FaultReason().c_str());
  return hi::return_type::ERROR;
}

hi::return_type KokalosSystem::write(const rclcpp::Time& time, const rclcpp::Duration&) {
  const bool ok = core_->Write(time.seconds());
  const bool damped = core_->Damped();
  if (damped && !was_damped_) {
    RCLCPP_WARN(logger_, "kokalos: damping every motor: %s", core_->DampReason().c_str());
  }
  was_damped_ = damped;
  return ok ? hi::return_type::OK : hi::return_type::ERROR;
}

}  // namespace kokalos

PLUGINLIB_EXPORT_CLASS(kokalos::KokalosSystem, hardware_interface::SystemInterface)
