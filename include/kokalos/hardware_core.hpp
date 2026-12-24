// SPDX-License-Identifier: Apache-2.0
//
// Everything the ros2_control plugin does, without ROS, so it can be unit
// tested against the mock buses on any machine.
//
// Start-up order (ariadne's kokalos entry, and the Daedalus wiring rules):
//   Configure: 1. torque off on every motor and servo
//              2. arm the motors' own comms-loss cut-off (MyActuator 0xB3)
//              3. read every joint's position
//              4. set every command to that position ("sync")
//   Activate:  5. read the pose again, refuse if any joint is outside its limits
//              6. servos: goal = present position, then torque on
//              7. motors: start MIT frames at the measured pose, with kp and kd
//                 ramped from 0 to their set values over enable_ramp_s
//              8. arm the host watchdog
// Any fault (watchdog, silent motor or servo, over-speed) cuts torque on
// every line and latches until Deactivate.
#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "kokalos/buses.hpp"
#include "kokalos/feetech_sts.hpp"
#include "kokalos/myactuator_mit.hpp"
#include "kokalos/stop_lease.hpp"
#include "kokalos/watchdog.hpp"

namespace kokalos {

struct MotorConfig {
  std::string name;
  std::string bus;  // CAN line name, e.g. "can0"
  uint8_t id = 0;   // 1..32
  std::string model;
  // Protocol edition of the motor's firmware: decides the reply layout and the
  // t_ff scale. A bench fact: read it from the motor before trusting the default.
  myactuator::Protocol protocol = myactuator::Protocol::kV43;
  // V4.4 only: the motor's "Max Torque" parameter (N*m) as read in MyActuator's
  // host software. t_ff is scaled to +-this; required, there is no safe default.
  double max_torque = 0.0;
  myactuator::MitRanges ranges{};  // for V4.4, t_min/t_max are set from max_torque
  double kp = 0.0;  // final MIT gains once the ramp is done
  double kd = 0.0;
  // rad/s at the joint. 0 = no extra limit. The X4-36-L is rated at 24 V and
  // spins faster than rated on the 48 V line, so it gets one (rated 83 rpm).
  double velocity_limit = 0.0;
  double position_min = -std::numeric_limits<double>::infinity();
  double position_max = std::numeric_limits<double>::infinity();
  double direction = 1.0;  // joint = direction * motor + offset
  double offset = 0.0;
};

struct ServoConfig {
  std::string name;
  std::string bus;  // serial line name
  uint8_t id = 0;
  int zero_counts = 2048;  // counts at joint zero
  double direction = 1.0;
  int min_counts = 0;
  int max_counts = 4095;
  double speed_unit_rpm = feetech::kDefaultSpeedUnitRpm;
};

struct CoreOptions {
  std::chrono::microseconds watchdog_timeout{50000};
  uint32_t motor_comm_timeout_ms = 100;  // sent with 0xB3; 0 leaves it off
  double enable_ramp_s = 1.0;
  int max_missed_replies = 10;  // consecutive cycles before a fault
  std::chrono::microseconds request_timeout{20000};  // start-up request/reply
  std::chrono::microseconds read_budget{500};        // per line, per cycle
  double can_rate_hz = 1000.0;
  double max_bus_load = 0.75;
  double overspeed_factor = 1.25;  // fault above factor * velocity_limit
  bool servo_sync_read = true;
  // Damping: every motor gets kp 0, kd damping_kd, t_ff 0; servos hold.
  double damping_kd = 3.0;
  // theseus's stop lease (stop_lease.hpp). Empty = not used. When set, every
  // Write() damps if the lease says stop, can't be read, or its stop process
  // has not renewed it for stop_lease_timeout_s.
  std::string stop_lease_path;
  double stop_lease_timeout_s = 0.05;
  // Feetech present current, per serial line: how many servos to read it from
  // each cycle, in turn (one extra SYNC READ of register 69, 2 bytes each).
  // 0 = off (the default). On the 8-servo 12 V line, 2 gives each servo's current
  // at 125 Hz and keeps the line under 2 ms a cycle (docs/interface.md). A cycle
  // that sends torque limits skips it; a missed current reply is not a fault.
  std::map<std::string, int> servo_current_per_cycle;
};

struct JointState {
  double position = 0.0;
  double velocity = 0.0;
  double effort = 0.0;  // N*m for motors; fraction of max (-1..1) for servos
  // Seconds since this actuator's last good reply, as of the latest Read().
  // kokalos repeats a silent actuator's last state, so this is the only way a
  // controller can see it go quiet before kokalos's own missed-reply fault.
  double reply_age = 0.0;
  // Servos only: present current in A (signed, Feetech register 69), from the
  // latest current read (servo_current_per_cycle). NaN = never read.
  // current_age: seconds since that read, as reply_age. A servo's `effort` is
  // its present load (register 60, read every cycle), a fraction of max torque.
  double current = std::numeric_limits<double>::quiet_NaN();
  double current_age = std::numeric_limits<double>::infinity();
};

struct JointCommand {
  double position = std::numeric_limits<double>::quiet_NaN();
  double velocity = std::numeric_limits<double>::quiet_NaN();
  double effort = std::numeric_limits<double>::quiet_NaN();
  // Per-cycle MIT gains for motors (ignored for servos). NaN = the configured
  // MotorConfig kp/kd. Clamped to kp <= 500 and the frame's kd range, and scaled
  // by the enable ramp like the configured gains.
  double kp = std::numeric_limits<double>::quiet_NaN();
  double kd = std::numeric_limits<double>::quiet_NaN();
};

enum class CoreState { kUnconfigured, kInactive, kActive, kFault };
const char* ToString(CoreState s);

class HardwareCore {
 public:
  HardwareCore(CoreOptions opts, std::vector<MotorConfig> motors, std::vector<ServoConfig> servos);
  ~HardwareCore();

  // Buses are not owned. They must outlive the core.
  void AttachCan(const std::string& name, CanBus* bus);
  void AttachSerial(const std::string& name, SerialPort* bus);

  bool Configure(std::string* error, std::vector<std::string>* warnings = nullptr);
  bool Activate(std::string* error);
  void Deactivate();
  bool Read(double now_s);  // now_s: the controller's clock, used for reply_age
  bool Write(double now_s);
  // Torque off on every line. Safe from any thread; never throws.
  void CutTorque();

  // Damp every motor (kp 0, kd damping_kd, t_ff 0) and hold the servos, from the
  // next Write() on. Latched: commands are ignored until Release() or the next
  // Activate(). Safe from any thread. A fault still wins: it cuts torque.
  void DampAll(const std::string& why);
  // Back to commands: the commands are reset to the current pose, gains ramp up
  // again from zero. Refused unless active, and while the stop lease (if used)
  // still says stop. Call it from the thread that runs Read()/Write().
  bool Release(std::string* error);
  bool Damped() const { return damped_.load(); }

  // Feetech torque limit (register 48) for joint i, in 0.1 % of max torque,
  // clamped to 0..1000. Sent by the next Write() (one SYNC WRITE per line, only
  // servos whose value changed), so only while active; if that cycle's Read()
  // used the spare time for current, by the Write() after. Returns the clamped
  // value, or -1 if i is not a servo. Safe from any thread. Not re-sent on its
  // own: a servo that loses power reloads 48 from EEPROM 16 (default 1000).
  int SetServoTorqueLimit(size_t i, int tenths_of_percent);
  // The last limit requested for joint i, or -1 if none (the servo's own value).
  int ServoTorqueLimit(size_t i) const;
  std::string DampReason() const;

  CoreState State() const;
  std::string FaultReason() const;

  // Joints: motors first, in config order, then servos.
  size_t Size() const { return motors_.size() + servos_.size(); }
  const std::string& Name(size_t i) const;
  bool IsMotor(size_t i) const { return i < motors_.size(); }
  JointState& StateOf(size_t i) { return states_[i]; }
  JointCommand& CommandOf(size_t i) { return commands_[i]; }
  int MissedReplies(size_t i) const { return missed_[i]; }

 private:
  bool CheckConfig(std::string* error, std::vector<std::string>* warnings);
  bool TorqueOffAndCheck(std::string* error);
  bool ArmMotorTimeouts(std::string* error);
  bool ReadPose(std::string* error);
  bool ServoRead(const std::string& bus, const std::vector<size_t>& idx, bool fault_on_missing);
  void EnableServos();
  void Fault(const std::string& why);
  // Wait for replies from `want` (motor ids) on one line; returns those seen.
  std::map<uint8_t, CanFrame> Collect(CanBus* bus, std::vector<uint8_t> want, uint8_t command,
                                      std::chrono::microseconds budget);
  bool ReadOnce();
  void HandleCanFrame(const std::string& bus, const CanFrame& f, std::vector<bool>* seen);

  double MotorToJoint(size_t i, double motor) const;
  double JointToMotor(size_t i, double joint) const;
  double ServoCountsToJoint(size_t s, int counts) const;
  int JointToServoCounts(size_t s, double joint) const;

  CoreOptions opts_;
  std::vector<MotorConfig> motors_;
  std::vector<ServoConfig> servos_;
  std::map<std::string, CanBus*> can_;
  std::map<std::string, SerialPort*> serial_;
  std::map<std::string, std::vector<size_t>> motors_by_bus_;  // indices into motors_
  std::map<std::string, std::vector<size_t>> servos_by_bus_;  // indices into servos_

  std::vector<JointState> states_;
  std::vector<JointCommand> commands_;
  std::vector<double> held_position_;  // last valid position command, joint frame
  std::vector<int> missed_;
  std::vector<double> last_reply_s_;  // Read() time of the last good reply; NaN = not yet
  double now_s_ = std::numeric_limits<double>::quiet_NaN();  // set during Read() only
  std::vector<bool> awaiting_;  // a reply is expected this cycle

  mutable std::mutex state_mu_;
  CoreState state_ = CoreState::kUnconfigured;
  std::string fault_reason_;
  std::timed_mutex serial_mu_;
  Watchdog watchdog_;
  double ramp_start_ = -1.0;

  std::atomic<bool> damped_{false};
  std::string damp_reason_;  // guarded by state_mu_
  bool damp_applied_ = false;  // Write() has captured the servo hold pose; Write thread only
  std::unique_ptr<StopLease> lease_;

  mutable std::mutex limit_mu_;
  std::vector<int> torque_limit_;          // per servo, -1 = never set
  std::vector<bool> torque_limit_pending_;  // per servo, to send on the next Write
  std::map<std::string, size_t> current_next_;     // per line: whose current is read next
  std::map<std::string, bool> current_read_done_;  // per line: this cycle's Read() read current
  std::vector<double> current_s_;                   // per servo: when its current was read
  void ServoCurrentRead(const std::string& bus, const std::vector<size_t>& idx, double now_s);
  // The last consistent stop record read since Activate(). A failed or torn read
  // keeps it, so only its age (stop_lease_timeout_s) can turn read failures into
  // a damp; theseus's writer may be preempted mid-record.
  std::optional<StopLease::Stop> lease_last_good_;
  std::string LeaseVerdict();
};

}  // namespace kokalos
