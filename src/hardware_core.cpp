// SPDX-License-Identifier: Apache-2.0
#include "kokalos/hardware_core.hpp"

#include <algorithm>
#include <utility>
#include <cmath>
#include <set>
#include <sstream>

#include "kokalos/bus_load.hpp"

namespace kokalos {

namespace mya = myactuator;
namespace ft = feetech;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kCountsToRad = 2.0 * kPi / ft::kCountsPerTurn;

double Or(double v, double fallback) { return std::isfinite(v) ? v : fallback; }

using Clock = std::chrono::steady_clock;

// Send one Feetech packet and collect up to `expect` status packets.
std::vector<ft::StatusPacket> Transact(SerialPort* port, const ft::Bytes& request, size_t expect,
                                       std::chrono::microseconds budget) {
  std::vector<ft::StatusPacket> out;
  port->DiscardInput();
  if (!port->Write(request.data(), request.size()) || expect == 0) return out;
  std::vector<uint8_t> buf;
  uint8_t chunk[256];
  const auto deadline = Clock::now() + budget;
  while (out.size() < expect) {
    const auto left = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now());
    const size_t n = port->Read(chunk, sizeof(chunk), std::max(left, std::chrono::microseconds(0)));
    if (n == 0) {
      if (Clock::now() >= deadline) break;
      continue;
    }
    buf.insert(buf.end(), chunk, chunk + n);
    for (;;) {
      size_t used = 0;
      auto s = ft::ParseStatus(buf.data(), buf.size(), &used);
      buf.erase(buf.begin(), buf.begin() + static_cast<long>(used));
      if (s) { out.push_back(*s); continue; }
      if (used == 0) break;
    }
  }
  return out;
}
}  // namespace

const char* ToString(CoreState s) {
  switch (s) {
    case CoreState::kUnconfigured: return "unconfigured";
    case CoreState::kInactive: return "inactive";
    case CoreState::kActive: return "active";
    case CoreState::kFault: return "fault";
  }
  return "?";
}

HardwareCore::HardwareCore(CoreOptions opts, std::vector<MotorConfig> motors, std::vector<ServoConfig> servos)
    : opts_(opts), motors_(std::move(motors)), servos_(std::move(servos)) {
  const size_t n = Size();
  states_.resize(n);
  commands_.resize(n);
  held_position_.assign(n, 0.0);
  missed_.assign(n, 0);
  last_reply_s_.assign(n, std::numeric_limits<double>::quiet_NaN());
  torque_limit_.assign(servos_.size(), -1);
  torque_limit_pending_.assign(servos_.size(), false);
  current_s_.assign(servos_.size(), std::numeric_limits<double>::quiet_NaN());
  awaiting_.assign(n, false);
  for (auto& m : motors_) {
    if (m.protocol == mya::Protocol::kV44) {  // V4.4 4.1: t_ff spans +-Motor Max Torque
      m.ranges.t_min = -m.max_torque;
      m.ranges.t_max = m.max_torque;
    }
  }
  for (size_t i = 0; i < motors_.size(); ++i) motors_by_bus_[motors_[i].bus].push_back(i);
  for (size_t s = 0; s < servos_.size(); ++s) servos_by_bus_[servos_[s].bus].push_back(s);
}

HardwareCore::~HardwareCore() { watchdog_.Stop(); }

void HardwareCore::AttachCan(const std::string& name, CanBus* bus) { can_[name] = bus; }
void HardwareCore::AttachSerial(const std::string& name, SerialPort* bus) { serial_[name] = bus; }

const std::string& HardwareCore::Name(size_t i) const {
  return IsMotor(i) ? motors_[i].name : servos_[i - motors_.size()].name;
}

CoreState HardwareCore::State() const {
  std::lock_guard<std::mutex> l(state_mu_);
  return state_;
}

std::string HardwareCore::FaultReason() const {
  std::lock_guard<std::mutex> l(state_mu_);
  return fault_reason_;
}

double HardwareCore::MotorToJoint(size_t i, double m) const { return motors_[i].direction * m + motors_[i].offset; }
double HardwareCore::JointToMotor(size_t i, double j) const {
  return (j - motors_[i].offset) / motors_[i].direction;
}
double HardwareCore::ServoCountsToJoint(size_t s, int c) const {
  return servos_[s].direction * (c - servos_[s].zero_counts) * kCountsToRad;
}
int HardwareCore::JointToServoCounts(size_t s, double j) const {
  const auto& c = servos_[s];
  const long counts = std::lround(j / (c.direction * kCountsToRad)) + c.zero_counts;
  return static_cast<int>(std::clamp<long>(counts, c.min_counts, c.max_counts));
}

// ------------------------------------------------------------------ checks

bool HardwareCore::CheckConfig(std::string* error, std::vector<std::string>* warnings) {
  std::set<std::string> names;
  for (size_t i = 0; i < Size(); ++i) {
    if (!names.insert(Name(i)).second) { *error = "duplicate joint name " + Name(i); return false; }
  }
  for (const auto& [bus, idx] : motors_by_bus_) {
    if (!can_.count(bus) || !can_[bus]) { *error = "CAN line " + bus + " not attached"; return false; }
    std::set<uint8_t> ids;
    for (size_t i : idx) {
      const auto& m = motors_[i];
      if (m.id < mya::kMinId || m.id > mya::kMaxId) {
        *error = m.name + ": motor id must be 1..32 (protocol 1.1.2)";
        return false;
      }
      if (!ids.insert(m.id).second) { *error = m.name + ": id used twice on " + bus; return false; }
      if (m.direction != 1.0 && m.direction != -1.0) { *error = m.name + ": direction must be +1 or -1"; return false; }
      if (m.kp < m.ranges.kp_min || m.kp > m.ranges.kp_max || m.kd < m.ranges.kd_min || m.kd > m.ranges.kd_max) {
        *error = m.name + ": kp/kd outside the MIT frame range (protocol 5.1)";
        return false;
      }
      if (m.kp > mya::kMaxKpAgreed) {
        *error = m.name + ": kp above 500; protocol V4.4's English and Chinese texts disagree above that";
        return false;
      }
      if (m.protocol == mya::Protocol::kV44 && !(m.max_torque > 0.0)) {
        *error = m.name + ": protocol v4.4 scales t_ff to the motor's Max Torque; set max_torque "
                 "to the value read in MyActuator's host software";
        return false;
      }
    }
    const double load = bus_load::CanLoad(idx.size(), opts_.can_rate_hz, mya::kBitrate);
    if (warnings && load > opts_.max_bus_load) {
      std::ostringstream w;
      w << bus << ": " << idx.size() << " motors at " << opts_.can_rate_hz << " Hz use about "
        << static_cast<int>(load * 100) << "% of the line (worst-case stuffing); limit is "
        << static_cast<int>(opts_.max_bus_load * 100) << "%";
      warnings->push_back(w.str());
    }
  }
  for (const auto& [bus, idx] : servos_by_bus_) {
    if (!serial_.count(bus) || !serial_[bus]) { *error = "servo line " + bus + " not attached"; return false; }
    std::set<uint8_t> ids;
    for (size_t s : idx) {
      if (servos_[s].id > ft::kMaxId) { *error = servos_[s].name + ": servo id must be 0..253"; return false; }
      if (!ids.insert(servos_[s].id).second) { *error = servos_[s].name + ": id used twice on " + bus; return false; }
    }
  }
  return true;
}

// ------------------------------------------------------------- CAN helpers

std::map<uint8_t, CanFrame> HardwareCore::Collect(CanBus* bus, std::vector<uint8_t> want, uint8_t command,
                                                  std::chrono::microseconds budget) {
  std::map<uint8_t, CanFrame> got;
  const auto deadline = Clock::now() + budget;
  while (got.size() < want.size()) {
    const auto left = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now());
    if (left.count() <= 0) break;
    CanFrame f;
    if (!bus->Receive(&f, left)) continue;
    const uint8_t id = mya::ReplyMotorId(f);
    if (f.id == mya::kReplyBase + id && f.data[0] == command &&
        std::find(want.begin(), want.end(), id) != want.end()) {
      got[id] = f;
    }
  }
  return got;
}

bool HardwareCore::TorqueOffAndCheck(std::string* error) {
  CutTorque();
  for (const auto& [bus, idx] : motors_by_bus_) {
    CanBus* b = can_[bus];
    // Drain the broadcast echoes, then confirm each motor one by one.
    CanFrame junk;
    while (b->Receive(&junk, std::chrono::microseconds(0))) {}
    for (size_t i : idx) {
      b->Send(mya::EncodeSimple(motors_[i].id, mya::cmd::kShutdown));
      if (Collect(b, {motors_[i].id}, mya::cmd::kShutdown, opts_.request_timeout).empty()) {
        *error = motors_[i].name + " (" + bus + " id " + std::to_string(motors_[i].id) +
                 ") did not answer the 0x80 shutdown";
        return false;
      }
    }
  }
  std::unique_lock<std::timed_mutex> l(serial_mu_);
  for (const auto& [bus, idx] : servos_by_bus_) {
    SerialPort* p = serial_[bus];
    for (size_t s : idx) {
      const auto r = Transact(p, ft::Write(servos_[s].id, ft::reg::kTorqueEnable, {ft::torque::kOff}), 1,
                              opts_.request_timeout);
      if (r.empty()) {
        *error = servos_[s].name + " (" + bus + " id " + std::to_string(servos_[s].id) +
                 ") did not answer the torque-off write";
        return false;
      }
    }
  }
  return true;
}

bool HardwareCore::ArmMotorTimeouts(std::string* error) {
  if (opts_.motor_comm_timeout_ms == 0) return true;
  for (const auto& [bus, idx] : motors_by_bus_) {
    CanBus* b = can_[bus];
    for (size_t i : idx) {
      b->Send(mya::EncodeCommTimeout(motors_[i].id, opts_.motor_comm_timeout_ms));
      if (Collect(b, {motors_[i].id}, mya::cmd::kCommTimeout, opts_.request_timeout).empty()) {
        *error = motors_[i].name + " did not confirm the 0xB3 comms timeout";
        return false;
      }
    }
  }
  return true;
}

bool HardwareCore::ReadPose(std::string* error) {
  for (const auto& [bus, idx] : motors_by_bus_) {
    CanBus* b = can_[bus];
    for (size_t i : idx) {
      b->Send(mya::EncodeSimple(motors_[i].id, mya::cmd::kReadMultiTurnAngle));
      const auto got = Collect(b, {motors_[i].id}, mya::cmd::kReadMultiTurnAngle, opts_.request_timeout);
      const auto angle = got.empty() ? std::nullopt : mya::DecodeMultiTurnAngleRad(got.begin()->second);
      if (!angle) {
        *error = motors_[i].name + " did not answer the 0x92 angle read";
        return false;
      }
      states_[i] = {MotorToJoint(i, *angle), 0.0, 0.0};
    }
  }
  for (const auto& [bus, idx] : servos_by_bus_) {
    if (!ServoRead(bus, idx, false)) {
      *error = "servo line " + bus + ": not every servo answered the position read";
      return false;
    }
  }
  return true;
}

bool HardwareCore::ServoRead(const std::string& bus, const std::vector<size_t>& idx, bool fault_on_missing) {
  std::unique_lock<std::timed_mutex> l(serial_mu_);
  SerialPort* p = serial_[bus];
  std::vector<ft::StatusPacket> replies;
  const uint8_t len = ft::kFeedbackLength;
  if (opts_.servo_sync_read) {
    std::vector<uint8_t> ids;
    for (size_t s : idx) ids.push_back(servos_[s].id);
    replies = Transact(p, ft::SyncRead(ft::kFeedbackStart, len, ids), ids.size(), opts_.request_timeout);
  }
  if (replies.size() < idx.size()) {  // no SYNC READ support, or someone missing: ask one by one
    for (size_t s : idx) {
      const bool have = std::any_of(replies.begin(), replies.end(),
                                    [&](const ft::StatusPacket& r) { return r.id == servos_[s].id; });
      if (have) continue;
      auto one = Transact(p, ft::Read(servos_[s].id, ft::kFeedbackStart, len), 1, opts_.request_timeout);
      replies.insert(replies.end(), one.begin(), one.end());
    }
  }
  bool all = true;
  for (size_t s : idx) {
    const size_t j = motors_.size() + s;
    auto it = std::find_if(replies.begin(), replies.end(),
                           [&](const ft::StatusPacket& r) { return r.id == servos_[s].id; });
    const auto fb = it == replies.end() ? std::nullopt : ft::DecodeFeedback(it->params);
    if (!fb) {
      all = false;
      if (fault_on_missing && ++missed_[j] > opts_.max_missed_replies) {
        l.unlock();
        Fault(servos_[s].name + " silent for " + std::to_string(missed_[j]) + " reads");
        return false;
      }
      continue;
    }
    missed_[j] = 0;
    last_reply_s_[j] = now_s_;
    states_[j].position = ServoCountsToJoint(s, fb->position_counts);
    states_[j].velocity = servos_[s].direction * fb->speed_raw * servos_[s].speed_unit_rpm * 2.0 * kPi / 60.0;
    states_[j].effort = servos_[s].direction * fb->load_raw * 0.001;
  }
  return fault_on_missing ? true : all;
}

// -------------------------------------------------------------- lifecycle

bool HardwareCore::Configure(std::string* error, std::vector<std::string>* warnings) {
  watchdog_.Stop();
  if (!CheckConfig(error, warnings)) return false;
  lease_.reset();
  if (!opts_.stop_lease_path.empty()) {
    lease_ = StopLease::Open(opts_.stop_lease_path, error);
    if (!lease_) return false;
  }
  if (!TorqueOffAndCheck(error)) return false;     // 1
  if (!ArmMotorTimeouts(error)) return false;      // 2
  if (!ReadPose(error)) return false;              // 3
  for (size_t i = 0; i < Size(); ++i) {            // 4
    held_position_[i] = states_[i].position;
    commands_[i] = {states_[i].position, 0.0, 0.0};
    missed_[i] = 0;
    last_reply_s_[i] = std::numeric_limits<double>::quiet_NaN();  // the pose read just heard it
  }
  std::lock_guard<std::mutex> l(state_mu_);
  state_ = CoreState::kInactive;
  fault_reason_.clear();
  return true;
}

void HardwareCore::EnableServos() {
  std::unique_lock<std::timed_mutex> l(serial_mu_);
  for (const auto& [bus, idx] : servos_by_bus_) {
    SerialPort* p = serial_[bus];
    std::vector<std::pair<uint8_t, ft::Bytes>> goals;
    for (size_t s : idx) {
      const int c = JointToServoCounts(s, held_position_[motors_.size() + s]);
      goals.push_back({servos_[s].id, ft::Le16(ft::EncodeSignMagnitude(c, 15))});
    }
    Transact(p, ft::SyncWrite(ft::reg::kGoalPosition, 2, goals), 0, opts_.request_timeout);  // 6a
    for (size_t s : idx) {                                                                      // 6b
      Transact(p, ft::Write(servos_[s].id, ft::reg::kTorqueEnable, {ft::torque::kOn}), 1, opts_.request_timeout);
    }
  }
}

bool HardwareCore::Activate(std::string* error) {
  if (State() != CoreState::kInactive) {
    *error = std::string("activate needs the inactive state, not ") + ToString(State());
    return false;
  }
  if (!ReadPose(error)) return false;  // 5
  for (size_t i = 0; i < motors_.size(); ++i) {
    const auto& m = motors_[i];
    const double p = states_[i].position;
    if (p < m.position_min || p > m.position_max) {
      std::ostringstream e;
      e << m.name << " is at " << p << " rad, outside [" << m.position_min << ", " << m.position_max
        << "]: move it by hand into range before enabling";
      *error = e.str();
      return false;
    }
  }
  for (size_t i = 0; i < Size(); ++i) {
    held_position_[i] = states_[i].position;
    commands_[i] = {states_[i].position, 0.0, 0.0};
    missed_[i] = 0;
    awaiting_[i] = false;
    last_reply_s_[i] = std::numeric_limits<double>::quiet_NaN();
  }
  EnableServos();       // 6
  ramp_start_ = -1.0;   // 7 starts on the first Write
  {
    // Re-activation releases a damp; the lease, if used, is checked again on the first Write.
    std::lock_guard<std::mutex> l(state_mu_);
    damped_ = false;
    damp_reason_.clear();
    damp_applied_ = false;
    lease_last_good_.reset();  // a record must be read again after this activation
  }
  {  // a servo may have lost power and reloaded register 48 since: send every limit set again
    std::lock_guard<std::mutex> l(limit_mu_);
    for (size_t s = 0; s < servos_.size(); ++s) torque_limit_pending_[s] = torque_limit_[s] >= 0;
  }
  {
    std::lock_guard<std::mutex> l(state_mu_);
    state_ = CoreState::kActive;
  }
  watchdog_.Arm(opts_.watchdog_timeout, [this] { Fault("watchdog: no write for longer than the timeout"); });  // 8
  return true;
}

void HardwareCore::Deactivate() {
  watchdog_.Stop();
  CutTorque();
  std::lock_guard<std::mutex> l(state_mu_);
  if (state_ != CoreState::kUnconfigured) state_ = CoreState::kInactive;
}

void HardwareCore::CutTorque() {
  for (const auto& [bus, idx] : motors_by_bus_) {
    auto it = can_.find(bus);
    if (it == can_.end() || !it->second) continue;
    it->second->Send(mya::EncodeBroadcast(mya::cmd::kShutdown));  // section 3
    for (size_t i : idx) it->second->Send(mya::EncodeSimple(motors_[i].id, mya::cmd::kShutdown));
  }
  // Do not wait forever for the control thread to release the serial lines.
  std::unique_lock<std::timed_mutex> l(serial_mu_, std::defer_lock);
  (void)l.try_lock_for(std::chrono::milliseconds(5));
  for (const auto& [bus, idx] : servos_by_bus_) {
    auto it = serial_.find(bus);
    if (it == serial_.end() || !it->second) continue;
    const auto pkt = ft::Write(ft::kBroadcastId, ft::reg::kTorqueEnable, {ft::torque::kOff});
    it->second->Write(pkt.data(), pkt.size());
  }
}

void HardwareCore::Fault(const std::string& why) {
  {
    std::lock_guard<std::mutex> l(state_mu_);
    if (state_ == CoreState::kFault) return;
    state_ = CoreState::kFault;
    fault_reason_ = why;
  }
  CutTorque();
}

// --------------------------------------------------------------- the loop

void HardwareCore::HandleCanFrame(const std::string& bus, const CanFrame& f, std::vector<bool>* seen) {
  const uint8_t id = mya::ReplyMotorId(f);
  if (id == 0) return;
  for (size_t i : motors_by_bus_[bus]) {
    if (motors_[i].id != id) continue;
    if (f.id == mya::kMitReplyBase + id) {
      const auto s = mya::DecodeMitReply(f, motors_[i].ranges, motors_[i].protocol);
      if (!s) return;
      if (s->motor_id != id) {  // V4.3/V4.4 carry the CAN id in DATA[0]; V3.9 does not
        Fault(motors_[i].name + ": MIT reply byte 0 is not the motor's CAN id; its firmware may "
              "use the V3.9 layout (joint param protocol is " +
              mya::ProtocolName(motors_[i].protocol) + ")");
        return;
      }
      const double d = motors_[i].direction;
      states_[i] = {MotorToJoint(i, s->position), d * s->velocity, d * s->torque};
      last_reply_s_[i] = now_s_;
      (*seen)[i] = true;
    } else if (f.data[0] == mya::cmd::kReadMultiTurnAngle) {
      const auto a = mya::DecodeMultiTurnAngleRad(f);
      if (!a) return;
      states_[i] = {MotorToJoint(i, *a), 0.0, 0.0};
      last_reply_s_[i] = now_s_;
      (*seen)[i] = true;
    }
    return;
  }
}

bool HardwareCore::Read(double now_s) {
  now_s_ = now_s;
  const bool ok = ReadOnce();
  now_s_ = std::numeric_limits<double>::quiet_NaN();
  // A NaN last reply means the actuator was last heard by Configure/Activate's
  // pose read, just before this first Read(): count from now.
  for (size_t i = 0; i < Size(); ++i) {
    if (std::isnan(last_reply_s_[i])) last_reply_s_[i] = now_s;
    states_[i].reply_age = now_s - last_reply_s_[i];
  }
  for (size_t s = 0; s < servos_.size(); ++s) {
    if (!std::isnan(current_s_[s])) states_[motors_.size() + s].current_age = now_s - current_s_[s];
  }
  return ok;
}

bool HardwareCore::ReadOnce() {
  const CoreState st = State();
  if (st == CoreState::kUnconfigured) return true;
  if (st == CoreState::kFault) return false;

  std::vector<bool> seen(Size(), false);
  for (const auto& [bus, idx] : motors_by_bus_) {
    CanBus* b = can_[bus];
    size_t expected = 0;
    for (size_t i : idx) expected += awaiting_[i] ? 1 : 0;
    const auto deadline = Clock::now() + opts_.read_budget;
    size_t got = 0;
    for (;;) {
      CanFrame f;
      const auto left = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now());
      const bool waiting = got < expected && left.count() > 0;
      if (!b->Receive(&f, waiting ? left : std::chrono::microseconds(0))) {
        if (!waiting) break;
        continue;
      }
      const size_t before = std::count(seen.begin(), seen.end(), true);
      HandleCanFrame(bus, f, &seen);
      got += std::count(seen.begin(), seen.end(), true) - before;
    }
    for (size_t i : idx) {
      if (!awaiting_[i]) continue;
      awaiting_[i] = false;
      if (seen[i]) { missed_[i] = 0; continue; }
      if (st == CoreState::kActive && ++missed_[i] > opts_.max_missed_replies) {
        Fault(motors_[i].name + " silent for " + std::to_string(missed_[i]) + " cycles");
        return false;
      }
    }
    if (st == CoreState::kInactive) {  // limp: keep the pose fresh with 0x92 polls
      for (size_t i : idx) {
        b->Send(mya::EncodeSimple(motors_[i].id, mya::cmd::kReadMultiTurnAngle));
        awaiting_[i] = true;
      }
    }
  }
  if (st == CoreState::kActive) {
    for (size_t i = 0; i < motors_.size(); ++i) {
      const double lim = motors_[i].velocity_limit;
      if (lim > 0 && std::abs(states_[i].velocity) > opts_.overspeed_factor * lim) {
        std::ostringstream e;
        e << motors_[i].name << " over speed: " << states_[i].velocity << " rad/s, limit " << lim;
        Fault(e.str());
        return false;
      }
    }
  }
  for (const auto& [bus, idx] : servos_by_bus_) {
    if (!ServoRead(bus, idx, st == CoreState::kActive)) return false;
    ServoCurrentRead(bus, idx, now_s_);
  }
  return State() != CoreState::kFault;
}

void HardwareCore::ServoCurrentRead(const std::string& bus, const std::vector<size_t>& idx, double now_s) {
  current_read_done_[bus] = false;
  const auto k_it = opts_.servo_current_per_cycle.find(bus);
  const size_t k = k_it == opts_.servo_current_per_cycle.end() ? 0 : size_t(std::max(0, k_it->second));
  if (k == 0 || idx.empty()) return;
  {  // torque limits waiting to go out take this cycle's spare bus time instead
    std::lock_guard<std::mutex> ll(limit_mu_);
    for (size_t s : idx)
      if (torque_limit_pending_[s]) return;
  }
  std::vector<size_t> pick;
  size_t& next = current_next_[bus];
  for (size_t n = 0; n < std::min(k, idx.size()); ++n) pick.push_back(idx[(next + n) % idx.size()]);
  next = (next + pick.size()) % idx.size();
  current_read_done_[bus] = true;

  std::unique_lock<std::timed_mutex> l(serial_mu_);
  SerialPort* p = serial_[bus];
  std::vector<uint8_t> ids;
  for (size_t s : pick) ids.push_back(servos_[s].id);
  std::vector<ft::StatusPacket> replies;
  if (opts_.servo_sync_read) {
    replies = Transact(p, ft::SyncRead(ft::reg::kPresentCurrent, ft::kCurrentLength, ids), ids.size(),
                       opts_.request_timeout);
  }
  if (replies.size() < pick.size()) {  // no SYNC READ support, or someone missing: ask one by one
    for (uint8_t id : ids) {
      if (std::any_of(replies.begin(), replies.end(), [&](const ft::StatusPacket& r) { return r.id == id; }))
        continue;
      auto one = Transact(p, ft::Read(id, ft::reg::kPresentCurrent, ft::kCurrentLength), 1, opts_.request_timeout);
      replies.insert(replies.end(), one.begin(), one.end());
    }
  }
  for (size_t s : pick) {  // a missing reply just leaves the old value to age: the position read faults
    auto it = std::find_if(replies.begin(), replies.end(),
                           [&](const ft::StatusPacket& r) { return r.id == servos_[s].id; });
    if (it == replies.end()) continue;
    const auto a = ft::DecodeCurrent(it->params);
    if (!a) continue;
    states_[motors_.size() + s].current = servos_[s].direction * *a;
    current_s_[s] = now_s;
  }
}

std::string HardwareCore::LeaseVerdict() {
  if (const auto s = lease_->ReadStop()) lease_last_good_ = s;
  if (!lease_last_good_) return "stop lease: no consistent read since activation";
  return StopLease::VerdictFor(*lease_last_good_, MonotonicSeconds(), opts_.stop_lease_timeout_s);
}

int HardwareCore::SetServoTorqueLimit(size_t i, int tenths) {
  if (i < motors_.size() || i >= Size()) return -1;
  const size_t s = i - motors_.size();
  const int v = std::clamp(tenths, 0, ft::kTorqueLimitMax);
  std::lock_guard<std::mutex> l(limit_mu_);
  if (torque_limit_[s] != v) torque_limit_pending_[s] = true;  // the same value again costs no bus time
  torque_limit_[s] = v;
  return v;
}

int HardwareCore::ServoTorqueLimit(size_t i) const {
  if (i < motors_.size() || i >= Size()) return -1;
  std::lock_guard<std::mutex> l(limit_mu_);
  return torque_limit_[i - motors_.size()];
}

void HardwareCore::DampAll(const std::string& why) {
  std::lock_guard<std::mutex> l(state_mu_);
  if (damped_) return;  // keep the first reason
  damp_reason_ = why;
  damped_ = true;
}

std::string HardwareCore::DampReason() const {
  std::lock_guard<std::mutex> l(state_mu_);
  return damp_reason_;
}

bool HardwareCore::Release(std::string* error) {
  if (State() != CoreState::kActive) {
    *error = std::string("release needs the active state, not ") + ToString(State());
    return false;
  }
  if (lease_) {
    const std::string v = LeaseVerdict();
    if (!v.empty()) { *error = "not released: " + v; return false; }
  }
  for (size_t i = 0; i < Size(); ++i) {
    held_position_[i] = states_[i].position;
    commands_[i] = JointCommand{};
    commands_[i].position = states_[i].position;
  }
  ramp_start_ = -1.0;  // gains ramp up from zero again
  std::lock_guard<std::mutex> l(state_mu_);
  damped_ = false;
  damp_reason_.clear();
  damp_applied_ = false;
  return true;
}

bool HardwareCore::Write(double now_s) {
  const CoreState st = State();
  if (st == CoreState::kFault) return false;
  if (st != CoreState::kActive) return true;
  watchdog_.Kick();
  if (lease_ && !damped_) {
    const std::string v = LeaseVerdict();
    if (!v.empty()) DampAll(v);
  }
  const bool damp = damped_;
  if (damp && !damp_applied_) {  // hold every servo where it is now
    for (size_t j = motors_.size(); j < Size(); ++j) held_position_[j] = states_[j].position;
    damp_applied_ = true;
  }
  if (ramp_start_ < 0) ramp_start_ = now_s;
  const double alpha =
      opts_.enable_ramp_s > 0 ? std::clamp((now_s - ramp_start_) / opts_.enable_ramp_s, 0.0, 1.0) : 1.0;

  for (const auto& [bus, idx] : motors_by_bus_) {
    CanBus* b = can_[bus];
    for (size_t i : idx) {
      const auto& m = motors_[i];
      JointCommand& c = commands_[i];
      if (damp) {
        mya::MitCommand mc;  // p_des is ignored with kp 0; send the measured pose anyway
        mc.position = JointToMotor(i, states_[i].position);
        mc.kd = std::min(opts_.damping_kd, m.ranges.kd_max);
        b->Send(mya::EncodeMitCommand(m.id, mc, m.ranges));
        awaiting_[i] = true;
        continue;
      }
      if (std::isfinite(c.position)) held_position_[i] = std::clamp(c.position, m.position_min, m.position_max);
      double v = Or(c.velocity, 0.0);
      if (m.velocity_limit > 0) v = std::clamp(v, -m.velocity_limit, m.velocity_limit);
      mya::MitCommand mc;
      mc.position = JointToMotor(i, held_position_[i]);
      mc.velocity = v / m.direction;
      mc.torque = alpha * Or(c.effort, 0.0) / m.direction;
      const double kp = std::isfinite(c.kp) ? std::clamp(c.kp, 0.0, std::min(mya::kMaxKpAgreed, m.ranges.kp_max)) : m.kp;
      const double kd = std::isfinite(c.kd) ? std::clamp(c.kd, 0.0, m.ranges.kd_max) : m.kd;
      mc.kp = alpha * kp;
      mc.kd = alpha * kd;
      b->Send(mya::EncodeMitCommand(m.id, mc, m.ranges));
      awaiting_[i] = true;
    }
  }
  std::unique_lock<std::timed_mutex> l(serial_mu_);
  {  // torque limits requested since the last Write: one SYNC WRITE to register 48 per line
    std::lock_guard<std::mutex> ll(limit_mu_);
    for (const auto& [bus, idx] : servos_by_bus_) {
      std::vector<std::pair<uint8_t, ft::Bytes>> limits;
      if (std::exchange(current_read_done_[bus], false)) continue;  // spare time went to current: next cycle
      for (size_t s : idx) {
        if (!torque_limit_pending_[s]) continue;
        limits.push_back({servos_[s].id, ft::Le16(static_cast<uint16_t>(torque_limit_[s]))});
        torque_limit_pending_[s] = false;
      }
      if (limits.empty()) continue;
      const auto pkt = ft::SyncWrite(ft::reg::kTorqueLimit, 2, limits);
      serial_[bus]->Write(pkt.data(), pkt.size());
    }
  }
  for (const auto& [bus, idx] : servos_by_bus_) {
    std::vector<std::pair<uint8_t, ft::Bytes>> goals;
    for (size_t s : idx) {
      const size_t j = motors_.size() + s;
      if (!damp && std::isfinite(commands_[j].position)) held_position_[j] = commands_[j].position;
      const int counts = JointToServoCounts(s, held_position_[j]);
      goals.push_back({servos_[s].id, ft::Le16(ft::EncodeSignMagnitude(counts, 15))});
    }
    const auto pkt = ft::SyncWrite(ft::reg::kGoalPosition, 2, goals);
    serial_[bus]->Write(pkt.data(), pkt.size());
  }
  return true;
}

}  // namespace kokalos
