// SPDX-License-Identifier: Apache-2.0
#include "kokalos/mock_buses.hpp"

#include <algorithm>
#include <cmath>

namespace kokalos {

namespace mya = myactuator;
constexpr double kPi = 3.14159265358979323846;
namespace ft = feetech;

// ---------------------------------------------------------------- CAN motors

void MockCanBus::AddMotor(uint8_t id, const MockMotorParams& p) {
  std::lock_guard<std::mutex> l(mu_);
  Motor m;
  m.p = p;
  m.pos = p.initial_position;
  motors_[id] = m;
}

void MockCanBus::SetSilent(uint8_t id, bool silent) {
  std::lock_guard<std::mutex> l(mu_);
  motors_.at(id).silent = silent;
}

void MockCanBus::SetPosition(uint8_t id, double position) {
  std::lock_guard<std::mutex> l(mu_);
  motors_.at(id).pos = position;
}

MockCanBus::MotorView MockCanBus::View(uint8_t id) const {
  std::lock_guard<std::mutex> l(mu_);
  const Motor& m = motors_.at(id);
  return {m.pos, m.vel, m.tau, m.enabled, m.comm_timeout_ms, m.mit_frames};
}

std::vector<CanFrame> MockCanBus::SentLog() const {
  std::lock_guard<std::mutex> l(mu_);
  return log_;
}

void MockCanBus::ClearLog() {
  std::lock_guard<std::mutex> l(mu_);
  log_.clear();
}

void MockCanBus::Reply(const CanFrame& f, const Motor& m) {
  if (!m.silent) rx_.push_back(f);
}

void MockCanBus::HandleSimple(uint8_t id, Motor& m, const CanFrame& f) {
  CanFrame r = f;
  r.id = mya::kReplyBase + id;
  switch (f.data[0]) {
    case mya::cmd::kShutdown:  // 2.17: output off; reply echoes the command
    case mya::cmd::kStop:
      m.enabled = false;
      m.tau = 0;
      break;
    case mya::cmd::kCommTimeout:  // 2.31: reply echoes the command
      m.comm_timeout_ms = uint32_t{f.data[4]} | (uint32_t{f.data[5]} << 8) |
                          (uint32_t{f.data[6]} << 16) | (uint32_t{f.data[7]} << 24);
      break;
    case mya::cmd::kReadMultiTurnAngle: {  // 2.12; mock answers even when shut down
      const auto centideg = static_cast<int32_t>(std::lround(m.pos * 180.0 / kPi * 100.0));
      const auto u = static_cast<uint32_t>(centideg);
      r.data = {mya::cmd::kReadMultiTurnAngle, 0, 0, 0, static_cast<uint8_t>(u),
                static_cast<uint8_t>(u >> 8), static_cast<uint8_t>(u >> 16), static_cast<uint8_t>(u >> 24)};
      break;
    }
    case mya::cmd::kReadStatus1:  // 2.14: 30 C, 48.0 V, no errors
      r.data = {mya::cmd::kReadStatus1, 30, 30, 0, 0xE0, 0x01, 0, 0};
      break;
    default:
      return;  // unknown commands: no reply
  }
  Reply(r, m);
}

bool MockCanBus::Send(const CanFrame& f) {
  std::lock_guard<std::mutex> l(mu_);
  log_.push_back(f);
  if (f.id == mya::kMultiCommandId) {  // section 3: every motor executes, each replies
    for (auto& [id, m] : motors_) HandleSimple(id, m, f);
    return true;
  }
  const uint8_t id = mya::CommandMotorId(f);
  auto it = motors_.find(id);
  if (id == 0 || it == motors_.end()) return true;  // nobody home: no reply, like a real bus
  Motor& m = it->second;
  if (f.id == mya::kMitCommandBase + id) {
    const auto c = mya::DecodeMitCommand(f, m.p.ranges);
    if (!c) return true;
    m.enabled = true;
    ++m.mit_frames;
    // 5.1: IqRef = [kp*(p_des-p) + kd*(v_des-v) + t_ff] * KT. Only t_ff is range-limited
    // by the frame; the total is limited here by the motor's own peak torque.
    double tau = c->kp * (c->position - m.pos) + c->kd * (c->velocity - m.vel) + c->torque;
    tau = std::clamp(tau, -m.p.peak_torque, m.p.peak_torque);
    m.tau = tau;
    const double acc = (tau - m.p.friction * m.vel) / m.p.inertia;
    m.vel += acc * dt_;
    m.pos += m.vel * dt_;
    mya::MitState s{id, m.pos, m.vel, m.tau};
    Reply(mya::EncodeMitReply(id, s, m.p.ranges, m.p.protocol), m);
  } else {
    HandleSimple(id, m, f);
  }
  return true;
}

bool MockCanBus::Receive(CanFrame* f, std::chrono::microseconds) {
  std::lock_guard<std::mutex> l(mu_);
  if (rx_.empty()) return false;
  *f = rx_.front();
  rx_.pop_front();
  return true;
}

// ------------------------------------------------------------ Feetech servos

void MockFeetechBus::AddServo(uint8_t id, const MockServoParams& p) {
  std::lock_guard<std::mutex> l(mu_);
  Servo s;
  s.p = p;
  const auto pos = ft::Le16(ft::EncodeSignMagnitude(p.initial_position_counts, 15));
  s.mem[ft::reg::kPresentPosition] = pos[0];
  s.mem[ft::reg::kPresentPosition + 1] = pos[1];
  s.mem[ft::reg::kGoalPosition] = pos[0];
  s.mem[ft::reg::kGoalPosition + 1] = pos[1];
  s.mem[ft::reg::kPresentVoltage] = 120;
  s.mem[ft::reg::kPresentTemperature] = 30;
  s.mem[ft::reg::kId] = id;
  const auto limit = ft::Le16(ft::kTorqueLimitMax);  // [M]: loaded from EEPROM 16, default 1000
  s.mem[ft::reg::kTorqueLimit] = limit[0];
  s.mem[ft::reg::kTorqueLimit + 1] = limit[1];
  servos_[id] = s;
}

void MockFeetechBus::SetSilent(uint8_t id, bool silent) {
  std::lock_guard<std::mutex> l(mu_);
  servos_.at(id).silent = silent;
}

void MockFeetechBus::SetBlocked(uint8_t id, bool blocked) {
  std::lock_guard<std::mutex> l(mu_);
  servos_.at(id).blocked = blocked;
}

void MockFeetechBus::SetExternalLoad(uint8_t id, int tenths) {
  std::lock_guard<std::mutex> l(mu_);
  servos_.at(id).external_load = tenths;
}

int MockFeetechBus::TorqueLimit(uint8_t id) const {
  std::lock_guard<std::mutex> l(mu_);
  return ft::FromLe16(&servos_.at(id).mem[ft::reg::kTorqueLimit]);
}

double MockFeetechBus::CurrentA(uint8_t id) const {
  std::lock_guard<std::mutex> l(mu_);
  return ft::DecodeSignMagnitude(ft::FromLe16(&servos_.at(id).mem[ft::reg::kPresentCurrent]), 15) *
         ft::kCurrentUnitA;
}

int MockFeetechBus::LoadRaw(uint8_t id) const {
  std::lock_guard<std::mutex> l(mu_);
  return ft::DecodeSignMagnitude(ft::FromLe16(&servos_.at(id).mem[ft::reg::kPresentLoad]), 10);
}

int MockFeetechBus::PositionCounts(uint8_t id) const {
  std::lock_guard<std::mutex> l(mu_);
  return ft::DecodeSignMagnitude(ft::FromLe16(&servos_.at(id).mem[ft::reg::kPresentPosition]), 15);
}

bool MockFeetechBus::TorqueEnabled(uint8_t id) const {
  std::lock_guard<std::mutex> l(mu_);
  return servos_.at(id).mem[ft::reg::kTorqueEnable] == ft::torque::kOn;
}

std::vector<MockFeetechBus::Event> MockFeetechBus::WriteLog() const {
  std::lock_guard<std::mutex> l(mu_);
  return log_;
}

void MockFeetechBus::Status(uint8_t id, const ft::Bytes& params) {
  ft::Bytes body{0};  // ERROR byte 0 = no alarm
  body.insert(body.end(), params.begin(), params.end());
  // Status frame: FF FF ID LEN ERR P.. CHK, same framing as an instruction.
  const ft::Bytes pkt = ft::BuildPacket(id, body[0], ft::Bytes(body.begin() + 1, body.end()));
  out_.insert(out_.end(), pkt.begin(), pkt.end());
}

void MockFeetechBus::Step(Servo& s) {
  auto put = [&](uint8_t addr, int value, int sign_bit) {
    const auto b = ft::Le16(ft::EncodeSignMagnitude(value, sign_bit));
    s.mem[addr] = b[0];
    s.mem[addr + 1] = b[1];
  };
  if (s.mem[ft::reg::kTorqueEnable] != ft::torque::kOn) {  // limp: no drive, no load
    put(ft::reg::kPresentLoad, 0, 10);
    put(ft::reg::kPresentCurrent, 0, 15);
    return;
  }
  const int goal = ft::DecodeSignMagnitude(ft::FromLe16(&s.mem[ft::reg::kGoalPosition]), 15);
  int pos = ft::DecodeSignMagnitude(ft::FromLe16(&s.mem[ft::reg::kPresentPosition]), 15);
  const int step = s.blocked ? 0 : std::clamp(goal - pos, -s.p.max_step_counts, s.p.max_step_counts);
  pos += step;
  put(ft::reg::kPresentPosition, pos, 15);
  put(ft::reg::kPresentSpeed, step, 15);
  // Load: the drive pushes against the remaining error and any outside load,
  // no harder than the torque limit allows.
  const int limit = std::clamp<int>(ft::FromLe16(&s.mem[ft::reg::kTorqueLimit]), 0, ft::kTorqueLimitMax);
  const int load = std::clamp(s.p.load_per_count * (goal - pos) + s.external_load, -limit, limit);
  put(ft::reg::kPresentLoad, load, 10);
  const double amps = s.p.idle_current_a + std::abs(load) / 1000.0 * s.p.stall_current_a;
  const int counts = static_cast<int>(std::lround(amps / ft::kCurrentUnitA));
  put(ft::reg::kPresentCurrent, load < 0 ? -counts : counts, 15);
}

void MockFeetechBus::WriteMem(uint8_t id, Servo& s, uint8_t addr, const uint8_t* d, size_t n) {
  for (size_t i = 0; i < n && addr + i < 256; ++i) s.mem[addr + i] = d[i];
  if (addr <= ft::reg::kTorqueEnable && ft::reg::kTorqueEnable < addr + n) {
    log_.push_back({id, ft::reg::kTorqueEnable, s.mem[ft::reg::kTorqueEnable]});
  }
  if (addr <= ft::reg::kTorqueLimit && ft::reg::kTorqueLimit + 1 < addr + n) {
    log_.push_back({id, ft::reg::kTorqueLimit, ft::FromLe16(&s.mem[ft::reg::kTorqueLimit])});
  }
  if (addr <= ft::reg::kGoalPosition && ft::reg::kGoalPosition + 1 < addr + n) {
    log_.push_back({id, ft::reg::kGoalPosition, ft::FromLe16(&s.mem[ft::reg::kGoalPosition])});
  }
}

void MockFeetechBus::Execute(const ft::InstructionPacket& pkt) {
  const auto& p = pkt.params;
  if (pkt.instruction == ft::inst::kSyncWrite && pkt.id == ft::kBroadcastId && p.size() >= 2) {
    const uint8_t addr = p[0], len = p[1];
    for (size_t i = 2; i + 1 + len <= p.size(); i += 1 + len) {
      auto it = servos_.find(p[i]);
      if (it != servos_.end()) {
        WriteMem(p[i], it->second, addr, &p[i + 1], len);
        Step(it->second);
      }
    }
    return;
  }
  if (pkt.instruction == ft::inst::kSyncRead && pkt.id == ft::kBroadcastId && p.size() >= 2) {
    if (!sync_read_supported) return;
    const uint8_t addr = p[0], len = p[1];
    for (size_t i = 2; i < p.size(); ++i) {
      auto it = servos_.find(p[i]);
      if (it == servos_.end() || it->second.silent) continue;
      Step(it->second);
      Status(p[i], ft::Bytes(it->second.mem + addr, it->second.mem + addr + len));
    }
    return;
  }
  if (pkt.id == ft::kBroadcastId) {  // broadcast WRITE: everyone, nobody answers ([P])
    if (pkt.instruction == ft::inst::kWrite && !p.empty()) {
      for (auto& [id, s] : servos_) WriteMem(id, s, p[0], p.data() + 1, p.size() - 1);
    }
    return;
  }
  auto it = servos_.find(pkt.id);
  if (it == servos_.end() || it->second.silent) return;
  Servo& s = it->second;
  switch (pkt.instruction) {
    case ft::inst::kPing:
      Status(pkt.id, {});
      break;
    case ft::inst::kRead:
      if (p.size() == 2) {
        Step(s);
        Status(pkt.id, ft::Bytes(s.mem + p[0], s.mem + std::min(256, p[0] + p[1])));
      }
      break;
    case ft::inst::kWrite:
      if (!p.empty()) WriteMem(pkt.id, s, p[0], p.data() + 1, p.size() - 1);
      Status(pkt.id, {});
      break;
    default:
      break;
  }
}

bool MockFeetechBus::Write(const uint8_t* data, size_t n) {
  std::lock_guard<std::mutex> l(mu_);
  in_.insert(in_.end(), data, data + n);
  while (!in_.empty()) {
    size_t used = 0;
    auto pkt = ft::ParseInstruction(in_.data(), in_.size(), &used);
    in_.erase(in_.begin(), in_.begin() + static_cast<long>(used));
    if (!pkt) {
      if (used == 0) break;
      continue;
    }
    Execute(*pkt);
  }
  return true;
}

size_t MockFeetechBus::Read(uint8_t* data, size_t n, std::chrono::microseconds) {
  std::lock_guard<std::mutex> l(mu_);
  size_t k = 0;
  while (k < n && !out_.empty()) {
    data[k++] = out_.front();
    out_.pop_front();
  }
  return k;
}

void MockFeetechBus::DiscardInput() {
  std::lock_guard<std::mutex> l(mu_);
  out_.clear();
}

}  // namespace kokalos
