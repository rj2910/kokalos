// SPDX-License-Identifier: Apache-2.0
// Layouts: MyActuator "Servo Motor Control Protocol" V4.3 (2025.05). See the
// header for the URL and for what the document leaves unpublished.
#include "kokalos/myactuator_mit.hpp"

#include <algorithm>
#include <cmath>

namespace kokalos::myactuator {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

uint32_t FloatToUint(double x, double lo, double hi, int bits) {
  const double max_raw = static_cast<double>((1u << bits) - 1u);
  if (!(hi > lo)) return 0;
  if (std::isnan(x)) x = lo;  // never send NaN as a mid-range value
  const double clamped = std::clamp(x, lo, hi);
  return static_cast<uint32_t>(std::lround((clamped - lo) / (hi - lo) * max_raw));
}

double UintToFloat(uint32_t raw, double lo, double hi, int bits) {
  const double max_raw = static_cast<double>((1u << bits) - 1u);
  return static_cast<double>(raw) / max_raw * (hi - lo) + lo;
}

// 5.2: DATA[0..1] p_des 16 bit, DATA[2] + DATA[3] high nibble v_des 12 bit,
// DATA[3] low nibble + DATA[4] kp 12 bit, DATA[5] + DATA[6] high nibble kd,
// DATA[6] low nibble + DATA[7] t_ff. Big-endian.
CanFrame EncodeMitCommand(uint8_t id, const MitCommand& c, const MitRanges& r) {
  const uint32_t p = FloatToUint(c.position, r.p_min, r.p_max, 16);
  const uint32_t v = FloatToUint(c.velocity, r.v_min, r.v_max, 12);
  const uint32_t kp = FloatToUint(c.kp, r.kp_min, r.kp_max, 12);
  const uint32_t kd = FloatToUint(c.kd, r.kd_min, r.kd_max, 12);
  const uint32_t t = FloatToUint(c.torque, r.t_min, r.t_max, 12);
  CanFrame f;
  f.id = kMitCommandBase + id;
  f.dlc = 8;
  f.data[0] = static_cast<uint8_t>(p >> 8);
  f.data[1] = static_cast<uint8_t>(p & 0xFF);
  f.data[2] = static_cast<uint8_t>(v >> 4);
  f.data[3] = static_cast<uint8_t>(((v & 0xF) << 4) | (kp >> 8));
  f.data[4] = static_cast<uint8_t>(kp & 0xFF);
  f.data[5] = static_cast<uint8_t>(kd >> 4);
  f.data[6] = static_cast<uint8_t>(((kd & 0xF) << 4) | (t >> 8));
  f.data[7] = static_cast<uint8_t>(t & 0xFF);
  return f;
}

std::optional<MitCommand> DecodeMitCommand(const CanFrame& f, const MitRanges& r) {
  if (f.dlc != 8 || f.id <= kMitCommandBase || f.id > kMitCommandBase + kMaxId) return std::nullopt;
  const auto& d = f.data;
  const uint32_t p = (uint32_t{d[0]} << 8) | d[1];
  const uint32_t v = (uint32_t{d[2]} << 4) | (d[3] >> 4);
  const uint32_t kp = (uint32_t{d[3] & 0xFu} << 8) | d[4];
  const uint32_t kd = (uint32_t{d[5]} << 4) | (d[6] >> 4);
  const uint32_t t = (uint32_t{d[6] & 0xFu} << 8) | d[7];
  MitCommand c;
  c.position = UintToFloat(p, r.p_min, r.p_max, 16);
  c.velocity = UintToFloat(v, r.v_min, r.v_max, 12);
  c.kp = UintToFloat(kp, r.kp_min, r.kp_max, 12);
  c.kd = UintToFloat(kd, r.kd_min, r.kd_max, 12);
  c.torque = UintToFloat(t, r.t_min, r.t_max, 12);
  return c;
}

std::optional<Protocol> ParseProtocol(const std::string& in) {
  std::string s = in;
  if (!s.empty() && (s[0] == 'v' || s[0] == 'V')) s = s.substr(1);
  if (s == "3.9") return Protocol::kV39;
  if (s == "4.3") return Protocol::kV43;
  if (s == "4.4") return Protocol::kV44;
  return std::nullopt;
}

const char* ProtocolName(Protocol p) {
  switch (p) {
    case Protocol::kV39: return "v3.9";
    case Protocol::kV43: return "v4.3";
    case Protocol::kV44: return "v4.4";
  }
  return "?";
}

MitRanges RangesFor(Protocol p, double max_torque) {
  MitRanges r;
  if (p == Protocol::kV44) {
    r.p_min = -12.566;
    r.p_max = 12.566;
    r.kp_max = 1000.0;
    r.t_min = -max_torque;
    r.t_max = max_torque;
  }
  return r;
}

// Reply: V4.3/V4.4 put the CAN id in DATA[0], then position 16 bit, velocity
// 12 bit, torque 12 bit (V4.3 5.3, V4.4 4.3). V3.9 (5.3) has the same fields
// starting at DATA[0], no id byte. Unused bytes are NULL.
CanFrame EncodeMitReply(uint8_t id, const MitState& s, const MitRanges& r, Protocol proto) {
  const uint32_t p = FloatToUint(s.position, r.p_min, r.p_max, 16);
  const uint32_t v = FloatToUint(s.velocity, r.v_min, r.v_max, 12);
  const uint32_t t = FloatToUint(s.torque, r.t_min, r.t_max, 12);
  CanFrame f;
  f.id = kMitReplyBase + id;
  f.dlc = 8;
  const int o = proto == Protocol::kV39 ? 0 : 1;
  if (o == 1) f.data[0] = id;
  f.data[o + 0] = static_cast<uint8_t>(p >> 8);
  f.data[o + 1] = static_cast<uint8_t>(p & 0xFF);
  f.data[o + 2] = static_cast<uint8_t>(v >> 4);
  f.data[o + 3] = static_cast<uint8_t>(((v & 0xF) << 4) | (t >> 8));
  f.data[o + 4] = static_cast<uint8_t>(t & 0xFF);
  return f;
}

std::optional<MitState> DecodeMitReply(const CanFrame& f, const MitRanges& r, Protocol proto) {
  const int o = proto == Protocol::kV39 ? 0 : 1;
  if (f.dlc < 5 + o || f.id <= kMitReplyBase || f.id > kMitReplyBase + kMaxId) return std::nullopt;
  const uint8_t* d = f.data.data() + o;
  const uint32_t p = (uint32_t{d[0]} << 8) | d[1];
  const uint32_t v = (uint32_t{d[2]} << 4) | (d[3] >> 4);
  const uint32_t t = (uint32_t{d[3] & 0xFu} << 8) | d[4];
  MitState s;
  s.motor_id = o == 1 ? f.data[0] : static_cast<uint8_t>(f.id - kMitReplyBase);
  s.position = UintToFloat(p, r.p_min, r.p_max, 16);
  s.velocity = UintToFloat(v, r.v_min, r.v_max, 12);
  s.torque = UintToFloat(t, r.t_min, r.t_max, 12);
  return s;
}

CanFrame EncodeSimple(uint8_t id, uint8_t command) {
  CanFrame f;
  f.id = kSingleCommandBase + id;
  f.data[0] = command;
  return f;
}

CanFrame EncodeBroadcast(uint8_t command) {
  CanFrame f;
  f.id = kMultiCommandId;
  f.data[0] = command;
  return f;
}

CanFrame EncodeCommTimeout(uint8_t id, uint32_t timeout_ms) {
  CanFrame f = EncodeSimple(id, cmd::kCommTimeout);
  f.data[4] = static_cast<uint8_t>(timeout_ms);
  f.data[5] = static_cast<uint8_t>(timeout_ms >> 8);
  f.data[6] = static_cast<uint8_t>(timeout_ms >> 16);
  f.data[7] = static_cast<uint8_t>(timeout_ms >> 24);
  return f;
}

std::optional<double> DecodeMultiTurnAngleRad(const CanFrame& f) {
  if (f.id <= kReplyBase || f.id > kReplyBase + kMaxId || f.data[0] != cmd::kReadMultiTurnAngle) {
    return std::nullopt;
  }
  const uint32_t u = uint32_t{f.data[4]} | (uint32_t{f.data[5]} << 8) |
                     (uint32_t{f.data[6]} << 16) | (uint32_t{f.data[7]} << 24);
  const auto centideg = static_cast<int32_t>(u);
  return static_cast<double>(centideg) * 0.01 * kPi / 180.0;
}

std::optional<Status1> DecodeStatus1(const CanFrame& f) {
  if (f.id <= kReplyBase || f.id > kReplyBase + kMaxId || f.data[0] != cmd::kReadStatus1) {
    return std::nullopt;
  }
  Status1 s;
  s.motor_temperature_c = static_cast<int8_t>(f.data[1]);
  s.mos_temperature_c = f.data[2];
  s.brake_released = f.data[3] == 1;
  s.voltage_v = static_cast<double>(uint16_t(f.data[4] | (f.data[5] << 8))) * 0.1;
  s.error_flags = static_cast<uint16_t>(f.data[6] | (f.data[7] << 8));
  return s;
}

uint8_t ReplyMotorId(const CanFrame& f) {
  for (uint32_t base : {kReplyBase, kMitReplyBase}) {
    if (f.id > base && f.id <= base + kMaxId) return static_cast<uint8_t>(f.id - base);
  }
  return 0;
}

uint8_t CommandMotorId(const CanFrame& f) {
  for (uint32_t base : {kSingleCommandBase, kMitCommandBase}) {
    if (f.id > base && f.id <= base + kMaxId) return static_cast<uint8_t>(f.id - base);
  }
  return 0;
}

}  // namespace kokalos::myactuator
