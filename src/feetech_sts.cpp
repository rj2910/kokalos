// SPDX-License-Identifier: Apache-2.0
// Sources [P], [M], [S]: see include/kokalos/feetech_sts.hpp.
#include "kokalos/feetech_sts.hpp"

#include <cstdlib>

namespace kokalos::feetech {

uint8_t Checksum(const uint8_t* body, size_t n) {
  unsigned sum = 0;
  for (size_t i = 0; i < n; ++i) sum += body[i];
  return static_cast<uint8_t>(~sum & 0xFF);  // [P]
}

Bytes BuildPacket(uint8_t id, uint8_t instruction, const Bytes& params) {
  Bytes p;
  p.reserve(params.size() + 6);
  p.push_back(kHeader);
  p.push_back(kHeader);
  p.push_back(id);
  p.push_back(static_cast<uint8_t>(params.size() + 2));  // [P] LEN = N + 2
  p.push_back(instruction);
  p.insert(p.end(), params.begin(), params.end());
  p.push_back(Checksum(p.data() + 2, p.size() - 2));
  return p;
}

Bytes Ping(uint8_t id) { return BuildPacket(id, inst::kPing); }

Bytes Read(uint8_t id, uint8_t address, uint8_t length) {
  return BuildPacket(id, inst::kRead, {address, length});
}

Bytes Write(uint8_t id, uint8_t address, const Bytes& data) {
  Bytes params{address};
  params.insert(params.end(), data.begin(), data.end());
  return BuildPacket(id, inst::kWrite, params);
}

Bytes SyncWrite(uint8_t address, uint8_t length,
                const std::vector<std::pair<uint8_t, Bytes>>& entries) {
  Bytes params{address, length};
  for (const auto& [id, data] : entries) {
    if (data.size() != length) return {};
    params.push_back(id);
    params.insert(params.end(), data.begin(), data.end());
  }
  if (params.size() + 2 > 0xFF) return {};  // LEN is one byte
  return BuildPacket(kBroadcastId, inst::kSyncWrite, params);
}

Bytes SyncRead(uint8_t address, uint8_t length, const std::vector<uint8_t>& ids) {
  Bytes params{address, length};
  params.insert(params.end(), ids.begin(), ids.end());
  return BuildPacket(kBroadcastId, inst::kSyncRead, params);
}

namespace {
// Shared frame scanner: FF FF ID LEN B0 B1.. CHK where LEN counts B0..CHK.
// Returns {id, payload(B0..), ok}.
bool ScanFrame(const uint8_t* buf, size_t n, size_t* consumed, uint8_t* id, Bytes* payload) {
  size_t i = 0;
  while (i + 1 < n && !(buf[i] == kHeader && buf[i + 1] == kHeader)) ++i;
  // Keep a trailing lone 0xFF, it may be the first header byte.
  if (i + 1 >= n) {
    *consumed = (n > 0 && buf[n - 1] == kHeader) ? n - 1 : n;
    return false;
  }
  // Allow FF FF FF ... : step over extra 0xFF before the ID.
  size_t h = i;
  while (h + 2 < n && buf[h + 2] == kHeader) ++h;
  if (h + 4 > n) { *consumed = i; return false; }
  const uint8_t frame_id = buf[h + 2];
  const uint8_t len = buf[h + 3];
  if (len < 2) { *consumed = h + 2; return false; }
  const size_t total = 4 + static_cast<size_t>(len);  // FF FF ID LEN + LEN bytes
  if (h + total > n) { *consumed = i; return false; }
  const uint8_t chk = buf[h + total - 1];
  if (Checksum(buf + h + 2, total - 3) != chk) {
    *consumed = h + 2;  // resync after this header
    return false;
  }
  *id = frame_id;
  payload->assign(buf + h + 4, buf + h + total - 1);
  *consumed = h + total;
  return true;
}
}  // namespace

std::optional<StatusPacket> ParseStatus(const uint8_t* buf, size_t n, size_t* consumed) {
  uint8_t id = 0;
  Bytes payload;
  if (!ScanFrame(buf, n, consumed, &id, &payload) || payload.empty()) return std::nullopt;
  StatusPacket s;
  s.id = id;
  s.error = payload[0];
  s.params.assign(payload.begin() + 1, payload.end());
  return s;
}

std::optional<InstructionPacket> ParseInstruction(const uint8_t* buf, size_t n, size_t* consumed) {
  uint8_t id = 0;
  Bytes payload;
  if (!ScanFrame(buf, n, consumed, &id, &payload) || payload.empty()) return std::nullopt;
  InstructionPacket p;
  p.id = id;
  p.instruction = payload[0];
  p.params.assign(payload.begin() + 1, payload.end());
  return p;
}

uint16_t EncodeSignMagnitude(int value, int sign_bit) {
  const int mask = (1 << sign_bit) - 1;
  int mag = std::abs(value);
  if (mag > mask) mag = mask;
  uint16_t raw = static_cast<uint16_t>(mag);
  if (value < 0) raw |= static_cast<uint16_t>(1u << sign_bit);
  return raw;
}

int DecodeSignMagnitude(uint16_t raw, int sign_bit) {
  const uint16_t sign = static_cast<uint16_t>(1u << sign_bit);
  const int mag = raw & (sign - 1);
  return (raw & sign) ? -mag : mag;
}

std::optional<Feedback> DecodeFeedback(const Bytes& p) {
  if (p.size() < kFeedbackLength) return std::nullopt;
  Feedback f;
  f.position_counts = DecodeSignMagnitude(FromLe16(&p[0]), 15);  // 56-57
  f.speed_raw = DecodeSignMagnitude(FromLe16(&p[2]), 15);        // 58-59
  f.load_raw = DecodeSignMagnitude(FromLe16(&p[4]), 10);         // 60-61
  f.voltage_v = p[6] * kVoltageUnitV;                            // 62
  f.temperature_c = p[7];                                        // 63
  return f;
}

std::optional<double> DecodeCurrent(const Bytes& p) {
  if (p.size() < kCurrentLength) return std::nullopt;
  return DecodeSignMagnitude(FromLe16(&p[0]), 15) * kCurrentUnitA;  // 69-70
}

}  // namespace kokalos::feetech
