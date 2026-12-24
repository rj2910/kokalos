// SPDX-License-Identifier: Apache-2.0
//
// Feetech STS serial-bus servo packets (STS3250 wrists/neck at 12 V and
// STS3032 fingers at 6 V on two separate lines).
//
// SOURCES (read 2026-12-21):
//  [P] FEETECH wiki, "FT-SCS protocol" (transcribes Feetech's "Servo SCS
//      Communication Protocol"):
//      https://ftservo.github.io/ftservo-wiki/en/reference/protocol/ft-scs/
//      Frame FF FF ID LEN INSTR P1..PN CHK; LEN = N + 2;
//      CHK = ~(ID + LEN + INSTR + P1 + ... + PN) & 0xFF; broadcast ID 0xFE;
//      instruction codes; status frame FF FF ID LEN ERR P.. CHK;
//      SYNC WRITE / SYNC READ layouts; worked examples (PING FF FF 01 02 01 FB).
//  [M] FEETECH wiki, "STS memory table":
//      https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/
//      Register addresses, units, "two-byte fields are transmitted with the low
//      byte first", default 1 Mbps 8N1, baud codes, status ERROR bits.
//  [S] Feetech's official Linux SDK, MIT licence:
//      https://github.com/ftservo/FTServo_Linux/blob/main/src/SMS_STS.h
//      https://github.com/ftservo/FTServo_Linux/blob/main/src/SMS_STS.cpp
//      Register constants and the sign-magnitude encoding: bit 15 for
//      position, speed and current, bit 10 for load.
//
// WHAT THE SOURCES DO NOT SETTLE:
//  * The STS3250 and STS3032 data sheets linked from Daedalus could not be read
//    as text, so nothing here is confirmed per model. [M] says it is "for STS
//    half-duplex TTL series servos" and that "initial values and ranges vary by
//    model". Whether the STS3032 uses exactly this table is not stated.
//  * Address 44-45: [S] names it GOAL_TIME, [M] names it PWM open-loop speed.
//    This driver never writes 44-45.
//  * Speed unit: [M] gives 0.732 rpm (or 0.0146 rpm with phase bit 2 set);
//    [P] example 4 calls 1000 "1000 steps per second". kDefaultSpeedUnitRpm
//    follows [M]; check on the bench before trusting velocity readings.
//  * SYNC READ (0x82) is listed in [P], but [S] has no SYNC READ function, so
//    firmware support on these two models is unconfirmed. The bus driver can
//    fall back to one READ per servo.
#pragma once

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace kokalos::feetech {

using Bytes = std::vector<uint8_t>;

constexpr uint8_t kHeader = 0xFF;      // [P] two header bytes
constexpr uint8_t kBroadcastId = 0xFE;  // [P]
constexpr uint8_t kMaxId = 253;         // [P] 0..253
constexpr uint32_t kDefaultBaud = 1000000;  // [M]
constexpr int kCountsPerTurn = 4096;        // [M] 0.0879 deg per count
constexpr double kDefaultSpeedUnitRpm = 0.732;  // [M], see note above
constexpr double kCurrentUnitA = 0.0065;        // [M] 6.5 mA
constexpr double kVoltageUnitV = 0.1;           // [M]

namespace inst {  // [P] instruction table
constexpr uint8_t kPing = 0x01;
constexpr uint8_t kRead = 0x02;
constexpr uint8_t kWrite = 0x03;
constexpr uint8_t kRegWrite = 0x04;
constexpr uint8_t kAction = 0x05;
constexpr uint8_t kReset = 0x0A;
constexpr uint8_t kSyncRead = 0x82;
constexpr uint8_t kSyncWrite = 0x83;
}  // namespace inst

namespace reg {  // [M] / [S] SMS_STS.h
constexpr uint8_t kId = 5;
constexpr uint8_t kBaudRate = 6;
constexpr uint8_t kMinAngleLimit = 9;   // 2 bytes
constexpr uint8_t kMaxAngleLimit = 11;  // 2 bytes
constexpr uint8_t kOffset = 31;         // 2 bytes
constexpr uint8_t kMode = 33;           // 0 = position servo
constexpr uint8_t kTorqueEnable = 40;   // 0 off, 1 on, 2 damping
constexpr uint8_t kAcc = 41;
constexpr uint8_t kGoalPosition = 42;   // 2 bytes, bit 15 = sign
constexpr uint8_t kGoalSpeed = 46;      // 2 bytes, bit 15 = sign
constexpr uint8_t kTorqueLimit = 48;    // 2 bytes, 0..1000 (0.1 %)
constexpr uint8_t kLock = 55;
constexpr uint8_t kPresentPosition = 56;  // 2 bytes, bit 15 = sign
constexpr uint8_t kPresentSpeed = 58;     // 2 bytes, bit 15 = sign
constexpr uint8_t kPresentLoad = 60;      // 2 bytes, bit 10 = sign
constexpr uint8_t kPresentVoltage = 62;
constexpr uint8_t kPresentTemperature = 63;
constexpr uint8_t kMoving = 66;
constexpr uint8_t kPresentCurrent = 69;   // 2 bytes, bit 15 = sign
}  // namespace reg

namespace torque {  // [M] register 40 values
constexpr uint8_t kOff = 0;
constexpr uint8_t kOn = 1;
constexpr uint8_t kDamping = 2;
}  // namespace torque

namespace status_err {  // [M] 3.2, 1 = abnormal
constexpr uint8_t kVoltage = 0x01;
constexpr uint8_t kEncoder = 0x02;
constexpr uint8_t kTemperature = 0x04;
constexpr uint8_t kCurrent = 0x08;
constexpr uint8_t kLoad = 0x20;
}  // namespace status_err

// The 8-byte block the driver reads every cycle: present position through
// present temperature, addresses 56..63.
constexpr uint8_t kFeedbackStart = reg::kPresentPosition;
constexpr uint8_t kFeedbackLength = 8;
// Present current, read on its own ([M] 2.4: 69-70, 6.5 mA, bit 15 = direction).
constexpr uint8_t kCurrentLength = 2;
// Torque limit, register 48 ([M] 2.3, SRAM: takes effect at once, reloaded from
// EEPROM 16 "Maximum torque" at power-up): 0..1000 in 0.1 % of max torque.
constexpr int kTorqueLimitMax = 1000;

uint8_t Checksum(const uint8_t* body, size_t n);  // over ID..last param
Bytes BuildPacket(uint8_t id, uint8_t instruction, const Bytes& params = {});

Bytes Ping(uint8_t id);
Bytes Read(uint8_t id, uint8_t address, uint8_t length);
Bytes Write(uint8_t id, uint8_t address, const Bytes& data);
// [P] SYNC WRITE: FF FF FE LEN 83 START L [ID d1..dL]... CHK.
// Every entry must carry exactly `length` bytes; otherwise empty is returned.
Bytes SyncWrite(uint8_t address, uint8_t length,
                const std::vector<std::pair<uint8_t, Bytes>>& entries);
// [P] SYNC READ: FF FF FE LEN 82 START L ID1..IDn CHK.
Bytes SyncRead(uint8_t address, uint8_t length, const std::vector<uint8_t>& ids);

struct StatusPacket {
  uint8_t id = 0;
  uint8_t error = 0;
  Bytes params;
};

// Parse one status packet from the front of `buf`. On success returns the
// packet and sets `consumed` to the bytes used (including any garbage skipped
// before the header). Returns nullopt with consumed = bytes that can be
// dropped when no complete, valid packet is present yet.
std::optional<StatusPacket> ParseStatus(const uint8_t* buf, size_t n, size_t* consumed);
// Same parser for instruction packets, used by the mock servo bus.
struct InstructionPacket {
  uint8_t id = 0;
  uint8_t instruction = 0;
  Bytes params;
};
std::optional<InstructionPacket> ParseInstruction(const uint8_t* buf, size_t n, size_t* consumed);

// Little-endian 2-byte fields ([M]) with sign-magnitude sign bit ([S]).
uint16_t EncodeSignMagnitude(int value, int sign_bit);
int DecodeSignMagnitude(uint16_t raw, int sign_bit);
inline Bytes Le16(uint16_t v) { return {static_cast<uint8_t>(v & 0xFF), static_cast<uint8_t>(v >> 8)}; }
inline uint16_t FromLe16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }

struct Feedback {
  int position_counts = 0;
  int speed_raw = 0;
  int load_raw = 0;  // 0.1 % of max torque, signed
  double voltage_v = 0.0;
  int temperature_c = 0;
};
// Decode the 8 bytes read from kFeedbackStart.
std::optional<Feedback> DecodeFeedback(const Bytes& params);
// Decode the 2 bytes read from reg::kPresentCurrent: amperes, signed.
std::optional<double> DecodeCurrent(const Bytes& params);

}  // namespace kokalos::feetech
