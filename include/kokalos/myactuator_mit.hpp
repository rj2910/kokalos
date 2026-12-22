// SPDX-License-Identifier: Apache-2.0
//
// MyActuator RMD X-series / RH-series CAN packets: MIT ("Motion Mode") frames
// plus the few single-motor commands the start-up and watchdog need.
//
// SOURCE (every layout in this file comes from here, section numbers are the
// document's own):
//   MyActuator, "Servo Motor Control Protocol", Applicable driver: V3,
//   Version V4.3, Date 2025.05, 101 numbered pages.
//   https://cdn.shopify.com/s/files/1/0673/6848/5000/files/Motor_Motion_Protocol.pdf?v=1756635504
//   (linked as "MyActuator motor protocol" from Daedalus
//   portal/src/data/humanoidWiring.ts; read 2026-12-21).
//
//   1.1.1  CAN bus at 1 Mbps.
//   1.1.2  Standard frame, DLC 8. Single-motor command 0x140 + ID (1..32),
//          multi-motor command 0x280, reply 0x240 + ID.
//   2.12   0x92 read multi-turn angle (int32, 0.01 deg/LSB, output shaft).
//   2.14   0x9A read status 1 + error flags.
//   2.17   0x80 motor shutdown (output off, running state cleared).
//   2.18   0x81 motor stop (stays in closed loop, speed brought to zero).
//   2.31   0xB3 communication-interruption protection time (ms, uint32).
//   3      0x280 multi-motor command: same payload, every motor executes it.
//   5      Motion Mode Control Command_CAN (0x400 + ID): the MIT frame.
//
// WHAT THE DOCUMENT DOES NOT PUBLISH (do not fill these in by guesswork):
//   * The reply identifier for the MIT frame is shown only in the worked
//     example of section 5.4 ("Reply command: ID No. 0x501"). Section 1.1.2
//     does not list it. kMitReplyBase = 0x500 follows that example.
//   * Section 5.3 labels the reply fields "p_des", "v_des" and "t_ff", the same
//     names as the command. It does not say in words that they are measured
//     values. The example reply differs from the command in one byte
//     (0x65 vs 0x66), which suggests measured values. Treat as measured, but
//     confirm on the bench.
//   * Protocol V3.9 (section 5.3, printed p. 87) has the same ranges but a
//     reply WITHOUT the CAN-id byte: position starts at DATA[0]. This file
//     decodes the V4.3 layout. Which one a motor sends depends on firmware.
//   * The ranges in section 5.1 (p +-12.5 rad, v +-45 rad/s, kp 0..500,
//     kd 0..5, t_ff +-24 N*m) are printed once, for all motors. The document
//     does not say whether they change per model or firmware. They are lower
//     than the robot needs in two places: t_ff +-24 N*m is far below the
//     X10-200's 200 N*m peak, and kp 500 is below the 2000 N*m/rad the MuJoCo
//     model uses on hip pitch and knee. MitRanges therefore holds them as
//     per-motor values that default to the published numbers; changing them
//     is a bench-verified decision, not a config tweak.
//   * Units of kp and kd are not stated beyond "position deviation
//     coefficient" and "speed deviation coefficient". From the function
//     expression IqRef = [kp*(p_des-p) + kd*(v_des-v) + t_ff] * KT they act
//     as N*m/rad and N*m*s/rad at the output shaft. Not confirmed.
//   * How a motor is put into, or taken out of, motion mode is not described.
//     There is no mode-switch command in V4.3. This driver assumes a 0x400+ID
//     frame is accepted directly and that 0x80 stops it. Bench item.
//   * Whether 0x92 answers while the motor is shut down (0x80) is not stated.
//     The start-up sequence depends on it. Bench item.
#pragma once

#include <cstdint>
#include <string>
#include <optional>

#include "kokalos/can_frame.hpp"

namespace kokalos::myactuator {

constexpr uint32_t kSingleCommandBase = 0x140;  // 1.1.2
constexpr uint32_t kReplyBase = 0x240;          // 1.1.2
constexpr uint32_t kMultiCommandId = 0x280;     // 1.1.2, 3
constexpr uint32_t kMitCommandBase = 0x400;     // 5
constexpr uint32_t kMitReplyBase = 0x500;       // 5.4 example only (see above)
constexpr uint8_t kMinId = 1;                   // 1.1.2 "ID(1~32)"
constexpr uint8_t kMaxId = 32;
constexpr uint32_t kBitrate = 1000000;          // 1.1.1

namespace cmd {
constexpr uint8_t kShutdown = 0x80;          // 2.17
constexpr uint8_t kStop = 0x81;              // 2.18
constexpr uint8_t kReadMultiTurnAngle = 0x92;  // 2.12
constexpr uint8_t kReadStatus1 = 0x9A;       // 2.14
constexpr uint8_t kCommTimeout = 0xB3;       // 2.31
}  // namespace cmd

// Error flags of 0x9A, DATA[6..7], uint16 little-endian (2.14.3, table 1).
namespace err {
constexpr uint16_t kStall = 0x0002;
constexpr uint16_t kLowVoltage = 0x0004;
constexpr uint16_t kOverVoltage = 0x0008;
constexpr uint16_t kOverCurrent = 0x0010;
constexpr uint16_t kPowerOverrun = 0x0040;
constexpr uint16_t kCalibrationWrite = 0x0080;
constexpr uint16_t kSpeeding = 0x0100;
constexpr uint16_t kComponentOverTemp = 0x0800;
constexpr uint16_t kMotorOverTemp = 0x1000;
constexpr uint16_t kEncoderCalibration = 0x2000;
constexpr uint16_t kEncoderData = 0x4000;
}  // namespace err

// Which edition of the protocol a motor's firmware follows. It decides two
// things the bytes alone do not show (docs/myactuator_mit_limits.md):
//   kV39  V3.9 5.3 (printed p. 87): reply WITHOUT the CAN-id byte, position at
//         DATA[0]; t_ff +-24 N*m.
//   kV43  V4.3 5.3 (p. 89): CAN id in DATA[0], position at DATA[1]; t_ff +-24 N*m.
//   kV44  V4.4 4.3 (pp. 155-156): reply as V4.3; t_ff scaled to +-"Motor Max
//         Torque", a per-motor host-software parameter (4.1, pp. 153-154).
// All three reply on 0x500 + ID in their worked examples and share the command layout.
enum class Protocol { kV39, kV43, kV44 };

// "v3.9" / "v4.3" / "v4.4" (also without the "v"); nullopt for anything else.
std::optional<Protocol> ParseProtocol(const std::string& s);
const char* ProtocolName(Protocol p);

// Scaling of the MIT frame. The defaults are the V3.9/V4.3 ranges (5.1).
struct MitRanges {
  double p_min = -12.5, p_max = 12.5;  // rad
  double v_min = -45.0, v_max = 45.0;  // rad/s
  double kp_min = 0.0, kp_max = 500.0;
  double kd_min = 0.0, kd_max = 5.0;
  double t_min = -24.0, t_max = 24.0;  // N*m
};

// Published ranges for a protocol edition.
//   V3.9 / V4.3: the defaults above.
//   V4.4: p +-12.566 rad (4.1 text; its 4.4 example still uses 12.5), t_ff
//         +-max_torque. kp is encoded on a 0..1000 scale: the English text says
//         1000, the Chinese text and the example say 500. Encoding on 1000 means a
//         motor that really uses 500 gets HALF the commanded kp, never double.
//         Callers must still keep kp <= kMaxKpAgreed. kd 0..5 (both texts; the
//         example's "0~50" is not followed).
MitRanges RangesFor(Protocol p, double max_torque = 0.0);
// The kp ceiling every edition agrees on.
constexpr double kMaxKpAgreed = 500.0;

struct MitCommand {
  double position = 0.0;  // p_des, rad
  double velocity = 0.0;  // v_des, rad/s
  double kp = 0.0;
  double kd = 0.0;
  double torque = 0.0;  // t_ff, N*m
};

struct MitState {
  uint8_t motor_id = 0;  // DATA[0], "Device CAN address number"
  double position = 0.0;
  double velocity = 0.0;
  double torque = 0.0;
};

struct Status1 {
  int8_t motor_temperature_c = 0;
  uint8_t mos_temperature_c = 0;
  bool brake_released = false;
  double voltage_v = 0.0;
  uint16_t error_flags = 0;
};

// Linear map from [lo, hi] to [0, 2^bits - 1] with clamping and rounding to
// nearest, the inverse of the decode formula printed in 5.4
// (value = raw / (2^bits - 1) * span + lo).
uint32_t FloatToUint(double x, double lo, double hi, int bits);
double UintToFloat(uint32_t raw, double lo, double hi, int bits);

// 5.2 send layout, big-endian, 0x400 + id.
CanFrame EncodeMitCommand(uint8_t id, const MitCommand& c, const MitRanges& r = {});
// Inverse of EncodeMitCommand (used by the mock motor). nullopt if the frame
// is not a MIT command.
std::optional<MitCommand> DecodeMitCommand(const CanFrame& f, const MitRanges& r = {});

// Reply layout, 0x500 + id, per protocol edition (see Protocol). For V3.9,
// motor_id comes from the frame id; for V4.3/V4.4 from DATA[0].
CanFrame EncodeMitReply(uint8_t id, const MitState& s, const MitRanges& r = {},
                        Protocol p = Protocol::kV43);
std::optional<MitState> DecodeMitReply(const CanFrame& f, const MitRanges& r = {},
                                       Protocol p = Protocol::kV43);

// Eight-byte single-motor command with DATA[0] = command and zeros elsewhere
// (0x80, 0x81, 0x92, 0x9A all use this form).
CanFrame EncodeSimple(uint8_t id, uint8_t command);
// Same payload to every motor on the line (section 3).
CanFrame EncodeBroadcast(uint8_t command);
// 0xB3 with CanRecvTime_MS in DATA[4..7] little-endian (2.31.2). 0 = off.
CanFrame EncodeCommTimeout(uint8_t id, uint32_t timeout_ms);

// 0x92 reply: DATA[4..7] int32 little-endian, 0.01 deg/LSB (2.12.3). Returns rad.
std::optional<double> DecodeMultiTurnAngleRad(const CanFrame& f);
std::optional<Status1> DecodeStatus1(const CanFrame& f);

// Which motor a frame on the bus came from / is addressed to, or 0.
uint8_t ReplyMotorId(const CanFrame& f);   // 0x240+ID or 0x500+ID
uint8_t CommandMotorId(const CanFrame& f);  // 0x140+ID or 0x400+ID

}  // namespace kokalos::myactuator
