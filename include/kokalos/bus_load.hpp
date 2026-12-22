// SPDX-License-Identifier: Apache-2.0
//
// Time budget of one control cycle on a line, so a configuration that cannot
// keep its rate is caught at start-up instead of showing up as late frames.
#pragma once

#include <cstddef>

namespace kokalos::bus_load {

// Bits on the wire for one classic CAN 2.0A data frame (11-bit id), including
// interframe space. Unstuffed: SOF 1 + id 11 + RTR 1 + IDE 1 + r0 1 + DLC 4 +
// data 8*dlc + CRC 15 + CRC delim 1 + ACK 2 + EOF 7 + IFS 3. Bit stuffing adds
// at most one bit per four after the first over SOF..CRC (34 + 8*dlc bits).
// Bosch CAN 2.0 specification, part A.
constexpr size_t CanFrameBits(size_t dlc, bool worst_case) {
  const size_t stuffable = 34 + 8 * dlc;
  const size_t fixed = stuffable + 1 + 2 + 7 + 3;
  return worst_case ? fixed + (stuffable - 1) / 4 : fixed;
}

// One MIT command plus its reply per motor (protocol V4.3, section 5), in s.
constexpr double MitCycleSeconds(size_t motors, double bitrate, bool worst_case = true) {
  return static_cast<double>(2 * motors * CanFrameBits(8, worst_case)) / bitrate;
}

// Share of the line used at `rate_hz`. Keep below 0.75 (the margin the
// Daedalus connection plan asks for).
constexpr double CanLoad(size_t motors, double rate_hz, double bitrate, bool worst_case = true) {
  return MitCycleSeconds(motors, bitrate, worst_case) * rate_hz;
}

// Feetech UART: 10 bits per byte (8N1, [M]). Servo return delay is NOT
// included: register 7 "return delay" is in the table, but its default for
// these two models is not published.
// One SYNC WRITE of `bytes_each` per servo, plus one SYNC READ of `read_len`
// with one status reply per servo.
constexpr double FeetechCycleSeconds(size_t servos, size_t bytes_each, size_t read_len, double baud) {
  const size_t sync_write = 7 + servos * (1 + bytes_each) + 1;  // FF FF FE LEN 83 A L [id d..].. CHK
  const size_t sync_read = 7 + servos + 1;                       // FF FF FE LEN 82 A L ids.. CHK
  const size_t replies = servos * (6 + read_len);               // FF FF ID LEN ERR data.. CHK
  return static_cast<double>((sync_write + sync_read + replies) * 10) / baud;
}

}  // namespace kokalos::bus_load
