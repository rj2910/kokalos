// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>

namespace kokalos {

// One classic CAN 2.0A data frame. MyActuator's protocol uses standard (11-bit)
// identifiers and DLC 8 for every frame ("Servo Motor Control Protocol" V4.3,
// section 1.1.2 "Message Format").
struct CanFrame {
  uint32_t id = 0;
  uint8_t dlc = 8;
  std::array<uint8_t, 8> data{};
};

}  // namespace kokalos
