// SPDX-License-Identifier: Apache-2.0
//
// Transport interfaces. The real robot uses six ODrive USB-CAN adapters
// (gs_usb, so Linux SocketCAN can0..can5) and a Feetech FE-URT-2 USB serial
// board (Daedalus portal/src/data/humanoidParts.ts, parts merged 2026-12-21).
// Nothing in this file has been run against that hardware.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "kokalos/can_frame.hpp"

namespace kokalos {

// One CAN line. Send() must be safe to call from the watchdog thread while the
// control thread is also using the bus (SocketCAN write() is per frame).
class CanBus {
 public:
  virtual ~CanBus() = default;
  virtual bool Send(const CanFrame& frame) = 0;
  // Wait up to `timeout` for one frame. Zero timeout = poll.
  virtual bool Receive(CanFrame* frame, std::chrono::microseconds timeout) = 0;
  virtual std::string Name() const = 0;
};

// One half-duplex servo line behind a USB serial adapter.
class SerialPort {
 public:
  virtual ~SerialPort() = default;
  virtual bool Write(const uint8_t* data, size_t n) = 0;
  // Read up to n bytes, waiting at most `timeout` for the first one.
  virtual size_t Read(uint8_t* data, size_t n, std::chrono::microseconds timeout) = 0;
  virtual void DiscardInput() = 0;
  virtual std::string Name() const = 0;
};

// Linux SocketCAN (e.g. "can0"). The interface must already be up at 1 Mbit/s:
//   sudo ip link set can0 up type can bitrate 1000000
// Returns nullptr (and sets *error) when not on Linux or when the socket fails.
std::unique_ptr<CanBus> OpenSocketCan(const std::string& ifname, std::string* error);

// POSIX serial port at `baud` 8N1, raw mode. 1 Mbit/s needs Linux (termios2 /
// B1000000). Returns nullptr (and sets *error) on failure.
std::unique_ptr<SerialPort> OpenSerial(const std::string& device, uint32_t baud, std::string* error);

}  // namespace kokalos
