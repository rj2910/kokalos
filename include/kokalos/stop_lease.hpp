// SPDX-License-Identifier: Apache-2.0
//
// Reader for theseus's stop lease: a 64-byte shared-memory file written by
// theseus's separate stop process (rj2910/theseus src/theseus/stop.py, format
// version 1). kokalos reads it on every Write() so the motors damp even when
// theseus's runtime is dead or hung.
//
// Layout, little-endian, no padding (Python struct "<"):
//   0   uint32 magic 0x54485353 ("THSS"), uint32 version 1
//   8   stop record: uint64 seq, double alive, double operator_seen,
//       uint32 allow, uint32 reason                         (32 bytes)
//   40  runtime record: uint64 seq, double runtime_alive    (theseus's own)
// Each record has one writer and is a seqlock: seq is odd while it is being
// written, even when done. Times are the machine's monotonic clock
// (Python time.monotonic()), which MonotonicSeconds() matches.
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace kokalos {

// The clock theseus writes into the lease: CLOCK_MONOTONIC on Linux,
// CLOCK_UPTIME_RAW (mach_absolute_time) on macOS, as Python's time.monotonic().
double MonotonicSeconds();

class StopLease {
 public:
  static constexpr uint32_t kMagic = 0x54485353;
  static constexpr uint32_t kVersion = 1;
  static constexpr size_t kSize = 64;
  static constexpr size_t kStopOffset = 8;

  struct Stop {
    double alive = 0.0;          // stop process's monotonic time at its last write
    double operator_seen = 0.0;  // last operator heartbeat
    bool allow = false;          // 1 only while the operator is present and no stop is latched
    uint32_t reason = 0;         // 1 stop button, 2 heartbeat lost, 3 no operator yet, 4 runtime lost
  };

  // nullptr and *error if the file is missing, too small, or not a version-1 lease.
  static std::unique_ptr<StopLease> Open(const std::string& path, std::string* error);
  ~StopLease();
  StopLease(const StopLease&) = delete;
  StopLease& operator=(const StopLease&) = delete;

  // A consistent copy of the stop record, or nullopt if no consistent read
  // was possible (a writer stuck mid-record) or the header changed.
  std::optional<Stop> ReadStop() const;

  // Empty if motors may follow commands; otherwise why they must damp.
  // max_age_s: how old the stop process's alive time may be.
  static std::string VerdictFor(const Stop& s, double now_s, double max_age_s);

  static const char* ReasonText(uint32_t reason);

 private:
  StopLease(int fd, void* map) : fd_(fd), map_(static_cast<uint8_t*>(map)) {}
  int fd_;
  uint8_t* map_;
};

}  // namespace kokalos
