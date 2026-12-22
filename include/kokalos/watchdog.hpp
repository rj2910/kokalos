// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace kokalos {

// Host-side watchdog. Its own thread fires `on_trip` once if Kick() is not
// called within `timeout`, i.e. if the control loop stalls or dies while the
// process is still up. It latches: after a trip it stays tripped until Arm()
// is called again.
//
// It is one of two layers. The other is in the motors: MyActuator's 0xB3
// "communication interruption protection" (protocol V4.3, 2.31) cuts a
// motor's output when its CAN traffic stops, which also covers a crashed
// process or a pulled USB cable. The Feetech memory table [M] lists no such
// timeout, so the servos rely on this host watchdog alone.
class Watchdog {
 public:
  using Clock = std::chrono::steady_clock;

  Watchdog() = default;
  ~Watchdog() { Stop(); }
  Watchdog(const Watchdog&) = delete;
  Watchdog& operator=(const Watchdog&) = delete;

  // Start (or restart) watching. The first deadline is now + timeout.
  void Arm(std::chrono::microseconds timeout, std::function<void()> on_trip);
  void Kick();
  // Stop watching without tripping.
  void Stop();
  bool Tripped() const { return tripped_.load(); }
  bool Armed() const { return armed_.load(); }

 private:
  void Run();

  std::mutex mu_;
  std::condition_variable cv_;
  std::thread thread_;
  std::function<void()> on_trip_;
  std::chrono::microseconds timeout_{0};
  Clock::time_point deadline_{};
  std::atomic<bool> armed_{false};
  std::atomic<bool> tripped_{false};
  bool quit_ = false;
};

}  // namespace kokalos
