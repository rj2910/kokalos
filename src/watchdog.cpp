// SPDX-License-Identifier: Apache-2.0
#include "kokalos/watchdog.hpp"

namespace kokalos {

void Watchdog::Arm(std::chrono::microseconds timeout, std::function<void()> on_trip) {
  Stop();
  {
    std::lock_guard<std::mutex> l(mu_);
    timeout_ = timeout;
    on_trip_ = std::move(on_trip);
    deadline_ = Clock::now() + timeout_;
    quit_ = false;
    tripped_ = false;
    armed_ = true;
  }
  thread_ = std::thread([this] { Run(); });
}

void Watchdog::Kick() {
  std::lock_guard<std::mutex> l(mu_);
  if (armed_) deadline_ = Clock::now() + timeout_;
}

void Watchdog::Stop() {
  {
    std::lock_guard<std::mutex> l(mu_);
    quit_ = true;
    armed_ = false;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

void Watchdog::Run() {
  std::unique_lock<std::mutex> l(mu_);
  while (!quit_) {
    const auto deadline = deadline_;
    if (cv_.wait_until(l, deadline, [&] { return quit_ || deadline_ != deadline; })) continue;
    // Deadline passed with no kick.
    tripped_ = true;
    armed_ = false;
    auto cb = on_trip_;
    l.unlock();
    if (cb) cb();
    return;
  }
}

}  // namespace kokalos
