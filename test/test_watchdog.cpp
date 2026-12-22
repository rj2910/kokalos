// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <atomic>
#include <thread>

#include "kokalos/watchdog.hpp"

using namespace std::chrono_literals;
using kokalos::Watchdog;

TEST(Watchdog, TripsWhenNotKicked) {
  Watchdog w;
  std::atomic<int> trips{0};
  w.Arm(20ms, [&] { ++trips; });
  std::this_thread::sleep_for(80ms);
  EXPECT_TRUE(w.Tripped());
  EXPECT_FALSE(w.Armed());
  EXPECT_EQ(trips.load(), 1);  // latches: fires once
}

TEST(Watchdog, KicksKeepItQuiet) {
  Watchdog w;
  std::atomic<int> trips{0};
  w.Arm(40ms, [&] { ++trips; });
  for (int i = 0; i < 20; ++i) {
    std::this_thread::sleep_for(5ms);
    w.Kick();
  }
  EXPECT_FALSE(w.Tripped());
  w.Stop();
  std::this_thread::sleep_for(60ms);
  EXPECT_EQ(trips.load(), 0);  // Stop never trips
}

TEST(Watchdog, RearmClearsTrip) {
  Watchdog w;
  std::atomic<int> trips{0};
  w.Arm(5ms, [&] { ++trips; });
  std::this_thread::sleep_for(30ms);
  ASSERT_TRUE(w.Tripped());
  w.Arm(1s, [&] { ++trips; });
  EXPECT_FALSE(w.Tripped());
  EXPECT_TRUE(w.Armed());
  w.Stop();
  EXPECT_EQ(trips.load(), 1);
}
