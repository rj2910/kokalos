// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include "kokalos/bus_load.hpp"

using namespace kokalos::bus_load;

TEST(BusLoad, FrameBits) {
  EXPECT_EQ(CanFrameBits(8, false), 111u);
  EXPECT_EQ(CanFrameBits(8, true), 135u);
}

// The Daedalus connection plan puts 6 motors on each leg line. At 1 Mbit/s a
// MIT command + reply is 222-270 us, so 6 motors take 1.33-1.62 ms: a 1 kHz
// loop does not fit on one line, 500 Hz does.
TEST(BusLoad, LegLineAt1kHzDoesNotFit) {
  EXPECT_GT(CanLoad(6, 1000.0, 1e6), 1.0);
  EXPECT_LT(CanLoad(6, 500.0, 1e6), 0.85);
  EXPECT_LT(CanLoad(6, 500.0, 1e6, false), 0.75);
  EXPECT_LT(CanLoad(3, 1000.0, 1e6), 0.85);
}

TEST(BusLoad, FeetechWristLine) {
  // 8 STS3250 at 1 Mbit/s: 2-byte goal write + 8-byte feedback read.
  const double t = FeetechCycleSeconds(8, 2, 8, 1e6);
  EXPECT_NEAR(t, (8 + 8 * 3 + 8 + 8 + 8 * 14) * 10 / 1e6, 1e-12);
  EXPECT_GT(t, 1e-3);  // so the servo lines cannot be read at 1 kHz either
}
