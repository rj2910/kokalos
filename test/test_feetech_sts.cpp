// SPDX-License-Identifier: Apache-2.0
// Expected bytes come from the worked examples on the FEETECH wiki "FT-SCS
// protocol" page ([P], see include/kokalos/feetech_sts.hpp) and the sign rules
// in Feetech's SDK SMS_STS.cpp ([S]).
#include <gtest/gtest.h>

#include "kokalos/feetech_sts.hpp"

using namespace kokalos::feetech;

// [P]: PING to ID 1 is FF FF 01 02 01 FB.
TEST(Feetech, PingExample) {
  EXPECT_EQ(Ping(1), (Bytes{0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB}));
}

// [P]: status reply FF FF 01 02 00 FC.
TEST(Feetech, ParsesStatusExample) {
  const Bytes in{0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC};
  size_t used = 0;
  const auto s = ParseStatus(in.data(), in.size(), &used);
  ASSERT_TRUE(s.has_value());
  EXPECT_EQ(used, in.size());
  EXPECT_EQ(s->id, 1);
  EXPECT_EQ(s->error, 0);
  EXPECT_TRUE(s->params.empty());
}

// [P] example 8: SYNC READ of IDs 1-2 from 0x38, 8 bytes: FF FF FE 06 82 38 08 01 02 36.
TEST(Feetech, SyncReadExample) {
  EXPECT_EQ(SyncRead(0x38, 8, {1, 2}), (Bytes{0xFF, 0xFF, 0xFE, 0x06, 0x82, 0x38, 0x08, 0x01, 0x02, 0x36}));
}

// [P] example 7 starts FF FF FE 20 83 2A 06 01 00 08 00 00 E8 03 02 ... and ends 58:
// IDs 1-4 from 0x2A, 6 bytes each. The page shows the first servo's data
// (position 0x0800, time 0, speed 0x03E8); the other three are not all shown,
// so this checks the framing (LEN = (L+1)*n + 4) and the first entry only.
TEST(Feetech, SyncWriteFraming) {
  std::vector<std::pair<uint8_t, Bytes>> e;
  for (uint8_t id = 1; id <= 4; ++id) e.push_back({id, {0x00, 0x08, 0x00, 0x00, 0xE8, 0x03}});
  const Bytes p = SyncWrite(0x2A, 6, e);
  ASSERT_EQ(p.size(), 4u + 0x20u);
  EXPECT_EQ((Bytes(p.begin(), p.begin() + 14)),
            (Bytes{0xFF, 0xFF, 0xFE, 0x20, 0x83, 0x2A, 0x06, 0x01, 0x00, 0x08, 0x00, 0x00, 0xE8, 0x03}));
  EXPECT_EQ(p.back(), Checksum(p.data() + 2, p.size() - 3));
  EXPECT_TRUE(SyncWrite(0x2A, 6, {{1, {0x00}}}).empty());  // wrong length per entry
}

TEST(Feetech, ReadAndWrite) {
  const Bytes r = Read(1, 0x38, 2);
  EXPECT_EQ(r, (Bytes{0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, static_cast<uint8_t>(~(1 + 4 + 2 + 0x38 + 2))}));
  const Bytes w = Write(1, reg::kTorqueEnable, {torque::kOff});
  EXPECT_EQ(w, (Bytes{0xFF, 0xFF, 0x01, 0x04, 0x03, 0x28, 0x00, static_cast<uint8_t>(~(1 + 4 + 3 + 0x28))}));
}

TEST(Feetech, ParserSkipsGarbageAndBadChecksum) {
  Bytes in{0x12, 0xFF, 0x34};                                    // garbage
  const Bytes bad{0xFF, 0xFF, 0x02, 0x02, 0x00, 0x00};           // wrong checksum
  const Bytes good{0xFF, 0xFF, 0x03, 0x04, 0x00, 0xAA, 0xBB, 0};  // fill checksum below
  in.insert(in.end(), bad.begin(), bad.end());
  Bytes g = good;
  g.back() = Checksum(g.data() + 2, g.size() - 3);
  in.insert(in.end(), g.begin(), g.end());
  std::optional<StatusPacket> s;
  size_t guard = 0;
  while (!s && !in.empty() && guard++ < 20) {
    size_t used = 0;
    s = ParseStatus(in.data(), in.size(), &used);
    in.erase(in.begin(), in.begin() + static_cast<long>(used));
    if (!s && used == 0) break;
  }
  ASSERT_TRUE(s.has_value());
  EXPECT_EQ(s->id, 3);
  EXPECT_EQ(s->params, (Bytes{0xAA, 0xBB}));
}

TEST(Feetech, ParserWaitsForPartialPacket) {
  const Bytes full = Ping(5);
  size_t used = 99;
  EXPECT_FALSE(ParseInstruction(full.data(), 4, &used).has_value());
  EXPECT_EQ(used, 0u);  // keep the bytes, the rest is still coming
  const auto p = ParseInstruction(full.data(), full.size(), &used);
  ASSERT_TRUE(p.has_value());
  EXPECT_EQ(p->id, 5);
  EXPECT_EQ(p->instruction, inst::kPing);
}

// [S]: bit 15 is the sign for position/speed/current, bit 10 for load.
TEST(Feetech, SignMagnitude) {
  EXPECT_EQ(EncodeSignMagnitude(100, 15), 100);
  EXPECT_EQ(EncodeSignMagnitude(-100, 15), 0x8000 | 100);
  EXPECT_EQ(DecodeSignMagnitude(0x8000 | 100, 15), -100);
  EXPECT_EQ(DecodeSignMagnitude(0x0400 | 500, 10), -500);
  EXPECT_EQ(EncodeSignMagnitude(-5000, 10), 0x0400 | 0x03FF);  // magnitude saturates
}

TEST(Feetech, DecodeFeedbackBlock) {
  // pos 2048, speed -10, load +300, 12.1 V, 35 C
  Bytes p;
  for (auto b : Le16(EncodeSignMagnitude(2048, 15))) p.push_back(b);
  for (auto b : Le16(EncodeSignMagnitude(-10, 15))) p.push_back(b);
  for (auto b : Le16(EncodeSignMagnitude(300, 10))) p.push_back(b);
  p.push_back(121);
  p.push_back(35);
  const auto f = DecodeFeedback(p);
  ASSERT_TRUE(f.has_value());
  EXPECT_EQ(f->position_counts, 2048);
  EXPECT_EQ(f->speed_raw, -10);
  EXPECT_EQ(f->load_raw, 300);
  EXPECT_NEAR(f->voltage_v, 12.1, 1e-9);
  EXPECT_EQ(f->temperature_c, 35);
  EXPECT_FALSE(DecodeFeedback({1, 2, 3}).has_value());
}
