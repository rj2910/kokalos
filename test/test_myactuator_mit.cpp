// SPDX-License-Identifier: Apache-2.0
// Expected bytes come from the worked examples printed in MyActuator's
// "Servo Motor Control Protocol" V4.3 (2025.05), sections 2.12.4, 2.14.4, 2.31,
// 3.2 and 5.4.
#include <gtest/gtest.h>

#include "kokalos/myactuator_mit.hpp"

using namespace kokalos;
using namespace kokalos::myactuator;

namespace {
CanFrame Frame(uint32_t id, std::array<uint8_t, 8> d) {
  CanFrame f;
  f.id = id;
  f.data = d;
  return f;
}
}  // namespace

// 5.4 Example 1, send command, ID 0x401: E6 66 82 E0 52 33 3B 55 means
// p_des = 58982 -> 10.0 rad (the document prints 9.99), v_des = 2094 ->
// 1.021 rad/s, kp = 82 -> 10.012, kd = 819 -> 1.0, t_ff = 2901 -> 10.004 N*m.
TEST(MyActuatorMit, DecodesPublishedCommandExample) {
  const auto c = DecodeMitCommand(Frame(0x401, {0xE6, 0x66, 0x82, 0xE0, 0x52, 0x33, 0x3B, 0x55}));
  ASSERT_TRUE(c.has_value());
  EXPECT_NEAR(c->position, 58982.0 / 65535.0 * 25.0 - 12.5, 1e-9);
  EXPECT_NEAR(c->velocity, 1.021, 1e-3);
  EXPECT_NEAR(c->kp, 10.012, 1e-3);
  EXPECT_NEAR(c->kd, 1.0, 1e-3);
  EXPECT_NEAR(c->torque, 10.004, 1e-3);
}

TEST(MyActuatorMit, EncodesPublishedCommandExample) {
  MitCommand c;
  c.position = 58982.0 / 65535.0 * 25.0 - 12.5;
  c.velocity = 1.021;
  c.kp = 10.012;
  c.kd = 1.0;
  c.torque = 10.004;
  const CanFrame f = EncodeMitCommand(1, c);
  EXPECT_EQ(f.id, 0x401u);
  EXPECT_EQ(f.dlc, 8);
  const std::array<uint8_t, 8> want{0xE6, 0x66, 0x82, 0xE0, 0x52, 0x33, 0x3B, 0x55};
  EXPECT_EQ(f.data, want);
}

// 5.4 reply, ID 0x501: 01 E6 65 82 EB 55 .. ..  The document's text says the
// position is 0xE666, but the byte it prints is 0x65, so position = 0xE665.
TEST(MyActuatorMit, DecodesPublishedReplyExample) {
  const auto s = DecodeMitReply(Frame(0x501, {0x01, 0xE6, 0x65, 0x82, 0xEB, 0x55, 0x00, 0x00}));
  ASSERT_TRUE(s.has_value());
  EXPECT_EQ(s->motor_id, 1);
  EXPECT_NEAR(s->position, 0xE665 / 65535.0 * 25.0 - 12.5, 1e-9);
  EXPECT_NEAR(s->velocity, 1.021, 1e-3);
  EXPECT_NEAR(s->torque, 10.004, 1e-3);
}

TEST(MyActuatorMit, ReplyRoundTrip) {
  MitState s{7, -3.2, 12.0, -5.5};
  const auto back = DecodeMitReply(EncodeMitReply(7, s));
  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(back->motor_id, 7);
  EXPECT_NEAR(back->position, -3.2, 25.0 / 65535);
  EXPECT_NEAR(back->velocity, 12.0, 90.0 / 4095);
  EXPECT_NEAR(back->torque, -5.5, 48.0 / 4095);
}

TEST(MyActuatorMit, ClampsOutOfRangeAndNaN) {
  MitCommand c;
  c.position = 100.0;
  c.velocity = -1000.0;
  c.kp = 9999.0;
  c.kd = -1.0;
  c.torque = std::numeric_limits<double>::quiet_NaN();
  const auto d = DecodeMitCommand(EncodeMitCommand(3, c));
  ASSERT_TRUE(d.has_value());
  EXPECT_DOUBLE_EQ(d->position, 12.5);
  EXPECT_DOUBLE_EQ(d->velocity, -45.0);
  EXPECT_DOUBLE_EQ(d->kp, 500.0);
  EXPECT_DOUBLE_EQ(d->kd, 0.0);
  EXPECT_DOUBLE_EQ(d->torque, -24.0);  // NaN goes to the bottom of the range, never mid-scale
}

TEST(MyActuatorMit, IdsAndRanges) {
  EXPECT_EQ(EncodeMitCommand(32, {}).id, 0x420u);
  EXPECT_FALSE(DecodeMitCommand(Frame(0x400, {})).has_value());
  EXPECT_FALSE(DecodeMitCommand(Frame(0x421, {})).has_value());
  EXPECT_FALSE(DecodeMitReply(Frame(0x401, {})).has_value());
  EXPECT_EQ(ReplyMotorId(Frame(0x241, {})), 1);
  EXPECT_EQ(ReplyMotorId(Frame(0x520, {})), 32);
  EXPECT_EQ(ReplyMotorId(Frame(0x280, {})), 0);
  EXPECT_EQ(CommandMotorId(Frame(0x142, {})), 2);
  EXPECT_EQ(CommandMotorId(Frame(0x405, {})), 5);
}

TEST(MyActuatorMit, CustomRangesScale) {
  MitRanges r;
  r.t_min = -200;
  r.t_max = 200;
  MitCommand c;
  c.torque = 150.0;
  const auto d = DecodeMitCommand(EncodeMitCommand(1, c, r), r);
  EXPECT_NEAR(d->torque, 150.0, 400.0 / 4095);
}

// 2.17 / 3.2: shutdown to one motor and to all.
TEST(MyActuatorSimple, ShutdownFrames) {
  const CanFrame one = EncodeSimple(1, cmd::kShutdown);
  EXPECT_EQ(one.id, 0x141u);
  EXPECT_EQ(one.data, (std::array<uint8_t, 8>{0x80, 0, 0, 0, 0, 0, 0, 0}));
  const CanFrame all = EncodeBroadcast(cmd::kShutdown);
  EXPECT_EQ(all.id, 0x280u);
  EXPECT_EQ(all.data[0], 0x80);
}

// 2.12.4: reply 0x241 92 00 00 00 A0 8C 00 00 -> 0x8CA0 = 36000 -> 360.00 deg.
TEST(MyActuatorSimple, MultiTurnAngleExample) {
  const auto a = DecodeMultiTurnAngleRad(Frame(0x241, {0x92, 0, 0, 0, 0xA0, 0x8C, 0, 0}));
  ASSERT_TRUE(a.has_value());
  EXPECT_NEAR(*a, 2 * 3.14159265358979323846, 1e-9);
  const auto neg = DecodeMultiTurnAngleRad(Frame(0x241, {0x92, 0, 0, 0, 0x60, 0x73, 0xFF, 0xFF}));
  EXPECT_NEAR(*neg, -2 * 3.14159265358979323846, 1e-9);  // -36000
  EXPECT_FALSE(DecodeMultiTurnAngleRad(Frame(0x241, {0x9A, 0, 0, 0, 0, 0, 0, 0})).has_value());
}

// 2.14.4: reply 0x241 9A 32 00 01 E5 01 04 00 -> 50 C, brake released,
// 48.5 V, error 0x0004 low voltage.
TEST(MyActuatorSimple, Status1Example) {
  const auto s = DecodeStatus1(Frame(0x241, {0x9A, 0x32, 0x00, 0x01, 0xE5, 0x01, 0x04, 0x00}));
  ASSERT_TRUE(s.has_value());
  EXPECT_EQ(s->motor_temperature_c, 50);
  EXPECT_TRUE(s->brake_released);
  EXPECT_NEAR(s->voltage_v, 48.5, 1e-9);
  EXPECT_EQ(s->error_flags, err::kLowVoltage);
}

// 2.31.2: timeout in DATA[4..7], little-endian.
TEST(MyActuatorSimple, CommTimeout) {
  const CanFrame f = EncodeCommTimeout(4, 0x01020304);
  EXPECT_EQ(f.id, 0x144u);
  EXPECT_EQ(f.data, (std::array<uint8_t, 8>{0xB3, 0, 0, 0, 0x04, 0x03, 0x02, 0x01}));
}

// ---------------------------------------------------------- protocol editions

TEST(MyActuatorProtocol, ParsesNames) {
  EXPECT_EQ(ParseProtocol("v3.9"), Protocol::kV39);
  EXPECT_EQ(ParseProtocol("4.3"), Protocol::kV43);
  EXPECT_EQ(ParseProtocol("V4.4"), Protocol::kV44);
  EXPECT_FALSE(ParseProtocol("v4.1").has_value());
  EXPECT_FALSE(ParseProtocol("").has_value());
  EXPECT_STREQ(ProtocolName(Protocol::kV44), "v4.4");
}

// V3.9 5.4 example reply: same values as V4.3's, without the CAN-id byte.
TEST(MyActuatorProtocol, DecodesV39PublishedReplyExample) {
  const auto s = DecodeMitReply(Frame(0x501, {0xE6, 0x65, 0x82, 0xEB, 0x55, 0x00, 0x00, 0x00}),
                                MitRanges{}, Protocol::kV39);
  ASSERT_TRUE(s.has_value());
  EXPECT_EQ(s->motor_id, 1) << "V3.9 takes the id from the frame id";
  EXPECT_NEAR(s->position, 0xE665 / 65535.0 * 25.0 - 12.5, 1e-9);
  EXPECT_NEAR(s->velocity, 1.021, 1e-3);
  EXPECT_NEAR(s->torque, 10.004, 1e-3);
}

TEST(MyActuatorProtocol, V39ReplyRoundTripAndLayoutsDiffer) {
  MitState s{5, 1.5, -2.0, 3.0};
  const CanFrame v39 = EncodeMitReply(5, s, MitRanges{}, Protocol::kV39);
  const CanFrame v43 = EncodeMitReply(5, s, MitRanges{}, Protocol::kV43);
  EXPECT_EQ(v43.data[0], 5);
  EXPECT_EQ(v39.data[0], v43.data[1]) << "V3.9 is V4.3 shifted one byte";
  const auto back = DecodeMitReply(v39, MitRanges{}, Protocol::kV39);
  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(back->motor_id, 5);
  EXPECT_NEAR(back->position, 1.5, 25.0 / 65535);
  EXPECT_NEAR(back->torque, 3.0, 48.0 / 4095);
  // Read with the wrong edition, byte 0 is not the id: the core faults on that.
  const auto wrong = DecodeMitReply(v39, MitRanges{}, Protocol::kV43);
  ASSERT_TRUE(wrong.has_value());
  EXPECT_NE(wrong->motor_id, 5);
}

TEST(MyActuatorProtocol, RangesPerEdition) {
  const MitRanges v43 = RangesFor(Protocol::kV43);
  EXPECT_EQ(v43.t_max, 24.0);
  EXPECT_EQ(v43.kp_max, 500.0);
  EXPECT_EQ(RangesFor(Protocol::kV39).t_max, 24.0);
  const MitRanges v44 = RangesFor(Protocol::kV44, 120.0);
  EXPECT_EQ(v44.t_min, -120.0);
  EXPECT_EQ(v44.t_max, 120.0);
  EXPECT_EQ(v44.p_max, 12.566);
  EXPECT_EQ(v44.kp_max, 1000.0) << "encode on 1000: a motor that uses 500 gets half, not double";
  EXPECT_EQ(v44.kd_max, 5.0);
}

// Why the edition matters: the same t_ff bits are 5x the torque if the host
// encodes for +-24 N*m and the V4.4 motor's Max Torque is 120 N*m.
TEST(MyActuatorProtocol, WrongTorqueScaleIsFiveTimesOff) {
  MitCommand c;
  c.torque = 10.0;
  const CanFrame f = EncodeMitCommand(1, c, RangesFor(Protocol::kV43));
  const auto seen = DecodeMitCommand(f, RangesFor(Protocol::kV44, 120.0));
  ASSERT_TRUE(seen.has_value());
  EXPECT_NEAR(seen->torque, 50.0, 0.1);
  const auto right = DecodeMitCommand(EncodeMitCommand(1, c, RangesFor(Protocol::kV44, 120.0)),
                                      RangesFor(Protocol::kV44, 120.0));
  EXPECT_NEAR(right->torque, 10.0, 240.0 / 4095);
}
