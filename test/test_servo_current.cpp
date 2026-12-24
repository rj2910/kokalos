// SPDX-License-Identifier: Apache-2.0
// Feetech present current (register 69), present load (60) and the run-time
// torque limit (48): decoding, the mock servo's load model, the core's
// round-robin current read, and the bytes each cycle puts on the line.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "kokalos/feetech_sts.hpp"
#include "kokalos/hardware_core.hpp"
#include "kokalos/mock_buses.hpp"

using namespace kokalos;
using namespace std::chrono_literals;
namespace ft = kokalos::feetech;

namespace {

// ------------------------------------------------------------------ protocol
TEST(FeetechCurrent, DecodesSignedSixPointFiveMilliampCounts) {
  const auto plus = ft::DecodeCurrent(ft::Le16(ft::EncodeSignMagnitude(100, 15)));
  const auto minus = ft::DecodeCurrent(ft::Le16(ft::EncodeSignMagnitude(-100, 15)));
  ASSERT_TRUE(plus && minus);
  EXPECT_NEAR(*plus, 0.65, 1e-12);  // 100 x 6.5 mA
  EXPECT_NEAR(*minus, -0.65, 1e-12);
  EXPECT_FALSE(ft::DecodeCurrent({0x01}).has_value());
  EXPECT_EQ(ft::reg::kPresentCurrent, 69);
  EXPECT_EQ(ft::reg::kTorqueLimit, 48);
  EXPECT_EQ(ft::kTorqueLimitMax, 1000);
}

// ------------------------------------------------------------------ the mock servo
// Drive the mock directly with the protocol's own packets.
void Send(MockFeetechBus& bus, const ft::Bytes& pkt) { bus.Write(pkt.data(), pkt.size()); }
void Drain(MockFeetechBus& bus) {
  uint8_t b[256];
  while (bus.Read(b, sizeof(b), 0us) > 0) {}
}
void Goal(MockFeetechBus& bus, uint8_t id, int counts) {
  Send(bus, ft::Write(id, ft::reg::kGoalPosition, ft::Le16(ft::EncodeSignMagnitude(counts, 15))));
  Drain(bus);
}
void Tick(MockFeetechBus& bus, uint8_t id, int n = 1) {  // each READ steps the mock once
  for (int k = 0; k < n; ++k) {
    Send(bus, ft::Read(id, ft::kFeedbackStart, ft::kFeedbackLength));
    Drain(bus);
  }
}
void TorqueOn(MockFeetechBus& bus, uint8_t id) {
  Send(bus, ft::Write(id, ft::reg::kTorqueEnable, {ft::torque::kOn}));
  Drain(bus);
}

TEST(MockServoLoad, IdleAtGoalDrawsOnlyIdleCurrent) {
  MockFeetechBus bus("servo_12v");
  bus.AddServo(1);
  TorqueOn(bus, 1);
  Tick(bus, 1);
  EXPECT_EQ(bus.LoadRaw(1), 0);
  EXPECT_NEAR(bus.CurrentA(1), 0.05, ft::kCurrentUnitA);
  EXPECT_EQ(bus.TorqueLimit(1), 1000);  // [M]: loaded from EEPROM 16, default 1000
}

TEST(MockServoLoad, CurrentRisesWithPositionErrorAndOutsideLoad) {
  MockFeetechBus bus("servo_12v");
  MockServoParams p;
  p.max_step_counts = 10;
  bus.AddServo(1, p);
  TorqueOn(bus, 1);
  Goal(bus, 1, 2048 + 30);
  Tick(bus, 1);  // moved 10, 20 left: load 10 x 20 = 200
  EXPECT_EQ(bus.LoadRaw(1), 200);
  EXPECT_NEAR(bus.CurrentA(1), 0.05 + 0.2 * 2.0, ft::kCurrentUnitA);
  Tick(bus, 1, 5);  // at the goal
  EXPECT_EQ(bus.LoadRaw(1), 0);
  bus.SetExternalLoad(1, -300);  // something pushing back
  Tick(bus, 1);
  EXPECT_EQ(bus.LoadRaw(1), -300);
  EXPECT_NEAR(bus.CurrentA(1), -(0.05 + 0.3 * 2.0), ft::kCurrentUnitA);  // signed like the load
}

TEST(MockServoLoad, BlockedServoBuildsLoadUpToTheTorqueLimit) {
  MockFeetechBus bus("servo_12v");
  bus.AddServo(1);
  TorqueOn(bus, 1);
  bus.SetBlocked(1, true);
  Goal(bus, 1, 2048 + 500);
  Tick(bus, 1, 3);
  EXPECT_EQ(bus.PositionCounts(1), 2048);  // did not move
  EXPECT_EQ(bus.LoadRaw(1), 1000);         // 10 x 500 = 5000, capped at the limit
  EXPECT_NEAR(bus.CurrentA(1), 0.05 + 2.0, ft::kCurrentUnitA);

  Send(bus, ft::Write(1, ft::reg::kTorqueLimit, ft::Le16(250)));  // 25 %
  Drain(bus);
  Tick(bus, 1);
  EXPECT_EQ(bus.TorqueLimit(1), 250);
  EXPECT_EQ(bus.LoadRaw(1), 250);
  EXPECT_NEAR(bus.CurrentA(1), 0.05 + 0.25 * 2.0, ft::kCurrentUnitA);

  bus.SetBlocked(1, false);  // freed: it reaches the goal and the load goes away
  Tick(bus, 1, 20);
  EXPECT_EQ(bus.PositionCounts(1), 2048 + 500);
  EXPECT_EQ(bus.LoadRaw(1), 0);
}

TEST(MockServoLoad, LimpServoReportsNoLoad) {
  MockFeetechBus bus("servo_12v");
  bus.AddServo(1);
  bus.SetExternalLoad(1, 400);
  Tick(bus, 1);  // torque off
  EXPECT_EQ(bus.LoadRaw(1), 0);
  EXPECT_EQ(bus.CurrentA(1), 0.0);
}

// ------------------------------------------------------------------ the core, on the 12 V line
// Counts the bytes on the line, both ways, and keeps what was sent.
class CountingPort final : public SerialPort {
 public:
  explicit CountingPort(MockFeetechBus* bus) : bus_(bus) {}
  bool Write(const uint8_t* d, size_t n) override {
    tx += n;
    sent.insert(sent.end(), d, d + n);
    return bus_->Write(d, n);
  }
  size_t Read(uint8_t* d, size_t n, std::chrono::microseconds t) override {
    const size_t got = bus_->Read(d, n, t);
    rx += got;
    return got;
  }
  void DiscardInput() override { bus_->DiscardInput(); }
  std::string Name() const override { return bus_->Name(); }
  void Clear() {
    tx = rx = 0;
    sent.clear();
  }
  // How many instruction packets of `instruction` at register `addr` were sent.
  int Count(uint8_t instruction, uint8_t addr) const {
    int c = 0;
    for (size_t i = 0; i + 5 < sent.size(); ++i) {
      if (sent[i] == 0xFF && sent[i + 1] == 0xFF && sent[i + 4] == instruction && sent[i + 5] == addr) ++c;
    }
    return c;
  }
  // Line time at 1 Mbit/s, 10 bits a byte (8N1), with no servo return delay.
  double Seconds() const { return double(tx + rx) * 10 / 1e6; }
  size_t tx = 0, rx = 0;
  std::vector<uint8_t> sent;

 private:
  MockFeetechBus* bus_;
};

constexpr double kCycle = 0.002;  // 500 Hz

// The streamlined humanoid's 12 V line: 8 STS3250, ids 1-8 (tools/gen_ros2_control.py).
struct Line12V {
  MockFeetechBus bus{"servo_12v"};
  CountingPort port{&bus};
  std::unique_ptr<HardwareCore> core;
  double t = 0.0;

  explicit Line12V(int current_per_cycle) {
    std::vector<ServoConfig> servos(8);
    for (int k = 0; k < 8; ++k) {
      bus.AddServo(uint8_t(k + 1));
      servos[k].name = "servo" + std::to_string(k + 1);
      servos[k].bus = "servo_12v";
      servos[k].id = uint8_t(k + 1);
    }
    CoreOptions o;
    o.watchdog_timeout = 500ms;
    o.request_timeout = 2ms;
    o.read_budget = 0us;
    o.enable_ramp_s = 0.0;
    if (current_per_cycle) o.servo_current_per_cycle["servo_12v"] = current_per_cycle;
    core = std::make_unique<HardwareCore>(o, std::vector<MotorConfig>{}, servos);
    core->AttachSerial("servo_12v", &port);
    std::string err;
    EXPECT_TRUE(core->Configure(&err)) << err;
    EXPECT_TRUE(core->Activate(&err)) << err;
  }
  // One control cycle; returns its line time.
  double Cycle() {
    port.Clear();
    core->Read(t);
    core->Write(t);
    t += kCycle;
    return port.Seconds();
  }
};

TEST(ServoCurrent, OffByDefaultAndTheWireIsUnchanged) {
  Line12V l(0);
  double worst = 0;
  for (int k = 0; k < 10; ++k) worst = std::max(worst, l.Cycle());
  EXPECT_EQ(l.port.Count(ft::inst::kSyncRead, ft::reg::kPresentCurrent), 0);
  EXPECT_TRUE(std::isnan(l.core->StateOf(0).current));
  EXPECT_TRUE(std::isinf(l.core->StateOf(0).current_age));
  // Today's line: goal SYNC WRITE 32 + SYNC READ 16 + 8 replies of 14 = 160 bytes.
  EXPECT_NEAR(worst, 160 * 10 / 1e6, 1e-12);
}

TEST(ServoCurrent, RoundRobinReadsEveryServoAndFitsTheCycle) {
  Line12V l(2);
  l.bus.SetBlocked(3, true);
  for (size_t i = 0; i < 8; ++i) l.core->CommandOf(i).position = 0.2;  // move every servo
  double worst = 0;
  for (int k = 0; k < 4; ++k) {  // 2 a cycle: everyone once in 4 cycles
    worst = std::max(worst, l.Cycle());
    EXPECT_EQ(l.port.Count(ft::inst::kSyncRead, ft::reg::kPresentCurrent), 1);
  }
  for (size_t i = 0; i < 8; ++i) {
    EXPECT_FALSE(std::isnan(l.core->StateOf(i).current)) << i;
    EXPECT_LE(l.core->StateOf(i).current_age, 3 * kCycle + 1e-9) << i;
  }
  // + current SYNC READ 10 + 2 replies of 8 = 186 bytes = 1.86 ms of the 2 ms cycle.
  EXPECT_NEAR(worst, 186 * 10 / 1e6, 1e-12);
  EXPECT_LT(worst, kCycle);
  for (int k = 0; k < 40; ++k) EXPECT_LT(l.Cycle(), kCycle);
  // The blocked servo (index 2) draws stall current; the others have arrived and idle.
  EXPECT_GT(l.core->StateOf(2).current, 1.5);
  EXPECT_LT(std::abs(l.core->StateOf(0).current), 0.1);
  EXPECT_NEAR(l.core->StateOf(2).effort, 1.0, 1e-9);  // present load, read every cycle
}

TEST(ServoCurrent, CurrentAgeGrowsBetweenReads) {
  Line12V l(1);  // one a cycle: each servo every 8 cycles
  for (int k = 0; k < 8; ++k) l.Cycle();
  const double a = l.core->StateOf(0).current_age;  // read on cycle 0 of 8
  EXPECT_NEAR(a, 7 * kCycle, 1e-9);
  l.Cycle();
  EXPECT_NEAR(l.core->StateOf(0).current_age, 0.0, 1e-9);  // its turn again
}

TEST(ServoTorqueLimit, ClampsAndRefusesMotorsOrBadIndices) {
  Line12V l(0);
  EXPECT_EQ(l.core->ServoTorqueLimit(0), -1);  // never set: the servo's own
  EXPECT_EQ(l.core->SetServoTorqueLimit(0, 1200), 1000);
  EXPECT_EQ(l.core->SetServoTorqueLimit(1, -5), 0);
  EXPECT_EQ(l.core->SetServoTorqueLimit(2, 400), 400);
  EXPECT_EQ(l.core->SetServoTorqueLimit(8, 400), -1);  // no joint 8
  EXPECT_EQ(l.core->ServoTorqueLimit(0), 1000);
  EXPECT_EQ(l.core->ServoTorqueLimit(2), 400);
}

TEST(ServoTorqueLimit, SentOnceInOneSyncWriteAndCapsTheServo) {
  Line12V l(0);
  l.Cycle();
  l.core->SetServoTorqueLimit(0, 300);
  l.core->SetServoTorqueLimit(4, 600);
  const double t = l.Cycle();
  EXPECT_EQ(l.port.Count(ft::inst::kSyncWrite, ft::reg::kTorqueLimit), 1);
  EXPECT_EQ(l.bus.TorqueLimit(1), 300);
  EXPECT_EQ(l.bus.TorqueLimit(5), 600);
  EXPECT_EQ(l.bus.TorqueLimit(2), 1000);  // untouched
  EXPECT_NEAR(t, (160 + 7 + 2 * 3 + 1) * 10 / 1e6, 1e-12);
  // The same value again costs nothing.
  l.core->SetServoTorqueLimit(0, 300);
  l.Cycle();
  EXPECT_EQ(l.port.Count(ft::inst::kSyncWrite, ft::reg::kTorqueLimit), 0);
  // A blocked servo under the lower limit pushes no harder than it.
  l.bus.SetBlocked(1, true);
  l.core->CommandOf(0).position = 0.5;
  for (int k = 0; k < 3; ++k) l.Cycle();
  EXPECT_EQ(l.bus.LoadRaw(1), 300);
  EXPECT_NEAR(l.core->StateOf(0).effort, 0.3, 1e-9);
}

TEST(ServoTorqueLimit, AllEightWithCurrentOnStillFitsBecauseTheyNeverShareACycle) {
  Line12V l(2);
  l.Cycle();
  for (size_t i = 0; i < 8; ++i) l.core->SetServoTorqueLimit(i, 500);
  const double t1 = l.Cycle();  // limits pending: no current read, the limits go out
  EXPECT_EQ(l.port.Count(ft::inst::kSyncRead, ft::reg::kPresentCurrent), 0);
  EXPECT_EQ(l.port.Count(ft::inst::kSyncWrite, ft::reg::kTorqueLimit), 1);
  EXPECT_NEAR(t1, (160 + 7 + 8 * 3 + 1) * 10 / 1e6, 1e-12);  // 1.92 ms
  EXPECT_LT(t1, kCycle);
  for (uint8_t id = 1; id <= 8; ++id) EXPECT_EQ(l.bus.TorqueLimit(id), 500);
  const double t2 = l.Cycle();  // back to current
  EXPECT_EQ(l.port.Count(ft::inst::kSyncRead, ft::reg::kPresentCurrent), 1);
  EXPECT_LT(t2, kCycle);
}

TEST(ServoTorqueLimit, ASetDuringTheCurrentReadGoesOutOnTheNextCycle) {
  Line12V l(2);
  l.Cycle();
  l.port.Clear();
  l.core->Read(l.t);                      // this cycle reads current...
  l.core->SetServoTorqueLimit(0, 200);    // ...and a limit arrives from another thread
  l.core->Write(l.t);
  l.t += kCycle;
  EXPECT_EQ(l.port.Count(ft::inst::kSyncRead, ft::reg::kPresentCurrent), 1);
  EXPECT_EQ(l.port.Count(ft::inst::kSyncWrite, ft::reg::kTorqueLimit), 0);
  EXPECT_LT(l.port.Seconds(), kCycle);
  l.Cycle();
  EXPECT_EQ(l.port.Count(ft::inst::kSyncWrite, ft::reg::kTorqueLimit), 1);
  EXPECT_EQ(l.bus.TorqueLimit(1), 200);
}

TEST(ServoTorqueLimit, ReactivateSendsEveryLimitAgain) {
  Line12V l(0);
  l.core->SetServoTorqueLimit(3, 450);
  l.Cycle();
  EXPECT_EQ(l.bus.TorqueLimit(4), 450);
  // The servo browns out and reloads 48 from EEPROM; kokalos is re-activated.
  ft::Bytes full = ft::Le16(1000);
  l.bus.Write(ft::Write(4, ft::reg::kTorqueLimit, full).data(), ft::Write(4, ft::reg::kTorqueLimit, full).size());
  Drain(l.bus);
  l.core->Deactivate();
  std::string err;
  ASSERT_TRUE(l.core->Activate(&err)) << err;
  l.Cycle();
  EXPECT_EQ(l.bus.TorqueLimit(4), 450);
}

TEST(ServoTorqueLimit, NotSentWhileInactive) {
  Line12V l(0);
  l.core->Deactivate();
  l.core->SetServoTorqueLimit(0, 100);
  l.port.Clear();
  l.core->Read(l.t);
  l.core->Write(l.t);
  EXPECT_EQ(l.port.Count(ft::inst::kSyncWrite, ft::reg::kTorqueLimit), 0);
  EXPECT_EQ(l.bus.TorqueLimit(1), 1000);
}

}  // namespace
