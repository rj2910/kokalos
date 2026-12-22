// SPDX-License-Identifier: Apache-2.0
// Start-up order, sync, ramp and fault handling against the mock buses.
#include <gtest/gtest.h>

#include <thread>

#include "kokalos/hardware_core.hpp"
#include "kokalos/mock_buses.hpp"

using namespace kokalos;
using namespace std::chrono_literals;
namespace mya = kokalos::myactuator;
namespace ft = kokalos::feetech;
constexpr double kPi = 3.14159265358979323846;

namespace {

struct Rig {
  MockCanBus can0{"can0"};
  MockCanBus can1{"can1"};
  MockFeetechBus wrist{"servo_12v"};
  MockFeetechBus hand{"servo_6v"};
  std::unique_ptr<HardwareCore> core;

  explicit Rig(CoreOptions o = Options()) {
    MockMotorParams knee;
    knee.initial_position = 0.8;  // the robot is not at zero when switched on
    can0.AddMotor(1, MockMotorParams{});
    can0.AddMotor(2, knee);
    MockMotorParams elbow;
    elbow.initial_position = -0.3;
    can1.AddMotor(4, elbow);
    MockServoParams w;
    w.initial_position_counts = 2148;
    wrist.AddServo(1, w);
    hand.AddServo(7);

    std::vector<MotorConfig> motors(3);
    motors[0] = {"hip_pitch_left", "can0", 1, "x10-200", myactuator::Protocol::kV43, 0.0, {}, 50, 2};
    motors[1] = {"knee_left", "can0", 2, "x10-200", myactuator::Protocol::kV43, 0.0, {}, 50, 2};
    motors[1].position_min = 0.0;
    motors[1].position_max = 2.6;
    motors[2] = {"elbow_left", "can1", 4, "x4-36-l", myactuator::Protocol::kV43, 0.0, {}, 20, 1};
    motors[2].velocity_limit = 8.69;  // 83 rpm
    motors[2].direction = -1.0;
    std::vector<ServoConfig> servos(2);
    servos[0].name = "wrist_roll_left";
    servos[0].bus = "servo_12v";
    servos[0].id = 1;
    servos[1].name = "finger_index_mcp_left";
    servos[1].bus = "servo_6v";
    servos[1].id = 7;
    core = std::make_unique<HardwareCore>(o, motors, servos);
    core->AttachCan("can0", &can0);
    core->AttachCan("can1", &can1);
    core->AttachSerial("servo_12v", &wrist);
    core->AttachSerial("servo_6v", &hand);
  }

  static CoreOptions Options() {
    CoreOptions o;
    o.watchdog_timeout = 200ms;
    o.request_timeout = 2ms;
    o.read_budget = 0us;
    o.enable_ramp_s = 0.1;
    o.can_rate_hz = 500;
    return o;
  }

  void Cycle(double t) {
    core->Read(t);
    core->Write(t);
  }
};

bool IsShutdown(const CanFrame& f) { return f.data[0] == mya::cmd::kShutdown && f.id < 0x400; }

}  // namespace

TEST(HardwareCore, ConfigureTurnsTorqueOffFirstThenReadsPose) {
  Rig r;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err)) << err;
  EXPECT_EQ(r.core->State(), CoreState::kInactive);

  const auto log = r.can0.SentLog();
  ASSERT_FALSE(log.empty());
  EXPECT_EQ(log.front().id, mya::kMultiCommandId);  // very first frame: shutdown to all
  EXPECT_EQ(log.front().data[0], mya::cmd::kShutdown);
  for (const auto& f : log) EXPECT_LT(f.id, mya::kMitCommandBase) << "no MIT frame before activate";

  // The motors' own comms cut-off is armed.
  EXPECT_EQ(r.can0.View(1).comm_timeout_ms, 100u);
  EXPECT_EQ(r.can1.View(4).comm_timeout_ms, 100u);

  // Pose read and commands synced to it.
  EXPECT_NEAR(r.core->StateOf(1).position, 0.8, 1e-3);
  EXPECT_NEAR(r.core->StateOf(2).position, 0.3, 1e-3);  // direction -1
  EXPECT_NEAR(r.core->CommandOf(1).position, 0.8, 1e-3);
  EXPECT_NEAR(r.core->StateOf(3).position, 100 * 2 * kPi / 4096, 1e-9);
  EXPECT_FALSE(r.wrist.TorqueEnabled(1));
  EXPECT_FALSE(r.hand.TorqueEnabled(7));
}

TEST(HardwareCore, ActivateSyncsBeforeEnablingAndRampsGains) {
  Rig r;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err)) << err;
  // Someone moves the limp knee between configure and activate.
  r.can0.SetPosition(2, 1.1);
  r.can0.ClearLog();
  ASSERT_TRUE(r.core->Activate(&err)) << err;
  EXPECT_NEAR(r.core->CommandOf(1).position, 1.1, 1e-3) << "activate re-reads the pose";

  // Servo: goal written before torque on, and goal == present position.
  const auto ev = r.wrist.WriteLog();
  int goal_at = -1, torque_on_at = -1;
  for (size_t i = 0; i < ev.size(); ++i) {
    if (ev[i].address == ft::reg::kGoalPosition && goal_at < 0) {
      goal_at = static_cast<int>(i);
      EXPECT_EQ(ev[i].value, 2148);
    }
    if (ev[i].address == ft::reg::kTorqueEnable && ev[i].value == ft::torque::kOn) torque_on_at = static_cast<int>(i);
  }
  ASSERT_GE(goal_at, 0);
  ASSERT_GE(torque_on_at, 0);
  EXPECT_LT(goal_at, torque_on_at);
  EXPECT_TRUE(r.wrist.TorqueEnabled(1));

  // First MIT frame: p_des = measured pose, kp = 0 (start of the ramp).
  r.Cycle(0.0);
  const auto log = r.can0.SentLog();
  const auto first = std::find_if(log.begin(), log.end(), [](const CanFrame& f) { return f.id == 0x402; });
  ASSERT_NE(first, log.end());
  const auto c = mya::DecodeMitCommand(*first);
  EXPECT_NEAR(c->position, 1.1, 25.0 / 65535 * 2);
  EXPECT_DOUBLE_EQ(c->kp, 0.0);
  // Halfway through the ramp, then done.
  r.Cycle(0.05);
  r.Cycle(0.2);
  const auto log2 = r.can0.SentLog();
  const auto last = std::find_if(log2.rbegin(), log2.rend(), [](const CanFrame& f) { return f.id == 0x402; });
  EXPECT_NEAR(mya::DecodeMitCommand(*last)->kp, 50.0, 500.0 / 4095);
  // The knee did not jump: still at its pose.
  EXPECT_NEAR(r.can0.View(2).position, 1.1, 0.01);
}

TEST(HardwareCore, TracksACommand) {
  Rig r;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err) && r.core->Activate(&err)) << err;
  double t = 0;
  for (int k = 0; k < 2000; ++k, t += 0.001) {
    r.core->Read(t);
    r.core->CommandOf(0).position = 0.5;
    r.core->Write(t);
  }
  EXPECT_NEAR(r.core->StateOf(0).position, 0.5, 0.02);
  EXPECT_NEAR(r.can0.View(1).position, 0.5, 0.02);
  EXPECT_EQ(r.core->State(), CoreState::kActive);
}

TEST(HardwareCore, ClampsToLimitsAndVelocityLimit) {
  Rig r;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err) && r.core->Activate(&err)) << err;
  r.core->CommandOf(1).position = 5.0;   // knee max is 2.6
  r.core->CommandOf(2).velocity = 50.0;  // elbow limited to 8.69 rad/s
  r.core->Write(1.0);
  const auto log0 = r.can0.SentLog();
  const auto knee = std::find_if(log0.rbegin(), log0.rend(), [](const CanFrame& f) { return f.id == 0x402; });
  EXPECT_NEAR(mya::DecodeMitCommand(*knee)->position, 2.6, 1e-3);
  const auto log1 = r.can1.SentLog();
  const auto elbow = std::find_if(log1.rbegin(), log1.rend(), [](const CanFrame& f) { return f.id == 0x404; });
  EXPECT_NEAR(mya::DecodeMitCommand(*elbow)->velocity, -8.69, 0.03);  // direction -1
}

TEST(HardwareCore, RefusesToEnableOutsideLimits) {
  Rig r;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err)) << err;
  r.can0.SetPosition(2, 3.0);  // knee beyond 2.6
  EXPECT_FALSE(r.core->Activate(&err));
  EXPECT_NE(err.find("knee_left"), std::string::npos);
  EXPECT_EQ(r.core->State(), CoreState::kInactive);
}

TEST(HardwareCore, ConfigureFailsWhenAMotorIsMissing) {
  Rig r;
  r.can1.SetSilent(4, true);
  std::string err;
  EXPECT_FALSE(r.core->Configure(&err));
  EXPECT_NE(err.find("elbow_left"), std::string::npos);
}

TEST(HardwareCore, SilentMotorFaultsAndCutsTorque) {
  Rig r;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err) && r.core->Activate(&err)) << err;
  for (int k = 0; k < 5; ++k) r.Cycle(k * 0.001);
  ASSERT_TRUE(r.can0.View(1).enabled);
  r.can1.SetSilent(4, true);
  double t = 0.01;
  for (int k = 0; k < 20 && r.core->State() == CoreState::kActive; ++k, t += 0.001) r.Cycle(t);
  EXPECT_EQ(r.core->State(), CoreState::kFault);
  EXPECT_NE(r.core->FaultReason().find("elbow_left"), std::string::npos);
  EXPECT_FALSE(r.can0.View(1).enabled) << "a fault on one line cuts every line";
  EXPECT_FALSE(r.wrist.TorqueEnabled(1));
  EXPECT_FALSE(r.core->Write(t)) << "fault latches";
  // Deactivate + configure + activate recovers once the motor is back.
  r.can1.SetSilent(4, false);
  r.core->Deactivate();
  ASSERT_TRUE(r.core->Configure(&err) && r.core->Activate(&err)) << err;
  EXPECT_EQ(r.core->State(), CoreState::kActive);
}

TEST(HardwareCore, WatchdogCutsTorqueWhenWritesStop) {
  CoreOptions o = Rig::Options();
  o.watchdog_timeout = 30ms;
  Rig r(o);
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err) && r.core->Activate(&err)) << err;
  r.Cycle(0.0);
  ASSERT_TRUE(r.can0.View(2).enabled);
  std::this_thread::sleep_for(100ms);  // control loop "hangs"
  EXPECT_EQ(r.core->State(), CoreState::kFault);
  EXPECT_NE(r.core->FaultReason().find("watchdog"), std::string::npos);
  EXPECT_FALSE(r.can0.View(2).enabled);
  EXPECT_FALSE(r.can1.View(4).enabled);
  EXPECT_FALSE(r.wrist.TorqueEnabled(1));
  EXPECT_FALSE(r.hand.TorqueEnabled(7));
  const auto log = r.can1.SentLog();
  EXPECT_TRUE(IsShutdown(log.back()));
}

TEST(HardwareCore, DeactivateCutsTorque) {
  Rig r;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err) && r.core->Activate(&err)) << err;
  r.Cycle(0.0);
  r.core->Deactivate();
  EXPECT_EQ(r.core->State(), CoreState::kInactive);
  EXPECT_FALSE(r.can0.View(1).enabled);
  EXPECT_FALSE(r.hand.TorqueEnabled(7));
}

TEST(HardwareCore, InactiveReadKeepsPoseFresh) {
  Rig r;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err)) << err;
  r.can0.SetPosition(1, -0.4);
  r.core->Read(0.0);  // sends 0x92 polls
  r.core->Read(0.001);  // collects them
  EXPECT_NEAR(r.core->StateOf(0).position, -0.4, 1e-3);
}

TEST(HardwareCore, ServoFallbackWithoutSyncRead) {
  Rig r;
  r.wrist.sync_read_supported = false;
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err)) << err;
  EXPECT_NEAR(r.core->StateOf(3).position, 100 * 2 * kPi / 4096, 1e-9);
}

TEST(HardwareCore, BusLoadWarning) {
  CoreOptions o = Rig::Options();
  o.can_rate_hz = 1000;
  o.max_bus_load = 0.5;
  Rig r(o);
  std::string err;
  std::vector<std::string> warn;
  ASSERT_TRUE(r.core->Configure(&err, &warn)) << err;
  ASSERT_EQ(warn.size(), 1u);
  EXPECT_NE(warn[0].find("can0"), std::string::npos);
}

TEST(HardwareCore, RejectsBadConfig) {
  std::vector<MotorConfig> m(2);
  m[0] = {"a", "can0", 1, "", myactuator::Protocol::kV43, 0.0, {}, 10, 1};
  m[1] = {"b", "can0", 1, "", myactuator::Protocol::kV43, 0.0, {}, 10, 1};
  HardwareCore dup(CoreOptions{}, m, {});
  MockCanBus bus("can0");
  dup.AttachCan("can0", &bus);
  std::string err;
  EXPECT_FALSE(dup.Configure(&err));
  EXPECT_NE(err.find("twice"), std::string::npos);

  m[1].id = 2;
  m[1].kp = 2000;  // MuJoCo hip gain, beyond the MIT frame's 500
  HardwareCore gain(CoreOptions{}, m, {});
  gain.AttachCan("can0", &bus);
  EXPECT_FALSE(gain.Configure(&err));
  EXPECT_NE(err.find("kp/kd"), std::string::npos);

  HardwareCore unattached(CoreOptions{}, {m[0]}, {});
  EXPECT_FALSE(unattached.Configure(&err));
  EXPECT_NE(err.find("not attached"), std::string::npos);
}

// ---------------------------------------------------------- protocol editions

namespace {
// One motor on can0: the host's configuration vs what the simulated firmware does.
struct OneMotor {
  MockCanBus can0{"can0"};
  std::unique_ptr<HardwareCore> core;
  OneMotor(mya::Protocol host, mya::Protocol firmware, double max_torque = 0.0) {
    MockMotorParams p;
    p.protocol = firmware;
    p.ranges = mya::RangesFor(firmware, max_torque);
    can0.AddMotor(3, p);
    MotorConfig m;
    m.name = "ankle_a_left";
    m.bus = "can0";
    m.id = 3;
    m.protocol = host;
    m.max_torque = max_torque;
    m.ranges = mya::RangesFor(host, max_torque);
    m.kp = 20;
    m.kd = 1;
    core = std::make_unique<HardwareCore>(Rig::Options(), std::vector<MotorConfig>{m},
                                          std::vector<ServoConfig>{});
    core->AttachCan("can0", &can0);
  }
};
}  // namespace

TEST(HardwareCoreProtocol, V39MotorRunsWithV39Setting) {
  OneMotor r(mya::Protocol::kV39, mya::Protocol::kV39);
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err) && r.core->Activate(&err)) << err;
  double t = 0.0;
  for (int k = 0; k < 50; ++k, t += 0.002) {
    r.core->Read(t);
    r.core->Write(t);
  }
  EXPECT_EQ(r.core->State(), CoreState::kActive) << r.core->FaultReason();
}

TEST(HardwareCoreProtocol, V39FirmwareWithV43SettingFaults) {
  OneMotor r(mya::Protocol::kV43, mya::Protocol::kV39);
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err)) << err;  // configure uses 0x92, not MIT
  bool activated = r.core->Activate(&err);
  double t = 0.0;
  for (int k = 0; activated && k < 20 && r.core->State() == CoreState::kActive; ++k, t += 0.002) {
    r.core->Read(t);
    r.core->Write(t);
  }
  const std::string why = activated ? r.core->FaultReason() : err;
  EXPECT_NE(why.find("V3.9 layout"), std::string::npos) << why;
  EXPECT_FALSE(r.can0.View(3).enabled);
}

TEST(HardwareCoreProtocol, V44NeedsMaxTorque) {
  OneMotor missing(mya::Protocol::kV44, mya::Protocol::kV44, 0.0);
  std::string err;
  EXPECT_FALSE(missing.core->Configure(&err));
  EXPECT_NE(err.find("max_torque"), std::string::npos) << err;

  OneMotor set(mya::Protocol::kV44, mya::Protocol::kV44, 120.0);
  ASSERT_TRUE(set.core->Configure(&err) && set.core->Activate(&err)) << err;
  EXPECT_EQ(set.core->State(), CoreState::kActive);
}

TEST(HardwareCoreProtocol, KpAbove500RefusedEvenOnV44) {
  std::vector<MotorConfig> m(1);
  m[0].name = "hip";
  m[0].bus = "can0";
  m[0].id = 1;
  m[0].protocol = mya::Protocol::kV44;
  m[0].max_torque = 120.0;
  m[0].ranges = mya::RangesFor(mya::Protocol::kV44, 120.0);  // kp encodes up to 1000
  m[0].kp = 600;
  HardwareCore core(CoreOptions{}, m, {});
  MockCanBus bus("can0");
  core.AttachCan("can0", &bus);
  std::string err;
  EXPECT_FALSE(core.Configure(&err));
  EXPECT_NE(err.find("kp above 500"), std::string::npos) << err;
}

// ---------------------------------------------------------------- reply_age

TEST(HardwareCore, ReplyAgeShowsASilentMotorBeforeTheFault) {
  CoreOptions o = Rig::Options();
  Rig r(o);
  std::string err;
  ASSERT_TRUE(r.core->Configure(&err) && r.core->Activate(&err)) << err;
  double t = 10.0;  // controller clock: any origin
  for (int k = 0; k < 5; ++k, t += 0.002) r.Cycle(t);
  for (size_t i = 0; i < r.core->Size(); ++i) {
    EXPECT_DOUBLE_EQ(r.core->StateOf(i).reply_age, 0.0) << r.core->Name(i);
  }
  r.can1.SetSilent(4, true);  // elbow_left, index 2
  double seen_15ms = -1;
  for (int k = 0; k < 30 && r.core->State() == CoreState::kActive; ++k, t += 0.002) {
    r.Cycle(t);
    if (r.core->State() != CoreState::kActive) break;
    const double age = r.core->StateOf(2).reply_age;
    // The first cycle still reads the reply to the command sent before the cut.
    EXPECT_NEAR(age, 0.002 * k, 1e-9);
    EXPECT_DOUBLE_EQ(r.core->StateOf(0).reply_age, 0.0) << "healthy motors stay fresh";
    if (age >= 0.015 && seen_15ms < 0) seen_15ms = age;
  }
  EXPECT_GE(seen_15ms, 0.015) << "a 15 ms check sees it before kokalos faults";
  EXPECT_EQ(r.core->State(), CoreState::kFault);
}
