// SPDX-License-Identifier: Apache-2.0
// The real Linux bus code (OpenSerial, OpenSocketCan) against kernel devices
// that need no hardware: a pseudo-terminal pair for the servo line, and a
// virtual CAN interface (vcan0) for the motor line. A bridge thread connects
// the far end of each to the same mock actuators the other tests use, so the
// whole start-up, tracking and fault path runs through the kernel.
//
// vcan0 must exist for the CAN tests (sudo modprobe vcan; sudo ip link add dev
// vcan0 type vcan; sudo ip link set up vcan0). Without it they skip, unless
// KOKALOS_REQUIRE_VCAN is set, as CI does once it has created vcan0.
#include <gtest/gtest.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>

#include <atomic>
#include <cstdlib>
#include <thread>

#include "kokalos/buses.hpp"
#include "kokalos/hardware_core.hpp"
#include "kokalos/mock_buses.hpp"

using namespace kokalos;
using namespace std::chrono_literals;

namespace {

CoreOptions Options() {
  CoreOptions o;
  o.watchdog_timeout = 200ms;
  o.request_timeout = 20ms;
  o.read_budget = 3ms;  // real kernel round trips, not an in-process queue
  o.enable_ramp_s = 0.05;
  o.can_rate_hz = 200;
  return o;
}

// Runs the controller loop in real time, `period` apart.
void RunFor(HardwareCore* core, double seconds, double period = 0.005) {
  const auto start = std::chrono::steady_clock::now();
  double t = 0.0;
  while (t < seconds && core->State() == CoreState::kActive) {
    core->Read(t);
    core->Write(t);
    t += period;
    std::this_thread::sleep_until(start + std::chrono::duration<double>(t));
  }
}

// Frames now cross the kernel and a bridge thread, so what kokalos sent shows up
// on the mock a little later: wait for it, up to `limit`.
template <typename Pred>
bool WaitFor(Pred done, std::chrono::milliseconds limit = 200ms) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (!done()) {
    if (std::chrono::steady_clock::now() > end) return false;
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

// ----------------------------------------------------------------- serial

// Master end of a pty <-> MockFeetechBus.
class SerialBridge {
 public:
  SerialBridge(int master, MockFeetechBus* mock) : master_(master), mock_(mock), thread_([this] { Loop(); }) {}
  ~SerialBridge() {
    stop_ = true;
    thread_.join();
  }

 private:
  void Loop() {
    uint8_t buf[512];
    while (!stop_) {
      pollfd p{master_, POLLIN, 0};
      if (::poll(&p, 1, 1) > 0 && (p.revents & POLLIN)) {
        const ssize_t r = ::read(master_, buf, sizeof(buf));
        if (r > 0) mock_->Write(buf, static_cast<size_t>(r));
      }
      const size_t n = mock_->Read(buf, sizeof(buf), 0us);
      for (size_t done = 0; done < n;) {
        const ssize_t w = ::write(master_, buf + done, n - done);
        if (w > 0) done += static_cast<size_t>(w);
      }
    }
  }
  int master_;
  MockFeetechBus* mock_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

struct Pty {
  int master = -1, slave = -1;
  std::string path;
  Pty() {
    char name[256];
    if (::openpty(&master, &slave, name, nullptr, nullptr) == 0) path = name;
  }
  ~Pty() {
    if (master >= 0) ::close(master);
    if (slave >= 0) ::close(slave);  // kept open so the master never sees a hang-up
  }
};

ServoConfig Servo(const std::string& name, uint8_t id) {
  ServoConfig s;
  s.name = name;
  s.bus = "servo_12v";
  s.id = id;
  return s;
}

TEST(LinuxSerial, OpenSerialRejectsBadInput) {
  std::string err;
  EXPECT_EQ(OpenSerial("/dev/kokalos-does-not-exist", 1000000, &err), nullptr);
  EXPECT_NE(err.find("kokalos-does-not-exist"), std::string::npos) << err;
  Pty pty;
  ASSERT_FALSE(pty.path.empty());
  EXPECT_EQ(OpenSerial(pty.path, 1234, &err), nullptr);
  EXPECT_NE(err.find("baud"), std::string::npos) << err;
}

TEST(LinuxSerial, StartUpTrackingAndFaultThroughAPty) {
  Pty pty;
  ASSERT_FALSE(pty.path.empty()) << "openpty failed";
  std::string err;
  auto port = OpenSerial(pty.path, 1000000, &err);
  ASSERT_NE(port, nullptr) << err;

  MockFeetechBus servos("servo_12v");
  MockServoParams p;
  p.initial_position_counts = 2148;  // not at zero when switched on
  servos.AddServo(1, p);
  servos.AddServo(2);
  SerialBridge bridge(pty.master, &servos);

  HardwareCore core(Options(), {}, {Servo("wrist_roll_left", 1), Servo("wrist_pitch_left", 2)});
  core.AttachSerial("servo_12v", port.get());
  ASSERT_TRUE(core.Configure(&err)) << err;
  EXPECT_FALSE(servos.TorqueEnabled(1)) << "configure leaves torque off";
  const double synced = core.StateOf(0).position;
  EXPECT_NEAR(synced, 100.0 / 4096.0 * 2.0 * 3.14159265358979, 1e-3) << "pose read through the pty";

  ASSERT_TRUE(core.Activate(&err)) << err;
  EXPECT_TRUE(servos.TorqueEnabled(1));
  core.CommandOf(1).position = 0.2;
  RunFor(&core, 1.0);
  EXPECT_EQ(core.State(), CoreState::kActive) << core.FaultReason();
  EXPECT_NEAR(core.StateOf(1).position, 0.2, 0.01);
  EXPECT_LT(core.StateOf(1).reply_age, 0.02);

  servos.SetSilent(2, true);
  RunFor(&core, 1.0);
  EXPECT_EQ(core.State(), CoreState::kFault);
  EXPECT_NE(core.FaultReason().find("wrist_pitch_left"), std::string::npos) << core.FaultReason();
  EXPECT_TRUE(WaitFor([&] { return !servos.TorqueEnabled(1); })) << "the fault cuts torque through the real port";
}

// -------------------------------------------------------------------- CAN

// A second socket on vcan0 <-> MockCanBus. vcan delivers each frame to every
// other socket on the interface, so the host's commands reach this side and
// the mock's replies reach the host.
class CanBridge {
 public:
  CanBridge(CanBus* wire, MockCanBus* mock) : wire_(wire), mock_(mock), thread_([this] { Loop(); }) {}
  ~CanBridge() {
    stop_ = true;
    thread_.join();
  }

 private:
  void Loop() {
    while (!stop_) {
      CanFrame f;
      if (wire_->Receive(&f, 1ms)) mock_->Send(f);
      while (mock_->Receive(&f, 0us)) wire_->Send(f);
    }
  }
  CanBus* wire_;
  MockCanBus* mock_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

#define REQUIRE_VCAN(bus, err)                                                     \
  if (!(bus)) {                                                                    \
    if (std::getenv("KOKALOS_REQUIRE_VCAN")) FAIL() << "vcan0 required: " << err;  \
    GTEST_SKIP() << "no vcan0 (" << err << ")";                                     \
  }

TEST(LinuxCan, OpenSocketCanRejectsMissingInterface) {
  std::string err;
  EXPECT_EQ(OpenSocketCan("kokalos-nope0", &err), nullptr);
  EXPECT_NE(err.find("kokalos-nope0"), std::string::npos) << err;
}

TEST(LinuxCan, StartUpTrackingAndFaultThroughVcan) {
  std::string err;
  auto host = OpenSocketCan("vcan0", &err);
  REQUIRE_VCAN(host, err);
  auto far = OpenSocketCan("vcan0", &err);
  ASSERT_NE(far, nullptr) << err;

  MockCanBus motors("vcan0");
  MockMotorParams knee;
  knee.initial_position = 0.8;
  motors.AddMotor(1, MockMotorParams{});
  motors.AddMotor(2, knee);
  CanBridge bridge(far.get(), &motors);

  std::vector<MotorConfig> cfg(2);
  for (int i = 0; i < 2; ++i) {
    cfg[i].bus = "vcan0";
    cfg[i].id = static_cast<uint8_t>(i + 1);
    cfg[i].kp = 50;
    cfg[i].kd = 2;
  }
  cfg[0].name = "hip_pitch_left";
  cfg[1].name = "knee_left";
  HardwareCore core(Options(), cfg, {});
  core.AttachCan("vcan0", host.get());

  ASSERT_TRUE(core.Configure(&err)) << err;
  EXPECT_FALSE(motors.View(1).enabled) << "configure leaves torque off";
  EXPECT_NEAR(core.StateOf(1).position, 0.8, 1e-3) << "0x92 pose read through vcan0";

  ASSERT_TRUE(core.Activate(&err)) << err;
  core.CommandOf(0).position = 0.3;
  RunFor(&core, 1.5);
  EXPECT_EQ(core.State(), CoreState::kActive) << core.FaultReason();
  EXPECT_TRUE(motors.View(1).enabled);
  EXPECT_NEAR(core.StateOf(0).position, 0.3, 0.02);
  EXPECT_NEAR(core.StateOf(1).position, 0.8, 0.02) << "the knee holds where it started";
  EXPECT_LT(core.StateOf(0).reply_age, 0.02);

  motors.SetSilent(2, true);
  RunFor(&core, 1.0);
  EXPECT_EQ(core.State(), CoreState::kFault);
  EXPECT_NE(core.FaultReason().find("knee_left"), std::string::npos) << core.FaultReason();
  EXPECT_TRUE(WaitFor([&] { return !motors.View(1).enabled; }))
      << "the fault's 0x80 reached the other motor through vcan0";
}

}  // namespace
