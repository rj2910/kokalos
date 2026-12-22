// SPDX-License-Identifier: Apache-2.0
//
// Fake robot for tests and for launching the ros2_control plugin with no
// hardware. The mock motors answer the same frames as the real ones, as far as
// MyActuator's protocol document describes them; anything the document leaves
// open (see myactuator_mit.hpp) is a choice made here, not a fact about the
// real motors. The physics is a rigid inertia with viscous friction, enough to
// see a PD loop settle, not a model of the robot.
#pragma once

#include <deque>
#include <map>
#include <mutex>
#include <vector>

#include "kokalos/buses.hpp"
#include "kokalos/feetech_sts.hpp"
#include "kokalos/myactuator_mit.hpp"

namespace kokalos {

struct MockMotorParams {
  double inertia = 0.05;    // kg*m^2 at the output
  double friction = 0.5;    // N*m*s/rad
  double initial_position = 0.0;
  // Total torque limit of the simulated motor. The protocol bounds only the
  // t_ff field (+-24 N*m in V3.9/V4.3); it does not say the PD term is capped
  // by the same number, so the mock does not assume it. See docs/myactuator_mit_limits.md.
  double peak_torque = 1e9;
  // What the simulated firmware does. Set these differently from the host's
  // MotorConfig to simulate a configuration mistake.
  myactuator::Protocol protocol = myactuator::Protocol::kV43;
  myactuator::MitRanges ranges{};
};

class MockCanBus final : public CanBus {
 public:
  explicit MockCanBus(std::string name, double sim_dt = 0.001) : name_(std::move(name)), dt_(sim_dt) {}

  void AddMotor(uint8_t id, const MockMotorParams& p);
  // Stop a motor from answering (simulates a broken cable or dead driver).
  void SetSilent(uint8_t id, bool silent);
  // Push an external position (simulates someone moving a limp joint).
  void SetPosition(uint8_t id, double position);

  struct MotorView {
    double position, velocity, torque;
    bool enabled;
    uint32_t comm_timeout_ms;
    int mit_frames;
  };
  MotorView View(uint8_t id) const;
  std::vector<CanFrame> SentLog() const;  // every frame the host sent
  void ClearLog();

  bool Send(const CanFrame& frame) override;
  bool Receive(CanFrame* frame, std::chrono::microseconds timeout) override;
  std::string Name() const override { return name_; }

 private:
  struct Motor {
    MockMotorParams p;
    double pos = 0, vel = 0, tau = 0;
    bool enabled = false;
    bool silent = false;
    uint32_t comm_timeout_ms = 0;
    int mit_frames = 0;
  };
  void HandleSimple(uint8_t id, Motor& m, const CanFrame& f);
  void Reply(const CanFrame& f, const Motor& m);

  std::string name_;
  double dt_;
  mutable std::mutex mu_;
  std::map<uint8_t, Motor> motors_;
  std::deque<CanFrame> rx_;
  std::vector<CanFrame> log_;
};

struct MockServoParams {
  int initial_position_counts = 2048;
  int max_step_counts = 40;  // how far it moves toward the goal per instruction
};

class MockFeetechBus final : public SerialPort {
 public:
  explicit MockFeetechBus(std::string name) : name_(std::move(name)) {}

  void AddServo(uint8_t id, const MockServoParams& p = {});
  void SetSilent(uint8_t id, bool silent);
  int PositionCounts(uint8_t id) const;
  bool TorqueEnabled(uint8_t id) const;
  // Order in which servos saw torque-enable and goal writes, for start-up tests.
  struct Event { uint8_t id; uint8_t address; uint16_t value; };
  std::vector<Event> WriteLog() const;
  bool sync_read_supported = true;  // set false to exercise the fallback

  bool Write(const uint8_t* data, size_t n) override;
  size_t Read(uint8_t* data, size_t n, std::chrono::microseconds timeout) override;
  void DiscardInput() override;
  std::string Name() const override { return name_; }

 private:
  struct Servo {
    MockServoParams p;
    uint8_t mem[256]{};
    bool silent = false;
  };
  void Execute(const feetech::InstructionPacket& pkt);
  void WriteMem(uint8_t id, Servo& s, uint8_t addr, const uint8_t* d, size_t n);
  void Step(Servo& s);
  void Status(uint8_t id, const feetech::Bytes& params);

  std::string name_;
  mutable std::mutex mu_;
  std::map<uint8_t, Servo> servos_;
  std::vector<uint8_t> in_;
  std::deque<uint8_t> out_;
  std::vector<Event> log_;
};

}  // namespace kokalos
