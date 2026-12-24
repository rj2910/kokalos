# kokalos: motor-bus drivers and the ros2_control hardware plugin

> [!WARNING]
> **Nothing here has touched a real motor.** The streamlined humanoid is designed and checked in
> simulation only; none of its motors, servos, CAN adapters or servo boards has been bought or built.
> Every test in this repo runs against software: packet encoders checked against the vendors' printed
> examples, and a mock bus that answers like the motors are *documented* to answer. The first power-up
> must be one motor on the bench, on a stand, with the emergency stop in reach. Do not use this to make
> safety decisions about a real robot.

Part of the Daedalus repo family. Map and study notes: [ariadne](https://github.com/rj2910/ariadne) ·
Robot design: [Daedalus](https://github.com/rj2910/Daedalus) · Layer 1, motor bus.

> Think of it as King Kokalos, who sheltered Daedalus and relayed every message from his palace.
> He carries signals to and from every muscle.

## What it does

| | |
|---|---|
| **MyActuator CAN** | MIT frames (`0x400 + id`, p/v/kp/kd/t_ff in one frame, the PD loop runs in the motor), plus shutdown `0x80`, multi-turn angle `0x92`, status `0x9A` and the motors' own comms-loss cut-off `0xB3`. 23 motors: 4 X10-200, 2 RH-25, 8 X8-120, 5 X6-60, 4 X4-36-L. 1 Mbit/s, Linux SocketCAN (`gs_usb` adapters show up as `can0..can5`). |
| **Feetech serial bus** | STS protocol: PING / READ / WRITE / SYNC WRITE / SYNC READ, checksum, sign-magnitude fields. Two lines that must stay separate: 8 STS3250 at 12 V (wrists, neck) and 12 STS3032 at 6 V (fingers). Present current (register 69, read from a few servos a cycle, in turn) and a run-time torque limit (register 48), off unless asked for. |
| **ros2_control plugin** | `kokalos_hardware/KokalosSystem`, a `SystemInterface`. Torque off at start, sync to the measured pose, then enable with a gain ramp. Per-cycle `kp`/`kd` command interfaces, a latched damp-all, and an optional external stop lease ([docs/interface.md](docs/interface.md)). |
| **Watchdog** | Two layers. A host thread cuts torque on every line if `write()` stops for 50 ms. The motors' `0xB3` timeout (100 ms) cuts them if the host dies or a cable is pulled. A silent motor or servo, or an X4-36-L over speed, also cuts torque. Faults latch until deactivate. |
| **Mock bus** | Simulated motors and servos behind the same interfaces, so the plugin launches with no hardware: `use_mock=true`. |

### Start-up order

```
configure  1 torque off: 0x80 to all (broadcast 0x280) and each motor; servos torque_enable = 0
           2 arm each motor's 0xB3 comms timeout
           3 read every position: 0x92 per motor, SYNC READ (or READ) per servo line
           4 every command := measured position
activate   5 read the pose again; refuse if any joint is outside its limits
           6 servos: goal := present position, THEN torque on
           7 motors: MIT frames at the measured pose, kp and kd ramped 0 -> set value over 1 s
           8 arm the host watchdog
deactivate torque off everywhere
```

## Build and test

Plain CMake (any OS, no ROS; GoogleTest is fetched if not installed):

```bash
cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure
```

On Linux this also builds `kokalos_linux_bus_tests`. They run the real SocketCAN and serial code through
the kernel, with no hardware: a pseudo-terminal stands in for the servo line, and a virtual CAN interface
for a motor line. The CAN test needs `vcan0` and skips without it; CI creates it and requires the test:

```bash
sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
```

As a ROS 2 Jazzy package (adds the plugin, its tests and a launch smoke test). This is what CI runs:

```bash
docker run --rm -v "$PWD":/ws/src/kokalos:ro ros:jazzy-ros-base /ws/src/kokalos/tools/ci_colcon.sh
```

Launch against the fake robot, in a sourced workspace:

```bash
ros2 launch kokalos mock_bringup.launch.py
```

The motor and servo table (which line, which id, limits, start gains) lives in one place,
`tools/gen_ros2_control.py`. It writes `urdf/humanoid_streamlined.ros2_control.xml` (for icarus to
include), the mock demo URDF and `config/mock_controllers.yaml`. CI fails if they are out of date.

## Sources

Every byte layout cites its source in the code.

- **MyActuator**, *Servo Motor Control Protocol*, driver V3, version V4.3, 2025.05,
  [PDF](https://cdn.shopify.com/s/files/1/0673/6848/5000/files/Motor_Motion_Protocol.pdf?v=1756635504).
  Section 5 gives the MIT frame and a worked example; `test/test_myactuator_mit.cpp` checks the
  encoder against that example byte for byte.
- **Feetech**: the FEETECH wiki's [FT-SCS protocol](https://ftservo.github.io/ftservo-wiki/en/reference/protocol/ft-scs/)
  and [STS memory table](https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/), and Feetech's
  official SDK [FTServo_Linux](https://github.com/ftservo/FTServo_Linux) (`SMS_STS.h/.cpp`) for the sign bits.
- The Daedalus Build page connection plan (`portal/src/data/humanoidWiring.ts`) and parts list
  (`portal/src/data/humanoidParts.ts`), and `actuators/catalog.json`.

## What the documents do not say (bench items)

These are written in the code where they matter. None of them is filled in by guesswork.

1. **The MIT ranges are printed once for all motors, and depend on the protocol edition** (per-model
   table and sources: [docs/myactuator_mit_limits.md](docs/myactuator_mit_limits.md)). V3.9 and V4.3:
   p ±12.5 rad, v ±45 rad/s, kp 0–500, kd 0–5, t_ff ±24 N·m. **V4.4 scales t_ff to each motor's own
   "Max Torque" setting** and gives kp as 0–1000 in English, 0–500 in Chinese. kokalos takes the
   edition per motor (joint param `protocol`: `v3.9`, `v4.3` default, or `v4.4`) and, for V4.4, the
   motor's `max_torque`; it refuses to start a V4.4 motor without it, and refuses kp above 500 on
   any edition. The MuJoCo model's kp of 2000 on hip pitch and knee can't be sent.
2. **The MIT reply layout changed between protocol V3.9 and V4.3**: V4.3 and V4.4 put the CAN id in
   byte 0, V3.9 does not. kokalos decodes the layout of the configured `protocol`, and faults with a
   message naming the V3.9 layout if a reply's byte 0 isn't the motor's id.
   The MIT reply id `0x500 + id` appears only in the worked example, not in the message-format section.
   The reply fields carry the command's names (`p_des`…); they are read as measured values.
3. No command to enter or leave motion mode is documented. The driver assumes a `0x400 + id` frame is
   accepted directly and that `0x80` ends it.
4. Whether `0x92` answers while a motor is shut down. Start-up depends on it.
5. Feetech: the STS3250 and STS3032 data sheets could not be read as text, so the STS table is not
   confirmed per model. Address 44–45 is "goal time" in the SDK and "PWM speed" in the wiki, so the
   driver never writes it. The speed unit is 0.732 rpm in the table but "steps/s" in one example.
   SYNC READ is in the protocol but not in the SDK; the driver falls back to one READ per servo.
6. Servo return-delay defaults are not published, so the serial timing below leaves them out.

## Findings for the rest of the family

- **1 kHz does not fit on a six-motor line.** One MIT command plus its reply is 222–270 µs at
  1 Mbit/s, so a leg line (6 motors) needs 1.33–1.62 ms per cycle: about 620–750 Hz at 100 % load.
  At 500 Hz it uses 67–81 %. The mock launch runs `controller_manager` at 500 Hz. 1 kHz would need about
  3 motors per line, or 8 lines. The plugin warns at configure time when a line is over 75 %.
- **The servo lines don't fit 1 kHz either.** A goal write plus a feedback read for the 8 wrist and neck
  servos is about 1.6 ms at 1 Mbit/s, before return delays. Reading present current from 2 of them a
  cycle makes it 1.86 ms (docs/interface.md).
- **The 6 V finger line doesn't fit 500 Hz.** Its 12 STS3032 need 2.32 ms per cycle at 1 Mbit/s for a goal
  write and a feedback read. Options: split it into two lines, read it every other cycle, or run it at a
  lower rate than the motors.
- **Gains:** the MuJoCo kp values (up to 2000 N·m/rad) are outside the published MIT kp range (500).
  The sim2real contract (minos) needs to settle this.
- **Two servo lines, one servo board:** the parts list has one FE-URT-2, but the 12 V and 6 V servos must not
  share power. Either a second board, or one that keeps the two supplies apart, is still open.
- **Motor-space joints must exist in the URDF.** ros2_control on Jazzy (4.50) rejects a
  `<ros2_control>` joint that is not also a URDF `<joint>`. Decided 2026-12-22: **theseus owns the
  ankle and waist joint-to-motor mapping**, so kokalos stays in motor space (`ankle_a/b_*`,
  `waist_a/b`). The real-hardware `<ros2_control>` block in icarus has to use those names, and the
  URDF has to contain them. The mock demo URDF adds a stub joint per actuator for this reason.
- The X4-36-L velocity limit is 83 rpm (8.69 rad/s, the rated speed at 24 V). The driver clamps
  commands to it and faults above 1.25 × that.

## Layout

```
include/kokalos/   myactuator_mit.hpp  feetech_sts.hpp  buses.hpp  mock_buses.hpp
                   watchdog.hpp  bus_load.hpp  hardware_core.hpp
src/               the same, implemented (SocketCAN and serial are Linux only; mocks build anywhere)
ros2/              kokalos_system.{hpp,cpp}: the ros2_control plugin
test/              GoogleTest: packets, bus timing, watchdog, start-up/fault logic, plugin lifecycle
tools/             gen_ros2_control.py, ci_colcon.sh
urdf/ config/ launch/   generated ros2_control block, mock demo, controllers, launch file
```

Learns from the K1 stack's `hermes` (DynamixelSDK) and `iris` (`dynamixel_hardware_interface`).
The lifecycle split (torque off in configure, enable in activate) and the "sync before enable" rule
follow the same pattern.

## Licence

Apache-2.0. See `LICENSE`.
