# kokalos interface for theseus and icarus

## Joints

- 23 MyActuator motors, motor space: the six linkage motors are `ankle_a_left`, `ankle_b_left`,
  `ankle_a_right`, `ankle_b_right`, `waist_a` and `waist_b`. theseus owns the joint↔motor mapping.
- Motors: command `position` / `velocity` / `effort` = MIT `p_des` / `v_des` / `t_ff` at the motor
  output (rad, rad/s, N·m), plus `kp` / `kd`, the MIT gains for that cycle. NaN gains mean the joint's
  configured `kp` / `kd`. Gains are clamped to kp 0…500 and kd 0…5 (the frame's range), and scaled by
  the enable ramp like the configured ones. State: position, velocity, effort.
- 20 Feetech servos: command `position`; state `position`, `velocity`, and `effort` (a load fraction, −1…1).
- Every actuator also has a state interface `reply_age`: seconds since its last good reply, as of the
  latest `read()`, on the controller's clock. kokalos repeats a silent actuator's last position,
  velocity and effort, so `reply_age` is the way to see it go quiet. It is 0 for an actuator that
  answered this cycle, and grows by one control period per missed reply until kokalos's own fault
  (`max_missed_replies`, about 20 ms at 500 Hz). theseus damps when it passes 15 ms.
- A NaN position means "hold the last valid position". NaN velocity or effort is sent as 0.

## Servo current and torque limit (Feetech STS)

For theseus's servo stall rule and 12 V current cap. `HardwareCore` only so far (theseus-bus's C shim);
the ros2_control plugin does not export them yet.

- **Present load** (register 60): already the servo's `effort`, read every cycle at no extra cost (it is
  in the 56–63 block). A fraction of max torque, −1…1; it is the drive's duty cycle ([M] 2.4).
- **Present current** (register 69, 6.5 mA a count, bit 15 = direction): `JointState::current` in A,
  signed by the joint's direction, and `current_age` in s (NaN / ∞ until first read). Off by default.
  `CoreOptions::servo_current_per_cycle[line] = k` reads it from k servos a cycle, in turn, with one
  extra SYNC READ of 2 bytes (or one READ each without SYNC READ). A missed current reply is not a fault;
  the value just ages (a servo that stops answering faults through its position read).
- **Torque limit** (register 48, SRAM, 0…1000 in 0.1 % of max torque): `SetServoTorqueLimit(i, v)`, any
  thread, clamped to 0…1000; returns the clamped value, or −1 if `i` is not a servo.
  `ServoTorqueLimit(i)` returns the last value set (−1 = never set, the servo's own). Only changed values
  are sent, one SYNC WRITE per line, by the next active `write()`, damped or not. kokalos sends every set
  limit again on activate. A servo that loses power reloads 48 from its EEPROM register 16 (default
  1000) and kokalos does not notice until the next activate. kokalos never writes EEPROM.
- **One extra at a time.** A cycle with a torque limit to send skips its current read. A limit set while
  a cycle's read is already reading current goes out one cycle later (2 ms at 500 Hz).

**Bus time per cycle** at 1 Mbit/s (10 bits a byte), counted from the bytes the core sends and receives
in `test/test_servo_current.cpp`. These are not measured on hardware, and they leave out servo return
delay (register 7; the default for these models is not published) and USB adapter latency. 500 Hz
allows 2.0 ms.

| Line | Cycle | Bytes | Time |
|---|---|---|---|
| 12 V, 8 STS3250 | today: goal SYNC WRITE + feedback SYNC READ | 160 | 1.60 ms |
| | + current, k = 2 (each servo 125 Hz) | 186 | **1.86 ms** |
| | + current, k = 1 (each servo 62.5 Hz) | 177 | 1.77 ms |
| | + current, k = 3 (187.5 Hz) | 195 | 1.95 ms |
| | + current, k = 4 (250 Hz) | 204 | 2.04 ms, over |
| | + torque limit to all 8 (no current read that cycle) | 192 | 1.92 ms |
| | current in the feedback read (56…70, 15 bytes), any cycle that has it | 216 | 2.16 ms, over |
| 6 V, 12 STS3032 | today | 232 | **2.32 ms, already over** |

Suggested setting: `servo_current_per_cycle["servo_12v"] = 2`. Current is not needed on the 6 V finger
line, and that line already doesn't fit 500 Hz (see the README findings).

## Damping

A latched state in which every motor gets kp 0, kd `damping_kd` (hardware param, default 3), t_ff 0,
and every servo holds where it was. Commands are ignored until it is released. It is not a fault:
torque stays on, and a fault still cuts torque.

- **Triggers:** `HardwareCore::DampAll(why)` (any thread), or the stop lease below.
- **Release:** `HardwareCore::Release()`, refused while the lease says stop; or deactivate + activate.
  Never by itself. On release, commands reset to the current pose and gains ramp up from zero again.
- **Stop lease** (hardware param `stop_lease_path`): theseus's 64-byte shared-memory file, written by its
  separate stop process (rj2910/theseus `src/theseus/stop.py`, version 1). Every `write()` reads it and
  damps if `allow` is 0, or if the stop process's alive time is older than `stop_lease_timeout_ms`
  (default 50). A failed or torn read (theseus's writer preempted mid-record) keeps the last good
  record, so read failures can only cause a damp through that 50 ms age check. With no good record
  since activation, it damps. Configure fails if the file is missing or isn't a
  version-1 lease. Without the parameter, kokalos ignores the lease.
- The plugin logs `kokalos: damping every motor: <reason>` once when damping starts.

## Timeouts, and the order in which they fire

| What | Default | Parameter | Effect |
|---|---|---|---|
| Silent motor or servo | 10 missed cycles in a row (20 ms at 500 Hz) | `max_missed_replies` | fault: torque off on every line, latched |
| Host watchdog: no `write()` | 50 ms | `watchdog_timeout_ms` | fault: torque off on every line, latched |
| Motor's own comms-loss cut-off (`0xB3`) | 100 ms | `motor_comm_timeout_ms` | that motor cuts its output |
| Over-speed (X4-36-L only, 8.69 rad/s) | above 1.25 × the limit | `overspeed_factor` | fault, latched |

Order decided by the owner (2026-12-22): **theseus damps first, kokalos cuts torque as the backstop.**
- **A silent motor:** theseus's stale-reading check is lowered to 15 ms, so its damping failsafe acts
  first. kokalos keeps `max_missed_replies` = 10 (about 20 ms at 500 Hz) and cuts torque on every line
  if the motor is still silent.
- **A stalled control loop:** the kokalos watchdog and theseus's motor watchdog are both 50 ms; whichever
  fires first wins.
- **A dead process or a pulled cable:** each motor cuts itself after 100 ms.

A fault latches until the hardware component is deactivated and activated again.

## Limits of the MIT frame

See [myactuator_mit_limits.md](myactuator_mit_limits.md): feed-forward torque is capped at ±24 N·m by
the frame encoding in protocol V3.9 and V4.3, and kp at 500, kd at 5. On V4.4 firmware the t_ff range
is each motor's "Max Torque" setting; per-motor joint params `protocol` (`v3.9`/`v4.3`/`v4.4`, default
`v4.3`) and `max_torque` tell kokalos which applies. theseus currently sends the
crank motors pure torque (kp 0, up to 52.5 N·m), which the frame clips to 24 N·m.

## Linkage motor limits

`position_min/max` for the six linkage motors come from theseus
(`robots/humanoid_streamlined_crank_limits.json`): ankle_a ±side −0.9725…1.1345 rad, ankle_b
−0.9780…1.1156 rad, waist_a/b −0.9358…0.9418 rad. kokalos clamps commands to them and refuses to
enable if a motor starts outside them. They are a second guard only, and their sign and zero must be
checked on the bench against the encoder before they are trusted.
