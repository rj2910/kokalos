# kokalos interface for theseus and icarus

## Joints

- 23 MyActuator motors, motor space: the six linkage motors are `ankle_a_left`, `ankle_b_left`,
  `ankle_a_right`, `ankle_b_right`, `waist_a` and `waist_b`. theseus owns the joint↔motor mapping.
- Motors: command `position` / `velocity` / `effort` = MIT `p_des` / `v_des` / `t_ff` at the motor
  output (rad, rad/s, N·m). State: the same three. Gains kp and kd are per-joint parameters, not
  command interfaces.
- 20 Feetech servos: command `position`; state `position`, `velocity`, and `effort` (a load fraction, −1…1).
- A NaN position means "hold the last valid position". NaN velocity or effort is sent as 0.

## Timeouts, and the order in which they fire

| What | Default | Parameter | Effect |
|---|---|---|---|
| Silent motor or servo | 10 missed cycles in a row (20 ms at 500 Hz) | `max_missed_replies` | fault: torque off on every line, latched |
| Host watchdog: no `write()` | 50 ms | `watchdog_timeout_ms` | fault: torque off on every line, latched |
| Motor's own comms-loss cut-off (`0xB3`) | 100 ms | `motor_comm_timeout_ms` | that motor cuts its output |
| Over-speed (X4-36-L only, 8.69 rad/s) | above 1.25 × the limit | `overspeed_factor` | fault, latched |

With theseus's timeouts (50 ms readings and motor watchdog, 0.2 s heartbeat):
- **A silent motor:** kokalos cuts torque at about 20 ms, before theseus's 50 ms reading timeout, so
  theseus's damping failsafe will not get to act. If theseus should damp first, raise
  `max_missed_replies` above 50 ms' worth of cycles (more than 25 at 500 Hz). That trades a later cut
  for a controlled one; it is the owner's call.
- **A stalled control loop:** the kokalos watchdog and theseus's motor watchdog are both 50 ms; whichever
  fires first wins.
- **A dead process or a pulled cable:** each motor cuts itself after 100 ms.

A fault latches until the hardware component is deactivated and activated again.

## Limits of the MIT frame

See [myactuator_mit_limits.md](myactuator_mit_limits.md): feed-forward torque is capped at ±24 N·m by
the frame encoding in protocol V3.9 and V4.3, and kp at 500, kd at 5. theseus currently sends the
crank motors pure torque (kp 0, up to 52.5 N·m), which the frame clips to 24 N·m.

## Linkage motor limits

`position_min/max` for the six linkage motors come from theseus
(`robots/humanoid_streamlined_crank_limits.json`): ankle_a ±side −0.9725…1.1345 rad, ankle_b
−0.9780…1.1156 rad, waist_a/b −0.9358…0.9418 rad. kokalos clamps commands to them and refuses to
enable if a motor starts outside them. They are a second guard only, and their sign and zero must be
checked on the bench against the encoder before they are trusted.
