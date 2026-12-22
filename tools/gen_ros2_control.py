#!/usr/bin/env python3
"""Write the <ros2_control> block for the streamlined humanoid's 43 actuators.

One table here is the single place that says which motor sits on which line
with which id. It writes:
  urdf/humanoid_streamlined.ros2_control.xml   hardware block, real buses
  urdf/kokalos_mock_demo.urdf                  stub robot + the same block, use_mock=true
  config/mock_controllers.yaml                 controller_manager setup for the demo

Run from the repo root:  python3 tools/gen_ros2_control.py
CI checks that the committed files match its output.

WHAT IS FACT AND WHAT IS PROPOSAL
  Fact (Daedalus, branch claude/streamlined-strength-pages-256158, read 2026-12-21):
    - actuator names and models: sim/humanoid_streamlined meshes + the Build page
      connection plan (portal/src/data/humanoidWiring.ts);
    - position limits of the 1:1 joints: ctrlrange in humanoid_streamlined.xml;
    - X4-36-L rated 83 rpm at 24 V, run on 48 V, so limit its speed (wiring rule).
  Proposal (nothing is wired yet):
    - the line split follows the connection plan's "five motor lines" (left leg 6,
      right leg 6, waist 3, left arm 4, right arm 4, spare); the ids within a line
      are this file's choice;
    - servo line ids, zero_counts = 2048 and every direction = +1;
    - kp = 20, kd = 1: low start-up gains for a first bench test, not tuned values;
    - ankle_a/b and waist_a/b are motors of parallel mechanisms (theseus maps joint
      space). Their limits are the per-motor extremes of the linkage over the joint
      limit box, from theseus (rj2910/theseus robots/humanoid_streamlined_crank_limits.json,
      received 2026-12-22). Zero = neutral pose, sign = rsu.py's alpha. Whether that
      sign is the encoder's positive direction, and where the encoder zero is set at
      assembly, is a bench check. A second guard only: theseus's joint-limit fault
      covers the coupled pair.
"""
from __future__ import annotations

import pathlib
import xml.sax.saxutils as su

ROOT = pathlib.Path(__file__).resolve().parent.parent
X4_LIMIT = round(83 * 2 * 3.141592653589793 / 60, 3)  # 8.692 rad/s

# name, model, line, id, (min, max) or None, mock start position (rad)
MOTORS = [
    ("hip_pitch_left", "x10-200", "can0", 1, (-1.91986, 0.698132), 0.0),
    ("hip_roll_left", "rh-25", "can0", 2, (-0.349066, 0.785398), 0.0),
    ("hip_yaw_left", "x8-120", "can0", 3, (-0.785398, 0.785398), 0.0),
    ("knee_left", "x10-200", "can0", 4, (0.0, 2.61799), 0.3),
    ("ankle_a_left", "x8-120", "can0", 5, (-0.9725, 1.1345), 0.0),
    ("ankle_b_left", "x8-120", "can0", 6, (-0.9780, 1.1156), 0.0),
    ("hip_pitch_right", "x10-200", "can1", 1, (-1.91986, 0.698132), 0.0),
    ("hip_roll_right", "rh-25", "can1", 2, (-0.785398, 0.349066), 0.0),
    ("hip_yaw_right", "x8-120", "can1", 3, (-0.785398, 0.785398), 0.0),
    ("knee_right", "x10-200", "can1", 4, (0.0, 2.61799), 0.3),
    ("ankle_a_right", "x8-120", "can1", 5, (-0.9725, 1.1345), 0.0),
    ("ankle_b_right", "x8-120", "can1", 6, (-0.9780, 1.1156), 0.0),
    ("waist_yaw", "x6-60", "can2", 1, (-2.61799, 2.61799), 0.0),
    ("waist_a", "x8-120", "can2", 2, (-0.9358, 0.9418), 0.0),
    ("waist_b", "x8-120", "can2", 3, (-0.9358, 0.9418), 0.0),
    ("shoulder_pitch_left", "x6-60", "can3", 1, (-3.14159, 1.0472), 0.0),
    ("shoulder_roll_left", "x6-60", "can3", 2, (0.0, 1.5708), 0.2),
    ("shoulder_yaw_left", "x4-36-l", "can3", 3, (-1.5708, 1.5708), 0.0),
    ("elbow_left", "x4-36-l", "can3", 4, (-2.0944, 0.0), -0.4),
    ("shoulder_pitch_right", "x6-60", "can4", 1, (-3.14159, 1.0472), 0.0),
    ("shoulder_roll_right", "x6-60", "can4", 2, (-1.5708, 0.0), -0.2),
    ("shoulder_yaw_right", "x4-36-l", "can4", 3, (-1.5708, 1.5708), 0.0),
    ("elbow_right", "x4-36-l", "can4", 4, (-2.0944, 0.0), -0.4),
]

# name, model, line, id
SERVOS = [
    ("wrist_roll_left", "sts3250", "servo_12v", 1),
    ("wrist_pitch_left", "sts3250", "servo_12v", 2),
    ("wrist_yaw_left", "sts3250", "servo_12v", 3),
    ("wrist_roll_right", "sts3250", "servo_12v", 4),
    ("wrist_pitch_right", "sts3250", "servo_12v", 5),
    ("wrist_yaw_right", "sts3250", "servo_12v", 6),
    ("neck_yaw", "sts3250", "servo_12v", 7),
    ("neck_pitch", "sts3250", "servo_12v", 8),
]
for side, base in (("left", 1), ("right", 7)):
    for k, f in enumerate(["finger_index_mcp", "finger_middle_mcp", "finger_ring_mcp",
                           "finger_little_mcp", "thumb_rotation", "thumb_mcp"]):
        SERVOS.append((f"{f}_{side}", "sts3032", "servo_6v", base + k))

assert len(MOTORS) == 23 and len(SERVOS) == 20
_counts = {}
for _, model, *_ in MOTORS:
    _counts[model] = _counts.get(model, 0) + 1
assert _counts == {"x10-200": 4, "rh-25": 2, "x8-120": 8, "x6-60": 5, "x4-36-l": 4}, _counts


def param(name: str, value) -> str:
    return f'<param name="{name}">{su.escape(str(value))}</param>'


def block(mock: bool) -> str:
    hw = [
        param("use_mock", "true" if mock else "false"),
        param("can_rate_hz", 500),
        param("watchdog_timeout_ms", 50),
        param("motor_comm_timeout_ms", 100),
        param("enable_ramp_s", 1.0),
        param("max_missed_replies", 10),
        param("serial.servo_12v.device", "/dev/kokalos_servo_12v"),
        param("serial.servo_6v.device", "/dev/kokalos_servo_6v"),
    ]
    out = ['  <ros2_control name="kokalos" type="system">', "    <hardware>",
           "      <plugin>kokalos_hardware/KokalosSystem</plugin>"]
    out += [f"      {h}" for h in hw]
    out.append("    </hardware>")
    for name, model, line, mid, lim, start in MOTORS:
        out.append(f'    <joint name="{name}">')
        for ci in ("position", "velocity", "effort", "kp", "kd"):
            out.append(f'      <command_interface name="{ci}"/>')
        for si in ("position", "velocity", "effort", "reply_age"):
            out.append(f'      <state_interface name="{si}"/>')
        ps = [("type", "myactuator"), ("model", model), ("bus", line), ("id", mid), ("kp", 20), ("kd", 1.0)]
        if lim:
            ps += [("position_min", lim[0]), ("position_max", lim[1])]
        if model == "x4-36-l":
            ps.append(("velocity_limit", X4_LIMIT))
        if mock:
            ps.append(("mock_initial_position", start))
        out += [f"      {param(k, v)}" for k, v in ps]
        out.append("    </joint>")
    for name, model, line, sid in SERVOS:
        out.append(f'    <joint name="{name}">')
        out.append('      <command_interface name="position"/>')
        for si in ("position", "velocity", "effort", "reply_age"):
            out.append(f'      <state_interface name="{si}"/>')
        ps = [("type", "feetech"), ("model", model), ("bus", line), ("id", sid), ("zero_counts", 2048)]
        out += [f"      {param(k, v)}" for k, v in ps]
        out.append("    </joint>")
    out.append("  </ros2_control>")
    return "\n".join(out) + "\n"


HEADER = ("<!-- GENERATED by tools/gen_ros2_control.py: edit the table there, not this file.\n"
          "     Line split and ids are a PROPOSAL; nothing is wired. Gains are low bench start values. -->\n")


def controllers_yaml() -> str:
    joints = [m[0] for m in MOTORS] + [s[0] for s in SERVOS]
    lines = [
        "# GENERATED by tools/gen_ros2_control.py",
        "# 500 Hz, not 1 kHz: six MIT motors on one 1 Mbit/s line need 1.33-1.62 ms per",
        "# cycle (see include/kokalos/bus_load.hpp and test/test_bus_load.cpp).",
        "controller_manager:",
        "  ros__parameters:",
        "    update_rate: 500",
        "    joint_state_broadcaster:",
        "      type: joint_state_broadcaster/JointStateBroadcaster",
        "    position_controller:",
        "      type: forward_command_controller/ForwardCommandController",
        "",
        "position_controller:",
        "  ros__parameters:",
        "    interface_name: position",
        "    joints:",
    ]
    lines += [f"      - {j}" for j in joints]
    return "\n".join(lines) + "\n"


def stub_joints() -> str:
    """One link + revolute joint per actuator. ros2_control (Jazzy 4.50) rejects
    <ros2_control> joints that are missing from the URDF, so the demo needs them."""
    out = []
    rows = [(m[0], m[4]) for m in MOTORS] + [(s[0], None) for s in SERVOS]
    for name, lim in rows:
        lo, hi = lim if lim else (-3.14159, 3.14159)
        out.append(f'  <link name="{name}_link"/>')
        out.append(f'  <joint name="{name}" type="revolute">')
        out.append(f'    <parent link="base_link"/><child link="{name}_link"/><axis xyz="0 0 1"/>')
        out.append(f'    <limit lower="{lo}" upper="{hi}" effort="200" velocity="20"/>')
        out.append("  </joint>")
    return "\n".join(out) + "\n"


def main() -> None:
    (ROOT / "urdf/humanoid_streamlined.ros2_control.xml").write_text(HEADER + block(mock=False))
    demo = ('<?xml version="1.0"?>\n' + HEADER +
            '<robot name="kokalos_mock_demo">\n'
            '  <!-- Stub robot: every actuator is a revolute joint on base_link, in motor\n'
            '       space (ankle_a/b, waist_a/b). icarus owns the real URDF. -->\n'
            '  <link name="base_link"/>\n' + stub_joints() + block(mock=True) + "</robot>\n")
    (ROOT / "urdf/kokalos_mock_demo.urdf").write_text(demo)
    (ROOT / "config/mock_controllers.yaml").write_text(controllers_yaml())


if __name__ == "__main__":
    main()
