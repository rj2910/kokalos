# MyActuator MIT-mode limits, per model

What MyActuator's own documents say about the MIT ("Motion Mode", CAN `0x400 + ID`) frame for the five
models on the streamlined humanoid. Read 2026-12-22. **Nothing here has been measured on a motor.**

## Sources read

| Ref | Document | Where it came from | Pages |
|---|---|---|---|
| **P43** | *Servo Motor Control Protocol*, driver V3, version V4.3, 2025.05 | [shopify CDN](https://cdn.shopify.com/s/files/1/0673/6848/5000/files/Motor_Motion_Protocol.pdf?v=1756635504), linked from the Daedalus Build page; same file at [Seeed](https://files.seeedstudio.com/products/Myactuator/CAN_BUS_Motor_Motion_Protocol_V4.3.pdf) | section 5, printed pp. 88–91 |
| **P39** | *Servo Motor Control Protocol V3.9* (file name "RMD-X-Motor-Motion-Protocol-V3.91") | [Teika mirror](https://teika-machine.co.jp/wp-content/uploads/2024/10/RMD-X-Motor-Motion-Protocol-V3.91.pdf) | section 5, printed pp. 86–88 |
| **M11** | *Instruction Manual for the Product*, X series, V1.1, 2025.05 | [shopify CDN](https://cdn.shopify.com/s/files/1/0673/6848/5000/files/User_Manual_for_X_Series_Products.pdf?v=1756635394) | Table 3-3, printed pp. 14–15 |
| **S** | Per-model spec-sheet images on myactuator.com, as recorded in Daedalus `actuators/catalog.json` (read 2026-12-13) | product pages, "Technical Parameters" tab | n/a |

**Not read**: protocol **V4.4** ("CAN BUS Motor Motion Protocol V4.4-260520.pdf"), the newest, and the
per-model "Motor Parameter" files. MyActuator publishes both only inside zip archives on
[downloads-xseries](https://www.myactuator.com/downloads-xseries) and
[downloads-rhseries](https://www.myactuator.com/downloads-rhseries). They have not been downloaded yet;
that needs the owner's OK. V4.01 and V3.8 mirrors on RobotShop refused the fetch (HTTP 403).

## The table

Every figure has a reference. "Not published" means none of the documents read gives a number.

| Model | p_des range | v_des range | kp range | kd range | t_ff range | Torque constant Kt (output) | Peak torque |
|---|---|---|---|---|---|---|---|
| X10-200 (RMD-X10-P20-200-E) | −12.5…12.5 rad (P43 p.88, P39 p.86) | −45…45 rad/s (same) | 0…500 (same) | 0…5 (same) | −24…24 N·m (same) | 5.1 N·m/A (S) | 200 N·m (model name, S) |
| RH-25 (EPS-RH-25-100-E-N-D) | same single range | same | same | same | same | 10.1 N·m/A (S) | 142 N·m (Kt × peak current, S) |
| X8-120 (RMD-X8-P20-120-E) | same | same | same | same | same | 2.4 N·m/A (M11 p.15) | 120 N·m (M11 p.14) |
| X6-60 (RMD-X6-P20-60-E) | same | same | same | same | same | 2.1 N·m/A (M11 p.15) | 60 N·m (M11 p.14) |
| X4-36-L (RMD-X4-P36-36-E-L) | same | same | same | same | same | 1.8 N·m/A rms (S); the non-L X4-P36 is 1.9 (M11 p.15) | 34 N·m reseller figure; not on MyActuator's sheet |

**Per-model MIT ranges: not published** in any document read. P43 and P39 each print **one** range set,
with no model column, no table of models, and no statement that it applies to every model or that it
changes per model.

## Is ±24 N·m per model, or scaled by a torque constant?

What the documents say:
- P43 5.1 and P39 5.1: "t_ff: −24 to 24, unit N-m", mapped linearly onto a 12-bit field.
- The function expression, in both: `IqRef = [kp*(p_des − p) + kd*(v_des − v) + t_ff] * KT_torque coefficient`,
  where "IqRef is the output current of the last given motor".

What follows from that, and what does not:
1. **t_ff is a torque in N·m, not a current, and its range is fixed by the frame encoding.** The motor turns
   torque into current with its own torque coefficient. So the ±24 N·m does **not** grow with a bigger
   motor's Kt; the per-model Kt only sets the current that 24 N·m needs.
2. **Only the t_ff field is capped at ±24 N·m.** The documents give no cap on the sum. The PD term
   kp·(p_des − p) can reach 500 × 25 = 12 500 N·m on paper. What actually limits the total is the motor's
   own current limit, which neither protocol states.
3. **Whether t_ff is output-shaft or rotor torque is not stated.** The Kt values in M11 are output-side
   (X8: rated 43 N·m / rated 17.6 A = 2.44 ≈ the listed 2.4), which suggests output torque. Not confirmed.
4. **Units of kp and kd are not stated** beyond "position deviation coefficient" and "speed deviation
   coefficient". From the expression they act as N·m/rad and N·m·s/rad.

So for the gains rule:
- Feed-forward torque per motor can't exceed ±24 N·m through the MIT frame, unless V4.4 or a per-model
  file says otherwise. That is 12 % of the X10-200's peak and 17 % of the RH-25's.
- kp ≤ 500 and kd ≤ 5 at the encoding level. The MuJoCo model's kp of 2000 (hip pitch, knee) can't be
  sent. Torque from the PD term is not capped at 24 N·m by the documents.
- Large holding or push-off torque has to come from the PD term inside the motor (position error × kp),
  not from t_ff.

## The frame layout changed between versions

P39 (V3.9) and P43 (V4.3) give the same ranges, but **different reply layouts**:
- V3.9 reply: DATA[0..1] position, DATA[2] + high nibble of DATA[3] velocity, low nibble of DATA[3] + DATA[4] torque.
- V4.3 reply: DATA[0] CAN id, then the same fields one byte later.

The command layout is the same in both. kokalos decodes the V4.3 layout. Which one a motor sends depends on
its firmware: check the reply on the bench before trusting it.

## What would close the gaps

1. Read protocol V4.4 and the five "Motor Parameter" files (zip downloads from myactuator.com, owner's OK needed).
2. On the bench, one motor on a stand: send t_ff = 30 N·m and check whether the encoding saturates at 24.
   Hold a known load with kp only and check that PD torque passes 24 N·m. Read the reply layout.
