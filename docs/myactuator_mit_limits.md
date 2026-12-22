# MyActuator MIT-mode limits, per model

What MyActuator's own documents say about the MIT ("Motion Mode", CAN `0x400 + ID`) frame and the
current and torque limits of the five models on the streamlined humanoid. Read 2026-12-22.
**Nothing here has been measured on a motor.**

## The short version

- **The torque range depends on the motor's firmware.** In protocol V3.9 and V4.3, t_ff is fixed at
  ±24 N·m. In **V4.4** it is **± the motor's own "Max Torque" parameter**, which is set and read in
  MyActuator's host software; no CAN command for reading it was found. The same 12-bit value means a
  different torque under each version. kokalos must be configured (joint params `protocol` and, for
  V4.4, `max_torque`) to what the motor actually uses, or the motor applies the wrong torque: with Max Torque at 120 N·m, a 10 N·m command
  encoded on the ±24 scale arrives as 50 N·m.
- **V4.4 contradicts itself on kp**: the English text says 0–1000, the Chinese text and the worked
  example say 0–500. **Use kp ≤ 500 until the bench settles it.** V4.4's kd is 0–5 in both languages'
  text, but its worked example says 0–50.
- **t_ff is output-shaft torque** in V4.4: the expression divides by `KT_OUT`, the output torque constant.
- **kp and kd units are still not stated**; from the expression they act as N·m/rad and N·m·s/rad.
- **The motor's current, and so its torque, is limited by the "stall current" set in the host software**
  (V4.4 §2.19.1). The protocol gives no number; the parameter sheets give each model's peak and stall
  figures.

## Sources read

| Ref | Document | From | Pages used |
|---|---|---|---|
| **P44** | *Servo Motor Control Protocol*, driver V3, version **V4.4**, cover date 2025.09 (file "CAN BUS Motor Motion Protocol V4.4 260425.pdf") | myactuator.com, zip "(X-V4.1) Protocol and manual of V4-261103" | §4.1 printed pp. 153–154; §4.2–4.3 pp. 154–156; §4.4 pp. 156–158; §2.19.1 pp. 66–67 |
| **P43** | the same protocol, V4.3, 2025.05 | [shopify CDN](https://cdn.shopify.com/s/files/1/0673/6848/5000/files/Motor_Motion_Protocol.pdf?v=1756635504) | §5.1 p. 88; §5.2–5.4 pp. 89–91 |
| **P39** | the same protocol, V3.9 | [Teika mirror](https://teika-machine.co.jp/wp-content/uploads/2024/10/RMD-X-Motor-Motion-Protocol-V3.91.pdf) | §5.1 p. 86; §5.3 p. 87 |
| **S10** | "X10-200 Motor Parameter 260820.pdf", one page | myactuator.com, zip "RMD-X10-P20-200-E 261214" | p. 1 |
| **S8** | "X8-120 Motor Parameter 260903.pdf", one page | myactuator.com, zip "RMD-X8-P20-120 261214" | p. 1 |
| **S6** | "X6-60 Motor Parameter 260903.pdf", one page | myactuator.com, zip "RMD-X6-P20-60 261214" | p. 1 |
| **SRH** | "RH-25 product manual 260805.pdf", one page | myactuator.com, zip "RH-25 261214" | p. 1 (the 100:1 column) |
| **CAT** | "2026 Product Catalog EN-261103.pdf" | myactuator.com, zip "(X-V4.1) Protocol and manual of V4-261103" | PDF p. 3 (X4-36-L, X10-200 columns) |
| **M11** | X-series *Instruction Manual* V1.1, 2025.05 | [shopify CDN](https://cdn.shopify.com/s/files/1/0673/6848/5000/files/User_Manual_for_X_Series_Products.pdf?v=1756635394) | Table 3-3, pp. 14–15 |

**No parameter sheet for the X4-36-L.** The zip under the RMD-X4-P36-36-E-L heading on
myactuator.com's download page holds the sheet for the **X4-10-L** (RMD-X4-P12-10-E-L, 12.5:1, 11 N·m
peak), a different motor. The X4-36-L figures below come from the 2026 catalog.

The zip files' names, sizes and SHA-256 are listed at the end.

## MIT frame ranges, by protocol version

The ranges are printed once for all motors in every version; no version has a per-model table.

| Field | V3.9 (P39 §5.1 p. 86) | V4.3 (P43 §5.1 p. 88) | V4.4 (P44 §4.1 pp. 153–154) |
|---|---|---|---|
| p_des | ±12.5 rad, 16 bit | ±12.5 rad, 16 bit | ±12.566 rad, 16 bit (the §4.4 example still uses ±12.5) |
| v_des | ±45 rad/s, 12 bit | ±45 rad/s, 12 bit | ±45 rad/s, 12 bit |
| kp | 0–500, 12 bit | 0–500, 12 bit | **0–1000 (English) / 0–500 (Chinese, and the §4.4 example)**, 12 bit |
| kd | 0–5, 12 bit | 0–5, 12 bit | 0–5 in text; the §4.4 example says 0–50 |
| t_ff | ±24 N·m, 12 bit | ±24 N·m, 12 bit | **± "Motor Max Torque"** (host-software parameter), 12 bit |
| Expression | IqRef = [kp·Δp + kd·Δv + t_ff] · KT | same as V3.9 | IqRef = [kp·Δp + kd·Δv + t_ff] **/ KT_OUT** |
| Reply layout | no CAN-id byte; position at DATA[0] | CAN id in DATA[0], position at DATA[1] | CAN id in DATA[0], same as V4.3 (§4.3 pp. 155–156) |

The command byte layout (big-endian) is the same in all three, and V4.4's worked example is the same
frame as V4.3's (`E6 66 82 E0 52 33 3B 55`, decoded with kp scaled to 500).

## Per model

Torque constants are output-side, as the sheets list them. "rms" and "peak" are as each sheet labels
its currents; SRH, S8 and S6 do not say which their torque constant is per.

| Model | Rated torque / current | Peak torque / current | Stall torque / current | Kt | Source |
|---|---|---|---|---|---|
| X10-200 (RMD-X10-P20-200-E, 20:1) | 60 N·m / 12.7 A rms | **170 N·m** | 200 N·m / 56.6 A rms | 5.1 N·m/A rms (3.6 per A peak) | S10 p. 1; CAT p. 3 gives the same peak and Kt |
| RH-25 (EPS-RH-25-100-E-N-D, 100:1) | 108 N·m / 10.6 A | **157 N·m** / 14.1 A | not given | 10.1 N·m/A | SRH p. 1 (note 10.1 × 14.1 = 142, not 157) |
| X8-120 (RMD-X8-P20-120-E, 19.612:1) | 43 N·m / 17.6 A rms | **120 N·m** / 43.8 A rms | stall table: 129 N·m at 43.8 A rms for 5 s | 2.4 N·m/A | S8 p. 1; M11 p. 15 agrees |
| X6-60 (RMD-X6-P20-60-E, 19.612:1) | 20 N·m / 9.5 A rms | **60 N·m** / 29.1 A rms | stall table: 60 N·m at 28.3 A rms for 5 s | 2.1 N·m/A | S6 p. 1; M11 p. 15 agrees |
| X4-36-L (RMD-X4-P36-36-E-L, 36:1) | 10.5 N·m (current not given) | **30 N·m** (current not given) | not given | 1.8 N·m/A rms (1.3 per A peak) | CAT p. 3 only; no parameter sheet |

Corrections to earlier figures in Daedalus `actuators/catalog.json`: the X10-200's peak is 170 N·m on
the new sheet (the catalog used 200, the model name, which the sheet gives as stall torque); the
RH-25's peak is 157 N·m (the catalog used 142 = Kt × peak current); the X4-36-L's peak is 30 N·m
(the catalog used a reseller's 34).

## What this means for the gains rule (minos) and for kokalos

1. **Find out each motor's protocol version on the bench, before any torque command.** The reply layout
   tells V3.9 apart from V4.3/V4.4. V4.3 and V4.4 share a layout, so the t_ff scale can't be told from
   the reply. Read "Max Torque" in the host software for each motor and record it.
2. **Set the joint param `protocol` per motor** (`v3.9`, `v4.3` default, `v4.4`). For `v4.4`, also set
   `max_torque` to that motor's Max Torque; kokalos refuses to configure a V4.4 motor without it. A
   V3.9 motor configured as V4.3 or V4.4 is caught by its reply (byte 0 isn't its id) and faults; a
   V4.3/V4.4 mix-up can't be seen in the bytes. For V4.4, kokalos encodes kp on the 0–1000 scale, so
   a motor that really uses 500 gets half the commanded kp, not double, and refuses kp above 500.
3. **kp ≤ 500, kd ≤ 5** in the gains rule until the bench settles V4.4's contradictions.
4. **Feed-forward torque**: on V3.9/V4.3 it is capped at ±24 N·m, which is 14 % of the X10-200's peak,
   15 % of the RH-25's, 20 % of the X8-120's, 40 % of the X6-60's and 80 % of the X4-36-L's. On V4.4 the
   cap is the configured Max Torque, which may be up to the motor's peak. Which applies is decided by
   firmware; the training run should assume the ±24 N·m cap unless the motors turn out to run V4.4.
5. **Total torque** is set by the motor's current limit (stall current in the host software), not by
   the frame. The documents give no cap on the PD term.

## Downloaded files

All from myactuator.com, each zip in its own folder outside any repo, unzipped without running
anything; only the PDFs were extracted and read. None of them are in git.

| Zip, as downloaded | Bytes | SHA-256 |
|---|---|---|
| (X-V4.1) Protocol and manual of V4-261103.zip | 4 899 562 | 27abdec59b2b076c8672583586c6aa0f6855180fa437b7e656dcd6da17f6f73d |
| RMD-X10-P20-200-E 261214.zip | 6 384 378 | c247c293fa223be15d2efb00f24ae9892b63ec61532b82eb8d5890e22b134ce8 |
| RMD-X8-P20-120 261214.zip | 3 197 261 | 6c5b30fe34533aef5baa945ac6d9df6c2c224d27f9c9154e2524287e66902610 |
| RMD-X6-P20-60 261214.zip | 2 378 633 | f81a4cfc9dd982e4633fc2b64a703a74a4618ee72b039558cc1c5e59f2be14d7 |
| RMD-X4-P12-10-E-L 261214.zip (listed under X4-36-L; holds the X4-10-L) | 639 477 | b1c310e33cefe58fec403b78e387061786b02757669d845f09c03bd5c554a2b6 |
| RH-25 261214.zip | 3 538 346 | 9f85a9ca7ef9bf29679b717dd27e8be9a27cfb768181355651d82055ee4acb15 |

| PDF read | Bytes | SHA-256 |
|---|---|---|
| CAN BUS Motor Motion Protocol V4.4 260425.pdf | 1 445 944 | 2e0e73a994cf3b15209b9c592654af9724c03bc4c991c3744fab3c08dfd5eecd |
| 2026 Product Catalog EN-261103.pdf | 3 565 379 | 44765d2eccdf78b76b123ef37913d6be5f72d5e282ee1089b55133c66081e0a4 |
| X10-200 Motor Parameter 260820.pdf | 275 628 | b86a24bd120cd78205ccd8519d54d9e074facf98f5cab2b868824fa4ed17ab5b |
| X8-120 Motor Parameter 260903.pdf | 167 118 | 0be41d77be9f259ead8a8e7bb0fc0d55dd15228c38eac40f9d32f2da0737e8f9 |
| X6-60 Motor Parameter 260903.pdf | 144 839 | 421836cfee9c20996c14ba099b8b77b8f4e861acefa8b3c56a8b59615f873e1d |
| X4-10-L Motor Parameter 261103.pdf | 65 423 | ca56238dd88745d68a5310549c00d35b2f56150e1cc574450da44fcc953c26bd |
| RH-25 product manual 260805.pdf | 514 184 | 6b95837484d04c8cd1228c505f1f1e7d3be08e05a037bdc3273d1240f5127d84 |

## Bench checks that would close the gaps

1. Each motor: read the firmware or protocol version and the "Max Torque" and stall-current parameters
   in the host software.
2. One motor on a stand: send a known t_ff and measure the output torque, to confirm the scale.
3. Send kp at the 500 and 1000 encodings against a known position error, to settle V4.4's kp range.
4. Hold a load with kp only, to confirm PD torque is not capped by the t_ff range.
