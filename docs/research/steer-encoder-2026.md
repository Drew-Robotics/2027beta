# The 2026 robot's steer encoders: span, wrap, seed, offsets

**Research for:** [Drew-Robotics/2027beta#166](https://github.com/Drew-Robotics/2027beta/issues/166)
**Date:** 2026-12-22

The 2026 chassis carries the parts this repo assumes: Mk5i modules, a Thrifty Absolute Magnetic
Encoder on each, read by a SPARK Flex. It got a week of steer-encoder debugging, and several
findings contradict what `DriveConstants` assumed at `2bf6e2f`, which is what "this repo" means below. The
span default and the minimum seed reading changed with this note; the rest is
[#228](https://github.com/Drew-Robotics/2027beta/issues/228).

## Source and trust level

- **[field]**: measured on the 2026 robot and reported in #166. Not re-measured here.
- **[measured]**: recomputed for this note from the two sweep logs below.
- **[source]**: read from a vendor page or named code.
- **[inferred]**: an explanation that fits the measurements. Nobody has tested it directly.
- **[unverified]**: assumed or not checked.

| Thing | Where |
| --- | --- |
| Sweep logs, 2026-11-21 | `FRC_20261121_085239.wpilog`, `FRC_20261121_102151.wpilog`; not in this repo |
| 2026 code | `drewbot-offseason-2026`, branch `camera`: `a760a0f`, `ea38537`, `49f14ec`, `927fc9a` |
| Live readings, 30 s drives | 2026-12-10, reported in #166 |

The logs hold 36 module sweeps: nine runs of four modules each, eight of about two
turns and one of about 1.5, at about 2.2 rad/s, all counterclockwise. "The Vortex" below is the steer motor's own encoder.

## A. What this repo has wrong or missing

### A1. One module turn is not 5 V, and the supply does not cancel

`STEER_SENSOR_SPAN` was 5 V, on the argument that the Thrifty is ratiometric and the Flex's ADC
reads to the same rail. Two numbers contradict that:

- The Flex never reports more than **5.00–5.01 V**, on any module. **[field] [measured]**
- The slope against the Vortex is **5.14–5.15 V per module turn** on all four modules, fitted
  between 0.3 V and 4.7 V. Some sweeps with an outlier in them fit lower, to 5.11 V. **[measured]**

#166 also reports a second analysis of the same sweeps, pairing each analog sample with a Vortex
angle, which gave 4.94 / 4.96 / 4.99 / 5.02 V (FL/FR/BL/BR). **[field]** The likely reason the two
disagree is that they measure different things: 5.15 V is the sensor's slope, and about 5.0 V is
the highest reading the ADC returns. **[inferred]**

**The ADC appears to fold.** Past about 5.0 V the reading starts again from 0 rather than sticking
at the top. Predicting `V - 5.0` for the last stretch of the turn misses the logged reading by
7–22 mV RMS; predicting no fold misses by 5 V. **[measured]** That the Flex's ADC is what folds is
**[inferred]**.

What follows:

- If both ends used one rail, the slope and the ceiling would match. They differ by 3%, so supply
  variation is not shown to cancel. **[inferred]**
- With a 5 V span, a seed is wrong by about 2° for each volt between the reading and the reading
  the offset was taken at: up to about 10°. **[inferred]**
- In these logs the four modules agree on the slope. That is one robot on one day, and the
  supply may differ on another, so measure the span for each module at bring-up.

The 2026 robot runs 5.167 V on all four modules. It steers well because its loop closes on the
Vortex, not because 5.167 is proven. **[field]**

### A2. Readings from 0 to about 0.10 V match two angles

For about 10–13° past the point where the reading drops to 0, it rises to 0.09–0.10 V, falls to
about 0.04 V, then climbs normally. FL against the Vortex: **[field] [measured]**

```
-8°:4.91  -5°:4.94  -3°:4.98   0°:0.00  +3°:0.04  +5°:0.07  +8°:0.09
+10°:0.09 +13°:0.04 +15°:0.08 +18°:0.12
```

The first rise is the folded top of the turn (true 5.00–5.15 V) and the fall is the sensor's own
wrap. **[inferred]** A seed taken on such a reading can be about **10°** off.

`SwerveModule` seeds anywhere in the turn. The 2026 code seeds only between 0.02 V and 4.9 V, and
0.02 V is too low to exclude this zone; #166 recommends a minimum of 0.12–0.25 V. The top of the
range reads cleanly up to the drop, so the "blind band" in the 2026 comments was not found.
**[measured]**

### A3. A single sample can be wrong by half a turn

#166 counts 7 one-sample jumps to about 2.5 V in 40 module sweeps. **[field]** This note's
recount finds 8 in 36, reading anywhere from **0.66 V to 4.39 V**, and all of them within about
4° of the sensor's own wrap. **[measured]** They look like the ADC sampling the output while it
falls from the top of the range to zero. **[inferred]**

A voltage band alone does not reject these, because 2.5 V is a good-looking reading. The stillness
gate does not either, because it reads the motor encoder. The 2026 code asks for two analog
readings in a row within 1° of each other. **[source]**

### A4. The offsets in `DriveConstants.DRIVE` are stale, and the inversions go with them

The offsets there (3.595 / 4.955 / 1.035 / 3.114 rad) were taken on the 2π/5 scale, before FL's
encoder board was moved (B1), and before the 2026-12-10 straightedge re-zero. **[field]**

The 2026 robot at `49f14ec`, on the 2π/5.167 scale, zeroed with a straightedge and the bevel
gears facing outward: **[field] [source]**

| Module | Offset (rad) | Drive inverted | Reads when straight | Volts when straight |
| --- | ---: | --- | ---: | ---: |
| FL | 3.4524 | no | 180° | 0.26 |
| FR | 1.8072 | no | 0° | 1.49 |
| BL | 4.1649 | yes | 0° | 3.42 |
| BR | 3.0752 | yes | 180° | 5.11, which the Flex reads as about 0.1 |

The volts are computed from the other columns, not read off the robot. **[inferred]**

This repo inverts FR and BR instead. In volts, only FR and BL moved between the two sets, each by
about half a turn, and only those two swap inversion, so each set is probably consistent in itself.
**[inferred]** Change an offset and its inversion together.

**Do not copy these numbers across**: they depend on the span
and on the inversion convention. Re-zero at bring-up, and record the volts at straight for each
module, because volts do not depend on the span.

### A5. Why J2 stays unsoldered

ADR 0008 used to say bridging J2 confines the output to 0–3.3 V inside a 0–5 V window. That is
wrong. [Thrifty's page](https://docs.thethriftybot.com/electrical/thrifty-absolute-encoder/latest/setup-guide--getting-set-up--using-with-3-3v)
says: **[source]**

- J2 shorts the board's 5 V rail to its 3.3 V rail, which is meant for FTC.
- The output follows the supply, so a bridged board powered at 5 V still swings 0–5 V.
- Powering a bridged board at 5 V "is not recommended".

Students bridged J2 on all four 2026 encoders, and the output still wrapped near 5 V. **[field]**
The reason to leave J2 open is possible damage to the sensor chip, not lost range. The chip is
probably an AS5600. **[unverified]** Un-bridge and check any bridged board.

The "3.3 V mode fixes it" advice on
[Chief Delphi](https://www.chiefdelphi.com/t/best-encoder-for-swerve/433894/13) is about the SPARK
MAX, which can supply 3.3 V. The Flex has no 3.3 V pin (#33). **[source]**

## B. Bring-up notes

1. **Check the encoder board's holes.** The Mk5i mount has more than one hole set. With FL's board
   in the wrong one, its error changed with angle by up to about 15°, and near 0° the Thrifty moved
   only 0.66–0.70× as far as the Vortex. After the move, all four modules stayed within ±1.5° at
   every angle. **[field]** Turn each module through a full turn and confirm `SteerAbsolute` minus
   `SteerAngle` stays within ±1.5°. A drift that grows with the reading means the span is
   wrong.
2. **Keep straight-ahead away from the wrap.** BR reads 0.09–0.10 V when straight, inside the A2
   zone. **[field]** Rotate its magnet or board about 90° and re-zero.
3. **Measured values.** **[field]**
   - Steering is 26:1: the 2026 sweep command's `TravelRatio` is 1.000 on all four modules.
   - All four count up when turned counterclockwise seen from above, so no steer inversion is
     needed. A module turned 180° on the frame does not change that.
   - Analog noise at rest is 0.05–0.1°.
   - Thrifty minus Vortex while turning is 0.45–0.68° RMS per module.
4. **Zero with a straightedge, not by eye.** An offset error of 2.3° on one module made the robot
   yaw about 2°/m, reversing with drive direction, with no rotation commanded. After the
   straightedge re-zero it was 0.4–0.7°/m. **[field]**
5. **Steer kP here is about 4× softer than the one that works.** The 2026 robot steers cleanly at
   2 duty per module radian (0.35 duty at 10° of error), with kD 1 in REV's 1 ms units. **[field]**
   REV gives kP's output as
   [duty cycle, not volts](https://docs.revrobotics.com/revlib/spark/closed-loop/units)
   **[source]**, so `REAL_GAINS`' 3.0 per module rotation is 0.48 duty per radian. That page is
   REV's 2026 documentation; the unit has not been checked on a SPARK running the 2027 library.
   **[unverified]**

## How the logs were read

`Diag/<module>/AnalogVolts` was paired with `Diag/<module>/InternalRad` from the same loop. A sweep
is any continuous travel of more than one turn. Each sweep was fitted with one slope and one phase
over readings between 0.3 V and 4.7 V. A spike is a sample more than 0.5 V from the folded model
and from both its neighbours, leaving out the 2° around the point where the reading drops to 0.
