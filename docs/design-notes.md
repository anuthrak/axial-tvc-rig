# Design notes

The engineering behind the rig: what it is, the key numbers, the axis convention, the control design and how it
was tested. For the build itself start with the [README](../README.md); for what went wrong, see
[lessons-learned.md](lessons-learned.md).

## Overview

A 632 mm 3D-printed rocket with a 30 mm electric ducted fan (EDF) in a two-axis gimbal (thrust vector control, TVC).
An Arduino Nano reads an MPU-6050 IMU and drives two MG90S servos through pushrods to keep the rocket upright.

The rocket can't fly (about 220 g of thrust against 648 g), and that's deliberate: it's held on a desk rig that
pivots at its centre of mass, so the TVC loop can be tested and tuned safely, indoors and repeatably, with the fan
running. Power comes from a 12 V supply through a tether, so there are no lithium batteries on board.

## Key numbers

- **Body:** OD 78.6 mm, bore 76.2 mm, wall 1.2 mm. Overall length 632 mm. Every printed part ≤ 200 mm tall.
- **Couplers:** separate sleeves, 2.4 mm wall × 25 mm engagement, 0.15 mm radial slip.
- **TVC:** K-9 gimbal V7 + motor tube V8. Gimbal point 57 mm above the tail, mounted by 2× M3×6 on gimbal axis X.
  Design travel ±8°.
- **Clearance window** in part A (30×12 obround at 270°, 19 mm from the tail): the inner-gimbal servo bracket swings
  outside the bore at ±8°.
- **Intake vents:** 4× 12×32 obround at 136 mm (the fan needs air from above).
- **Avionics sled:** 100 mm tall, Ø75.8, in a 104 mm bay at 229–329 mm from the tail, 4× M3×8. Half-size breadboard
  stands vertically with the IMU at the bottom.
- **Mass / CG:** 648 g with coin ballast. CG ~240 mm from the tail, lever arm to the gimbal 183 mm,
  I_cg ≈ 0.017 kg·m², ~185 °/s² of control authority at 8° and 220 g thrust.
- **Fins / grid fins** clocked at 45/135/225/315° so holes, vents and the window sit between them.

## Axes (the same everywhere)

- Body frame, as in the drawings: z = rocket axis (up), **+X = toward the 2× M3 TVC mount screws (body 0°)**,
  +Y = 90° from that.
- Drawings name the **pivot** axes: axis X = motor tube pin, axis Y = inner gimbal pin.
- Firmware and visualizer name the **servos by the direction they tilt the nozzle**: the X servo (D6) tilts it
  toward ±X and corrects a lean toward ±X, so it drives the inner gimbal (pivot axis Y). The Y servo (D7) drives
  the motor tube (pivot axis X). Calibration can swap them if they're wired the other way round.
- The IMU can be mounted any way round: calibration maps its axes to the rocket's.

## TVC assembly

- Pivots: M3×12 + nylon lock nuts as axles; drill the outer gimbal's axis-Y holes to Ø3.2; snug, then back off
  ⅛ turn.
- Pushrods: 1.2 mm Z-pushrod + linkage-stopper kit (the approach from BPS.space's Signal, which the K-9 is based on).
  Linkage stopper in the gimbal hole, free to rotate; straight rod end through the stopper; Z-bend in the servo horn.
- Linkage ratio ≈ gimbal lever arm (≈ 42 mm) / horn radius, about 4–7 servo° per gimbal°. Measure it per axis with
  the laser helper in Calibrate and store it in EEPROM.

## Control

- 100 Hz loop. Complementary filter (α 0.98), MPU digital low-pass 44 Hz, gyro ±500 °/s, D-term from the gyro rate.
- PID per axis, gains scaled by thrust (×150 g / current thrust). Gimbal clamped to ±8° and slew-limited; servo
  pulses in microseconds so fractional degrees work; linkage ratio and trims stored in EEPROM.
- Starting gains from a model (b ≈ 16 rad/s² per rad at ~150 g thrust, 1 Hz, ζ 0.7): Kp ≈ 2.5 °/°,
  Kd ≈ 0.55 °/(°/s), Ki ≈ 0.3 /s (clamped integrator). Final: **Kp 2.5 / Kd 0.9 / Ki 0.3 at 60 % throttle**.
- Safety: tilt past 40° centres the gimbal and cuts the motor; re-arms after 1 s back within 5°. The motor also stops
  0.5 s after the last line from the computer. Throttle capped at 85 % (the EDF can draw more than the 10 A supply).
- Why it works: at the CG the plant is a double integrator (neutral). The bottleneck is the servos (50 Hz frames,
  ~30–40 ms total lag), so the design target is ~1–2 Hz closed-loop bandwidth. Fan gyroscopic coupling is ~3 % of the
  control torque and can be ignored.

Details of every firmware command and test page: [firmware-and-tests.md](firmware-and-tests.md).

## Desk rig (SLDP-GS-001)

A 2-axis gimbal on the edge of a desk that holds the rocket at its CG. The rocket can tilt ±30° in any direction
(hard stops) but can't roll. One hinged collar clamps the body (no screws into the rocket) and slides, so the pivot
is set on the real CG with the rocket on the rig (usable 200–270 mm from the tail, read on a 1 mm scale). The final
build runs the pivots on bearings (the drawings show screw-tip pivots).

Around it: the **cable tower** (GS-004) carries the 12 V cable from above, the **arm support** (GS-005) stiffens the
arm, and the **cable anchor** (GS-006) clamps the power and USB cables to the arm, so only a slack loop reaches the
rocket.

## Wiring

| From | To |
|---|---|
| 12 V 10 A supply | barrel-to-XT60 adapter → inline fuse holder (kill switch, within reach) → ESC |
| ESC BEC 5.5 V (thin red) | + rail → both servos |
| ESC signal | Nano D3 |
| X servo signal | Nano D6 |
| Y servo signal | Nano D7 |
| MPU-6050 | Nano 5 V, GND, A4 (SDA), A5 (SCL) |
| Nano | USB to the computer (power + telemetry) |
| Grounds | one common rail: ESC, servos, Nano, MPU |

Never put the Nano's 5 V pin or VIN on the servo rail. Power up: Nano on USB → open the visualizer and connect →
12 V on (the ESC plays its tune) → test. Power down in reverse: stop the motor → 12 V off → disconnect → unplug USB.

## Requirements and tests

| Requirement | Test | Result |
|---|---|---|
| Gimbal error and backlash ≤ 1° | CT-1 laser gimbal | 0.66° X / 1.00° Y, backlash 0.00° / 0.64° |
| Recover from ~10° within ±2° in ≤ 2 s, overshoot ≤ 30 % | ST-2 recovery (motor on) | 12/12, 0.48–1.02 s, 0–21 % |
| 100 Hz control loop | firmware timing | 100 Hz |
| Under $100 | budget | $93.39 |

Test IDs: CT = component tests (CT-1 laser gimbal, CT-4 throttle, CT-5 thrust vector), IT = integration tests
(IT-3 rig balance), ST = system tests (ST-2 recovery). Each test page in the visualizer saves a CSV of every run;
sample runs are in [tests/](../tests).

## Future work

Rig-tested TVC → hover (thrust/weight ≥ 1.5, ~64 mm EDF on onboard power, roll control, height and drift sensing,
on a tether) → targeted translation and precision landing → outdoor hops (follow FAA recreational rules) →
landing into catch arms on the tower.
