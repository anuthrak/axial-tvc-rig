# Lessons learned

What we found while building, testing and tuning the rig, most useful first. If you build your own, read this
before you print anything. Numbers come from our test logs (CT = component test, IT = integration test,
ST = system test; see [design-notes.md](design-notes.md#requirements-and-tests)).

## 1. The fan's intake air was pushing the rocket over

The biggest problem of the project, and the hardest to find. With the motor on, the rocket recovered well
toward +X / +Y but struggled or failed toward −X / −Y, and the weakness grew with throttle (so 80 % was no better
than 60 %).

**Cause:** the two large servo cutouts in the lower body (part A) face −X and −Y, low on the rocket and next to the
EDF intake. The fan pulls air in sideways through them, which pushes the tail toward +X / +Y and tips the rocket
toward −X / −Y.

**What the airflow simulation shows:** we modelled the TVC bay (lower body, K-9 mount, servos, EDF) in a Fusion 360
airflow study, with the fan moving 36 CFM (about 60 % throttle). Air reaches the fan through the intake vents as
intended, but it also comes in sideways through the servo openings low on the body, right next to the motor tube's
mouth, and only on one side.

| Flow lines | Section through X (−X on the left) | Section through Y (−Y on the left) |
|---|---|---|
| ![CFD flow lines around the TVC bay](images/cfd/cfd-flow-lines.jpg) | ![CFD velocity slice through the X axis](images/cfd/cfd-xz-slice.jpg) | ![CFD velocity slice through the Y axis](images/cfd/cfd-yz-slice.jpg) |

Slice colours are capped at 5 m/s so the slow intake flow shows up. The peak speed, in the exhaust, was 35.7 m/s (a hand estimate gave ~34 m/s).

**How we proved it on the rig:** an A/B/A test on the CT-5 thrust-vector page (rocket resting on a stop, gimbal at 8°,
throttle ramped until it lifts off):

| −X cutout | Throttle to lift off | Torque needed |
|---|---|---|
| taped | 35.8 % | 153 g·mm |
| open | 49.8 % | 531 g·mm |
| taped again | 39.0 % | 219 g·mm |

About 3× the torque with the cutout open. Before that we ruled out the gains, IMU level, servo travel, pivot
friction, the exhaust path, EDF alignment, the cable and the avionics door.

**Other signs:** in a calm hover-like hold the gimbal sat at about −5° on both axes, so it only had ~3° of travel
left on the weak side.

**Workaround:** re-trim the servo centres to the calm-hold gimbal angle, so the controller starts from where the
gimbal actually needs to be. **Real fix (next print):** close the servo cutouts with covers or a ducted intake, so
the EDF only breathes through the intake vents. The −Y cutout is open from underneath, so tape on the side isn't
enough.

## 2. Measure the linkage ratio of each axis

The servo moves the gimbal through a pushrod, so 1° of servo is not 1° of gimbal. Our first CT-1 laser test
(laser on the motor tube, wall 1 m away) missed by up to **4.2°**. Measuring and storing the ratio of each axis
separately (X ≈ 7.1, Y ≈ 5.5 servo° per gimbal° at the time) brought the final error to **0.66° (X) and 1.00° (Y)**,
with backlash 0.00° / 0.64°.

- Rule of thumb: ratio ≈ gimbal lever arm / servo horn radius (≈ 42 mm / 10 mm ≈ 4). A guessed 2.5 gave half the
  travel.
- If a horn can't sit square at servo centre (ours was ~25° off), that axis is weaker on one side. Re-seat the horn
  one spline over rather than trimming in software.
- ±8° looks small (the tube end moves about 8 mm). That's normal.

## 3. A rig at the centre of mass changes the physics

Pivoting the rocket at its CG removes gravity's tipping torque, so the plant is a **double integrator** (it stays
wherever it's left), not an inverted pendulum. That makes it a fair, safe place to tune TVC, but it means:

- **Balance matters more than the controller.** We balanced it with coins: the nose cap pocket full plus one coin,
  and coins on the body level with the top of the door to cancel the ESC and EDF hanging off one side (648 g total).
- **There is a controllable limit.** One more nose coin than that and X could no longer recover: the TVC ran out of
  authority. A few mm of CG above the pivot turns it into a real inverted pendulum, which is a good demo but leaves
  little margin with a 30 mm EDF.
- The IT-3 Stability page (motor off, hand releases, fitted swings) told us where the CG was and how to fix it
  faster than trial and error.

## 4. Pivot friction hides everything

Our first pivots were screw tips in printed holes. IT-3 measured a dead band of up to **±8°** on X, and on Y the
pivot nuts were too tight to reach inside the rocket. The controller can't fix friction that large: the rocket
just sticks. Moving the pivots onto **bearings** took the measured friction to zero and the rocket's resting lean
disappeared. Use bearings from the start.

## 5. Cables are springs

The 12 V cable alone made X overshoot and pushed Y over. Anything stiff connecting the rocket to the world acts as a
spring. Fix: take the cable's weight on the rig (the cable tower, SLDP-GS-004, and the cable anchor, SLDP-GS-006)
and run only a short, slack, soft silicone pair to the rocket, at pivot height, near an outer pivot.

## 6. Tuning

- The servos are the bandwidth limit (50 Hz frames, ~30–40 ms of lag), so design for **~1–2 Hz** closed-loop.
  A 100 Hz control loop is plenty.
- Starting gains from a simple model (Kp 2.5, Kd 0.55, Ki 0.3, scaled by thrust) were close. The final gains were
  **Kp 2.5 / Kd 0.9 / Ki 0.3 at 60 % throttle**: Kd 0.7 overshot past the 30 % limit, Kd 0.6 was faster but
  overshot harder.
- Final ST-2 recovery test: **12/12 releases** back within ±2° in 0.48–1.02 s, overshoot 0–21 %.
- Use the D-term from the gyro rate, not the derivative of the filtered angle.

## 7. Power and wiring

- Never connect the Nano's 5 V pin to the servo rail: it fights USB (the ESC beeped continuously). VIN needs
  7–12 V; at 5.5 V the Nano browns out.
- One servo supply at a time. We killed a servo by leaving it powered from a battery with the Nano off.
- Calibrate the ESC's throttle range first. Before that the fan only started at 15 %; after, at ~6 %.
- If the fan blows the wrong way, swap any two of the three motor wires.
- Servo plugs come loose on a vibrating rig. Tape them.
- A 12 V 10 A supply limits the EDF: going from 60 % to 80 % throttle didn't help.

## 8. Printing

- Couplers: a printed 0.8 mm shoulder snapped along a layer line. Separate sleeves with a 2.4 mm wall and 25 mm of
  engagement held. Print the joint test piece first.
- The desk-rig collar has a print-in-place hinge. Print the small hinge test coupon first to check your printer's
  clearance.
- Keep every part under your printer's build height (ours: ≤ 200 mm parts for a 254 mm bed).

## What we'd change in a v2

1. Close the servo cutouts (covers or a ducted intake).
2. Bearings in every pivot, designed in rather than retrofitted.
3. A wiring harness with locking connectors.
4. A bigger fan and onboard power if it's ever going to hover.
