# Axial TVC Rig

An open-source thrust vector control (TVC) model rocket: 3D-printed, it steers itself upright by tilting its fan's
thrust, on a desk rig you can push it around on.

[![Design sheet: exploded view of the rocket](docs/images/design-sheet.jpg)](docs/drawings/SLDP-GA-005_rocket_exploded.pdf)

![The rig in CAD and as built](docs/images/cad-and-prototype.jpg)

*From the design sheet ([PDF](docs/drawings/SLDP-GA-005_rocket_exploded.pdf)) to CAD (left) to the built prototype (right).*

A 632 mm rocket with a 30 mm electric ducted fan (EDF) in a two-axis gimbal. An Arduino Nano reads an MPU-6050 IMU
and runs a PID loop 100 times a second, tilting the fan with two servos to keep the rocket upright: the same thrust
vector control (TVC) idea real rockets use to land. The rig holds the rocket at its centre of mass, so you can tune
the controller safely indoors, with the fan running and no launch site. A browser app shows the rocket live and
runs every test.

Built by **Axial Dynamics** for NYU Tandon's EG1004 Semester-Long Design Project (Fall 2026). Total cost
**$93.39** in parts. The project is complete; this repo is the reference build.

**Live visualizer:** https://axial-tvc-rig.vercel.app (runs in demo mode without hardware)

## Results

| Test | Requirement | Result |
|---|---|---|
| CT-1 laser gimbal accuracy | error and backlash ≤ 1° | max error 0.66° X / 1.00° Y, backlash 0.00° / 0.64°: **pass** |
| ST-2 recovery, motor on | back within ±2° in ≤ 2 s, overshoot ≤ 30 % | 12/12 releases, 0.48–1.02 s, overshoot 0–21 %: **pass** |
| Budget | ≤ $100 | $93.39 |

The CT-1 first run missed by 4.2°; measuring each axis's linkage ratio got it under 1°. The hardest bug was intake
air pulling the rocket over: see [lessons learned](docs/lessons-learned.md).

## How it works

```
MPU-6050 ──► Arduino Nano ──► 2× MG90S servos ──► pushrods ──► K-9 gimbal tilts the EDF
 (IMU)       filter + PID         (±8°)                                    │
   ▲          100 Hz                                                       ▼
   └──────────────────────── the rocket leans back upright ◄──── thrust pushes the tail
```

- **Sensing:** a complementary filter fuses gyro and accelerometer into tilt.
- **Control:** one PID per axis, gains scaled by thrust, gimbal limited to ±8°. Final gains Kp 2.5 / Kd 0.9 /
  Ki 0.3 at 60 % throttle.
- **Power:** a 12 V supply on a tether runs the EDF through a 20 A ESC, whose 5 V BEC powers the servos. No
  batteries on board.
- **Safety:** an inline kill switch, an 85 % throttle cap, and the firmware cuts the motor past 40° of tilt or 0.5 s
  after losing the computer link.
- **Rig:** a two-axis gimbal clamped to the body at its CG, ±30° hard stops, no roll. A cable tower takes the
  supply cable's weight so it doesn't pull on the rocket.

More detail in the [design notes](docs/design-notes.md).

![Visualizer, Bench view](docs/images/visualizer-bench.jpg)

## Drawings

ANSI B engineering drawings for every part of the rocket and the rig (third-angle projection, mm). Click a sheet to
open the full PDF; first sheets shown. House standard: [docs/drawing-standard.md](docs/drawing-standard.md).

<table>
<tr><td width="50%" valign="top"><a href="releases/batch-004_2026-12-07/SLDP-GA-004_rocket-ga/SLDP-GA-004_rocket_ga.pdf"><img src="docs/images/drawings/SLDP-GA-004_rocket_ga.jpg" alt="SLDP-GA-004 Rocket general assembly, sheet 1" width="400"></a><br><b>SLDP-GA-004 Rocket general assembly</b> · 4 sheets · <a href="releases/batch-004_2026-12-07/SLDP-GA-004_rocket-ga/SLDP-GA-004_rocket_ga.pdf">PDF</a></td><td width="50%" valign="top"><a href="releases/batch-004_2026-12-07/SLDP-ST-008_rocket-body/SLDP-ST-008_rocket_body.pdf"><img src="docs/images/drawings/SLDP-ST-008_rocket_body.jpg" alt="SLDP-ST-008 Rocket body, sheet 1" width="400"></a><br><b>SLDP-ST-008 Rocket body</b> · 6 sheets · <a href="releases/batch-004_2026-12-07/SLDP-ST-008_rocket-body/SLDP-ST-008_rocket_body.pdf">PDF</a></td></tr>
<tr><td width="50%" valign="top"><a href="releases/batch-004_2026-12-07/SLDP-TVC-002_tvc-mount/SLDP-TVC-002_tvc-mount-ga.pdf"><img src="docs/images/drawings/SLDP-TVC-002_tvc-mount-ga.jpg" alt="SLDP-TVC-002 TVC mount assembly, sheet 1" width="400"></a><br><b>SLDP-TVC-002 TVC mount assembly</b> · 3 sheets · <a href="releases/batch-004_2026-12-07/SLDP-TVC-002_tvc-mount/SLDP-TVC-002_tvc-mount-ga.pdf">PDF</a></td><td width="50%" valign="top"><a href="releases/batch-004_2026-12-07/SLDP-AV-001_avionic-sled/SLDP-AV-001_avionics_sled.pdf"><img src="docs/images/drawings/SLDP-AV-001_avionics_sled.jpg" alt="SLDP-AV-001 Avionics sled, sheet 1" width="400"></a><br><b>SLDP-AV-001 Avionics sled</b> · 1 sheet · <a href="releases/batch-004_2026-12-07/SLDP-AV-001_avionic-sled/SLDP-AV-001_avionics_sled.pdf">PDF</a></td></tr>
<tr><td width="50%" valign="top"><a href="releases/batch-004_2026-12-07/SLDP-GS-001_desk-rig/SLDP-GS-001_desk_rig.pdf"><img src="docs/images/drawings/SLDP-GS-001_desk_rig.jpg" alt="SLDP-GS-001 Desk rig, Rev C, sheet 1" width="400"></a><br><b>SLDP-GS-001 Desk rig, Rev C</b> · 3 sheets · <a href="releases/batch-004_2026-12-07/SLDP-GS-001_desk-rig/SLDP-GS-001_desk_rig.pdf">PDF</a></td><td width="50%" valign="top"><a href="releases/batch-004_2026-12-07/SLDP-GS-004_cable-tower/SLDP-GS-004_cable-tower.pdf"><img src="docs/images/drawings/SLDP-GS-004_cable-tower.jpg" alt="SLDP-GS-004 Cable tower, Rev B, sheet 1" width="400"></a><br><b>SLDP-GS-004 Cable tower, Rev B</b> · 4 sheets · <a href="releases/batch-004_2026-12-07/SLDP-GS-004_cable-tower/SLDP-GS-004_cable-tower.pdf">PDF</a></td></tr>
<tr><td width="50%" valign="top"><a href="releases/batch-004_2026-12-07/SLDP-GS-003_launch-mount/SLDP-GS-003_launch_mount.pdf"><img src="docs/images/drawings/SLDP-GS-003_launch_mount.jpg" alt="SLDP-GS-003 Launch mount, Rev C, sheet 1" width="400"></a><br><b>SLDP-GS-003 Launch mount, Rev C</b> · 3 sheets · <a href="releases/batch-004_2026-12-07/SLDP-GS-003_launch-mount/SLDP-GS-003_launch_mount.pdf">PDF</a></td><td></td></tr>
</table>

The exploded design sheet at the top of this page is [SLDP-GA-005](docs/drawings/SLDP-GA-005_rocket_exploded.pdf). Also in the release: a [cover sheet](releases/batch-004_2026-12-07/SLDP-GA-000_cover/SLDP-GA-000_cover.pdf) for the set, and models, print files
and renders (no drawing) for the arm support (GS-005) and cable anchor (GS-006). Every drawing sits next to its
STEP and STL files.

## Build your own

### 1. Parts

| Part | Notes |
|---|---|
| 30 mm EDF with motor (QX-Motor QF1611 7000 KV, 6-blade) | ~220 g thrust at 11.1 V |
| 20 A brushless ESC with 5 V BEC (XT60) | BEC powers the servos |
| 12 V 10 A power supply + barrel-to-XT60 adapter | |
| 20 A inline fuse holder | the kill switch, within reach on every run |
| 1.2 mm Z-pushrods + linkage stoppers | TVC linkage |
| Arduino Nano, MPU-6050 (GY-521), 2× MG90S servos | |
| Half-size breadboard, jumpers, M3 screws, glue | |
| ~520 g PLA for the rocket, plus the rig | |

Full list with prices: [docs/bom.md](docs/bom.md).

### 2. Print

Everything is in the final release, **[releases/batch-004_2026-12-07](releases/batch-004_2026-12-07)**: drawings (PDF),
print-ready STLs and STEP files for every part. Start with its README for the print order, and print the test
pieces first (coupler joint, rig hinge coupon).

### 3. Wire

| Connection | Pin |
|---|---|
| ESC signal | D3 |
| X servo signal | D6 |
| Y servo signal | D7 |
| MPU-6050 SDA / SCL | A4 / A5 (VCC to the Nano's 5 V, the only thing on that pin) |
| Servo power | ESC BEC (+5.5 V) rail, never the Nano's 5 V |
| Ground | one common rail for the ESC, servos, Nano and MPU |

12 V supply → adapter → kill switch → ESC. The Nano runs on USB, which is also the telemetry link. Full table and
power-up order: [design notes → Wiring](docs/design-notes.md#wiring). You can also try the firmware in a
[Wokwi simulation](firmware/wokwi/README.md) first.

### 4. Flash

Open `firmware/nano_tvc/nano_tvc.ino` in the Arduino IDE (board: Arduino Nano; libraries: Adafruit MPU6050, Servo)
and upload. It prints its version at boot.

### 5. Calibrate and test

Open the [visualizer](https://axial-tvc-rig.vercel.app) in Chrome or Edge, click **Connect Arduino** (115200 baud),
then go to **Tests**:

1. **System check**: every part in about 5 minutes, nothing rewired. Run it before each session.
2. **Calibrate**: servo centres, level, sensor direction, servo direction and linkage ratio, saved to the Nano.
3. **Laser (CT-1)**: check the gimbal goes where it's told (≤ 1° error).
4. **Stability (IT-3)**: motor off; tells you where the CG is and how much ballast to add.
5. **Throttle (CT-4)** and **Thrust vector (CT-5)**: the motor, step by step.
6. **Recovery (ST-2)** and **Showcase**: motor on, controller in charge. Push it and watch it come back.

Every test and serial command is documented in [docs/firmware-and-tests.md](docs/firmware-and-tests.md).

**Safety:** keep fingers and loose cables clear of the fan, wear hearing protection when it runs, keep the kill
switch in reach, and fix the rig firmly to the desk.

## Repository layout

```
firmware/nano_tvc/        Arduino firmware: IMU → filter → PID → servos, calibration, safety, telemetry
firmware/wokwi/           Wokwi simulation of the avionics
visualizer/               Web app (Three.js + Web Serial, no build step): Bench, Tests, Mars landing sim
cad/                      Drawing generators and part scripts (Python); vendor/k9-gimbal = the K-9 TVC mount
releases/                 Drawing releases in numbered batches; batch-004 is the final, complete set
tests/                    CT-1 laser test (sketch, logger, results) and System check plots, with sample CSVs
docs/                     Design notes, lessons learned, firmware and test reference, parts list, drawing standard
```

**Run the visualizer locally:** the JS files are ES modules, so serve the folder rather than opening the file:

```
cd visualizer
python -m http.server 8000
```

Then open http://localhost:8000 in Chrome or Edge. **Demo mode** runs a simulated rig without hardware.

**CAD:** the parts were designed in Fusion 360. Use the STEP files in the release to edit them. The scripts in
`cad/` regenerate the release drawings (`pip install cadquery trimesh shapely rtree scipy matplotlib numpy`).

## Credits

- **TVC mount:** [K-9 Rocket Thrust Vector Control Gimbal](https://www.thingiverse.com/thing:3657663) (gimbal V7,
  motor tube V8) by CanineRocketTechnologies, released into the public domain. It is itself inspired by Joe Barnard's
  [BPS.space Signal](https://bps.space/signal). The original files are in [cad/vendor/k9-gimbal](cad/vendor/k9-gimbal).
- Pushrod and linkage-stopper approach from BPS.space.
- Libraries: [Three.js](https://threejs.org), Adafruit MPU6050, Arduino Servo.

## License

- Code (firmware, visualizer, scripts): [MIT](LICENSE).
- Hardware (CAD, STEP, STL, drawings): [CERN-OHL-P v2](LICENSE-HARDWARE).
- The K-9 gimbal files are public domain (see [their license](cad/vendor/k9-gimbal/LICENSE.txt)).

Rocketry and spinning fans can hurt you. Build and run this at your own risk.

## Versioning

Versions follow `MAJOR.MINOR.PATCH`. The firmware (`FW_VERSION`) and the visualizer (`VERSION` in
`visualizer/main.js`) are versioned separately; changes are in [CHANGELOG.md](CHANGELOG.md). Drawings are released
in numbered batches under `releases/`, with the revision letter on each sheet.
