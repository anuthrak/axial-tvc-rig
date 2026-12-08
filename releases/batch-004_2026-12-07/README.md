# Release batch 004 (2026-12-07): final, complete set

Everything needed to build the rocket and the desk rig as they were at the end of the project: drawings (PDF, with
PNG previews), print-ready STLs (already laid flat) and STEP files for editing in Fusion 360 or any other CAD tool.
Earlier batches (001–003) stay unchanged in `releases/` as the history.

## Contents

| Folder | What it is | Rev |
|---|---|---|
| `SLDP-GA-000_cover` | Drawing set cover sheet | – |
| `SLDP-GA-004_rocket-ga` | Whole rocket, general assembly (4 sheets) + assembly STEP on the launch mount | – |
| `SLDP-ST-008_rocket-body` | Rocket body: lower body A, avionics bay B, couplers C1/C2, upper body D, nose E with screw-on ballast cap E2, bay door G, 4 grid fins H | – |
| `SLDP-AV-001_avionic-sled` | Sled that holds the breadboard, Nano and MPU-6050 inside the avionics bay | – |
| `SLDP-TVC-002_tvc-mount` | TVC mount assembly drawing; the printed parts are the K-9 gimbal in `k9-gimbal/` | A |
| `SLDP-GS-001_desk-rig` | The 2-axis desk rig: hinged collar, clamp knob, middle and outer rings, arm, base (3 sheets) | C |
| `SLDP-GS-003_launch-mount` | Display / launch stand with lock keys (3 sheets) | C |
| `SLDP-GS-004_cable-tower` | Lattice mast that carries the 12 V cable from above (4 sheets) | B |
| `SLDP-GS-005_arm-support` | Support block and shims under the rig arm | – |
| `SLDP-GS-006_cable-anchor` | Fully printed clamp on the rig arm for the power and USB cables | – |

Each folder has its own README or print notes where needed, and a `source/` folder with the Python that generated
the drawings and STEP/STL exports.

## Changed since batch 003

- **Added:** GS-004 cable tower Rev B, GS-005 arm support, GS-006 cable anchor.
- **Added:** the K-9 gimbal print files in `SLDP-TVC-002_tvc-mount/k9-gimbal/`, so the whole build is in one place.
- **Not in the CAD:** the final rig ran its pivots on small bearings instead of the screw tips shown on the GS-001
  drawing. See [lessons-learned](../../docs/lessons-learned.md#4-pivot-friction-hides-everything).
- Old revisions (`archive/` folders) and internal notes were left out; they're still in batches 002 and 003.

## Print order

PLA, 0.20 mm layers, no supports unless a part's notes say otherwise. Check every fit test before the full part.

1. **Fit tests:** the coupler joint test (`SLDP-ST-005_test-coupler-C1` + `test-tube-stub` ×2 in
   `../batch-001_2026-10-30/print/`), the GS-001 hinge test coupon, the GS-004 saddle fit test, the GS-006 fit
   test pair.
2. **Rocket:** ST-008 parts A, B, C1, C2, D, E + E2, G, 4× H; then the AV-001 sled.
3. **TVC:** K-9 outer gimbal V7, inner gimbal V7, motor tube V8 (follow the K-9 print notes).
4. **Rig:** GS-001 collar + knob, middle ring, outer ring, arm, base.
5. **Accessories:** GS-004 tower, GS-005 support, GS-006 anchor. GS-003 launch mount only if you want a display stand.

## Credit

The TVC mount is the [K-9 Rocket Thrust Vector Control Gimbal](https://www.thingiverse.com/thing:3657663)
(gimbal V7, motor tube V8) by CanineRocketTechnologies, released into the public domain and itself inspired by
Joe Barnard's [BPS.space Signal](https://bps.space/signal). Its license and original notes are in `k9-gimbal/`.

## License

Hardware files in this batch: [CERN-OHL-P v2](../../LICENSE-HARDWARE). Scripts in `source/`: [MIT](../../LICENSE).
The K-9 files remain public domain.
