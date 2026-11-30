# SLDP-GS-003 Launch mount, Rev C

Display / launch stand for the rocket: printed ring with 10 clamps on 6 columns over an octagon base with a flame
deflector. Rev C adds a lock so the rocket cannot lift or tip off the seat.

## Rev C changes (2026-11-22)
- **Lock sleeve + keys.** A 3 mm sleeve on the ring (to z 47 above the seat) has vertical slots at 0/45/180/225 deg
  for the heads of the TVC mount screws (part A Rev F; an older part A with 2 screws uses the 0/180 slots).
  Two printed keys (item 4) push into pockets over the heads at 0 and 180 deg: the rocket can then rise 0.6 mm at most.
  No keys at 45/225: the strakes at 55/235 deg are in the way. (A twist-lock was tried first and rejected: the
  servo below the tail fills the notch gap, so the rocket cannot turn.)
- **Seat ledges start at r 37** (was 35): room for the TVC-004 fan holder at full gimbal tilt.
- **Screwed columns.** 6x M3 x 12 self-tapping down through the ring (counterbore from the top) into dia 2.5 pilots in the
  column pegs. No CA glue.

## Use
1. Pull both keys out. 2. Tail notch over the clamp gap (280 deg), lower the rocket so the screw heads run down the
slots. 3. Push the keys in at 0 and 180 deg.

## Checks (mesh)
Heads 0.6 under the keys; body A 0.34 to the sleeve; TVC-004 gimbal sweep +-8 deg: servo Y 2.7, servo X 4.0,
tube + holder 3.0, inner ring 3.7 mm to the mount (Rev B: servo X 2.6, tube 1.0, inner 1.7).

## Files
| File | What |
|---|---|
| `SLDP-GS-003_launch_mount.pdf` (+ `_sheet1-3.png`) | Drawing, 3 sheets (sheet 3 = Rev C lock + column screws) |
| `SLDP-GS-003_1-ring` .step / `_print.stl` | Item 1, print upright, no supports |
| `SLDP-GS-003_2-base` .step / `_print.stl` | Item 2, print upright, no supports |
| `SLDP-GS-003_3-qd-clip` .step / `_print.stl` | Item 3, print on an end face |
| `SLDP-GS-003_4-lock-key` .step / `_x2_print.stl` | Item 4, print 2, flat, 100% infill |
| `source/SLDP-GS-003_launch_mount.py` | CadQuery model; writes the STEP/STL files |
| `source/SLDP-GS-003_launch_mount_drawing.py` | Drawing (needs `cad/lib`, part A mesh from ST-008) |

Hardware: 1x M3 x 8 (item 3), 6x M3 x 12 (columns), all self-tapping.
