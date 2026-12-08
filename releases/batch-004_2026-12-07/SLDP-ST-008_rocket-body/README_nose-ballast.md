# SLDP-ST-008 rocket body: nose cone with a screw-on ballast cap

This folder holds the working copy of the **nose (part E)** change. The rest of ST-008 is as released in
`releases/batch-002_2026-11-08/SLDP-ST-008_rocket-body/`, plus the later no-glue and TVC-hole changes that are in
`source/SLDP-ST-008_rocket_body.py`.

## What changed
The top 32 mm of the nose is now a **cap (E2) that unscrews like a bottle cap**. Under it is a **coin cup** in the
nose (E), so you can add or remove nose weight in seconds without taking the rocket apart.

- Cup: Ø24.6, holds a 13.5 mm stack. Fits US quarters (5.67 g), nickels (5.0 g) or pennies (2.5 g), M3 nuts or steel
  BBs. Pad loose weights with a bit of foam so they don't rattle.
- Thread: pitch 3, about 3 turns, hand-tight. It is a 45° triangular thread, which prints without supports in
  both parts. Radial clearance 0.35. If it is too tight, run it in and out a few times; if too loose, a
  turn of tape on the spigot.
- The old Ø8 ballast column inside the nose is still there below the cup (M3 pilot from below).

## Print
| File | Orientation | ~Mass (solid) |
|---|---|---|
| `SLDP-ST-008_E-nose-cone-ballast_print.stl` | shoulder down, as the old nose; no supports (the cup floor sits on the centre column and a 45° cone) | 68 g |
| `SLDP-ST-008_E2-ballast-cap_print.stl` | flat base down; no supports | 9 g |

Print both (the old nose has no thread, so the cap only fits the new one). The cap goes on and off with the
nose on the rocket.

## How much weight
The cup is about 384 mm above the CG (CG ~222 from the tail, rocket ~650 g), so the CG moves up about
**0.6 mm per gram**:

| Add | CG moves up |
|---|---|
| 1 penny (2.5 g) | ~1.5 mm |
| 1 nickel (5 g) | ~3 mm |
| 1 quarter (5.67 g) | ~3.4 mm |
| 3 quarters (17 g) | ~10 mm, about the most the TVC can hold at 8° and 220 g thrust |

Use it with the desk rig (SLDP-GS-001 Rev C): balance with the collar first (neutral), then add weight here to make
it deliberately nose-heavy, and raise it test by test as the controller gets better. Write the grams on the run
sheet. The cap itself adds a few grams at the tip compared with the old nose: re-balance with the collar once.

`nose_ballast_preview.png` shows the section and the calibration chart. Regenerate everything with
`python source/SLDP-ST-008_nose_ballast.py` (needs CadQuery; the body model is in `source/`).
