# SLDP-GS-004 Cable tower

A lattice mast on the SLDP-GS-001 desk rig that carries the 12 V supply cable from above, so the heavy cable never
touches the rig's moving parts or the rocket. The supply cable hangs in the hook at the top, runs down the back
through snap clips, and plugs into the female barrel adapter held in a sleeve near the foot. From there only a soft
22 AWG silicone pair (slack loop at pivot height) goes to the rocket.

The foot fills one clamp gap of the GS-001 base (item 6): it sits on the ledge, hugs both base ends, and reaches
60 mm out onto the desk (double-sided tape under the pad). No load goes into the arm.

## Parts

| Item | File | Print |
|---|---|---|
| 1 | `SLDP-GS-004_1_foot_lower_mast_print.stl` | upright, foot on the bed, 15-20 % infill, no supports |
| 2 | `SLDP-GS-004_2_upper_mast_print.stl` | as exported (top slab on the bed, socket up), no supports |
| 3 | `SLDP-GS-004_3_hook_arm_print.stl` | flat, 40 % infill |

Items 1 and 2 are drawn for the +y clamp gap; `_mirrored` files are for the -y gap. Hardware: 2 x M3 x 12 (mast
joint, from the sides into the spigot pilots), 2-4 x M3 x 12 (hook arm into the top slab pilots), zip ties.

## Rules

- The hook arm turns in 90 deg steps: back or either side, **never toward the rocket (+x)**.
- The foot clears the base ends by 0.6 mm: sand the foot if a printed base is longer.
- The adapter sleeve (13.8 x 14.8 mm inside) is sized from the adapter's listing: check it against the real part.

## Clearance

`source/sweep_check.py` sweeps a conservative rocket envelope (body, grid fins + flaps as a full ring, ogive nose)
through the GS-001 stops (+/-29.75 deg on both axes) at pivot heights 200-270 mm: minimum 30 mm at pivot 200,
41 mm at 222, 54 mm at 247, 65 mm at 270 (mast; the hook arm has more).

Regenerate: `python source/SLDP-GS-004_cable_tower.py` (CadQuery), previews `python source/render.py`.
