# Axial TVC Rig (EG1004 SLDP 45, complete)

Whole-project repo (GitHub `anuthrak/axial-tvc-rig`, formerly `eg-rocket-tvc`; public, open source: MIT code,
CERN-OHL-P hardware; Vercel deploys `visualizer/` from `main`). The README is written for outsiders who want to build it.
Open VS Code and Claude at this folder.

## Source of truth
| Topic | File |
|---|---|
| Design, numbers, axes, control, wiring, requirements | `docs/design-notes.md` |
| What went wrong and why (from the rig log) | `docs/lessons-learned.md` |
| Firmware commands and test pages | `docs/firmware-and-tests.md` |
| Old team working summary (roles, schedule, full rig log) | `archive/PROJECT_SUMMARY.md` (local only) |
| Parts and spend | `docs/bom.md` |
| How drawings are made and named | `docs/drawing-standard.md` |
| Released drawings, print STLs, STEP | `releases/batch-004_2026-12-07/` = final set (never edit a batch; a new batch gets a new folder) |
| CAD models + drawing generators | `cad/` (shared code in `cad/lib/`, vendor K-9 files in `cad/vendor/`) |
| Firmware | `firmware/nano_tvc/nano_tvc.ino` (`FW_VERSION`) |
| Visualizer | `visualizer/` (`VERSION` in `main.js`) |

Local only (gitignored): `submissions/` (as submitted: Milestone 1 deck, PDI), `admin/` (shopping cart, private
team notes), `archive/` (old iterations).

## Conventions
- Axes: z = rocket axis up, +X = toward the 2× M3 TVC mount screws (body 0°). Drawings name pivot axes; firmware
  and visualizer name servos by the direction they tilt the nozzle (X servo D6 = pivot axis Y / inner gimbal).
- File names: `SLDP-[AREA]-[NUM]_details` with hyphens; areas GA, ST, TVC, AV, GS, EL.
- Visual/UI changes: feature branch → Vercel preview → user approves → merge to `main` → release (README).
- Firmware: 100 Hz loop; compile with the Arduino IDE (board Arduino Nano, libs Adafruit MPU6050 + Servo).
- Don't put team members' names or private notes in tracked files (public repo).

## Key dates (2026)
Benchmark B Nov 13 · Commissioning Dec 4 · Final submission Dec 11.
