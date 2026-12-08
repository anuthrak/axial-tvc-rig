"""
SLDP-GS-005  Arm support block for the SLDP-GS-001 desk rig (replaces the pouch under the arm).

A second support under the GS-001 arm (item 5), as close to the desk edge as it fits, so the arm overhang to the
rocket is shorter and stiffer. The arm sits in a shallow channel on top; the block is 1 mm short of the gap on
purpose and is brought up to just-snug with the 1 mm / 2 mm shims (never force the arm up: that loads the base).
Double-sided tape under the block (and between shims).

Rig frame as GS-001: z = 0 at the pivot, desk top at -40, arm underside at -5 (35 mm above the desk), arm 24 wide.
Place it between the base front (x -230) and the arm flange (x -115), clear of the GS-004 foot (ends at x -222.5).
"""
import os, importlib.util, cadquery as cq

here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('GS1', os.path.join(here, '..', '..', 'SLDP-GS-001_desk-rig', 'source', 'SLDP-GS-001_desk_rig.py'))
GS1 = importlib.util.module_from_spec(spec); spec.loader.exec_module(GS1)

GAP = GS1.ARM_Z[0] + GS1.DESK_H          # 35: desk to arm underside
ARM_W = GS1.ARM_W                         # 24
SHORT = 1.0                               # block top 1 mm under the arm; shims make it snug
L, W = 50.0, 64.0                         # along the arm (x) x across (y)
CH_CLR, LIP = 0.4, 8.0                    # channel clearance each side, lip height up the arm sides
SHIMS = (1.0, 2.0)

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def block():
    h = GAP - SHORT
    b = box(0, L, -W / 2, W / 2, 0, h + LIP).edges('|Z').fillet(3.0)
    b = b.cut(box(-1, L + 1, -ARM_W / 2 - CH_CLR, ARM_W / 2 + CH_CLR, h, h + LIP + 1))       # channel for the arm
    b = b.cut(box(-1, L + 1, -W / 2 - 1, -ARM_W / 2 - CH_CLR - 6, h + 2, h + LIP + 1))       # lips only 6 wide
    b = b.cut(box(-1, L + 1, ARM_W / 2 + CH_CLR + 6, W / 2 + 1, h + 2, h + LIP + 1))
    return b

def shim(t):
    s = box(0, L, -W / 2, W / 2, 0, t).edges('|Z').fillet(3.0)
    return s.faces('>Z').workplane().text(f'{t:g}', 8, -0.4, kind='bold')                    # thickness engraved

if __name__ == '__main__':
    out = os.path.join(here, '..')
    P = {'1_support_block': block(), **{f'2_shim_{t:g}mm': shim(t) for t in SHIMS}}
    for k, s in P.items():
        bb = s.val().BoundingBox(); s = s.translate((-bb.xmin, -bb.ymin, -bb.zmin))
        cq.exporters.export(s, os.path.join(out, f'SLDP-GS-005_{k}_print.stl'), tolerance=0.05, angularTolerance=0.2)
        cq.exporters.export(s, os.path.join(out, f'SLDP-GS-005_{k}.step'))
        bb = s.val().BoundingBox()
        print(f'{k}: {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.1f} mm')
    print(f'block top (channel floor) {GAP - SHORT:.0f} mm above the desk; the arm underside is at {GAP:.0f}')
