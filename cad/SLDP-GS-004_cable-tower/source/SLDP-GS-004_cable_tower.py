"""
SLDP-GS-004  Cable tower for the SLDP-GS-001 desk rig.

A square lattice mast that stands on the GS-001 base (item 6), in one of its two clamp gaps, and carries the 12 V
supply cable from above (like hanging it off the laptop screen, but fixed). The heavy cable runs down the back of the
mast to the female barrel adapter held near the foot; from there only the soft 22 AWG silicone pair goes to the rocket.

Rig frame (same as GS-001): z up the rocket axis, 0 at the pivot; rocket axis at x = y = 0; the arm runs along -x.
The tower is drawn in the +y clamp gap. For the -y gap use the mirrored print files (mirror in y): the back of the
mast, the clips and the adapter sleeve then still face away from the rocket.

Items
  1  Foot + lower mast (one print): foot fills the clamp gap, sits on the ledge and on the desk (double-sided tape
     under the pad), mast to z 195, square spigot on top, adapter sleeve and cable clips on the back (-x) face.
  2  Upper mast: socket over the spigot (2 x M3 x 12 sideways into the spigot pilots), mast to z 400, top slab
     with 4 pilots for the hook arm, cable clips on the back face.
  3  Hook arm: bolts on the top slab (2-4 x M3 x 12), U-saddle at the end for the supply cable. Square bolt
     pattern, so it can point any of 4 ways: never toward the rocket (+x).
"""
import os, sys, importlib.util, numpy as np, cadquery as cq
from functools import reduce

here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('GS1', os.path.join(here, '..', '..', 'SLDP-GS-001_desk-rig', 'source', 'SLDP-GS-001_desk_rig.py'))
GS1 = importlib.util.module_from_spec(spec); spec.loader.exec_module(GS1)

# ---------------- GS-001 interfaces (from the rig model) ----------------
BASE_X = GS1.BASE_X                      # (-305, -230)
BASE_W = GS1.BASE_W                      # 70
DESK_Z = -GS1.DESK_H                     # -40: desk top
LEDGE_Z = DESK_Z + 8.0                   # -32: clamp ledge top
BASE_TOP = GS1.ARM_Z[0]                  # -5: base top = arm underside
SPINE_Y = BASE_W / 2 - 14.0              # 21: centre wall face (clamp gap inner face)
ARM_HALF = GS1.ARM_W / 2                 # 12
BASE_MID = (BASE_X[0] + BASE_X[1]) / 2   # -267.5

# ---------------- tower ----------------
CLR = 0.3                 # fit clearance to the printed base
END_CLR = 0.6             # clearance to the base ends (printed base length may vary)
FOOT_X = (BASE_MID - 45.0, BASE_MID + 45.0)     # 90 long, symmetric about the base centre
FOOT_Y1 = 95.0            # pad reaches 60 past the base side
MW = 40.0                 # mast square
MX = (BASE_MID - MW / 2, BASE_MID + MW / 2)     # mast x
MY = (25.0, 25.0 + MW)    # mast y: 13 clear of the arm side
POST, BAR = 6.0, 4.0      # corner posts, girts and diagonals
Z_JOINT = 195.0           # lower / upper split
Z_TOP = 400.0             # mast top (nose tip is 385 above the pivot)
SPIGOT, SPIGOT_H, SOCKET_CLR = 28.0, 15.0, 0.2
SLAB = 4.0
TOP_SLAB = 6.0
HOLE, PILOT = 3.4, 2.5
HOOK_BOLT = 12.0          # hook-arm bolt square half-pitch
CLIP_RI, CLIP_RO, CLIP_H, CLIP_GAP = 3.5, 5.5, 10.0, 4.5      # cable clips: 7 mm bore, 4.5 snap opening
CLIP_Z_LOWER, CLIP_Z_UPPER = (95.0, 160.0), (255.0, 345.0)
ADP = (13.8, 14.8, 28.0)  # adapter sleeve inner (x, y) and height; listing: ~36 x 14 x 13 mm adapter
ADP_Z0, ADP_WALL = 30.0, 2.0
HOOK_LEN = 70.0

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def union_all(parts):
    return reduce(lambda a, b: a.union(b), parts)

def truss(z0, z1):
    """Square lattice between z0 and z1: 4 corner posts, girts at each bay line, one diagonal per bay per face
    (alternating), so every face is a zig-zag. Diagonals are ~50 deg: prints upright without supports."""
    x0, x1 = MX; y0, y1 = MY
    n = max(1, int(round((z1 - z0) / 40.0))); bay = (z1 - z0) / n
    p = []
    for x in (x0, x1 - POST):
        for y in (y0, y1 - POST):
            p.append(box(x, x + POST, y, y + POST, z0, z1))
    span = MW - POST
    L = np.hypot(span, bay); ang = np.degrees(np.arctan2(bay, span))
    for i in range(n + 1):
        z = z0 + i * bay
        zb0, zb1 = (z, z + BAR) if i == 0 else ((z - BAR, z) if i == n else (z - BAR / 2, z + BAR / 2))
        p += [box(x0, x1, y0, y0 + BAR, zb0, zb1), box(x0, x1, y1 - BAR, y1, zb0, zb1),
              box(x0, x0 + BAR, y0, y1, zb0, zb1), box(x1 - BAR, x1, y0, y1, zb0, zb1)]
    for i in range(n):
        zc = z0 + (i + 0.5) * bay; s = 1 if i % 2 == 0 else -1
        for y in (y0 + BAR / 2, y1 - BAR / 2):                       # faces normal to y: diagonal in the xz plane
            d = cq.Workplane('XY').box(L, BAR, BAR).rotate((0, 0, 0), (0, 1, 0), -s * ang).translate(((x0 + x1) / 2, y, zc))
            p.append(d)
        for x in (x0 + BAR / 2, x1 - BAR / 2):                       # faces normal to x: diagonal in the yz plane
            d = cq.Workplane('XY').box(BAR, L, BAR).rotate((0, 0, 0), (1, 0, 0), s * ang).translate((x, (y0 + y1) / 2, zc))
            p.append(d)
    t = union_all(p)
    return t.intersect(box(x0, x1, y0, y1, z0, z1))                 # trim diagonal ends flush

def clip(z):
    """Snap clip for the supply cable on the back (-x) face, bore vertical, opening facing -x."""
    cx, cy = MX[0] - CLIP_RO - 1.0, (MY[0] + MY[1]) / 2
    ring = cq.Workplane('XY').workplane(offset=z).center(cx, cy).circle(CLIP_RO).circle(CLIP_RI).extrude(CLIP_H)
    ring = ring.cut(box(cx - CLIP_RO - 1, cx - CLIP_RI + 0.5, cy - CLIP_GAP / 2, cy + CLIP_GAP / 2, z - 1, z + CLIP_H + 1))
    bridge = box(cx + CLIP_RI - 0.2, MX[0] + 1.0, cy - 4, cy + 4, z, z + CLIP_H)
    return ring.union(bridge)

def adapter_sleeve():
    """Vertical sleeve for the female barrel adapter (socket up, screw terminals out of the bottom), zip-tie windows."""
    ix, iy, h = ADP; w = ADP_WALL; cy = (MY[0] + MY[1]) / 2
    x1 = MX[0] + 1.0; x0 = x1 - 1.0 - ix - 2 * w
    s = box(x0, x1, cy - iy / 2 - w, cy + iy / 2 + w, ADP_Z0, ADP_Z0 + h)
    s = s.cut(box(x0 + w, x0 + w + ix, cy - iy / 2, cy + iy / 2, ADP_Z0 - 1, ADP_Z0 + h + 1))
    zw = ADP_Z0 + h / 2
    s = s.cut(box(x0 + w + 2, x0 + w + ix - 2, cy - iy / 2 - w - 1, cy + iy / 2 + w + 1, zw - 2.5, zw + 2.5))   # tie window
    return s

def foot():
    f = box(FOOT_X[0], FOOT_X[1], SPINE_Y + CLR, FOOT_Y1, DESK_Z, BASE_TOP)
    # pocket for the clamp ledge + base side: the foot sits on the ledge and hugs the base ends
    f = f.cut(box(BASE_X[0] - END_CLR, BASE_X[1] + END_CLR, 0, BASE_W / 2 + CLR, DESK_Z - 1, LEDGE_Z + CLR))
    f = f.edges('|Z and >Y').fillet(6.0)
    return f

def lower():
    t = foot()
    t = t.union(truss(BASE_TOP, Z_JOINT - SLAB))
    t = t.union(box(MX[0], MX[1], MY[0], MY[1], Z_JOINT - SLAB, Z_JOINT))
    cx, cy = (MX[0] + MX[1]) / 2, (MY[0] + MY[1]) / 2
    sp = box(cx - SPIGOT / 2, cx + SPIGOT / 2, cy - SPIGOT / 2, cy + SPIGOT / 2, Z_JOINT, Z_JOINT + SPIGOT_H)
    zs = Z_JOINT + SPIGOT_H / 2
    for sgn in (-1, 1):                                                 # pilots for the 2 joint screws (along y)
        y_face = cy + sgn * SPIGOT / 2
        sp = sp.cut(cq.Workplane('XZ', origin=(cx, y_face + sgn * 0.01, zs)).circle(PILOT / 2).extrude(sgn * 8.0))
    t = t.union(sp)
    t = t.union(adapter_sleeve())
    for z in CLIP_Z_LOWER: t = t.union(clip(z))
    return t

def upper():
    cx, cy = (MX[0] + MX[1]) / 2, (MY[0] + MY[1]) / 2
    sock_h = SPIGOT_H + 4.0
    s = box(MX[0], MX[1], MY[0], MY[1], Z_JOINT, Z_JOINT + sock_h)
    pk = SPIGOT + 2 * SOCKET_CLR
    s = s.cut(box(cx - pk / 2, cx + pk / 2, cy - pk / 2, cy + pk / 2, Z_JOINT - 1, Z_JOINT + SPIGOT_H + 0.5))
    zs = Z_JOINT + SPIGOT_H / 2
    s = s.cut(cq.Workplane('XZ', origin=(cx, MY[1] + 1, zs)).circle(HOLE / 2).extrude(MW + 2))   # through both walls
    u = s.union(truss(Z_JOINT + sock_h, Z_TOP - TOP_SLAB))
    top = box(MX[0], MX[1], MY[0], MY[1], Z_TOP - TOP_SLAB, Z_TOP)
    for dx in (-HOOK_BOLT, HOOK_BOLT):
        for dy in (-HOOK_BOLT, HOOK_BOLT):
            top = top.cut(cq.Workplane('XY').workplane(offset=Z_TOP - TOP_SLAB - 1).center(cx + dx, cy + dy).circle(PILOT / 2).extrude(TOP_SLAB + 2))
    u = u.union(top)
    for z in CLIP_Z_UPPER: u = u.union(clip(z))
    return u

def hook_arm():
    """Drawn installed, pointing -x (away from the rocket). Plate on the top slab, arm, U-saddle at the end."""
    cx, cy = (MX[0] + MX[1]) / 2, (MY[0] + MY[1]) / 2
    z0 = Z_TOP
    plate = box(MX[0], MX[1], MY[0], MY[1], z0, z0 + 5)
    for dx in (-HOOK_BOLT, HOOK_BOLT):
        for dy in (-HOOK_BOLT, HOOK_BOLT):
            plate = plate.cut(cq.Workplane('XY').workplane(offset=z0 - 1).center(cx + dx, cy + dy).circle(HOLE / 2).extrude(7))
    xe = MX[0] - HOOK_LEN
    arm = box(xe, MX[0] + 1, cy - 7, cy + 7, z0, z0 + 9)
    sad = box(xe - 2, xe + 14, cy - 12, cy + 12, z0, z0 + 22)
    sad = sad.cut(box(xe - 3, xe + 15, cy - 4.5, cy + 4.5, z0 + 9, z0 + 23))            # 9 wide U for the cable
    sad = sad.cut(box(xe + 3, xe + 9, cy - 13, cy + 13, z0 + 14, z0 + 17.5))            # zip-tie slot across the U
    return plate.union(arm).union(sad)

def parts():
    return {'1_foot_lower_mast': lower(), '2_upper_mast': upper(), '3_hook_arm': hook_arm()}

PRINT = {   # orientation on the bed (rotation about x, deg) and notes
    '1_foot_lower_mast': (0, 'upright, foot on the bed; 4 walls, 15-20 % infill; no supports (pocket bridges 75 mm)'),
    '2_upper_mast': (180, 'upside down: top slab on the bed, socket up; 4 walls, 15 % infill; no supports'),
    '3_hook_arm': (0, 'as drawn, plate on the bed; 4 walls, 40 % infill'),
}

if __name__ == '__main__':
    out = os.path.join(here, '..')
    P = parts()
    for k, s in P.items():
        cq.exporters.export(s, os.path.join(out, f'SLDP-GS-004_{k}.step'))
        rx = PRINT[k][0]
        sp = s.rotate((0, 0, 0), (1, 0, 0), rx) if rx else s
        bb = sp.val().BoundingBox()
        sp = sp.translate((-bb.xmin, -bb.ymin, -bb.zmin))
        cq.exporters.export(sp, os.path.join(out, f'SLDP-GS-004_{k}_print.stl'), tolerance=0.05, angularTolerance=0.2)
        if k != '3_hook_arm':                                           # the hook arm is symmetric
            sm = sp.mirror('XZ'); b2 = sm.val().BoundingBox(); sm = sm.translate((-b2.xmin, -b2.ymin, -b2.zmin))
            cq.exporters.export(sm, os.path.join(out, f'SLDP-GS-004_{k}_print_mirrored.stl'), tolerance=0.05, angularTolerance=0.2)
        bb = sp.val().BoundingBox()
        print(f'{k}: {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm on the bed, {sp.val().Volume() / 1000:.0f} cm3 solid')
