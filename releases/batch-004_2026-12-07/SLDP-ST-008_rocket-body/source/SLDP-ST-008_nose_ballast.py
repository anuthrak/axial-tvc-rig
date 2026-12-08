"""SLDP-ST-008 part E nose cone, ballast version: the top 32 mm is a screw-on cap (like a bottle cap) over a coin cup.
- E (body): the nose cut at Z_SPLIT, with a floor (supported by the central column and a 45 deg cone, prints without
  supports) and a threaded spigot = the weight cup (ID 24.6: quarters, nickels, pennies, M3 nuts, steel BBs).
- E2 (cap): the ogive tip, internal thread + a cavity above the cup. Screws on hand-tight, ~3 turns.
Thread: 90 deg triangular (45 deg flanks both sides, prints both ways), pitch 3, 0.35 radial clearance.
Rocket frame: z from the tail. Needs the SLDP-ST-008 body model (SLDP_ST008_SOURCE)."""
import os, sys, importlib.util, math, numpy as np, cadquery as cq
SRC = os.environ.get('SLDP_ST008_SOURCE', os.path.dirname(os.path.abspath(__file__)))
spec = importlib.util.spec_from_file_location('BM', os.path.join(SRC, 'SLDP-ST-008_rocket_body.py'))
BM = importlib.util.module_from_spec(spec); sys.path.insert(0, SRC); spec.loader.exec_module(BM)
TIP_Z = BM.TOP                          # ogive tip (632.2)
CAP_L = 32.0                            # cap length from the tip
Z_SPLIT = TIP_Z - CAP_L
CUP_R = 12.3                            # weight cup radius (ID 24.6: a US quarter is 24.26)
SPIG_R = 14.3                           # spigot outer = male thread root
PITCH, DEPTH, THR_H, CLR = 3.0, 1.3, 8.0, 0.35
SPIG_H = 9.0                            # spigot height above the split
FLOOR_T = 2.5                           # cup floor
CAP_BORE = SPIG_R + DEPTH + CLR          # 15.95 female thread root
CAV_WALL = 1.6

def rev(pts):
    return cq.Workplane('XZ').polyline(pts).close().revolve(360, (0, 0, 0), (0, 1, 0))

def thread(r_root, z0, external=True):
    helix = cq.Wire.makeHelix(PITCH, THR_H, r_root, center=cq.Vector(0, 0, z0))
    w = PITCH / 2 * 0.95; s = 1 if external else -1
    pts = [(r_root - s * 0.3, z0 - w), (r_root + s * DEPTH, z0 - 0.15), (r_root + s * DEPTH, z0 + 0.15), (r_root - s * 0.3, z0 + w)]
    return cq.Workplane('XZ').polyline(pts).close().sweep(cq.Workplane(obj=helix), isFrenet=True)

def envelope():
    """Solid ogive (outer surface) from the ogive base to the tip."""
    zc = BM.Z_NOSE + BM.NOSE_BAND
    out = BM.ogive(BM.RO, BM.NOSE_L, BM.OGIVE_TIP, n=120)
    return rev([(0, zc)] + [(r, zc + x) for r, x in out])

def nose_r(z): return BM.nose_r(z - BM.Z_NOSE - BM.NOSE_BAND)

def build():
    E0 = BM.joint_pilots(BM.nose(BM.Z_NOSE), [BM.Z_NOSE - BM.JOINT_HOLE])     # current part E (with the shoulder pilot)
    env = envelope()
    above = cq.Workplane('XY').workplane(offset=Z_SPLIT).circle(60).extrude(60)
    # ---- E body: cut at the split, add floor + 45 deg support cone + spigot + male thread
    body = E0.cut(above)
    zf0 = Z_SPLIT - FLOOR_T
    floor = cq.Workplane('XY').workplane(offset=zf0).circle(30).extrude(FLOOR_T).intersect(env)
    cone = rev([(CUP_R, zf0 + 0.01), (CUP_R + 14, zf0 - 14), (CUP_R + 15.6, zf0 - 14), (CUP_R + 1.6, zf0 + 0.01)]).intersect(env)
    spig = rev([(CUP_R, Z_SPLIT - 0.01), (SPIG_R, Z_SPLIT - 0.01), (SPIG_R, Z_SPLIT + SPIG_H), (CUP_R, Z_SPLIT + SPIG_H)])
    male = thread(SPIG_R, Z_SPLIT + 0.4 + PITCH / 2)
    male = male.intersect(cq.Workplane('XY').workplane(offset=Z_SPLIT + 0.4).circle(20).extrude(SPIG_H - 0.8))
    body = body.union(floor).union(cone).union(spig).union(male)
    # ---- E2 cap: the tip above the split, bore + female thread + coin cavity with a 45 deg roof
    cap = env.intersect(above)
    zb1 = Z_SPLIT + SPIG_H + 0.5                                              # bore top (spigot + 0.5)
    zr = zb1 + (CAP_BORE - CUP_R)                                             # 45 deg step in to the cavity
    # cavity: cylinder r CUP_R while the wall allows, then a 45 deg roof
    zc_top = zr
    while nose_r(zc_top + 0.5) - CAV_WALL > CUP_R: zc_top += 0.5
    roof = [(CUP_R, zc_top), (0.0, zc_top + CUP_R)]
    cut = rev([(0, Z_SPLIT - 1), (CAP_BORE, Z_SPLIT - 1), (CAP_BORE, zb1), (CUP_R, zr), (CUP_R, zc_top)] + roof[1:])
    cap = cap.cut(cut)
    female = thread(CAP_BORE, Z_SPLIT + 0.4 + PITCH, external=False)            # half a pitch above the male teeth
    female = female.intersect(cq.Workplane('XY').workplane(offset=Z_SPLIT + 0.2).circle(20).extrude(SPIG_H))
    cap = cap.union(female)
    return body, cap, E0, zc_top

if __name__ == '__main__':
    import trimesh, manifold3d as m3
    body, cap, E0, zc_top = build()
    here = os.path.dirname(os.path.abspath(__file__))
    def clean(p):
        q = trimesh.load(p); M = m3.Manifold(m3.Mesh(vert_properties=np.asarray(q.vertices, np.float32), tri_verts=np.asarray(q.faces, np.uint32)))
        if M.status() == m3.Error.NoError:
            mm = M.simplify(0.001).to_mesh(); trimesh.Trimesh(mm.vert_properties[:, :3], mm.tri_verts).export(p)
    for nm, wp, flip in (('E-nose-cone-ballast', body, False), ('E2-ballast-cap', cap, True)):
        cq.exporters.export(wp, os.path.join(here, f'SLDP-ST-008_{nm}.step'))
        cq.exporters.export(wp, os.path.join(here, f'rocketframe_{nm}.stl'), tolerance=0.02, angularTolerance=0.08)
        p = wp.rotate((0, 0, 0), (1, 0, 0), 180) if False else wp
        bb = p.val().BoundingBox(); p = p.translate((0, 0, -bb.zmin))
        f = os.path.join(here, f'SLDP-ST-008_{nm}_print.stl')
        cq.exporters.export(p, f, tolerance=0.02, angularTolerance=0.08); clean(f)
        print(nm, 'solids', len(wp.solids().vals()), 'valid', wp.val().isValid(), 'mass ~', round(wp.val().Volume() * 1.24e-3, 1), 'g solid')
    print('split z', round(Z_SPLIT, 1), 'cavity top', round(zc_top, 1), 'old E mass', round(E0.val().Volume() * 1.24e-3, 1))
