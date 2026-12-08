"""Clearance sweep for SLDP-GS-001 Rev C. The rocket group (rocket + collar + knob/clamp screw) rotates Rx(a) in the
middle ring; the middle ring (+ rocket group) rotates Ry(b) in the outer ring. Run for several pivot heights on the
rocket (the collar slides on the body) and for both TVC builds. Reports minimum clearances and where the stops engage.
Needs the rocket STLs + TVC meshes of SLDP-GA-004 (set SLDP_GA_SOURCE, default ../../../ga004/source style path)."""
import sys, os, numpy as np, trimesh
from trimesh.collision import CollisionManager
from trimesh.transformations import rotation_matrix as Rm
here = os.path.dirname(os.path.abspath(__file__))
GA = os.environ.get('SLDP_GA_SOURCE', '/home/claude/work/ga004/source')
TVC_SHORT = os.environ.get('SLDP_TVC004_CHK', '/home/claude/work/tvc004/chkD')      # TVC-002 rev C tube + TVC-004 holder
import importlib.util
spec = importlib.util.spec_from_file_location('LM', os.path.join(here, 'SLDP-GS-001_desk_rig.py')); LM = importlib.util.module_from_spec(spec); spec.loader.exec_module(LM)
sys.path.insert(0, GA)
cwd = os.getcwd(); os.chdir(GA); import body_model as BM; import servos; os.chdir(cwd)
L = lambda f: trimesh.load(f)
body = [L(f'{GA}/{n}.stl') for n in ('A_lower_body', 'B_avionics_bay', 'C1_coupler', 'C2_interstage_coupler', 'D_upper_body', 'E_nose_cone', 'G_bay_door')]
gf = L(f'{GA}/H_grid_fin_x4.stl')
for k in range(4): g = gf.copy(); g.apply_transform(Rm(np.radians(90 * k), [0, 0, 1])); body.append(g)
def tvc(folder):
    os.chdir(folder); ms = servos.assemble_servos(0, 0); os.chdir(cwd)
    out = []
    for m in ms: m = m.copy(); m.apply_translation((0, 0, BM.GIMBAL_Z)); out.append(m)
    return out
BUILDS = {'TVC-002 long tube (now)': tvc(GA)}
if os.path.isdir(TVC_SHORT): BUILDS['TVC-002 rev C short tube + TVC-004 holder'] = tvc(TVC_SHORT)
collar = trimesh.util.concatenate([L(os.path.join(here, f)) for f in ('gs001_1_collar.stl', 'gs001_hw_rocket.stl')])
middle = trimesh.util.concatenate([L(os.path.join(here, f)) for f in ('gs001_3_middle_ring.stl', 'gs001_hw_middle.stl')])
fixed = trimesh.util.concatenate([L(os.path.join(here, f)) for f in ('gs001_4_outer_ring.stl', 'gs001_5_arm.stl', 'gs001_6_base.stl', 'gs001_hw_outer.stl')])
desk = trimesh.creation.box(extents=(800, 800, 760)); desk.apply_translation((-LM.REACH - 400, 0, -LM.DESK_H - 380))
I = np.eye(4)
def dist(a, Ta, b, Tb=I):
    cm = CollisionManager(); cm.add_object('b', b, transform=Tb)
    return cm.min_distance_single(a, transform=Ta)
PIVOTS = [float(sys.argv[1])] if len(sys.argv) > 1 else [LM.P_USE[0], 222.0, LM.P_Z, LM.P_USE[1]]
for bname, tv in BUILDS.items():
    rocket0 = trimesh.util.concatenate(body + tv)
    for P in PIVOTS:
        r = rocket0.copy(); r.apply_translation((0, 0, -P))
        RG = trimesh.util.concatenate([r, collar])
        m_in = min(dist(RG, Rm(np.radians(a), [1, 0, 0]), middle) for a in np.arange(-29, 29.1, 2.0))
        m_rig, m_desk, w_rig, w_desk = 1e9, 1e9, None, None
        for a in np.arange(-29, 29.1, 7.25):
            for b in np.arange(-29, 29.1, 7.25):
                T = Rm(np.radians(b), [0, 1, 0]) @ Rm(np.radians(a), [1, 0, 0])
                d1 = dist(RG, T, fixed); d2 = dist(RG, T, desk)
                if d1 < m_rig: m_rig, w_rig = d1, (a, b)
                if d2 < m_desk: m_desk, w_desk = d2, (a, b)
        print(f'[{bname}] pivot {P:.0f} from the tail: rocket+collar vs middle ring {m_in:.1f} mm; vs outer ring/arm/base '
              f'{m_rig:.1f} mm at a,b={w_rig}; vs desk {m_desk:.0f} mm at a,b={w_desk}', flush=True)
m_mo = min(dist(middle, Rm(np.radians(b), [0, 1, 0]), fixed) for b in np.arange(-29, 29.1, 1.0))
print(f'middle ring vs outer ring/arm (outer axis, +/-29): min {m_mo:.2f} mm')
r = trimesh.util.concatenate(body + BUILDS['TVC-002 long tube (now)']); r.apply_translation((0, 0, -LM.P_Z))
RG = trimesh.util.concatenate([r, collar])
for name, A, B, ax in (('inner (post peg in middle ring)', RG, middle, [1, 0, 0]), ('outer (middle-ring peg in outer ring)', middle, fixed, [0, 1, 0])):
    for sgn in (1, -1):
        hit = None
        for a in np.arange(28.0, 36.0, 0.25):
            if dist(A, Rm(np.radians(sgn * a), ax), B) < 0.05: hit = a; break
        print(f'stop {name}, {"+" if sgn > 0 else "-"}: contact at {hit} deg', flush=True)
