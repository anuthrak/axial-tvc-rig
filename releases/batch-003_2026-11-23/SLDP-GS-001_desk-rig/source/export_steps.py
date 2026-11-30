"""Writes SLDP-GS-001_desk_rig_assembly.step (rig only) and SLDP-GS-001_desk_rig_with_rocket.step (rig + rocket +
simple screws) in rocket coordinates: Z up, 0 at the rocket tail, pivot at P_Z (nominal 247).
Needs the SLDP-ST-008 body model (body_model.py) and the SLDP-AV-001 sled model: set SLDP_BODY_MODEL / SLDP_SLED_MODEL."""
import os, sys, importlib.util, cadquery as cq
here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('rig', os.path.join(here, 'SLDP-GS-001_desk_rig.py'))
R = importlib.util.module_from_spec(spec); spec.loader.exec_module(R)
C = lambda r, g, b: cq.Color(r, g, b)
SS, BLK, GRY, DRK, BLU, STL = C(.84, .86, .89), C(.13, .13, .14), C(.6, .62, .65), C(.25, .25, .27), C(.16, .42, .86), C(.55, .55, .58)
P = R.parts()
names = {'1_collar_half_a': '1 Collar half A', '1_collar_half_b': '1 Collar half B', '2_knob': '2 Clamp knob',
         '3_middle_ring': '3 Middle ring', '4_outer_ring': '4 Outer ring + stub', '5_arm': '5 Arm', '6_base': '6 Base'}
zm = (R.Z_B0 + R.Z_B1) / 2
def rig_asm():
    rg = cq.Assembly(name='Desk rig SLDP-GS-001 rev C', loc=cq.Location(cq.Vector(0, 0, R.P_Z)))
    for k, nm in names.items():
        wp = P[k]
        if k == '2_knob': wp = wp.rotate((0, 0, 0), (0, 1, 0), -90).translate((R.SPLIT_GAP / 2 + R.LUG_T[0] + 3.0, -R.SCREW_R, zm))
        rg.add(wp, name=nm, color=BLU if k[0] in '12' else GRY)
    hw = cq.Assembly(name='Hardware (M3 x 12, simplified)')
    xh = R.x_mb + R.ENGAGE; yh = R.y_mb + R.GAP + R.ENGAGE
    def screw(p0, d, name):
        s = cq.Workplane(cq.Plane(origin=p0, xDir=(0, 0, 1) if abs(d[2]) < 0.5 else (1, 0, 0), normal=d)).circle(2.75).extrude(3.0)
        s = s.union(cq.Workplane(cq.Plane(origin=p0, xDir=(0, 0, 1) if abs(d[2]) < 0.5 else (1, 0, 0), normal=tuple(-c for c in d))).circle(1.5).extrude(R.SCREW_L))
        hw.add(s, name=name, color=STL)
    screw((xh, 0, 0), (1, 0, 0), 'Pivot screw inner +X'); screw((-xh, 0, 0), (-1, 0, 0), 'Pivot screw inner -X')
    screw((0, yh, 0), (0, 1, 0), 'Pivot screw outer +Y'); screw((0, -yh, 0), (0, -1, 0), 'Pivot screw outer -Y')
    screw((R.SPLIT_GAP / 2 + R.LUG_T[0], -R.SCREW_R, zm), (1, 0, 0), 'Clamp screw')
    rg.add(hw)
    return rg
a = cq.Assembly(name='SLDP-GS-001 desk rig rev C'); a.add(rig_asm())
a.save(os.path.join(here, 'SLDP-GS-001_desk_rig_assembly.step')); print('assembly ok')
bm = os.environ.get('SLDP_BODY_MODEL', '/home/claude/work/cover'); sm = os.environ.get('SLDP_SLED_MODEL', '/home/claude/work/av001/source')
sys.path.insert(0, bm); sys.path.insert(0, sm)
import body_model as BM, avionics_sled as AV
parts, _ = BM.build()
w = cq.Assembly(name='SLDP-GS-001 desk rig rev C with rocket')
rk = cq.Assembly(name='Rocket SLDP-ST-008')
for k, col in (('A_lower_body', SS), ('C1_coupler', SS), ('B_avionics_bay', SS), ('G_bay_door', SS),
               ('C2_interstage_coupler', SS), ('D_upper_body', BLK), ('E_nose_cone', BLK)):
    rk.add(parts[k], name=k.replace('_', ' ', 1), color=col)
for i, ang in enumerate(BM.GF_ANGLES):
    rk.add(parts['H_grid_fin'].rotate((0, 0, 0), (0, 0, 1), ang - BM.GF_ANGLES[0]), name=f'H grid fin {i + 1}', color=BLK)
rk.add(AV.build().translate((0, 0, BM.SLED_Z0)), name='Avionics sled SLDP-AV-001', color=C(.2, .45, .75))
w.add(rk); w.add(rig_asm())
w.save(os.path.join(here, 'SLDP-GS-001_desk_rig_with_rocket.step')); print('with rocket ok')
