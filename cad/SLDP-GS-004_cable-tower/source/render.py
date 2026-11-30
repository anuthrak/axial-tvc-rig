"""Preview renders of GS-004 + GS-005 on the GS-001 rig (matplotlib, no GUI)."""
import os, sys, importlib.util, numpy as np, cadquery as cq
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
here = os.path.dirname(os.path.abspath(__file__))
def load(name, path):
    s = importlib.util.spec_from_file_location(name, path); m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
T = load('T', os.path.join(here, 'SLDP-GS-004_cable_tower.py'))
S = load('S', os.path.join(here, '..', '..', 'SLDP-GS-005_arm-support', 'source', 'SLDP-GS-005_arm_support.py'))
G = T.GS1
P = 222.0
RO, NL = 39.3, 1.3 * 78.6
prof = [(RO, -20 - P), (RO, 530 - P)] + [(np.sqrt(max(((RO**2+NL**2)/(2*RO))**2 - x**2, 0)) + RO - (RO**2+NL**2)/(2*RO), 530 - P + x) for x in np.linspace(0, NL - 2, 12)[1:]] + [(0.5, 632 - P)]
rocket = cq.Workplane('XZ').polyline([(0, prof[0][1])] + prof + [(0, prof[-1][1])]).close().revolve(360, (0, 0, 0), (0, 1, 0))
blk = S.block().translate((-215, 0, G.ARM_Z[0] - S.GAP))
desk = T.box(-420, -60, -150, 170, -46, -40)
items = [(desk, '#d9d6cc', 0.35), (G.base(), '#f2f2f2', 1), (G.arm(), '#f2f2f2', 1), (G.outer_ring(), '#d23b3b', 1),
         (G.middle_ring(), '#d23b3b', 1), (rocket, '#c9a25a', 0.55), (blk, '#4a90d9', 1),
         (T.lower(), '#2f9e75', 1), (T.upper(), '#2f9e75', 1), (T.hook_arm(), '#1d6e52', 1)]
def tris(wp):
    v, f = wp.val().tessellate(0.6, 0.4); v = np.array([(p.x, p.y, p.z) for p in v]); return v[np.array(f)]
def draw(fn, elev, azim, lims, title):
    fig = plt.figure(figsize=(9, 9), dpi=130); ax = fig.add_subplot(111, projection='3d')
    for wp, c, a in items:
        t = tris(wp)
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); n /= (np.linalg.norm(n, axis=1)[:, None] + 1e-9)
        sh = 0.55 + 0.45 * np.clip(n @ np.array([0.3, -0.5, 0.8]), 0, 1)
        base = np.array(matplotlib.colors.to_rgb(c)); cols = np.clip(base[None] * sh[:, None], 0, 1)
        ax.add_collection3d(Poly3DCollection(t, facecolors=np.c_[cols, np.full(len(cols), a)], edgecolor='none'))
    (x0, x1), (y0, y1), (z0, z1) = lims
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_zlim(z0, z1); ax.set_box_aspect((x1 - x0, y1 - y0, z1 - z0))
    ax.view_init(elev, azim); ax.set_axis_off(); ax.set_title(title, fontsize=11)
    plt.tight_layout(); plt.savefig(fn, bbox_inches='tight'); plt.close(fig)
out = sys.argv[1] if len(sys.argv) > 1 else here
draw(os.path.join(out, 'gs004_overview.png'), 18, -62, ((-420, 100), (-150, 170), (-280, 440)), 'GS-004 cable tower + GS-005 arm support on the GS-001 rig (pivot 222)')
draw(os.path.join(out, 'gs004_foot_closeup.png'), 30, -125, ((-330, -150), (-60, 110), (-45, 90)), 'Foot in the +y clamp gap, adapter sleeve and support block')
