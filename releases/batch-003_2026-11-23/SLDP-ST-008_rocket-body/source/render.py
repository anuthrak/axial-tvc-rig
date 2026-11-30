import trimesh, numpy as np, matplotlib, importlib.util
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
spec = importlib.util.spec_from_file_location('N', 'SLDP-ST-008_nose_ballast.py'); N = importlib.util.module_from_spec(spec); spec.loader.exec_module(N)
fig = plt.figure(figsize=(14, 7.6))
ax = fig.add_axes([0.03, 0.08, 0.42, 0.85])
def sec(path, col):
    m = trimesh.load(path); p = m.section([1, 0, 0], [0, 0, 0]); p2, T = p.to_2D(normal=[1, 0, 0])
    for poly in p2.polygons_full:
        for ring, c in [(poly.exterior, col)] + [(h, 'white') for h in poly.interiors]:
            xy = np.array(ring.coords); w = trimesh.transform_points(np.c_[xy, np.zeros(len(xy))], T)
            ax.fill(w[:, 1], w[:, 2], color=c, ec='#1d3557', lw=0.6)
sec('rocketframe_E-nose-cone-ballast.stl', '#d9dee6'); sec('rocketframe_E2-ballast-cap.stl', '#9cc3e6')
z = N.Z_SPLIT
for k in range(5): ax.add_patch(Rectangle((-12.1, z + 0.2 + k * 1.8), 24.2, 1.75, fc='#c0c0c0', ec='#777', lw=0.5))
ax.text(0, z + 5, '5 quarters\n28 g', ha='center', va='center', fontsize=8)
for zz, t in ((z, 'split: cap seats here'), (z + N.SPIG_H, 'thread: pitch 3, ~3 turns'), (N.TIP_Z, 'tip')):
    ax.axhline(zz, color='#c1121f', lw=0.4, ls='--'); ax.text(26, zz, t, fontsize=8.5, va='center')
ax.annotate('cap (E2): unscrew\nlike a bottle cap', xy=(14, z + 20), xytext=(26, z + 24), fontsize=8.5, arrowprops=dict(arrowstyle='-', lw=0.6))
ax.annotate('cup: Ø24.6, holds a\n13.5 mm stack of coins', xy=(-12, z + 4), xytext=(-62, z + 12), fontsize=8.5, arrowprops=dict(arrowstyle='-', lw=0.6))
ax.annotate('floor on the centre column\n+ 45° cone: no supports', xy=(-8, z - 2), xytext=(-62, z - 14), fontsize=8.5, arrowprops=dict(arrowstyle='-', lw=0.6))
ax.set_xlim(-65, 75); ax.set_ylim(z - 40, N.TIP_Z + 5); ax.set_aspect('equal'); ax.axis('off')
ax.set_title('Nose tip, section (rocket z from the tail)', fontsize=11)
# calibration chart
a2 = fig.add_axes([0.55, 0.14, 0.42, 0.72])
M, zcg, zw = 650.0, 222.0, z + 6.0
g = np.linspace(0, 40, 81); d = g * (zw - zcg) / (M + g)
a2.plot(g, d, color='#2a6fdb', lw=2)
a2.axhspan(0, 10, color='#2a9d8f', alpha=0.08); a2.text(1, 9.2, 'TVC can hold it (~10 mm at 8°, 220 g)', fontsize=9, color='#2a9d8f')
for gg, lab in ((2.5, 'penny'), (5.0, 'nickel'), (5.67, 'quarter')):
    a2.plot(gg, gg * (zw - zcg) / (M + gg), 'o', color='#e76f51'); a2.text(gg + 0.6, gg * (zw - zcg) / (M + gg) - 0.9, lab, fontsize=8.5)
a2.set_xlabel('weight in the cup (g)'); a2.set_ylabel('CG moves up by (mm)')
a2.set_title(f'Calibration: ~{(zw - zcg) / M:.2f} mm per gram (rocket ~{M:.0f} g, CG ~{zcg:.0f})', fontsize=11)
a2.grid(alpha=0.25); a2.set_xlim(0, 40); a2.set_ylim(0, 22)
plt.savefig('nose_ballast_preview.png', dpi=120)
