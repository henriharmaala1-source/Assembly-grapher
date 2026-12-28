"""Speed picture of a duct run.   python3 ductview.py out.png case [case ...]"""
import sys, os, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, axi, ductpod as D
def panel(ax, n, xl, yl, t=None):
    c = '/tmp/duct/'+n; t = t or max(int(q) for q in os.listdir(c) if q.isdigit()); m = np.load(c+'/flat.npz'); U = axi.field(c, t, 'U', len(m['cor'])); X, C = m['X']*1e3, m['C']; cor = m['cor']*1e3; k = (cor[:, 0] > xl[0]-3) & (cor[:, 0] < xl[1]+3) & (cor[:, 1] < yl[1]+3); tri = np.vstack([C[k][:, :3], C[k & (C[:, 3] >= 0)][:, [0, 2, 3]]]); val = np.r_[np.hypot(U[k, 0], U[k, 1]), np.hypot(U[k & (C[:, 3] >= 0), 0], U[k & (C[:, 3] >= 0), 1])]/180
    h = ax.tripcolor(X[:, 0], X[:, 1], tri, facecolors=val, cmap='viridis', vmin=0, vmax=1.4, rasterized=True); ax.set_xlim(*xl); ax.set_ylim(*yl); ax.set_aspect('equal'); ax.set_facecolor('#d8dade'); ax.set_title(f'{n} (step {t})', loc='left', fontsize=10); return h
if __name__ == '__main__':
    N = sys.argv[2:]; f, A = plt.subplots(len(N), 2, figsize=(16, 3.6*len(N)), squeeze=False, gridspec_kw=dict(width_ratios=[2.2, 1]))
    for a, n in zip(A, N): h = panel(a[0], n, (-26, 75), (0, 32)); panel(a[1], n, (-9, 3), (10, 22))
    f.colorbar(h, ax=A[:, 1].tolist(), label='speed / flight speed'); f.savefig(sys.argv[1], dpi=80, bbox_inches='tight')
