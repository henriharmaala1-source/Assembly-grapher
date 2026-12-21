import numpy as np, json, pyvista as pv, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, sys
pv.OFF_SCREEN = True; what = sys.argv[1:]; N = {'p10': 'Printed frame (PP-CF)', 'mk4s': 'Modified MK4, no braces', 'mk4': 'Stock MK4 (baseline)'}
CF_ = [(0, 2, 1), (0, 1, 3), (1, 2, 3), (0, 3, 2)]
def surf(d):
    e = d['e'][:, :4]; F = np.vstack([e[:, list(f)] for f in CF_]); own = np.tile(np.arange(len(e)), 4)
    _, i, c = np.unique(np.sort(F, 1), axis=0, return_index=True, return_counts=True); k = i[c == 1]; return F[k], own[k]
def poly(x, F): return pv.PolyData(x, np.hstack([np.full((len(F), 1), 3), F]).ravel())
def view(p, z=1.35): p.camera_position = [(420, -520, 380), (0, 0, 10), (0, 0, 1)]; p.camera.zoom(z*.8)
MODES = {'mk4': [0, 1, 4, 7], 'mk4s': [0, 1, 7, 8], 'p10': [0, 3, 4, 7]}
for t in what:
    d = np.load(f'/tmp/{t}.npz'); F, own = surf(d); x = d['x']
    p = pv.Plotter(shape=(2, 2), window_size=(1800, 1240), border=False)
    for j, m in enumerate(MODES[t]):
        p.subplot(j//2, j%2); U = d['U'][:, 6+m].reshape(-1, 3); a = np.linalg.norm(U, axis=1); s = poly(x+U*28/np.percentile(a, 99.5), F); s['a'] = a
        p.add_mesh(poly(x, F), color='#bbbbbb', opacity=.18); p.add_mesh(s, scalars='a', cmap='viridis', show_scalar_bar=False, smooth_shading=False); p.add_text(f"{d['f'][6+m]:.0f} Hz", font_size=14, color='black'); view(p)
    p.set_background('white'); p.screenshot(f'fig/modes_{t}.png'); p.close()
    p = pv.Plotter(shape=(1, 2), window_size=(1800, 700), border=False)
    for j, (c, tt) in enumerate((('max thrust, all motors', 'Max thrust, all motors'), ('arm-tip landing hit 200 N up', '200 N landing hit on one arm tip'))):
        p.subplot(0, j); u = d['u_'+c].reshape(-1, 3); fi = d['fi_'+c]; s = poly(x+u*(15 if j == 0 else 5), F); s.cell_data['utilisation'] = fi[own]
        p.add_mesh(s, scalars='utilisation', cmap='inferno_r', clim=(0, .05 if j == 0 else .3), scalar_bar_args=dict(title=f'fraction of strength ({"max thrust" if j == 0 else "landing"})', color='black', title_font_size=20, label_font_size=18)); p.add_text(tt, font_size=13, color='black'); view(p)
    p.set_background('white'); p.screenshot(f'fig/stress_{t}.png'); p.close()
