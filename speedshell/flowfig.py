"""Picture of the solved flow: surface pressure on the whole aircraft, air speed in the plane through two pods. python3 flowfig.py /tmp/c3/final"""
import sys; from cfd3d import *; import pyvista as pv
pv.OFF_SCREEN = True; Q = ['body', 'arm', 'pod']; o, D, V = drag(sys.argv[1], Q, 180., detail=True); p = pv.Plotter(off_screen=True, shape=(2, 1), window_size=(1700, 1500), border=False); p.set_background('white'); sb = dict(vertical=False, height=.07, width=.36, position_x=.32, position_y=.03, title_font_size=24, label_font_size=20, color='black')
p.subplot(0, 0); first = True
for k in Q:
    m = D[k].cell_data_to_point_data(); [m.point_data.remove(n) for n in ('Normals',) if n in m.point_data]
    for a in (1, -1):
        for b in (1, -1): q = m.copy(); q.points = q.points*[1, a, b]; p.add_mesh(q, scalars='Cp', cmap='RdBu_r', clim=(-.6, .6), ambient=.75, diffuse=.25, smooth_shading=False, show_scalar_bar=first, scalar_bar_args=dict(title='Surface pressure (blue = suction, red = push)', **sb)); first = False
p.camera_position = [(-.35, -.62, .34), (.27, 0, -.01), (0, 0, 1)]; p.camera.zoom(1.5); p.subplot(1, 0)
s = V.cell_data_to_point_data().slice(normal=(0, 1, -1), origin=(0, 0, 0)); s['v'] = np.linalg.norm(s['U'], axis=1)/180.
for a in (1, -1): q = s.copy(); q.points = q.points*[1, a, a]; p.add_mesh(q, scalars='v', cmap='viridis', clim=(0, 1.2), show_scalar_bar=a > 0, scalar_bar_args=dict(title='Air speed / flight speed', **sb))
p.camera_position = [(.29, -2, 2), (.29, 0, 0), (0, 1, 1)]; p.parallel_projection = True; p.camera.parallel_scale = .175; p.enable_anti_aliasing('ssaa'); p.screenshot('fig/flow.png')
