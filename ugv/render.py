import sys, numpy as np, pyvista as pv, tempfile, os; from rover import *
pv.OFF_SCREEN = True; P = build(); os.makedirs('fig', exist_ok=True)
def mesh(s): f = tempfile.mktemp(suffix='.stl'); cq.exporters.export(s, f, tolerance=.08, angularTolerance=.2); r = pv.read(f); os.remove(f); return r
Q = {n: (mesh(q[0]), q[1]) for n, q in P.items()}
def shot(fn, cam, zoom, off=lambda n: (0, 0, 0), hide=(), glass=(), ground=True):
    p = pv.Plotter(window_size=(1800, 1250)); p.set_background('white')
    for n, (m, c) in Q.items():
        if n.split('_')[0] in hide: continue
        p.add_mesh(m.translate(off(n)), color=c, opacity=.22 if n.split('_')[0] in glass else 1, smooth_shading=True, split_sharp_edges=True, specular=.25)
    if ground: p.add_mesh(pv.Disc((0, 0, -.5), 0, 260, (0, 0, 1), 1, 90), color='#e9e6df')
    p.camera_position = cam; p.camera.zoom(zoom); p.enable_anti_aliasing('ssaa'); p.screenshot(fn); p.close()
A = [(430, 380, 300), (0, 0, 65), (0, 0, 1)]
shot('fig/rover.png', A, 1.25); shot('fig/rover_inside.png', [(330, 330, 430), (0, 0, 60), (0, 0, 1)], 1.25, glass=('cover', 'deck', 'tub'))
def ex(n):
    k = n.split('_')[0]; sy = 1 if n[-1] == 'L' else -1; w = dict(motor=0, coupling=55, rim=85, tyre=135).get(k); d = dict(hatch=(-70, 0, 0), battery=(0, 0, 0), deck=(0, 0, 65), pi5=(0, 0, 110), skr=(0, 0, 110), buck=(0, 0, 110), cover=(0, 0, 175), mast=(45, 0, 85), cradle=(75, 0, 110), d435i=(130, 0, 110)).get(k, (0, 0, 0))
    return (0, sy*w, 0) if w is not None else d
shot('fig/rover_exploded.png', [(620, 560, 520), (0, 0, 120), (0, 0, 1)], 1.15, off=ex, ground=False)
shot('fig/rover_rear.png', [(-430, 330, 230), (0, 0, 65), (0, 0, 1)], 1.25)
