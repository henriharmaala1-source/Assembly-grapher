import sys, numpy as np, pyvista as pv, tempfile, os; from rover import *
pv.OFF_SCREEN = True; P = build(); os.makedirs('fig', exist_ok=True)
def mesh(s): f = tempfile.mktemp(suffix='.stl'); cq.exporters.export(s, f, tolerance=.08, angularTolerance=.2); r = pv.read(f); os.remove(f); return r
Q = {n: (mesh(q[0]), q[1]) for n, q in P.items()}
SOFT = ('tyre', 'slick', 'cover', 'tub', 'deck', 'hatch', 'mast', 'cradle', 'rimdrive', 'rimfree', 'hubcap')
def shot(fn, cam, zoom, off=lambda n: (0, 0, 0), hide=(), glass=(), ground=True):
    p = pv.Plotter(window_size=(1800, 1250), lighting='none'); p.set_background('white')
    for pos, k in (((300, 500, 700), .75), ((600, -300, 300), .35), ((-500, 200, 350), .35), ((0, 0, -500), .12)): p.add_light(pv.Light(position=pos, focal_point=(0, 0, 60), intensity=k, light_type='scene light'))
    for n, (m, c) in Q.items():
        k = n.split('_')[0]
        if k in hide or n in hide: continue
        metal = max(c)-min(c) < .06 and .55 < max(c) < .9
        p.add_mesh(m.translate(off(n)), color=c, opacity=.18 if k in glass else 1, smooth_shading=True, split_sharp_edges=True, ambient=.22, diffuse=.85, specular=.6 if metal else .15 if k in SOFT else .3, specular_power=25)
    if ground: p.add_mesh(pv.Disc((0, 0, -.5), 0, 260, (0, 0, 1), 1, 90), color='#e6e4df', ambient=.3)
    p.camera_position = cam; p.camera.zoom(zoom); p.enable_anti_aliasing('ssaa'); p.screenshot(fn); p.close()
which = sys.argv[1:]; do = lambda k: not which or k in which
A = [(430, 380, 300), (0, 0, 62), (0, 0, 1)]; loose = tuple({n.split('_')[0] for n in Q if n.startswith(('wire', 'usb', 'plug', 'coax'))}); C = ('cover', 'stop', 'switch')
if do('hero'): shot('fig/rover.png', A, 1.12)
if do('rear'): shot('fig/rover_rear.png', [(-430, 360, 270), (0, 0, 62), (0, 0, 1)], 1.12)
if do('inside'): shot('fig/rover_inside.png', [(-60, 420, 470), (-12, 8, 82), (0, 0, 1)], 1.75, hide=('cover', 'antenna', 'elrs_antenna', 'scr_antenna0', 'scr_antenna1', 'scr_cover0', 'scr_cover1', 'scr_cover2', 'scr_cover3'))
if do('drive'): shot('fig/rover_drive.png', [(150, 520, 260), (0, 30, 60), (0, 0, 1)], 1.35, glass=('tub',), hide=('tyre', 'slick', 'hubcap', 'rimdrive', 'rimfree'), ground=False)
def ex(n):
    p = n.split('_'); k = p[0]; sy = 1 if any(q in ('L', 'FL', 'RL') for q in p) or 'L' in p[-1] and k == 'b608' else -1; d = dict(motor=0, coupling=45, axle=45, rimdrive=80, rimfree=95, b608=70, hubcap=125, tyre=165, slick=165).get(k)
    if d is not None: return (0, sy*d, 0)
    return dict(tub=(0, 0, 0), battery=(0, 0, 60), hatch=(-60, 0, 0), xt60=(0, 0, 60), deck=(0, 0, 125), cover=(0, 0, 260), antenna=(0, 0, 290), stop=(0, 0, 300), switch=(-60, 0, 260), mast=(45, 0, 135), cradle=(75, 0, 160), d435i=(110, 0, 160)).get(k, (0, 0, 170))
if do('exploded'): shot('fig/rover_exploded.png', [(660, 600, 560), (0, 0, 130), (0, 0, 1)], .95, off=ex, hide=loose+('scr',), ground=False)
