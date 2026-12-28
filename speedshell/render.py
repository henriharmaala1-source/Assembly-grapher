import pyvista as pv, glob, os, sys, numpy as np
pv.OFF_SCREEN = True; os.makedirs('fig', exist_ok=True); D = '/tmp/cad_rounded_square/'
def col(k):
    for a, c in dict(nose_cap='#a9d4e8', front='#d8452c', core='#2b2f36', tail='#d8452c', pod_cap='#d8452c', avionics='#8a8f98', battery='#3f6fb5', esc='#3c8a4e', board='#3c8a4e', camera='#1b1b1b', motor='#b9bdc4', spinner='#2b2f36', blade='#f2a33a').items():
        if k.startswith(a): return c
def load(D=D): return {os.path.basename(f)[:-4]: pv.read(f) for f in sorted(glob.glob(D+'*.stl'))}
def shot(name, items, pos, foc, up=(0, 0, 1), zoom=1., size=(1500, 950), par=False):
    p = pv.Plotter(off_screen=True, window_size=size); p.set_background('white')
    for m, c, o in items: p.add_mesh(m, color=c, opacity=o, smooth_shading=True, split_sharp_edges=True, feature_angle=35, specular=.35, specular_power=18)
    p.camera_position = [pos, foc, up]; p.camera.zoom(zoom); p.enable_anti_aliasing('ssaa'); p.parallel_projection = par; p.screenshot(f'fig/{name}.png'); p.close()
if __name__ == '__main__':
    M = load(); sh = lambda k: any(k.startswith(a) for a in ('nose_cap', 'front', 'core', 'tail', 'pod_cap')); f = (262, 0, 0)
    shot('hero', [(m, col(k), 1) for k, m in M.items()], (-420, -560, 330), f, zoom=1.35)
    shot('inside', [(m, col(k), .16 if sh(k) else 1) for k, m in M.items()], (120, -900, 420), f, zoom=1.75)
    ex = dict(nose_cap=-90, camera=-55, avionics_sled=-30, board=-30, front_shell_a=0, battery_front=0, front_shell_b=70, battery_rear=70, core=150, esc=150, motor=95, spinner=65, blade=65, tail_cone=230, pod_cap=230)
    shot('exploded', [(m.translate((next(v for a, v in ex.items() if k.startswith(a)), 0, 0)), col(k), .35 if k.startswith('front') else 1) for k, m in M.items()], (120, -1350, 600), (330, 0, 0), zoom=1.3, size=(1900, 900))
    N = load('/tmp/cad_round/'); up = lambda m, d: m.translate((0, 0, d)); shot('square_or_round', [(up(m, 165), col(k), 1) for k, m in M.items()]+[(up(m, -165), col(k), 1) for k, m in N.items()], (-520, -900, 420), f, zoom=.98, size=(1500, 1400))
