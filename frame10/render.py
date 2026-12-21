import pyvista as pv, numpy as np, cadquery as cq, tempfile, os; from frames import *
pv.OFF_SCREEN = True
def m(s, tol=.08): f = tempfile.mktemp(suffix='.stl'); cq.exporters.export(s, f, tolerance=tol, angularTolerance=.15); r = pv.read(f); os.remove(f); return r
imp = lambda f: cq.importers.importStep('cad/'+f+'.step'); O = (0, 0, 0); Z = (0, 0, 1)
def scene(items, fn, zoom=1.05):
    p = pv.Plotter(window_size=(1800, 1150)); p.set_background('white')
    for s, c, o in items: p.add_mesh(s, color=c, opacity=o, smooth_shading=True, split_sharp_edges=True, specular=.25)
    p.camera_position = [(430, -540, 420), (0, 0, 12), Z]; p.camera.zoom(zoom); p.enable_anti_aliasing('ssaa'); p.screenshot(fn); p.close()
def motor(x, y, z): return [(pv.Cylinder((x, y, z+16), Z, 18.7, 32, 60), '#8a3b2e', 1), (pv.Disc((x, y, z+36), 0, 127, Z, 1, 100), '#7d8ea3', .16)]
A, B, T_ = [m(imp('p10_printed/'+k)) for k in ('arm_x4', 'bottom_plate', 'top_plate')]; it = [(B.translate((0, 0, -5)), '#3f7896', 1), (T_.translate((0, 0, P10['H'])), '#3f7896', 1)]
for q in (45, 135, 225, 315): it.append((A.rotate_z(q, inplace=False), '#2e3236', 1)); it += motor(P10['R']*np.cos(np.deg2rad(q)), P10['R']*np.sin(np.deg2rad(q)), P10['H1'])
scene(it, 'fig/cad_p10.png')
p = MK4S; k = 'mk4_modified/'; S1, C, B, M, H, T_ = [m(imp(k+n)) for n in ('arm_skin_x8_1.5mm_carbon', 'arm_core_x4_printed', 'bottom_plate_3mm_carbon', 'mid_plate_3mm_carbon', 'hub_spacer_printed', 'top_plate_1.5mm_carbon')]
it = [(B.translate((0, 0, -3)), '#2e3236', 1), (M.translate((0, 0, 20)), '#2e3236', 1), (H, '#d08a3a', 1), (T_.translate((0, 0, 58)), '#2e3236', 1)]
for x in (25, 66):
    for a in (1, -1):
        for b in (1, -1): it.append((pv.Cylinder((a*x, b*22, 40.5), Z, 2.5, 35), '#b9bec4', 1))
for q in mk_angles(p):
    d = np.rad2deg(q)
    for s, z, c in ((S1, 0, '#2e3236'), (C, 1.5, '#d08a3a'), (S1, 18.5, '#2e3236')): it.append((s.rotate_z(d, inplace=False).translate((0, 0, z)), c, 1))
    R = np.hypot(p['X'], p['Y']); it += motor(R*np.cos(q), R*np.sin(q), 20)
scene(it, 'fig/cad_mk4s.png')

# exploded arm: shows the hollow core
scene([(S1.translate((-110, 0, 45)), '#2e3236', 1), (C.translate((-110, 0, 15)), '#d08a3a', 1), (S1.translate((-110, 0, -15)), '#2e3236', 1)], 'fig/cad_mk4s_arm.png', 2.9)
