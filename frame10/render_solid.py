from frames import *; import pyvista as pv, tempfile, os
pv.OFF_SCREEN = True; p = MK4F; R = np.hypot(p['X'], p['Y'])
def m(n): s = cq.importers.importStep(f'cad/mk4_solid8/{n}.step'); f = tempfile.mktemp(suffix='.stl'); cq.exporters.export(s, f, tolerance=.05, angularTolerance=.15); r = pv.read(f); os.remove(f); return r
A, B, M, T = [m(n) for n in ('arm_x4_8mm', 'bottom_plate_3mm', 'mid_plate_3mm', 'top_plate_3mm')]; pl = pv.Plotter(window_size=(1800, 1150)); pl.set_background('white')
add = lambda s, c, o=1: pl.add_mesh(s, color=c, opacity=o, smooth_shading=True, split_sharp_edges=True)
for s, z in ((B, -3), (M, 8), (T, 46)): add(s.translate((0, 0, z)), '#4a5058')
for x, y in mk_so(p): add(pv.Cylinder((x, y, 28.5), (0, 0, 1), 2.5, 35), '#c4c9ce')
for q in mk_angles(p): add(A.rotate_z(np.rad2deg(q), inplace=False), '#25282b'); x, y = R*np.cos(q), R*np.sin(q); add(pv.Cylinder((x, y, 24), (0, 0, 1), 18.7, 32), '#8a3b2e'); add(pv.Disc((x, y, 44), 0, 127, (0, 0, 1), 1, 90), '#7d8ea3', .16)
pl.camera_position = [(430, -540, 420), (0, 0, 12), (0, 0, 1)]; pl.camera.zoom(1.05); pl.enable_anti_aliasing('ssaa'); pl.screenshot('fig/cad_mk4_solid8.png')
