import sys; sys.argv = sys.argv[:1]; from mk4real import *; import pyvista as pv, tempfile, os
pv.OFF_SCREEN = True
def m(s): f = tempfile.mktemp(suffix='.stl'); cq.exporters.export(s, f, tolerance=.05, angularTolerance=.15); r = pv.read(f); os.remove(f); return r
A = new_arm(NEW, True); M = NEW['M']
plates = [(m(eared('low', NEW, True)), 0, 0), (m(eared('belly', NEW, True)), -11, -45), (m(flat('top', 3.)), 38, 55)]; arms = [m(a) for a in (A, A.mirror('XZ'), A.mirror('YZ'), A.mirror('XZ').mirror('YZ'))]
def shot(fn, cam, zoom, gap=0, motors=True, par=False):
    pl = pv.Plotter(window_size=(1800, 1250)); pl.set_background('white'); add = lambda s, c, o=1: pl.add_mesh(s, color=c, opacity=o, smooth_shading=True, split_sharp_edges=True, specular=.3)
    for s, z, g in plates: add(s.translate((0, 0, z+g*gap)), '#5b7f95')
    for a in arms: add(a.translate((0, 0, -8-18*gap)), '#33373b')
    for x, y in SO_: add(pv.Cylinder((x, y, 20.5+24*gap), (0, 0, 1), 3, 35), '#c98a3c')
    if motors:
        for sx, sy in SD: add(pv.Cylinder((sx*M[0], sy*M[1], 16), (0, 0, 1), 18.7, 32), '#9aa1a8'); add(pv.Disc((sx*M[0], sy*M[1], 36), 0, 127, (0, 0, 1), 1, 90), '#7d8ea3', .14)
    pl.camera_position = cam
    if par: pl.enable_parallel_projection()
    pl.camera.zoom(zoom); pl.enable_anti_aliasing('ssaa'); pl.screenshot(fn); pl.close()
shot('fig/cad_mk4_light.png', [(430, 520, 400), (0, 0, 8), (0, 0, 1)], 1.05)
shot('fig/cad_mk4_light_top.png', [(0, 0, 900), (0, 0, 0), (0, 1, 0)], 1.35, motors=False, par=True)
shot('fig/cad_mk4_light_exploded.png', [(430, 520, 330), (0, 0, 15), (0, 0, 1)], .98, gap=1, motors=False)
