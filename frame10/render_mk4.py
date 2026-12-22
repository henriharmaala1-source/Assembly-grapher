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

# 100 Hz version
from export_mk4_100 import skin, core, hub, low as l2, belly as b2, top as t2
def shot100(fn, cam, zoom, gap):
    pl = pv.Plotter(window_size=(1800, 1250)); pl.set_background('white'); add = lambda s, c, o=1: pl.add_mesh(s, color=c, opacity=o, smooth_shading=True, split_sharp_edges=True, specular=.3); P = SAND['M']
    for s, z, g, c in ((l2, 0, 0, '#5b7f95'), (b2, -23, -120, '#5b7f95'), (t2, 38, 55, '#5b7f95'), (hub, -20, -75, '#d08a3a')): add(m(s).translate((0, 0, z+g*gap)), c)
    for s, z, g, c in ((skin, -1.5, -22, '#33373b'), (core, -18.5, -45, '#d08a3a'), (skin, -20, -75, '#33373b')):
        for a in (s, s.mirror('XZ'), s.mirror('YZ'), s.mirror('XZ').mirror('YZ')): add(m(a).translate((0, 0, z+g*gap)), c)
    for x, y in SO_: add(pv.Cylinder((x, y, 20.5+24*gap), (0, 0, 1), 3, 35), '#b9bec4')
    if not gap:
        for sx, sy in SD: add(pv.Cylinder((sx*P[0], sy*P[1], 16), (0, 0, 1), 18.7, 32), '#9aa1a8'); add(pv.Disc((sx*P[0], sy*P[1], 36), 0, 127, (0, 0, 1), 1, 90), '#7d8ea3', .14)
    pl.camera_position = cam; pl.camera.zoom(zoom); pl.enable_anti_aliasing('ssaa'); pl.screenshot(fn); pl.close()
shot100('fig/cad_mk4_100hz.png', [(430, 520, 400), (0, 0, 8), (0, 0, 1)], 1.05, 0)
shot100('fig/cad_mk4_100hz_exploded.png', [(430, 520, 330), (0, 0, -10), (0, 0, 1)], .95, 1)
