import sys; sys.argv = sys.argv[:1]; from mk4real import *; import pyvista as pv, tempfile, os
pv.OFF_SCREEN = True; pl = pv.Plotter(window_size=(1800, 1150)); pl.set_background('white')
def m(s): f = tempfile.mktemp(suffix='.stl'); cq.exporters.export(s, f, tolerance=.05, angularTolerance=.15); r = pv.read(f); os.remove(f); return r
add = lambda s, c, o=1: pl.add_mesh(s, color=c, opacity=o, smooth_shading=True, split_sharp_edges=True)
A = new_arm(NEW, True); M = NEW['M']
for s, z in ((eared('low', NEW, True), 0), (eared('belly', NEW, True), -11), (flat('top', 3.), 38)): add(m(s).translate((0, 0, z)), '#4a5058')
for a in (A, A.mirror('XZ'), A.mirror('YZ'), A.mirror('XZ').mirror('YZ')): add(m(a).translate((0, 0, -8)), '#25282b')
for x, y in SO_: add(pv.Cylinder((x, y, 20.5), (0, 0, 1), 3, 35), '#c4c9ce')
for sx, sy in SD: add(pv.Cylinder((sx*M[0], sy*M[1], 16), (0, 0, 1), 18.7, 32), '#8a3b2e'); add(pv.Disc((sx*M[0], sy*M[1], 36), 0, 127, (0, 0, 1), 1, 90), '#7d8ea3', .16)
pl.camera_position = [(540, 430, 420), (0, 0, 8), (0, 0, 1)]; pl.camera.zoom(1.05); pl.enable_anti_aliasing('ssaa'); pl.screenshot('fig/cad_mk4_light.png')
