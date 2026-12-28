"""Dummy motors and propellers for a display model. They fit both bodies. FOR SHOW ONLY: never spin a printed propeller from here."""
import os; from cad import *
s, P, B = build(PF); xm = s.st['motor']; o = G.MR*MM/math.sqrt(2); os.makedirs('cad/display/stl', exist_ok=True); D = {}
D['motor_dummy_x4'] = B['motor_1'].translate((0, -o, -o))
for q in np.radians([45, 135, 225, 315]): D['motor_dummy_x4'] = D['motor_dummy_x4'].cut(cylx(xm-9, xm+1, 2.7).translate((0, 9.5*math.cos(q), 9.5*math.sin(q))))      # same screw circle as the real motor
for n, k, y, z in (('propeller_a_x2', 1, o, o), ('propeller_b_x2', 2, -o, o)): D[n] = B[f'spinner_{k}'].union(B[f'blade_{k}a']).union(B[f'blade_{k}b']).cut(cylx(s.x0+10, s.x0+40, 5.3).translate((0, y, z))).translate((0, -y, -z))
for n, v in D.items():
    b = v.val().BoundingBox(); print(n, 'solids', v.solids().size(), 'valid', v.val().isValid(), 'size %.0f x %.0f x %.0f mm' % (b.xlen, b.ylen, b.zlen), '%.1f cm3' % (v.val().Volume()/1000)); up = v.rotate((0, 0, 0), (0, 1, 0), 90); u = up.val().BoundingBox(); up = up.translate((0, 0, -u.zmin)); stl_closed(up, f'cad/display/stl/{n}.stl')
pl = P['core']; m = D['motor_dummy_x4'].translate((0, o, o)); print('motor against core, overlap mm3', round(pl.intersect(m).val().Volume(), 2) if pl.intersect(m).solids().size() else 0)
