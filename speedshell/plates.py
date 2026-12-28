"""Mockup print plates (3MF, 256 mm bed) of the round version, plus a stand. python3 plates.py round"""
import zipfile, pyvista as pv; from cad import *
s = Shell(PF); O = 'cad/display/'; tip = s.L-1.5; top = tip-52                   # the tail stands 52 mm deep in the stand
cup = cylx(top, tip+3, 44).union(cylx(tip+3, tip+8, 170)).cut(s.solid(top-1, tip+.6, -.4, 14)); base = cup.edges('>X').chamfer(.6)
print('stand valid', base.val().isValid(), 'solids', base.solids().size(), 'overlap with tail mm3', round(sum(q.Volume() for q in base.intersect(s.solid(430, tip, 0, 14)).solids().vals()), 2))
st = base.rotate((0, 0, 0), (0, 1, 0), 90); st = st.translate((0, 0, -st.val().BoundingBox().zmin)); stl_closed(st, O+'stl/stand_x1.stl')
def tri(f): m = pv.read(f).clean(tolerance=1e-4, absolute=True).triangulate(); assert m.n_open_edges == 0, f; p = m.points-np.array([(m.bounds[0]+m.bounds[1])/2, (m.bounds[2]+m.bounds[3])/2, m.bounds[4]]); return p, m.faces.reshape(-1, 4)[:, 1:]
R_, D_ = 'cad/round/stl/', O+'stl/'
PL = {'plate_1_core': [(R_+'core_x1', 128, 128)],
      'plate_2_shells_and_caps': [(R_+'front_shell_a_x1', 50, 50), (R_+'front_shell_b_x1', 128, 50), (R_+'tail_cone_x1', 204, 50), (R_+'nose_cap_x1', 40, 120)]+[(R_+'pod_cap_x4', 90+40*k, 120) for k in range(4)]+[(D_+'motor_dummy_x4', 40+55*k, 185) for k in range(4)],
      'plate_3_propellers': [(D_+f'propeller_{"ab"[k > 1]}_x2', 128, 34+62*k) for k in range(4)], 'plate_4_stand': [(D_+'stand_x1', 128, 128)]}
for n, items in PL.items():
    ob, bi, box, seen = [], [], [], {}
    for f, x, y in items:
        p, t = tri(f+'.stl'); e = np.ptp(p, axis=0); box.append((x-e[0]/2, x+e[0]/2, y-e[1]/2, y+e[1]/2)); i = len(ob)+1
        ob.append(f'<object id="{i}" type="model" name="{os.path.basename(f)[:-3]}"><mesh><vertices>'+''.join('<vertex x="%.4f" y="%.4f" z="%.4f"/>' % tuple(q) for q in p)+'</vertices><triangles>'+''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(q) for q in t)+'</triangles></mesh></object>'); bi.append(f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x} {y} 0"/>')
    for i, a in enumerate(box):
        assert min(a[0], a[2]) > 5 and max(a[1], a[3]) < 251, (n, a)
        for b in box[i+1:]: assert a[1]+3 < b[0] or b[1]+3 < a[0] or a[3]+3 < b[2] or b[3]+3 < a[2], (n, a, b)
    with zipfile.ZipFile(f'{O}{n}.3mf', 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml', '<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr('_rels/.rels', '<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr('3D/3dmodel.model', '<?xml version="1.0" encoding="UTF-8"?><model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>'+''.join(ob)+'</resources><build>'+''.join(bi)+'</build></model>')
