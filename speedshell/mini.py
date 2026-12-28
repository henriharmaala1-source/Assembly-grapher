"""Small display model, 1:3, rounded-square version, for a 180 mm printer (A1 mini). Two solid parts, no supports, glued together.
The two holes in the joint take short bits of 1.75 mm filament as optional pins."""
from cad import *; import pyvista as pv, zipfile
K = 1/3; O = 'cad/mini_a1/'; os.makedirs(O+'stl', exist_ok=True); s = Shell(PF); XC = 348.; o = G.MR*MM/math.sqrt(2); D = {}   # XC: flat joint, also the print bed for arms and pods
small = lambda w: cq.Workplane(obj=w.val().scale(K)); hole = lambda x1, x2, y=0, z=0, d=2.: cylx(x1, x2, d).translate((0, y, z))
G.ARM = dict(G.ARM, x=.345-s.x0/MM, sweep=0., cr=.076, ct=.072, te=.0012)                                                         # front edge moved to the joint plane so the arms start on the print bed; thicker rear edge
rear = s.solid(XC, s.L-1.5, 0, 16)
for a in around(armsolid(s)): rear = rear.union(a)
RP = G.POD['R']*MM; t0 = .19; xs = np.linspace(t0, 1, 14); LD = 28*(1-t0)                                                      # pod nose: the spinner curve, cut flat where it would start to need supports. Pods are 61 mm (full size) shorter than the real ones
pod_ = podsolid(s, XC+LD, s.x0+(G.POD['nose']+G.POD['cyl']+G.POD['tail'])*MM-1.5).union(at_pod(rev(XC+28*(xs-t0), RP*np.sqrt(1-(1-xs)**2))))
for a in around(pod_): rear = rear.union(a)
rear = small(rear.intersect(cq.Workplane('XY').box(400, 400, 400).translate((XC+200, 0, 0)))); c, q = XC*K, o*K
for y in (-4.5, 4.5): rear = rear.cut(hole(c-1, c+6, y))
D['rear'] = rear; f = small(s.solid(1., XC, 0, 16))
for y in (-4.5, 4.5): f = f.cut(hole(c-6, c+1, y))
D['body'] = f; m1 = (s.x0+30)*K
A = dict(D)
N = list(A); bad = [(a, b) for i, a in enumerate(N) for b in N[i+1:] if sum(z.Volume() for z in A[a].intersect(A[b]).solids().vals()) > .05]; print('clashes', bad or 'none')
QTY = dict(body=1, rear=1); mesh = {}; os.makedirs('/tmp/cad_mini', exist_ok=True)
for k, w in D.items():
    up = w.rotate((0, 0, 0), (0, 1, 0), -90 if k == 'rear' else 90); up = up.translate((0, 0, -up.val().BoundingBox().zmin)); fn = f'{O}stl/mini_{k}_x{QTY[k]}.stl'; stl_closed(up, fn); m = pv.read(fn).clean(tolerance=1e-4, absolute=True); assert m.n_open_edges == 0 and w.solids().size() == 1 and w.val().isValid(), k
    n = m.compute_normals(cell_normals=True, point_normals=False, auto_orient_normals=False, consistent_normals=False).cell_data['Normals']; a = m.compute_cell_sizes()['Area']; z = m.cell_centers().points[:, 2]; b = m.bounds; mesh[k] = (m.points-np.array([(b[0]+b[1])/2, (b[2]+b[3])/2, 0]), m.faces.reshape(-1, 4)[:, 1:])
    print(f'{k:10s} {b[1]-b[0]:.0f} x {b[3]-b[2]:.0f} x {b[5]-b[4]:.0f} mm, {w.val().Volume()/1000:.1f} cm3, on the bed {a[(n[:, 2] < -.99) & (z < .05)].sum():.0f} mm2, steep overhang {a[(n[:, 2] < -.72) & (z > .3)].sum():.0f} mm2')
for k, w in A.items(): cq.exporters.export(cq.Workplane(obj=w.val()), f'/tmp/cad_mini/{k}.stl', tolerance=.02, angularTolerance=.1)
P1 = [('rear', 105, 90), ('body', 40, 90)]; ob, it, box = [], [], []
for i, (k, x, y) in enumerate(P1, 1):
    p, t = mesh[k]; e = np.ptp(p, axis=0); box.append((k, x-e[0]/2, x+e[0]/2, y-e[1]/2, y+e[1]/2)); ob.append(f'<object id="{i}" type="model" name="{k}"><mesh><vertices>'+''.join('<vertex x="%.4f" y="%.4f" z="%.4f"/>' % tuple(v) for v in p)+'</vertices><triangles>'+''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(v) for v in t)+'</triangles></mesh></object>'); it.append(f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x} {y} 0"/>')
for i, a in enumerate(box):
    assert min(a[1], a[3]) > 5 and max(a[2], a[4]) < 175, a
    for b in box[i+1:]: assert a[2]+3 < b[1] or b[2]+3 < a[1] or a[4]+3 < b[3] or b[4]+3 < a[3], (a, b)
with zipfile.ZipFile(O+'mini_square_a1mini.3mf', 'w', zipfile.ZIP_DEFLATED) as z:
    h = '<?xml version="1.0" encoding="UTF-8"?>'; z.writestr('[Content_Types].xml', h+'<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    z.writestr('_rels/.rels', h+'<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    z.writestr('3D/3dmodel.model', h+'<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>'+''.join(ob)+'</resources><build>'+''.join(it)+'</build></model>')
print('plate ok, length %.0f mm' % ((s.L-2.5)*K), 'total cm3 %.0f' % sum(D[k].val().Volume()*n/1000 for k, n in QTY.items()))
