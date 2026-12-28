"""Pegs for the two-part mini. Holes are 2.0 mm wide and 6 mm deep on each side. Printed lying down, with flats top and bottom."""
from cad import *; import trimesh
O = 'cad/mini_a1/'; S = trimesh.Scene()
for r, (n, d, L) in enumerate((('snug', 1.8, 11.), ('loose', 1.6, 10.))):
    p = cq.Workplane('YZ').circle(d/2).extrude(L).faces('<X or >X').chamfer(.3).intersect(cq.Workplane('XY').box(40, 10, .8*d)); p = p.translate((-L/2, 0, .4*d)); f = f'{O}stl/mini_peg_{n}_x2.stl'; stl_closed(p, f); m = trimesh.load(f); m.merge_vertices(); assert m.is_watertight and p.solids().size() == 1
    both = 12-L; print(n, m.extents.round(2), 'length to spare in the holes %.1f mm' % both, 'gap across %.1f mm' % (2-d))
    for k in range(4): S.add_geometry(m, node_name=f'{n}_{k}', geom_name=f'peg_{n}', transform=trimesh.transformations.translation_matrix((75+30*r, 75+10*k, 0)))
S.export(O+'mini_pegs.3mf'); q = trimesh.load(O+'mini_pegs.3mf'); print(len(q.graph.nodes_geometry), 'pegs on the plate', q.bounds.round(1).tolist())
for part, s in (('body', 1), ('rear', 1)):                                        # the holes really are there in the printed files
    m = trimesh.load(f'{O}stl/mini_{part}_x1.stl'); c = m.section(plane_origin=(0, 0, 3), plane_normal=(0, 0, 1)); print(part, 'round holes 3 mm above the bed:', [(e.round(2).tolist()) for e in (np.ptp(l, axis=0)[:2] for l in c.discrete) if max(e) < 3])
