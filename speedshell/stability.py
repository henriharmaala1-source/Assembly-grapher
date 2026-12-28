"""Is the drone stable by itself, like an arrow? Compares where the side force acts (3D CFD at 2 degrees) with the balance point (CAD).   python3 stability.py square|round"""
import sys, json, numpy as np, trimesh, os, glob; import pyvista as pv; from axi import RHO
def centre_of_pressure(case, U=180.):
    r = pv.OpenFOAMReader(case+'/a.foam'); r.set_active_time_value(r.time_values[-1]); r.cell_to_point_creation = False; r.enable_all_patch_arrays(); B = r.read()['boundary']; o, F, M = {}, 0, 0
    for k in ('body', 'arm', 'pod'):                             # pressure only: it makes nearly all of the side force
        P = B[k].compute_normals(cell_normals=True, point_normals=False, consistent_normals=False, auto_orient_normals=False); c, n, S = P.cell_centers().points, np.asarray(P['Normals']), np.asarray(P.compute_cell_sizes(length=False, volume=False)['Area']); out = np.sign((c[:, 0]*n[:, 0]*S).sum()+(c[:, 1]*n[:, 1]*S).sum()); f = -RHO*np.asarray(P['p'])[:, None]*n*out*S[:, None]*2; fz = f[:, 2].sum(); m = (c[:, 0]*f[:, 2]-c[:, 2]*f[:, 0]).sum(); o[k] = (float(fz), float(m/fz*1e3)); F += fz; M += m
    return M/F*1e3, float(F), o
def balance(kind):
    D = f'/tmp/cad_{kind}/'; bought = dict(battery=500, camera=8, motor=113.1, esc=45, board=9, spinner=14); m = x = 0
    for f in glob.glob(D+'*.stl'):
        n = os.path.basename(f)[:-4]; g = trimesh.load(f); b = next((v for k, v in bought.items() if n.startswith(k)), None)
        if n.startswith('blade'): b = 2.
        w = b if b is not None else abs(g.volume)*1.30e-3*(.75 if 'core' in n else 1); m += w; x += w*(g.center_mass[0] if g.is_watertight else g.centroid[0])
    return x/m, m
if __name__ == '__main__':
    k = sys.argv[1]; cp, F, o = centre_of_pressure(f'/tmp/c3/half_{k}_2'); cg, m = balance('rounded_square' if k == 'square' else k); print(k, 'side force %.1f N at %.0f mm from the nose' % (F, cp), {a: (round(b[0], 1), round(b[1])) for a, b in o.items()}, '| balance point %.0f mm, %.0f g' % (cg, m), '| margin %.0f mm' % (cp-cg)); json.dump(dict(cp_mm=cp, force_N=F, parts=o, cg_mm=cg, mass_g=m), open(f'results/stability_{k}.json', 'w'), indent=1)
