"""Checks: orthotropic cantilever and free beam against theory, and against CalculiX."""
import numpy as np, cadquery as cq, subprocess, re, os, tempfile
from fem import *
Cpp = ortho_C(10300, 1470, 1470, .35, .35, .4, 800, 800, 525)
b, h, L = 12., 10., 200.
box = cq.Workplane().box(L, b, h, centered=(False, True, True)); mesh = mesh_shape(box, 5)
def mk(C, rho=1.07e-9, a=0): m = Model(); m.add('b', mesh, C, rho, a); return m
m = mk(Cpp).build(); fix = m.nodes_in('b', lambda x: x[:, 0] < 1e-6); tip = m.nodes_in('b', lambda x: x[:, 0] > L-1e-6)
F = {('node', n): np.array([0, 0, 10./len(tip)]) for n in tip}; u = m.static(F, fix).reshape(-1, 3)
I = b*h**3/12; th = 10*L**3/3/10300/I+10*L/(5/6*800*b*h); print('tip', u[tip, 2].mean(), 'Timoshenko', th); assert abs(u[tip, 2].mean()/th-1) < .02
f, _ = m.modes(4, fixed=fix); fth = 1.8751**2/2/np.pi*np.sqrt(10300*b**3*h/12/(1.07e-9*b*h*L**4)); fz = 1.8751**2/2/np.pi*np.sqrt(10300*I/(1.07e-9*b*h*L**4))
print('f1', f[:2], 'Euler', fz, fth); assert abs(f[0]/fz-1) < .03
f, _ = m.modes(8); print('free', f[:8]); assert f[5] < 1 and f[6] > 50
# inertia relief: free beam pulled at one end -> peak axial force F at the end, ~F/2 mid-span
u = m.static({('node', n): np.array([100./len(tip), 0, 0]) for n in tip}); s = m.stress('b', u); xc = m.x[mesh[1][:, :4]].mean(1)[:, 0]; mid = abs(xc-100) < 8
print('mid stress', s[mid, 0].mean(), 'theory', 50/b/h, 'acc', m.acc[0], 100/m.mass); assert abs(s[mid, 0].mean()*b*h/50-1) < .05
# material turned 30 deg vs CalculiX, clamped modes with a tip mass free model
a = np.deg2rad(30); m = mk(Cpp, a=a).build(); f, _ = m.modes(4, fixed=fix)
x, e = mesh; d = tempfile.mkdtemp(); C = m.parts['b']['C']
o = [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]             # gmsh -> Abaqus C3D10
with open(d+'/a.inp', 'w') as g:
    g.write('*NODE,NSET=ALL\n'+''.join(f'{i+1},{p[0]:.9g},{p[1]:.9g},{p[2]:.9g}\n' for i, p in enumerate(x)))
    g.write('*ELEMENT,TYPE=C3D10,ELSET=E\n'+''.join(f'{i+1},'+','.join(str(q[k]+1) for k in o)+'\n' for i, q in enumerate(e)))
    g.write('*NSET,NSET=FIX\n'+''.join(f'{n+1},\n' for n in fix))
    g.write('*MATERIAL,NAME=M\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n10300,1470,1470,.35,.35,.4,800,800\n525\n*DENSITY\n1.07e-9\n')
    g.write(f'*ORIENTATION,NAME=OR\n{np.cos(a)},{np.sin(a)},0,{-np.sin(a)},{np.cos(a)},0\n*SOLID SECTION,ELSET=E,MATERIAL=M,ORIENTATION=OR\n*BOUNDARY\nFIX,1,3\n*STEP\n*FREQUENCY\n4\n*END STEP\n')
subprocess.run(['ccx', 'a'], cwd=d, capture_output=True); t = open(d+'/a.dat').read()
fc = [float(l.split()[3]) for l in t.splitlines() if re.match(r'\s+[1-4]\s+[\d.]+E', l)][:4]
print('mine', f, 'ccx', fc); assert np.allclose(f, fc, rtol=2e-3)
# tie + rigid mass: two half beams glued, tip mass
m = Model(); hb = mesh_shape(cq.Workplane().box(L/2, b, h, centered=(False, True, True)), 5); C = iso_C(70000, .3)
m.add('p', hb, C, 2.7e-9); hb2 = mesh_shape(cq.Workplane().box(L/2, b, h, centered=(False, True, True)), 3.7)
m.add('q', hb2, C, 2.7e-9, xf=lambda x: x+[L/2, 0, 0]); print('tie gap', m.tie(m.nodes_in('q', lambda x: abs(x[:, 0]-L/2) < 1e-6), 'p'))
m.ref('M', [L, 0, 0], 1e-4, [1e-3]*3, m.nodes_in('q', lambda x: x[:, 0] > L-1e-6), True); m.build()
f, _ = m.modes(2, fixed=m.nodes_in('p', lambda x: x[:, 0] < 1e-6)); mb = 2.7e-9*b*h*L; th = np.sqrt(3*70000*I/L**3/(1e-4+.2357*mb))/2/np.pi
print('tied tip mass', f[0], 'Rayleigh', th); assert abs(f[0]/th-1) < .02
print('ALL OK')
