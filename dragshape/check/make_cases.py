"""Collect outlines and CFD drag from the speedshell runs, to test the browser solver against. python3 make_cases.py"""
import json, os, sys, numpy as np; D = os.path.dirname(os.path.abspath(__file__)); S = os.path.join(D, '../../speedshell'); sys.path.insert(0, S); os.chdir(S)
from shapeopt import Problem; from fineness import shape
C = []
def add(n, x, r, U, cda, src):                                   # outline thinned to 160 points along the arc
    if not np.isfinite(cda): return
    s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(r)))]; u = np.linspace(0, 1, 160); u = (.35*u+.65*(1-np.cos(np.pi*u))/2)*s[-1]; X, R = np.interp(u, s, x), np.interp(u, s, r); C.append(dict(name=n, set=src, U=U, x=[round(float(a)*1e3, 4) for a in X], r=[round(float(a)*1e3, 4) for a in R], CdA=float(cda)))
for t in ('pod', 'round_body'):
    q = json.load(open(f'results/shapeopt_{t}.json')); P = Problem(q['spec'])
    for i, (z, y) in enumerate(zip(q['Z'], q['y'])): add(f'{t}{i}', *P.profile(np.array(z), 300), 180., y if y is not None else np.nan, t)
f = json.load(open('results/fineness.json'))
for o in f['runs']: add(f"{o['style']}{o['ld']}", *shape(o['ld'], o['style'], f['volume_cm3']*1e-6), 180., o['CdA_mm2'] if o['drift'] < .003 else np.nan, 'fineness')
json.dump(C, open(D+'/cases.json', 'w')); print(len(C), {s: sum(c['set'] == s for c in C) for s in ('pod', 'round_body', 'fineness')}, 'size', os.path.getsize(D+'/cases.json')//1000, 'kB')
