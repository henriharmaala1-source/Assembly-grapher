import os, sys, json, glob, numpy as np, pytest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import geom as G, body as B; from aircraft import P, POD2, parts
def edges_closed(F):                                             # every edge used once in each direction, and outward facing
    V, i = np.unique(np.round(F.reshape(-1, 3), 9), axis=0, return_inverse=True); t = i.reshape(-1, 3); e = np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]); e = e[e[:, 0] != e[:, 1]]; a = {}
    for u, v in e: a[(u, v)] = a.get((u, v), 0)+1
    return all(a.get((v, u), 0) == n for (u, v), n in a.items())
def test_surfaces_closed():
    for k, F in parts('final').items(): assert edges_closed(F), k; assert G.volume(F) > 0, k
def test_internals_fit(): assert B.fits(P)
def test_body_section():                                         # 49 mm wide, area and perimeter used for the equivalent circle
    s = G.section(B.REQ, B.REQ, 1); assert abs(np.ptp(s[:, 0])-.049) < 1e-6; assert np.isclose(np.ptp(s[:, 1]), .049)
def test_battery_box_inside_skin():                              # 43 x 40 mm battery corner (3 mm radius) inside the 1.2 mm wall
    a, c = .0245-.0012, .0245*.408-.0012; y, z = .0215-.003, .020-.003; e = a-c; d = np.hypot(max(y-e, 0), max(z-e, 0))+.003; assert d < c and .0215 < a
def test_props_clear():
    assert G.MR*np.sqrt(2)-.1524 > .008; r = max(np.hypot(*G.section(B.REQ, B.REQ, 1).T)); assert G.MR-.0762-r > .004
def test_results_settled():                                      # last two stored drag values within 1 %
    for f in glob.glob(os.path.join(os.path.dirname(__file__), '../results/3d_*.json')):
        if 'roundbody' in f or 'bodyonly' in f: continue
        h = json.load(open(f))['history']; assert abs(h[-1][1]/h[-2][1]-1) < .01, f
def test_printable_parts():
    for n in ('round', 'rounded_square'):
        for k, d in json.load(open(os.path.join(os.path.dirname(__file__), f'../results/parts_{n}.json'))).items(): assert max(d['size']) < 250 and d['solids'] == 1 and d['valid'], (n, k)
def test_battery_and_props_with_round_body(): assert .0317-.0012 > np.hypot(.0215-.003, .020-.003)+.003 and G.MR-.0762-.0317 > .004; assert B.fits(P, .0317)
def test_angle_model_matches_quarter_model():                    # same aircraft, two different meshes, air from dead ahead
    r = os.path.join(os.path.dirname(__file__), '../results/'); a = json.load(open(r+'angle_square_0.json')); b = json.load(open(r+'3d_final.json')); assert abs(a['CdA_mm2']/b['drag']['CdA_mm2']-1) < .01
