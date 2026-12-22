"""python analyse.py mk4|mk4s|p10 [tag] [overrides]  -> results/<tag>.npz/json : statics, modes, 1P response."""
import sys, json, os; from frames import *
g0 = 9810.; TMAX = 49.8; QMAX = 1000.                # 5.08 kgf static maximum per motor (XRotor 3115 PRO data), ~1 N m
CT, D = .138, .254                                   # fits ~4.8 kgf at ~15 500 rpm; assumption, gives rpm from thrust
def rps(kgf): return np.sqrt(kgf*9.81/(CT*1.225*D**4))
S = {'pp': dict(X=81.8, Y=17.4, S=12.), 'ppq': dict(X=35., Y=17.4, S=12.), 'cf': dict(X=450., Y=30., S=40.), 'core': dict(X=45., Y=20., S=18.), 'al': dict(X=250., Y=250., S=140.)}
def kind(part, fr):
    if part[0] == 's' and part[1:].isdigit(): return 'al'
    if part[:2] == 'co' or part == 'hub': return 'core'
    if fr != 'p10': return 'cf'
    return 'pp' if part[:3] == 'arm' else 'ppq'
def util(m, u, fr):
    """max-stress utilisation per element; elements touching glued / rigid patches are masked (constraint artefacts)."""
    bad = near(m.info['bolts'], 9)(m.x)
    for r in m.refs.values(): bad[r['nodes']] = True
    tied = np.zeros(m.n, bool); tied[list(m.rows)] = True       # standoffs: only the glued end faces are masked
    out = {}
    for n, p in m.parts.items():
        s = m.stress(n, u); k = S[kind(n, fr)]; inp = np.abs(s[:, 0])/k['X']; k2 = k['Y'] if kind(n, fr) in ('pp', 'core') else k['X']
        t = np.maximum(s[:, 2], 0)/k['Y']; c = np.maximum(-s[:, 2], 0)/k['X']; sh = np.maximum(np.abs(s[:, 4]), np.abs(s[:, 5]))/k['S']; ip = np.abs(s[:, 3])/(k['S']*(1 if kind(n, fr) in ('pp', 'core') else 2))
        if 'zone' in p: z = p['zone']; inp = np.where(z, np.abs(s[:, 0])/28., inp); k2 = np.where(z, 28., k2); ip = np.where(z, np.abs(s[:, 3])/35., ip)   # +-45 skins: ~2 x shear strength per direction (assumed)
        fi = np.max([inp, np.abs(s[:, 1])/k2, t, c, sh, ip], axis=0); bb = bad if kind(n, fr) != 'al' else tied; fi[bb[p['e']].any(1)] = 0; out[n] = fi
    return out
def loads(m):
    q = [-1, 1, -1, 1]; R = m.info['motors']; F = lambda T, Q=0: np.array([0, 0, T, 0, 0, Q], float); M = lambda k: ('ref', f'M{k}')
    tg = np.array([-R[0][1], R[0][0]])/np.hypot(*R[0])
    return {'max thrust, all motors': {M(k): F(TMAX, q[k]*QMAX) for k in range(4)},
            'max yaw + twist, 2 diagonal motors': {M(k): F(TMAX, q[k]*QMAX) for k in (0, 2)},
            'hard roll, 2 side motors': {M(k): F(TMAX, q[k]*QMAX) for k in (0, 1)},
            'arm-tip landing hit 200 N up': {M(0): F(200.)},
            'side hit 200 N at motor': {M(0): np.r_[tg*200., 0, 0, 0, 0]}}
def response(m, f, U, fr, zeta=.02, U0=5e-6):        # 5 g mm residual imbalance on each rotor, tonne*mm
    k = f > 5; w0 = 2*np.pi*f[k]; P = U[:, k]; g = P[m.refdof('fc')]; tot = 0; mt = 0
    for j in range(4):
        d = m.refdof(f'M{j}'); w = 2*np.pi*fr; A = U0*w**2; z = 15.    # force in the prop disc, 15 mm above the CG
        for sgn in (1,):
            Fv = np.array([1, 1j, 0, -z*1j, z, 0]); q = (P[d].T@Fv)[:, None]*A/(w0[:, None]**2-w**2+2j*zeta*w0[:, None]*w)
            x = g@q; mx = P[d]@q; tot = tot+np.abs(x)**2; mt = np.maximum(mt, np.linalg.norm(np.abs(mx[:3]), axis=0))
    w = 2*np.pi*fr
    return np.sqrt(tot[:3].sum(0))*w**2/g0, np.rad2deg(np.sqrt(tot[3:].sum(0))*w), mt    # g, deg/s, mm
MODEL = None
def main():
    fr = sys.argv[1]; tag = sys.argv[2] if len(sys.argv) > 2 else fr; ov = eval(sys.argv[3]) if len(sys.argv) > 3 else {}; kw = ov.pop('kw', {})
    st = ov.pop('static', True); base = dict(real={}, mk4=MK4, mk4s=MK4S, p10=P10)[fr]; kw.setdefault('h', 6.5)
    if 'mat' in ov: kw['mat'] = dict(PP, **ov.pop('mat'))
    m = MODEL(kw, ov) if MODEL else (build_p10 if fr == 'p10' else build_mk4)(dict(base, **ov), **kw); R = dict(tag=tag, nodes=m.n, frame_g=m.frame_mass*1e6, auw_g=m.mass*1e6)
    n = 22; f, U = m.modes(n); R['modes'] = []
    for i in range(6, n):
        T = np.array([U[m.refdof(f'M{k}'), i] for k in range(4)]); z = T[:, 2]; H = np.linalg.norm(T[:, :2], axis=1); g = U[m.refdof('fc'), i]
        R['modes'].append(dict(f=f[i], z=list(np.round(z/np.abs(T[:, :3]).max(), 2)), hz=H.max()/max(np.abs(z).max(), 1e-9), fc_rot=np.linalg.norm(g[3:])*100, fc_lin=np.linalg.norm(g[:3])))
    ff = np.arange(40, 301, .5); a, r, d = response(m, f, U, ff)
    hov = m.mass*1e3/4; R['hover_kgf'] = hov; R['hover_1P'] = rps(hov); R['max_1P'] = rps(TMAX/9.81); R['min_1P'] = rps(hov*.4)
    band = (ff > R['min_1P'])&(ff < R['max_1P']); hb = abs(ff/R['hover_1P']-1) < .1
    R['gyro_dps_hover'] = r[hb].max(); R['gyro_dps_band'] = r[band].max(); c2 = (ff >= R['hover_1P']*.9)&(ff <= R['hover_1P']*2**.5); R['gyro_dps_to2g'] = r[c2].max(); R['acc_g_to2g'] = a[c2].max(); R['f_band_peak'] = ff[band][r[band].argmax()]; R['acc_g_hover'] = a[hb].max(); R['acc_g_band'] = a[band].max()
    ex = {}; R['rot'] = [[float(np.linalg.norm(U[m.refdof(b), i][3:])*100) for b in ('fc', 'pay', 'batt') if b in m.refs] for i in range(6, n)]
    if st:
        R['static'] = {}
        for nm, F in loads(m).items():
            u = m.static(F); X = u.reshape(-1); rg = [u[m.refdof(f'M{k}')][2] for k in range(4)]; fc = u[m.refdof('fc')]
            ut = util(m, u, fr); pk = {n_: v.max() for n_, v in ut.items()}; w = max(pk, key=pk.get)
            grp = {}
            for n_, v in pk.items(): G = n_.rstrip('0123456789'); grp[G] = max(grp.get(G, 0), v)
            rel = max(abs(np.dot([0, 0, 1], u[m.refdof(f'M{k}')][:3]-(fc[:3]+np.cross(fc[3:], m.refs[f'M{k}']['pos']-m.refs['fc']['pos'])))) for k in range(4))
            relh = max(np.linalg.norm((u[m.refdof(f'M{k}')][:3]-(fc[:3]+np.cross(fc[3:], m.refs[f'M{k}']['pos']-m.refs['fc']['pos'])))[:2]) for k in range(4))
            R['static'][nm] = dict(tip_z=rel, tip_h=relh, util=pk[w], part=w, sf=1/pk[w], by=grp); ex['u_'+nm] = u[:3*m.n]; ex['fi_'+nm] = np.concatenate([ut[k] for k in m.parts])
    if '--save' in sys.argv or tag in ('mk4', 'mk4s', 'p10'):
        np.savez_compressed(f'/tmp/{tag}.npz', x=m.x, e=np.vstack([p['e'] for p in m.parts.values()]), pid=np.concatenate([np.full(len(p['e']), i) for i, p in enumerate(m.parts.values())]), names=list(m.parts), f=f, U=U[:3*m.n], ff=ff, acc=a, gyro=r, **ex)
    os.makedirs('results', exist_ok=True); json.dump(R, open(f'results/{tag}.json', 'w'), indent=1, default=float)
    print(tag, 'g', round(R['frame_g']), 'auw', round(R['auw_g']), 'hover1P %.0f max %.0f'%(R['hover_1P'], R['max_1P']), 'modes', [round(q['f']) for q in R['modes']][:9], 'gyro hover/2xhover/max %.2f/%.2f/%.2f dps @%.0f'%(R['gyro_dps_hover'], R['gyro_dps_to2g'], R['gyro_dps_band'], R['f_band_peak']), 'acc %.2f/%.2f/%.2f g'%(R['acc_g_hover'], R['acc_g_to2g'], R['acc_g_band']))
    for nm, v in R.get('static', {}).items(): print(f"   {nm:38s} tip z {v['tip_z']:.2f} h {v['tip_h']:.2f} mm  SF {v['sf']:.1f} ({v['part']})", {k: round(q, 2) for k, q in v['by'].items()})
if __name__ == '__main__': main()
