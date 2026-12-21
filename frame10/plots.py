import numpy as np, json, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
C = {'mk4': ('#8c8c8c', 'Stock MK4 with braces'), 'mk4s': ('#c2701c', 'Modified MK4, no braces'), 'p10': ('#2f6f8f', 'Printed frame')}
R = {t: json.load(open(f'results/{t}.json')) for t in C}; fig, ax = plt.subplots(2, 1, figsize=(9.5, 6.6), sharex=True, gridspec_kw=dict(height_ratios=[1, 2.6], hspace=.06))
h, mx = R['p10']['hover_1P'], R['p10']['max_1P']
for a in ax: a.axvspan(h*.9, h*2**.5, color='#e9e4d8', lw=0); a.axvline(h, color='#777', lw=1, ls=':'); a.axvline(mx, color='#777', lw=1, ls=':'); [a.spines[k].set_visible(False) for k in ('top', 'right')]
for i, t in enumerate(('p10', 'mk4s', 'mk4')):
    f = [q['f'] for q in R[t]['modes']]; ax[0].plot(f, [i]*len(f), '|', ms=17, mew=2, color=C[t][0]); d = np.load(f'/tmp/{t}.npz'); ax[1].semilogy(d['ff'], d['gyro'], color=C[t][0], lw=2, label=C[t][1])
ax[0].set_yticks([0, 1, 2], [C[t][1] for t in ('p10', 'mk4s', 'mk4')]); ax[0].set_ylim(-.6, 2.6); ax[0].set_title('Natural frequencies (top) and gyro shake from prop imbalance (bottom), 3 kg payload', loc='left', fontsize=11)
ax[1].set_xlim(40, 300); ax[1].set_xlabel('Frequency = prop rotation speed (Hz)'); ax[1].set_ylabel('Gyro rate (deg/s), 5 g·mm per rotor'); ax[1].legend(frameon=False, loc='lower right', bbox_to_anchor=(.86, .12))
for x, t_, ha in ((h+2, 'hover', 'left'), (h*1.41-2, '2× hover\nthrust', 'right'), (mx-2, 'full\nthrottle', 'right')): ax[1].text(x, .025, t_, color='#555', fontsize=9, ha=ha)
plt.savefig('fig/response.png', dpi=150, bbox_inches='tight')
