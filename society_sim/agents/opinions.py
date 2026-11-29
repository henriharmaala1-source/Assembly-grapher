from __future__ import annotations

import numpy as np

from sim.constants import (ISSUES, K, I_TAX, I_WEL, I_IMM, I_ENV, I_SEC, I_PRO, I_AUT, O, E, A, N,
                           EMPLOYED, UNEMPLOYED, RETIRED)


def compute_anchors(sim, idx: np.ndarray) -> None:
    """Self-interest anchors: where each agent's material situation pulls their views.

    These pull against consensus: a wealthy agent keeps drifting toward lower taxes regardless of
    what their friends say, an unemployed one toward more welfare, and so on.
    """
    pop, econ = sim.pop, sim.econ
    names = econ.sectors.names
    pct = pop.income_pct[idx]
    status = pop.status[idx]
    sector = pop.sector[idx]
    selfish = 0.4 + 0.5 * (1 - pop.big5[idx, A])
    anc = np.zeros((len(idx), K))
    w = np.zeros((len(idx), K))

    anc[:, I_TAX] = 0.9 - 1.8 * pct
    w[:, I_TAX] = 0.8 * selfish

    welfare_dep = (status == UNEMPLOYED) | (status == RETIRED) | (pct < 0.25)
    anc[:, I_WEL] = np.where(welfare_dep, 0.6, 0.45 - 1.4 * pct)
    w[:, I_WEL] = np.where(welfare_dep, 0.7, 0.5) * selfish

    low_skill = (pop.education[idx] <= 1) & ~pop.immigrant[idx].astype(bool)
    u_r = econ.region_unemployment[pop.region[idx]]
    anc[:, I_IMM] = np.where(pop.immigrant[idx] == 1, 0.85, -0.6)
    w[:, I_IMM] = np.where(pop.immigrant[idx] == 1, 0.8, low_skill * np.clip(u_r / 0.06, 0, 3) * 0.3)

    dirty = (status == EMPLOYED) & np.isin(sector, [names.index("agriculture"), names.index("manufacturing")])
    young = pop.age[idx] < 30
    anc[:, I_ENV] = np.where(dirty, -0.5, 0.5)
    w[:, I_ENV] = np.where(dirty, 0.4, np.where(young, 0.25, 0.0)) + 0.4 * (1 - econ.env_quality) * ~dirty

    crime_r = econ.region_crime[pop.region[idx]]
    anc[:, I_SEC] = 0.7
    w[:, I_SEC] = np.clip(crime_r - 0.9, 0, 2) * (0.3 + 0.6 * pop.big5[idx, N])

    urban = np.array([r["urban"] for r in sim.regions])[pop.region[idx]]
    anc[:, I_AUT] = np.where(urban < 0.5, 0.6, -0.4)
    w[:, I_AUT] = 0.25 * np.abs(urban - 0.5) * 2

    # Interests shift each person relative to their own core values instead of pulling everyone to the
    # same point; material issues (taxes, welfare) blend the income-based target with the core.
    core = pop.core[idx]
    blended = anc.copy()
    blended[:, [I_TAX, I_WEL]] = 0.6 * anc[:, [I_TAX, I_WEL]] + 0.4 * core[:, [I_TAX, I_WEL]]
    for k in (I_IMM, I_ENV, I_SEC, I_AUT):
        blended[:, k] = core[:, k] + 0.45 * np.sign(anc[:, k] - core[:, k]) * np.minimum(np.abs(anc[:, k] - core[:, k]), 1)
    pop.anchor[idx] = np.clip(blended, -1, 1)
    pop.anchor_w[idx] = w


def update_salience(sim, idx: np.ndarray) -> None:
    """Current events raise the weight of related issues (unemployment -> welfare, crime -> security...)."""
    pop, econ = sim.pop, sim.econ
    bonus = np.zeros(K)
    bonus[I_WEL] += 6 * max(econ.unemployment - 0.06, 0)
    bonus[I_TAX] += 3 * max(econ.unemployment - 0.06, 0) + 2 * max(econ.inflation - 0.03, 0)
    bonus[I_SEC] += 1.5 * max(econ.crime - 1, 0)
    imm_rate = sim.metrics.get("immigrant_share", 0.0)
    bonus[I_IMM] += 3 * imm_rate
    bonus[I_ENV] += 1.2 * max(0.6 - econ.env_quality, 0)
    for issue, b in sim.shocks.mods["salience"].items():
        bonus[ISSUES.index(issue)] += b
    for issue, b in sim.society.salience_bonus.items():
        bonus[ISSUES.index(issue)] += b
    s = pop.salience_base[idx] * (1 + bonus)
    pop.salience[idx] = s / s.mean(axis=1, keepdims=True)


def step(sim) -> None:
    pop, rng, oc = sim.pop, sim.rng, sim.cfg["opinion"]
    adults = pop.adults_idx(sim.cfg["politics"]["voting_age"])
    if len(adults) < 2:
        return
    compute_anchors(sim, adults)
    update_salience(sim, adults)

    talk_p = np.clip(oc["conversation_rate"] * (0.4 + 1.2 * pop.big5[adults, E]), 0, 1)
    talkers = adults[rng.random(len(adults)) < talk_p]
    G = sim.net.G
    eps_b, mu_b = oc["base_epsilon"], oc["base_mu"]
    bf_t, bf_p, bf_mu = oc["backfire_threshold"], oc["backfire_prob"], oc["backfire_mu"]
    n_talks = n_moves = n_backfire = 0
    online_p = oc.get("online_share", 0.35)
    for i in rng.permutation(talkers):
        i = int(i)
        if not G.has_node(i):
            continue
        # Online, people also argue with strangers: wider reach, but views far apart backfire more often.
        is_online = rng.random() < pop.online[i] * online_p
        if is_online:
            j = int(adults[rng.integers(len(adults))])
            if j == i:
                continue
        else:
            nbrs = list(G.adj[i])
            if not nbrs:
                continue
            j = nbrs[rng.integers(len(nbrs))]
        sal = pop.salience[i] + pop.salience[j]
        k = int(rng.choice(K, p=sal / sal.sum()))
        n_talks += 1
        pop.conversations[i] += 1
        pop.conversations[j] += 1
        xi, xj = pop.issues[i, k], pop.issues[j, k]
        d = xj - xi
        for a, sign in ((i, 1.0), (j, -1.0)):
            eps = eps_b * (0.5 + pop.big5[a, O])
            mu = mu_b * (0.5 + pop.big5[a, A])
            if is_online:
                eps *= 0.7
            if abs(d) < eps:
                pop.issues[a, k] += sign * mu * d
                n_moves += 1
            elif abs(d) > (bf_t * 0.75 if is_online else bf_t) and rng.random() < (bf_p * 2 if is_online else bf_p):
                pop.issues[a, k] -= sign * bf_mu * d
                n_backfire += 1

    rate = oc["anchor_rate"]
    pop.issues[adults] += rate * pop.anchor_w[adults] * (pop.anchor[adults] - pop.issues[adults])
    core_rate = oc["core_rate"] * (1.2 - pop.big5[adults, O])[:, None]
    pop.issues[adults] += core_rate * (pop.core[adults] - pop.issues[adults])
    pop.issues[adults] += rng.normal(0, 0.004, (len(adults), K))
    for issue, push in sim.shocks.mods["opinion_push"].items():
        k = ISSUES.index(issue)
        pop.issues[adults, k] += push * (0.5 + pop.big5[adults, N])
    np.clip(pop.issues, -1, 1, out=pop.issues)
    sim.stats["conversations"] += n_talks
    sim.stats["opinion_moves"] += n_moves
    sim.stats["backfires"] += n_backfire


# ------------------------------------------------------------------ polarization metrics

def mean_abs_diff(x: np.ndarray) -> float:
    """Exact mean |xi - xj| over all pairs in O(n log n)."""
    n = len(x)
    if n < 2:
        return 0.0
    s = np.sort(x)
    i = np.arange(1, n + 1)
    return float(2 * ((2 * i - n - 1) * s).sum() / (n * (n - 1)))


def bimodality(x: np.ndarray) -> float:
    """Sarle's bimodality coefficient; > 0.555 suggests a two-camp distribution."""
    n = len(x)
    if n < 4 or x.std() < 1e-9:
        return 0.0
    z = (x - x.mean()) / x.std()
    g = (z ** 3).mean()
    kurt = (z ** 4).mean() - 3
    return float((g ** 2 + 1) / (kurt + 3 * (n - 1) ** 2 / ((n - 2) * (n - 3))))


def polarization(sim) -> dict:
    pop = sim.pop
    adults = pop.adults_idx(sim.cfg["politics"]["voting_age"])
    if len(adults) < 4:
        return {"dispersion": 0.0, "bimodality": 0.0, "econ_axis": 0.0, "social_axis": 0.0}
    X = pop.issues[adults]
    dispersion = float(np.mean([mean_abs_diff(X[:, k]) for k in range(K)]))
    Xc = X - X.mean(axis=0)
    _, _, vt = np.linalg.svd(Xc, full_matrices=False)
    pc1 = Xc @ vt[0]
    econ = X[:, [I_TAX, I_WEL]].mean(axis=1)
    social = X[:, [I_IMM, I_PRO]].mean(axis=1) - X[:, I_SEC] * 0.5
    sal = pop.salience[adults]
    sal_share = sal.mean(axis=0) / max(sal.mean(axis=0).sum(), 1e-9)
    return {
        "consensus_by_issue": {ISSUES[k]: float(1 - mean_abs_diff(X[:, k])) for k in range(K)},
        "concern_by_issue": {ISSUES[k]: float(sal_share[k]) for k in range(K)},
        "dispersion": dispersion,
        "bimodality": bimodality(pc1),
        "econ_axis": float(econ.mean()),
        "social_axis": float(social.mean()),
    }
