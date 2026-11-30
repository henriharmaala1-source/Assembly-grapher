from __future__ import annotations

import numpy as np

from sim.constants import EMPLOYED, UNEMPLOYED


def stochastic_round(rng, x: float) -> int:
    x = max(x, 0.0)
    base = int(np.floor(x))
    return base + int(rng.random() < x - base)


def adjust_employment(sim, targets: np.ndarray, prod_by_agent: dict, wage_floor: float) -> dict:
    """Firms move employment toward demand-driven targets; layoffs and hires are gradual.

    Hiring weights favour unemployed people whose region has that sector and who are more productive;
    people whose productivity is below the minimum wage are rarely hired (min-wage trade-off).
    """
    pop, rng, sec = sim.pop, sim.rng, sim.econ.sectors
    n = pop.n
    alive = pop.view("alive") == 1
    status = pop.view("status")
    sector = pop.view("sector")
    flows = {"hires": 0, "layoffs": 0, "separations": 0}

    employed = np.flatnonzero(alive & (status == EMPLOYED))
    sep = employed[rng.random(len(employed)) < sim.cfg["economy"]["separation_rate"]]
    pop.status[sep] = UNEMPLOYED
    pop.sector[sep] = -1
    pop.unemp_months[sep] = 0
    flows["separations"] = len(sep)

    order = rng.permutation(sec.S)
    for s in order:
        current = np.flatnonzero(alive & (pop.view("status") == EMPLOYED) & (pop.view("sector") == s))
        gap = targets[s] - len(current)
        if gap < -0.5:
            n_fire = stochastic_round(rng, min(-gap * 0.14, len(current) * 0.04 + 0.5))
            if n_fire and len(current):
                p = prod_by_agent.get(s)
                w = 1.0 / np.maximum(p, 1e-3) if p is not None and len(p) == len(current) else np.ones(len(current))
                w = w * rng.uniform(0.5, 1.5, len(current))
                fired = current[np.argsort(-w)[:n_fire]]
                pop.status[fired] = UNEMPLOYED
                pop.sector[fired] = -1
                pop.unemp_months[fired] = 0
                flows["layoffs"] += len(fired)
        elif gap > 0.5:
            n_hire = stochastic_round(rng, gap * 0.22)
            if not n_hire:
                continue
            pool = np.flatnonzero(alive & (pop.view("status") == UNEMPLOYED) & (pop.view("education") >= sec.min_edu[s]))
            if len(pool) == 0:
                continue
            mult = sec.worker_multiplier(pop, pool, sim.econ.edu_quality)
            value = sec.base_prod[s] * sec.tech[s] * mult * sim.econ.price_level
            mix = np.array([sim.regions[r]["mix"].get(sec.names[s], 0.0) for r in range(len(sim.regions))])
            w = (mix[pop.region[pool]] + 0.03) * mult ** 2
            w *= np.where(value * sec.labor_share[s] < wage_floor * 0.98, 0.15, 1.0)
            w *= np.exp(-pop.unemp_months[pool] / 36)
            ds = getattr(sim, "districts", None)
            if ds is not None:
                w *= ds.job_access(sim, pool, sec.names[s])
            k = min(n_hire, len(pool))
            chosen = rng.choice(pool, size=k, replace=False, p=w / w.sum())
            pop.status[chosen] = EMPLOYED
            pop.sector[chosen] = s
            pop.unemp_months[chosen] = 0
            flows["hires"] += k
    return flows
