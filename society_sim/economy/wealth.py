"""Wealth dynamics and the wealth distribution.

On top of saving, consumption out of wealth and inheritance (handled elsewhere), this adds the mechanisms
that make real wealth so concentrated:
  * unequal, risky returns: richer households hold more equity and businesses; their financial wealth
    gets random good and bad years (a Kesten process), which produces a fat top tail over time
  * housing: the middle class mainly owns homes; people buy once they can afford a deposit; house
    prices follow incomes and interest rates, so owners gain and young renters fall behind
  * consumer debt: negative net worth accrues interest
  * policy: an annual wealth tax above a threshold and an inheritance tax (applied in demographics)
It also computes the distribution statistics, who-owns-what tables and a 10-year mobility matrix.
"""
from __future__ import annotations

import numpy as np

from agents import personas as P
from sim.constants import CHILD, EDU_NAMES

HOUSE_MULT = 4.0      # a typical home costs ~4x the initial average wage
DEPOSIT = 0.2


class Wealth:
    def __init__(self, sim):
        self.house_index = 1.0
        self.house_unit = None          # nominal price of a typical home at index 1 (set on first step)
        self.wage0 = None
        self.snaps: list = []           # yearly (month, {agent: quintile}) for mobility
        self.mobility = None
        self.wealth_tax_revenue = 0.0
        self.inheritance_tax_revenue = 0.0
        self.metrics: dict = {}

    # ------------------------------------------------------------------ monthly
    def step(self, sim) -> None:
        pop, rng, econ, pol = sim.pop, sim.rng, sim.econ, sim.policy
        if not hasattr(pop, "home"):
            pop.upgrade()
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        if len(adults) < 5:
            return
        if self.house_unit is None:
            self.wage0 = econ.avg_wage
            self.house_unit = HOUSE_MULT * econ.avg_wage
            self._initial_owners(sim, adults)
        P = econ.price_level

        # house prices: follow wages, fall with high real interest rates, revert to fundamentals
        real_rate = econ.shadow_rate - econ.inflation
        fundamental = (econ.avg_wage / max(self.wage0, 1e-9)) * np.exp(-3.0 * (real_rate - 0.02))
        old = self.house_index
        self.house_index = max(0.2, old + 0.03 * (fundamental - old) + rng.normal(0, 0.004) * old
                               + (0.15 * old * (sim.shocks.mods["confidence"] - 1) / 12))
        land = _land(sim, adults)
        owners = adults[pop.home[adults] == 1]
        pop.wealth[owners] += self.house_unit * (self.house_index - old) * land[pop.home[adults] == 1]

        # buying a first home once a deposit is saved (age 25-75); some older owners sell and downsize
        price = self.house_unit * self.house_index
        rmask = (pop.home[adults] == 0) & (pop.age[adults] >= 25) & (pop.age[adults] <= 75)
        renters = adults[rmask]
        can = renters[pop.wealth[renters] >= DEPOSIT * price * land[rmask]]
        pop.home[can[rng.random(len(can)) < 0.02]] = 1
        old_owners = owners[(pop.age[owners] > 78) & (rng.random(len(owners)) < 0.004)]
        pop.home[old_owners] = 0

        # risky returns on financial wealth: the richer, the more equity and business risk
        w = pop.wealth[adults]
        house_eq = np.where(pop.home[adults] == 1, price * land, 0.0)
        fin = np.maximum(w - house_eq, 0)
        rank = np.argsort(np.argsort(w)) / max(len(w) - 1, 1)
        sigma = 0.1 * np.clip((rank - 0.5) / 0.5, 0, 1) ** 1.5
        shock = np.exp(rng.normal(-0.5 * sigma ** 2, sigma)) - 1
        pop.wealth[adults] += fin * shock

        # unexpected expenses (car repairs, illness, a broken boiler) hit those without a cushion hardest
        hit = adults[rng.random(len(adults)) < 0.02]
        cost = rng.exponential(0.12 * econ.avg_wage, len(hit)) * (1.4 - pop.income_pct[hit])
        pop.wealth[hit] -= cost

        # consumer debt accrues interest
        debtors = adults[pop.wealth[adults] < 0]
        pop.wealth[debtors] *= 1 + (econ.debt_rate + 0.06) / 12

        # annual wealth tax above a threshold (collected monthly)
        thr = 10 * econ.avg_wage
        rate = pol.get("wealth_tax", 0.0)
        if rate > 0:
            base = np.maximum(pop.wealth[adults] - thr, 0)
            tax = rate / 12 * base
            pop.wealth[adults] -= tax
            collected = float(tax.sum())
            econ.debt -= collected
            self.wealth_tax_revenue = 0.9 * self.wealth_tax_revenue + 0.1 * collected * 12
        else:
            self.wealth_tax_revenue *= 0.9
        self._metrics(sim, adults)
        if sim.month % 12 == 0:
            self._snapshot(sim, adults)

    def _initial_owners(self, sim, adults) -> None:
        pop, rng = sim.pop, sim.rng
        price = self.house_unit
        p_own = np.clip(0.15 + 0.012 * (pop.age[adults] - 25), 0, 0.8) * (pop.wealth[adults] >= DEPOSIT * price * 0.5)
        own = adults[rng.random(len(adults)) < p_own]
        pop.home[own] = 1
        # their recorded wealth now includes the home: add the missing equity so owners aren't poorer than before
        pop.wealth[own] += 0.6 * price

    # ------------------------------------------------------------------ statistics
    def _metrics(self, sim, adults) -> None:
        pop = sim.pop
        P = sim.econ.price_level
        w = np.sort(pop.wealth[adults] / P)
        n = len(w)
        tot = w[w > 0].sum() if (w > 0).any() else 1.0
        tot_all = max(w.sum(), 1e-9)
        top1 = w[int(n * 0.99):].sum() / tot_all
        top10 = w[int(n * 0.9):].sum() / tot_all
        bottom50 = w[: n // 2].sum() / tot_all
        self.metrics = dict(wealth_top1=float(top1), wealth_top10=float(top10), wealth_bottom50=float(bottom50),
                            wealth_mid40=float(1 - top10 - bottom50), wealth_median=float(np.median(w)),
                            wealth_mean=float(w.mean()), home_ownership=float(pop.home[adults].mean()),
                            house_price=float(self.house_index / max(P, 1e-9)), in_debt=float((w < 0).mean()))

    def _snapshot(self, sim, adults) -> None:
        pop = sim.pop
        q = np.minimum((np.argsort(np.argsort(pop.wealth[adults])) * 5) // len(adults), 4)
        self.snaps.append((sim.month, dict(zip(adults.tolist(), q.tolist()))))
        self.snaps = self.snaps[-11:]
        old = next((s for s in self.snaps if sim.month - s[0] >= 60), None)
        if old is None:
            return
        then, now = old[1], self.snaps[-1][1]
        M = np.zeros((5, 5))
        for a, q0 in then.items():
            if a in now:
                M[q0, now[a]] += 1
        rows = M.sum(axis=1, keepdims=True)
        self.mobility = dict(years=round((sim.month - old[0]) / 12), matrix=(M / np.maximum(rows, 1)).round(3).tolist(),
                             counts=rows.ravel().astype(int).tolist())

    def report(self, sim) -> dict:
        """Distribution views for the GUI: Lorenz curve, histogram, who-owns-what, mobility."""
        pop = sim.pop
        PL = sim.econ.price_level
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        if len(adults) < 5:
            return {}
        w = pop.wealth[adults] / PL
        ws = np.sort(w)
        cum = np.concatenate([[0], np.cumsum(ws)]) / max(ws.sum(), 1e-9)
        xs = np.linspace(0, 1, 21)
        lorenz = [round(float(cum[min(int(x * len(ws)), len(ws))]), 4) for x in xs]
        edges = [-1e12, 0, 5, 20, 50, 100, 250, 500, 1000, 1e12]
        labels = ["in debt", "0-5k", "5-20k", "20-50k", "50-100k", "100-250k", "250-500k", "0.5-1M", "1M+"]
        hist = np.histogram(w, bins=edges)[0].tolist()
        home = pop.home[adults]
        age_band = np.digitize(pop.age[adults], [30, 45, 65])
        age_names = ["18-29", "30-44", "45-64", "65+"]
        groups = dict(
            age=[dict(r, group=age_names[k]) for k, r in _rows_k(w, age_band, home)],
            archetype=[dict(r, group=P.ARCHETYPES[k]["label"]) for k, r in _rows_k(w, pop.archetype[adults], home)],
            region=[dict(r, group=sim.regions[k]["name"]) for k, r in _rows_k(w, pop.region[adults], home)],
            education=[dict(r, group=EDU_NAMES[k]) for k, r in _rows_k(w, pop.education[adults], home)],
        )
        return dict(lorenz=lorenz, hist=hist, hist_labels=labels, groups=groups, mobility=self.mobility,
                    metrics={k: round(v, 4) for k, v in self.metrics.items()},
                    wealth_tax_revenue=round(self.wealth_tax_revenue / PL, 1),
                    house_price=round(self.house_unit * self.house_index / PL, 1) if self.house_unit else None)


def _land(sim, idx) -> np.ndarray:
    ds = getattr(sim, "districts", None)
    if ds is None:
        return np.ones(len(idx))
    d = sim.pop.district[idx]
    return np.where(d >= 0, ds.land[np.maximum(d, 0)], 1.0)


def _row(w, mask, home) -> dict:
    return dict(n=int(mask.sum()), median=round(float(np.median(w[mask])), 1), mean=round(float(w[mask].mean()), 1),
                share=round(float(w[mask].sum() / max(w.sum(), 1e-9)), 3), owners=round(float(home[mask].mean()), 2))


def _rows_k(w, keys, home):
    out = []
    for k in np.unique(keys):
        if k < 0:
            continue
        m = keys == k
        if m.sum() >= 3:
            out.append((int(k), _row(w, m, home)))
    return out
