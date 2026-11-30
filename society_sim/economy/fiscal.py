from __future__ import annotations

import numpy as np

from sim.constants import CHILD, STUDENT, EMPLOYED, UNEMPLOYED, RETIRED


def income_tax(taxable: np.ndarray, policy: dict, avg_wage: float) -> np.ndarray:
    allowance = 0.15 * avg_wage
    threshold = 1.2 * avg_wage
    t = np.maximum(taxable - allowance, 0)
    return policy["income_tax_low"] * np.minimum(t, threshold) + policy["income_tax_high"] * np.maximum(t - threshold, 0)


def household_incomes(sim, idx: np.ndarray, capital_pool: float) -> dict:
    """Annualised nominal incomes, transfers and taxes for living agents `idx`."""
    pop, pol, econ = sim.pop, sim.policy, sim.econ
    avg_w = econ.avg_wage
    status = pop.status[idx]
    labor = np.where(status == EMPLOYED, pop.wage[idx], 0.0)
    last_wage = np.minimum(pop.wage[idx], 1.5 * avg_w)
    insured = (pop.unemp_months[idx] <= 24) & (pop.wage[idx] > 0)
    ub = np.where(status == UNEMPLOYED,
                  np.where(insured, pol["unemployment_benefit"] * last_wage, 0.25 * avg_w), 0.0)
    pension = np.where(status == RETIRED, pol["pension"] * (0.5 * avg_w + 0.5 * np.minimum(pop.wage[idx], 2 * avg_w)), 0.0)
    stipend = np.where(status == STUDENT, 0.22 * avg_w, 0.0)

    w_pos = np.maximum(pop.wealth[idx], 0) * (status != CHILD)
    w_ret = w_pos ** 1.6  # richer households hold more equity/business: higher return per unit
    cap = capital_pool * w_ret / w_ret.sum() if w_ret.sum() > 0 else np.zeros(len(idx))

    child_ben = np.zeros(len(idx))
    kids = np.flatnonzero((pop.view("alive") == 1) & (pop.view("status") == CHILD))
    if len(kids):
        recv = np.where((pop.mother[kids] >= 0) & (pop.alive[np.maximum(pop.mother[kids], 0)] == 1),
                        pop.mother[kids], pop.father[kids])
        recv = recv[(recv >= 0)]
        recv = recv[pop.alive[recv] == 1]
        counts = np.bincount(recv, minlength=pop.n)[idx]
        child_ben = counts * pol["child_benefit"] * avg_w

    taxable = labor + ub + pension + cap
    tax = income_tax(taxable, pol, avg_w)
    disposable = taxable - tax + stipend + child_ben
    return dict(labor=labor, ub=ub, pension=pension, stipend=stipend, capital=cap, child=child_ben,
                tax=tax, disposable=disposable)
