from __future__ import annotations

from collections import deque

import numpy as np

from economy import fiscal, labor
from economy.sectors import Sectors
from sim.constants import CHILD, EMPLOYED, UNEMPLOYED, STUDENT


def gini_signed(x: np.ndarray) -> float:
    """Standard Gini (mean absolute difference / 2*mean); valid with debts as long as the mean is positive."""
    x = np.sort(np.asarray(x, dtype=float))
    n = len(x)
    if n < 2 or x.mean() <= 0:
        return 0.0
    i = np.arange(1, n + 1)
    return float(min(1.5, (2 * ((2 * i - n - 1) * x).sum() / (n * (n - 1))) / (2 * x.mean())))


def gini(x: np.ndarray) -> float:
    x = np.sort(np.asarray(x, dtype=float))
    n = len(x)
    if n < 2:
        return 0.0
    x = x - min(x.min(), 0)
    total = x.sum()
    if total <= 0:
        return 0.0
    cum = np.cumsum(x)
    return float((n + 1 - 2 * (cum.sum() / total)) / n)


class Economy:
    """Demand-driven macro loop with agent-level jobs, wages and incomes.

    Monthly cycle: productivity & wages -> profits & investment -> household incomes, taxes and
    consumption -> aggregate demand -> labour demand per sector -> hiring/firing -> inflation,
    central-bank rate, public finances, quality indices (education, health, environment), crime, trust.
    A Taylor-rule central bank keeps demand near capacity, so policy shifts change the level and
    composition of activity rather than making the economy explode or collapse.
    """

    def __init__(self, sim):
        cfg = sim.cfg
        self.ec = cfg["economy"]
        self.sectors = Sectors(cfg)
        R = len(sim.regions)
        self.price_level = 1.0
        self.wage_price = 1.0
        self.inflation = self.ec["inflation_target"]
        self.expected_inflation = self.inflation
        self.policy_rate = self.ec["neutral_rate"] + self.inflation
        self.shadow_rate = self.policy_rate
        self.debt_rate = self.policy_rate + 0.01
        self.wage_premium = 0.0
        self.edu_quality = 1.0
        self.health_quality = 1.0
        self.infra_quality = 1.0
        self.env_quality = 0.6
        self.mortality_factor = 1.0
        self.crime = 1.0
        self.social_trust = 0.55
        self.confidence = 1.0
        self.foreign_demand = 1.0
        self.world_index = 1.0
        self.export_base = None
        self.unemployment = 0.06
        self.unemployment_smooth = 0.06
        self.region_unemployment = np.full(R, 0.06)
        self.region_crime = np.ones(R)
        self.gdp = 0.0
        self.gdp_trend = 0.0
        self.gdp_hist: deque = deque(maxlen=13)
        self.growth = 0.0
        self.debt = None
        self.avg_wage = 40.0
        self.gini_income = 0.3
        self.gini_wealth = 0.6
        self.estate_revenue = 0.0
        self.capital_pool = 0.0
        self.fiscal = {}
        self.demand = {}
        self.targets = np.zeros(self.sectors.S)
        self.demand_smooth = None
        self.flows = {}

    # ------------------------------------------------------------------ main step
    def step(self, sim) -> None:
        pop, pol, sec, ec = sim.pop, sim.policy, self.sectors, self.ec
        mods = sim.shocks.mods
        P = self.price_level
        corruption = sim.regime.corruption
        conf = self.confidence * mods["confidence"] * (1 - 1.5 * corruption) * (0.85 + 0.15 * sim.regime.index)
        alive = pop.alive_idx()
        status = pop.status[alive]
        emp = alive[status == EMPLOYED]
        emp_sec = pop.sector[emp]

        # productivity & wages
        mult = sec.worker_multiplier(pop, emp, self.edu_quality)
        env_drag = 1 - 2.0 * max(pol["spend_environment"] - 0.01, -0.005) * (sec.pollution > 0.5)
        soc = sim.society
        unit_prod = sec.base_prod * sec.tech * env_drag * mods["productivity"] * soc.productivity_factor
        prod = unit_prod[emp_sec] * mult * (0.7 + 0.3 * pop.health[emp])
        base_wage = sec.labor_share * sec.base_prod * sec.tech * (1 + self.wage_premium) * self.wage_price
        floor = pol["min_wage"] * self.avg_wage
        wages = np.maximum(base_wage[emp_sec] * mult, floor)
        pop.wage[emp] = wages
        if len(wages):
            self.avg_wage = float(wages.mean())

        is_pub = emp_sec == sec.public
        priv_out_real = float(prod[~is_pub].sum())
        pub_wage_bill = float(wages[is_pub].sum())
        profits = float((prod[~is_pub] * P - wages[~is_pub]).sum())
        self.gdp = priv_out_real + pub_wage_bill / P
        nominal_gdp = self.gdp * P
        if self.gdp_trend <= 0:
            self.gdp_trend = self.gdp
        self.gdp_trend += (self.gdp - self.gdp_trend) / 36
        trend_nominal = self.gdp_trend * P
        if self.debt is None:
            self.debt = ec["initial_debt_ratio"] * nominal_gdp

        # investment and capital income
        after_tax_profit = profits * (1 - pol["corporate_tax"]) if profits > 0 else profits
        rate_gap = self.shadow_rate - self.inflation - ec["neutral_rate"]
        debt_ratio = self.debt / max(nominal_gdp, 1e-9)
        invest = max(ec["investment_rate"] * max(after_tax_profit, 0) * conf
                     * np.exp(-6 * rate_gap) * (1 - 0.4 * max(debt_ratio - 1.0, 0)), 0)
        interest = self.debt * self.debt_rate
        self.capital_pool = max(after_tax_profit - invest, 0) + interest

        # households
        h = fiscal.household_incomes(sim, alive, self.capital_pool)
        disp = h["disposable"]
        adults_mask = status != CHILD
        pct = np.zeros(len(alive))
        if adults_mask.sum() > 1:
            order = np.argsort(np.argsort(disp[adults_mask]))
            pct[adults_mask] = order / (adults_mask.sum() - 1)
        pop.income_pct[alive] = pct
        mpc = np.clip(1.02 - 0.45 * pct, 0.55, 1.0) * (1 - 1.5 * rate_gap) * conf ** 0.5  # low earners save ~nothing
        mpc *= 1 - 0.6 * max(self.unemployment - ec["nairu"], 0)
        wealth = pop.wealth[alive]
        w_rank = np.argsort(np.argsort(wealth)) / max(len(wealth) - 1, 1)
        wc = ec["wealth_consumption"] * (1.3 - 1.0 * w_rank)  # the richest spend a much smaller share of their wealth
        cons = (mpc * disp + wc * np.maximum(wealth, 0)) * pop.spend_mult[alive]
        constrained = wealth < -0.5 * self.avg_wage
        cons = np.where(constrained, np.minimum(cons, disp * 0.98), cons)
        cons = np.where(adults_mask, np.maximum(cons, 0), 0)
        pop.wealth[alive] = wealth + (disp - cons) / 12
        pop.prev_income[alive] = np.where(pop.prev_income[alive] <= 0, disp, 0.93 * pop.prev_income[alive] + 0.07 * disp)
        pop.income[alive] = disp
        pop.consumption[alive] = cons
        pop.benefits[alive] = h["ub"] + h["pension"] + h["stipend"] + h["child"]
        pop.taxes_paid[alive] = h["tax"]
        tot_inc = max(float((h["labor"] + h["capital"] + h["ub"] + h["pension"] + h["child"] + h["stipend"]).sum()), 1e-9)
        self.income_sources = dict(labor=float(h["labor"].sum()) / tot_inc, capital=float(h["capital"].sum()) / tot_inc,
                                   transfers=float((h["ub"] + h["pension"] + h["child"] + h["stipend"]).sum()) / tot_inc)
        if getattr(sim, "wealth", None) is not None:
            sim.wealth.step(sim)
        C = float(cons.sum())

        # government budget
        vat = pol["vat"]
        C_net = C / (1 + vat)
        programs = (pol["spend_education"] + pol["spend_health"] + pol["spend_security"]
                    + pol["spend_environment"] + pol["spend_infrastructure"] + ec["admin_spending"]
                    + mods["gov_spending"]) * trend_nominal
        transfers = float((h["ub"] + h["pension"] + h["stipend"] + h["child"]).sum())
        g_goods = max(programs - pub_wage_bill, 0.15 * programs)
        rev_income = float(h["tax"].sum())
        rev_vat = C - C_net
        rev_corp = pol["corporate_tax"] * max(profits, 0)
        self.debt -= self.estate_revenue
        self.estate_revenue = 0.0
        revenue = rev_income + rev_vat + rev_corp
        spending = pub_wage_bill + g_goods + transfers + interest
        balance = revenue - spending
        self.debt -= balance / 12
        self.fiscal = dict(revenue=revenue, spending=spending, balance=balance, transfers=transfers,
                           programs=programs, interest=interest, rev_income=rev_income, rev_vat=rev_vat,
                           rev_corp=rev_corp, pub_wages=pub_wage_bill, debt=self.debt,
                           debt_ratio=self.debt / max(nominal_gdp, 1e-9),
                           balance_ratio=balance / max(nominal_gdp, 1e-9))

        # aggregate demand
        imp_adj = getattr(getattr(sim, "markets", None), "import_adj", 0.0)
        imports = (ec["import_share"] + imp_adj) * (C_net + invest)
        competitiveness = (1 + self.wage_premium) ** -1.5
        if self.export_base is None:
            needed = priv_out_real * P - (C_net + invest + g_goods - imports)
            self.export_base = max(needed, 0.05 * priv_out_real * P) / P
        self.world_index *= np.exp(0.016 / 12)
        exports = self.export_base * self.world_index * self.foreign_demand * mods["foreign_demand"] * competitiveness * P
        demand_nom = C_net + invest + g_goods + exports - imports
        demand_real = demand_nom / P
        if self.demand_smooth is None:
            self.demand_smooth = demand_real
        self.demand_smooth += 0.35 * (demand_real - self.demand_smooth)
        self.demand = dict(consumption=C_net, investment=invest, government=g_goods + pub_wage_bill,
                           exports=exports, imports=imports, private_demand=demand_real)

        # labour demand per sector
        targets = np.zeros(sec.S)
        shares = sec.shares()
        sd = dict(mods.get("sector_demand", {}))
        mk = getattr(sim, "markets", None)
        if mk is not None:
            for s_name, f in mk.sector_factor.items():
                sd[s_name] = sd.get(s_name, 0.0) + f
        if sd:
            shares = shares * np.array([max(1 + sd.get(name, 0.0), 0.05) for name in sec.names])
            shares[sec.public] = 0
            shares = shares / shares.sum()
        prod_by_sector = {}
        for s in range(sec.S):
            m = emp_sec == s
            prod_by_sector[s] = prod[m]
            if s == sec.public:
                avg_pub = wages[m].mean() if m.any() else base_wage[s]
                targets[s] = programs * 0.55 / max(avg_pub, 1e-6)
            else:
                avg_p = prod[m].mean() if m.any() else unit_prod[s]
                targets[s] = self.demand_smooth * shares[s] / max(avg_p, 1e-6)
        self.targets = targets
        self.flows = labor.adjust_employment(sim, targets, prod_by_sector, floor)

        # labour market stats
        alive = pop.alive_idx()
        st = pop.status[alive]
        lf = (st == EMPLOYED) | (st == UNEMPLOYED)
        unemployed = alive[st == UNEMPLOYED]
        pop.unemp_months[unemployed] += 1
        self.unemployment = float((st == UNEMPLOYED).sum() / max(lf.sum(), 1))
        reg = pop.region[alive]
        for r in range(len(sim.regions)):
            m = reg == r
            self.region_unemployment[r] = (st[m] == UNEMPLOYED).sum() / max(lf[m].sum(), 1)

        # prices, wages, central bank
        excess = np.clip(demand_real / max(priv_out_real, 1e-9) - 1, -0.3, 0.3)
        self.unemployment_smooth += 0.3 * (self.unemployment - self.unemployment_smooth)
        u_gap = ec["nairu"] - self.unemployment_smooth
        phillips = 0.35 * u_gap if u_gap > 0 else 0.2 * u_gap
        self.inflation = float(np.clip(self.expected_inflation + phillips + 0.12 * excess + mods["inflation"], -0.05, 0.4))
        self.expected_inflation += 0.05 * (self.inflation - self.expected_inflation) + 0.04 * (ec["inflation_target"] - self.expected_inflation)
        self.price_level *= (1 + self.inflation) ** (1 / 12)
        self.wage_price += 0.1 * (self.price_level - self.wage_price)
        self.wage_premium = float(np.clip(self.wage_premium + (0.3 * u_gap - 0.03 * self.wage_premium + soc.wage_push) / 12, -0.25, 0.25))
        # Below zero the central bank acts through QE: a "shadow rate" still eases demand.
        target_rate = max(-0.04, ec["neutral_rate"] + self.inflation + 0.5 * (self.inflation - ec["inflation_target"]) + 1.2 * u_gap)
        self.shadow_rate += 0.15 * (target_rate - self.shadow_rate)
        self.policy_rate = max(self.shadow_rate, 0.0)
        risk = 0.03 * max(self.fiscal["debt_ratio"] - 0.9, 0)
        self.debt_rate += (self.policy_rate + 0.01 + risk - self.debt_rate) / 60

        # growth
        self.gdp_hist.append(self.gdp)
        if len(self.gdp_hist) == 13 and self.gdp_hist[0] > 0:
            self.growth = self.gdp_hist[-1] / self.gdp_hist[0] - 1

        # long-run quality indices driven by public spending
        eff = 1 - corruption  # skimmed money achieves nothing
        self.edu_quality += ((eff * pol["spend_education"] / 0.055) ** 0.5 - self.edu_quality) / 120
        self.health_quality += ((eff * pol["spend_health"] / 0.07) ** 0.4 - self.health_quality) / 36
        self.infra_quality += ((eff * pol["spend_infrastructure"] / 0.03) ** 0.5 - self.infra_quality) / 120
        self.mortality_factor = 1 / max(self.health_quality, 0.3)
        out_s = np.array([prod_by_sector[s].sum() for s in range(sec.S)])
        pollution = float((sec.pollution * out_s).sum() / max(out_s.sum(), 1e-9))
        mk = getattr(sim, "markets", None)
        green_gain = 0.3 * (mk.green - mk.green0) if mk is not None and mk.green0 is not None else 0.0
        env_target = np.clip(0.62 + 8 * (pol["spend_environment"] - 0.01) - 0.6 * (pollution - 0.45) + green_gain, 0.05, 1)
        self.env_quality += (env_target - self.env_quality) / 60

        inv_ratio = invest / max(nominal_gdp, 1e-9)
        g = sec.tech_growth * np.clip(inv_ratio / 0.12, 0.3, 2.0) ** 0.5 * self.edu_quality \
            + 0.004 * (self.infra_quality - 1) + mods["tech_growth"] + soc.tech_bonus
        sec.tech *= np.exp(g / 12)
        sec.drift(1)

        # inequality, crime, social trust
        adults = alive[pop.status[alive] != CHILD]
        self.gini_income = gini(pop.income[adults])
        self.gini_wealth = gini_signed(pop.wealth[adults])
        youth = ((pop.age[adults] >= 16) & (pop.age[adults] < 30)).mean() if len(adults) else 0.2
        crime_target = ((1 + 4 * (self.unemployment - 0.06) + 2.5 * (self.gini_income - 0.3) + 1.5 * (youth - 0.2))
                        * (0.02 / max(pol["spend_security"], 0.002)) ** 0.4 * (1.15 - 0.3 * self.social_trust))
        crime_target += mods["crime"] + soc.crime_add + (sim.movements.crime_add if getattr(sim, "movements", None) else 0.0)
        self.crime += (max(crime_target, 0.1) - self.crime) / (4 if mods["crime"] > 0 else 12)
        urban = np.array([r["urban"] for r in sim.regions])
        self.region_crime = np.maximum(self.crime * (1 + 3 * (self.region_unemployment - self.unemployment)) * (0.75 + 0.5 * urban), 0.05)
        trust_target = (0.6 - 0.8 * (self.gini_income - 0.3) - 1.2 * (self.unemployment - 0.06) - 0.15 * (self.crime - 1)
                        - 0.4 * max(sim.metrics.get("dispersion", 0.3) - 0.35, 0) + 0.1 * (sim.politics.approval - 0.5) + soc.trust_bonus)
        self.social_trust += (np.clip(trust_target, 0.05, 0.95) - self.social_trust) / 36

    def snapshot(self) -> dict:
        return dict(
            gdp=self.gdp, growth=self.growth, unemployment=self.unemployment, inflation=self.inflation,
            price_level=self.price_level, policy_rate=self.policy_rate, avg_wage=self.avg_wage / self.price_level,
            gini_income=self.gini_income, gini_wealth=self.gini_wealth, crime=self.crime,
            social_trust=self.social_trust, edu_quality=self.edu_quality, health_quality=self.health_quality,
            env_quality=self.env_quality, debt_ratio=self.fiscal.get("debt_ratio", 0),
            balance_ratio=self.fiscal.get("balance_ratio", 0), tech=float(self.sectors.tech.mean()),
        )
