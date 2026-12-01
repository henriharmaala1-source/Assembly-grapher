"""Districts: neighbourhoods inside each region that citizens shape with their votes and their money.

Each region is split into a few districts. A district has a land-value index (house prices and rents
relative to the national average), a local budget, and up to PLOTS buildings. Every month:
  * residents pay a small local tax; a policy lever pools part of it nationally (equalisation)
  * land values follow residents' incomes and what has been built; owners gain or lose with them
  * renters pay more in expensive districts; when rent eats too much of their income they are pushed out
  * households re-sort: people move toward districts that suit their wealth, family and tastes
  * buildings act on residents: clinics on health, schools on children's chances, parks on happiness...
Once a year each district council votes on what to build. Votes are weighted by influence, and money
buys influence (donations, lobbying, time to attend meetings), so the result can differ from what the
majority wanted. Private developers, financed by the richest citizens, build luxury flats, gated
communities, private schools, offices or factories where it pays; council approval is again a
wealth-weighted vote, and when a district is full the cheapest public building may be demolished.
"""
from __future__ import annotations

import numpy as np

from sim.constants import CHILD, EMPLOYED, UNEMPLOYED, I_TAX, I_WEL, I_ENV, I_SEC, I_PRO

PLOTS = 10
MAX_PER_TYPE = 3
NAMES = ["Old Town", "Hillcrest", "Harbourside", "Eastgate", "Ironworks", "Northfield", "Kingsmead", "Riverside",
         "Millbrook", "Ashgrove", "Southbank", "Highmoor", "Saltmarsh", "Westcliff", "Larkspur", "Dockside",
         "Pinewood", "Stonebridge", "Brookhaven", "Fernhill", "Thornbury", "Elmstead", "Copperfield", "Marlow"]

# cost: share of a year's average wage per adult resident; land: effect on land value at full strength
TYPES = {
    "social_housing": dict(label="Affordable housing", icon="🏘", public=True, cost=0.035, land=-0.07,
                           desc="cheap homes: poorer families can afford to stay"),
    "school": dict(label="Public school", icon="🏫", public=True, cost=0.04, land=0.04,
                   desc="more local children go on to university"),
    "clinic": dict(label="Health clinic", icon="🏥", public=True, cost=0.04, land=0.02, desc="better health for everyone"),
    "park": dict(label="Park", icon="🌳", public=True, cost=0.02, land=0.05, desc="happier residents, cleaner air"),
    "transit": dict(label="Tram stop", icon="🚋", public=True, cost=0.05, land=0.06,
                    desc="easier to find work; helps people without cars"),
    "police": dict(label="Police station", icon="🚓", public=True, cost=0.03, land=0.02, desc="people feel safer"),
    "community": dict(label="Community centre", icon="⛪", public=True, cost=0.02, land=0.0,
                      desc="civic life and less loneliness"),
    "luxury": dict(label="Luxury flats", icon="🏙", public=False, cost=0.05, land=0.14,
                   desc="draws the wealthy; land and rents rise"),
    "gated": dict(label="Gated community", icon="🏰", public=False, cost=0.05, land=0.09,
                  desc="safety for those inside, resentment outside"),
    "private_school": dict(label="Private school", icon="🎓", public=False, cost=0.04, land=0.06,
                           desc="university for the children of the rich"),
    "private_clinic": dict(label="Private clinic", icon="⚕", public=False, cost=0.04, land=0.03,
                           desc="better health for those who can pay"),
    "golf": dict(label="Golf & yacht club", icon="⛳", public=False, cost=0.04, land=0.07, desc="leisure for the wealthy"),
    "offices": dict(label="Office tower", icon="🏢", public=False, cost=0.06, land=0.08,
                    desc="office jobs; land prices rise"),
    "mall": dict(label="Shopping mall", icon="🛍", public=False, cost=0.04, land=0.03, desc="shopping and some jobs"),
    "factory": dict(label="Factory", icon="🏭", public=False, cost=0.05, land=-0.09, desc="industrial jobs, noise and pollution"),
    "temple": dict(label="Temple", icon="🛕", public=False, cost=0.03, land=0.01, desc="a faith's house of worship: community and belonging"),
}
TKEYS = list(TYPES)
TI = {k: i for i, k in enumerate(TKEYS)}
PUBLIC = [k for k in TKEYS if TYPES[k]["public"]]
PRIVATE = [k for k in TKEYS if not TYPES[k]["public"] and k != "temple"]
LOCAL_TAX_INCOME = 0.015
LOCAL_TAX_WEALTH = 0.001


def money_power(sim) -> float:
    """How many extra 'votes' money buys: weaker with campaign-finance limits, stronger in corrupt or
    authoritarian states."""
    lim = sim.policy.get("campaign_finance_limits", 0.5)
    return 1.1 * (1 - 0.75 * lim) * (1 + 1.5 * max(0.0, 1 - sim.regime.index)) * (1 + 2 * sim.regime.corruption)


def influence_weights(sim, idx: np.ndarray) -> np.ndarray:
    """Influence of each person in local decisions: one vote, plus money, scaled by how engaged they are."""
    pop = sim.pop
    w = np.maximum(pop.wealth[idx], 0) / max(sim.econ.avg_wage, 1e-9)
    return (1 + money_power(sim) * np.sqrt(w / 3)) * (0.4 + pop.civic[idx])


class Districts:
    def __init__(self, sim):
        regions = sim.regions
        per = int(sim.cfg.get("districts", {}).get("per_region", 4))
        self.region, self.name, self.cx, self.cy, self.r = [], [], [], [], []
        angles = np.linspace(-0.75 * np.pi, 1.25 * np.pi, per, endpoint=False)
        k = 0
        for ri, reg in enumerate(regions):
            for a in angles:
                self.region.append(ri)
                self.name.append(NAMES[k] if k < len(NAMES) else f"District {k + 1}")
                self.cx.append(reg["x"] + 0.52 * reg["r"] * np.cos(a))
                self.cy.append(reg["y"] + 0.52 * reg["r"] * np.sin(a) * 1.35)
                self.r.append(0.46 * reg["r"])
                k += 1
        self.region = np.array(self.region)
        D = self.D = len(self.region)
        rng = sim.rng
        base = np.array([1.35, 1.1, 0.95, 0.75] * (D // 4 + 1))[:D]
        for ri in range(len(regions)):
            m = np.flatnonzero(self.region == ri)
            base[m] = rng.permutation(base[m]) * (0.85 + 0.3 * regions[ri]["urban"])
        self.land = base / base.mean()
        self.budget = np.zeros(D)
        self.tax_cut = np.zeros(D, dtype=int)   # months of lower local tax left (after a "cut taxes" vote)
        self.buildings: list[list[dict]] = [[] for _ in range(D)]
        self.votes: list[dict | None] = [None] * D
        self.log: list[dict] = []
        self.private_pool = 0.0
        self.displaced_year = 0
        self.displaced_total = 0
        self.stats: dict = {}
        self._rank = None
        self._seed_buildings(sim)

    # ------------------------------------------------------------------ setup
    def _seed_buildings(self, sim) -> None:
        rng = sim.rng
        for d in range(self.D):
            urban = sim.regions[self.region[d]]["urban"]
            pick = ["school", "clinic"] if rng.random() < 0.8 else ["school"]
            if self.land[d] > 1.05:
                pick += [str(t) for t in rng.choice(["park", "private_school", "golf", "luxury"], 2, replace=False)]
            elif self.land[d] < 0.9:
                pick += ["social_housing"] + (["factory"] if rng.random() < 0.6 else ["community"])
            else:
                pick += [str(t) for t in rng.choice(["park", "community", "police", "mall"], 2, replace=False)]
            if urban > 0.6 and rng.random() < 0.6:
                pick.append("transit" if rng.random() < 0.6 else "offices")
            for t in pick:
                self.buildings[d].append(dict(type=t, month=0, by="history"))

    def counts(self) -> np.ndarray:
        C = np.zeros((self.D, len(TKEYS)))
        for d, bl in enumerate(self.buildings):
            for b in bl:
                C[d, TI[b["type"]]] += 1
        return C

    def eff(self) -> np.ndarray:
        """Strength of each amenity per district with diminishing returns (0 = none, ->1)."""
        return 1 - 0.55 ** self.counts()

    def point(self, rng, d: int) -> tuple[float, float]:
        ang = rng.uniform(0, 2 * np.pi)
        rad = self.r[d] * np.sqrt(rng.uniform(0, 1))
        return self.cx[d] + rad * np.cos(ang), self.cy[d] + rad * np.sin(ang) * 1.35

    def initial_assign(self, sim) -> None:
        """Place everyone in a district of their region: richer households in pricier districts, with noise."""
        pop, rng = sim.pop, sim.rng
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        rank = np.zeros(pop.n)
        rank[adults] = np.argsort(np.argsort(pop.wealth[adults])) / max(len(adults) - 1, 1)
        for i in adults:
            p = pop.partner[i]
            if p >= 0 and p < i and pop.alive[p] and pop.region[p] == pop.region[i] and pop.district[p] >= 0:
                self._place(sim, int(i), int(pop.district[p]))
                continue
            ds = np.flatnonzero(self.region == pop.region[i])
            s = 3.5 * (rank[i] - 0.5) * (self.land[ds] - 1) / 0.3
            pr = np.exp(s - s.max())
            self._place(sim, int(i), int(rng.choice(ds, p=pr / pr.sum())))
        for i in alive[pop.status[alive] == CHILD]:
            self._place_child(sim, int(i))
        self.cap = np.maximum(np.bincount(pop.district[adults], minlength=self.D).astype(float), 2.0)
        self.cap_total = float(len(adults))

    def _place(self, sim, i: int, d: int) -> None:
        pop = sim.pop
        pop.district[i] = d
        pop.x[i], pop.y[i] = self.point(sim.rng, d)

    def _place_child(self, sim, i: int) -> None:
        pop = sim.pop
        for par in (pop.mother[i], pop.father[i]):
            if par >= 0 and pop.alive[par] and pop.district[par] >= 0 and self.region[pop.district[par]] == pop.region[i]:
                self._place(sim, i, int(pop.district[par]))
                return
        ds = np.flatnonzero(self.region == pop.region[i])
        self._place(sim, i, int(sim.rng.choice(ds)))

    # ------------------------------------------------------------------ monthly
    def step(self, sim) -> None:
        pop, rng, econ = sim.pop, sim.rng, sim.econ
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        if len(adults) < 10:
            return
        rank = np.argsort(np.argsort(pop.wealth[adults])) / max(len(adults) - 1, 1)
        self._rank = np.full(pop.n, 0.5)
        self._rank[adults] = rank
        self._fix_assignments(sim)
        D, aw = self.D, max(econ.avg_wage, 1e-9)
        dist = pop.district[adults]
        n_d = np.bincount(dist, minlength=D).astype(float)
        E = self.eff()

        # local taxes and budgets
        rate_mult = np.where(self.tax_cut > 0, 0.4, 1.0)[dist]
        tax = (LOCAL_TAX_INCOME * np.maximum(pop.income[adults], 0) + LOCAL_TAX_WEALTH * np.maximum(pop.wealth[adults], 0)) / 12 * rate_mult
        pop.wealth[adults] -= tax
        rev = np.bincount(dist, weights=tax, minlength=D)
        eq = sim.policy.get("district_equalisation", 0.4)
        pooled = eq * rev.sum()
        self.budget += (1 - eq) * rev + pooled * n_d / max(n_d.sum(), 1)
        self.tax_cut = np.maximum(self.tax_cut - 1, 0)

        # land values: residents' incomes + what has been built, normalised to a national average of 1
        inc = np.bincount(dist, weights=np.maximum(pop.income[adults], 0), minlength=D) / np.maximum(n_d, 1)
        rel = inc / max(np.average(inc, weights=np.maximum(n_d, 1e-9)), 1e-9)
        lands = np.array([TYPES[k]["land"] for k in TKEYS])
        # housing stock: affordable housing and luxury flats add homes; crowded districts get pricier
        stock = self.cap * (1 + 0.15 * E[:, TI["social_housing"]] + 0.1 * E[:, TI["luxury"]]) * len(adults) / max(self.cap_total, 1)
        self._occupancy = n_d / np.maximum(stock, 1)
        crowd = np.clip(self._occupancy, 0.25, 3) ** 0.6
        target = (0.35 + 0.65 * np.clip(rel, 0.2, 3) ** 0.9) * (1 + E @ lands) * crowd
        target /= max(np.average(target, weights=np.maximum(n_d, 1e-9)), 1e-9)
        old = self.land.copy()
        self.land = np.clip(old + 0.02 * (target - old) + rng.normal(0, 0.004, D), 0.3, 4.0)
        wl = sim.wealth
        if wl.house_unit is not None:
            owners = adults[pop.home[adults] == 1]
            pop.wealth[owners] += wl.house_unit * wl.house_index * (self.land - old)[pop.district[owners]]

        # rents: renters in expensive districts pay a premium, in cheap ones they save
        renters = adults[(pop.home[adults] == 0)]
        rd = pop.district[renters]
        pop.wealth[renters] -= (self.land[rd] - 1) * 0.06 * aw / 12
        poor_r = (self._rank[renters] < 0.5).astype(float)
        burden = self.rent(sim, rd, poor_r) / np.maximum(pop.income[renters], 0.45 * aw)

        self._amenity_effects(sim, adults, dist, rank, E)
        self._sort(sim, adults, rank, renters, burden)
        if sim.month % 12 == 0:
            self.displaced_year = 0
        for d in range(D):
            if (sim.month + 5 * d) % 12 == 0 and n_d[d] >= 3:
                self._council(sim, d)
        self._private_development(sim, adults, rank)
        self._stats(sim, adults, rank, renters, burden)

    def rent(self, sim, d, poor=None) -> np.ndarray:
        r = 0.22 * sim.econ.avg_wage * self.land[d]
        if poor is not None:
            r = r * (1 - 0.45 * self.eff()[d, TI["social_housing"]] * poor)
        return r

    def _fix_assignments(self, sim) -> None:
        pop = sim.pop
        alive = pop.alive_idx()
        d = pop.district[alive]
        bad = alive[(d < 0) | (self.region[np.maximum(d, 0)] != pop.region[alive])]
        if len(bad) == 0:
            return
        self._med_cache = self._median_rank(sim)
        for i in bad[pop.status[bad] != CHILD]:
            i = int(i)
            p = pop.partner[i]
            if p >= 0 and pop.alive[p] and pop.district[p] >= 0 and self.region[pop.district[p]] == pop.region[i]:
                self._place(sim, i, int(pop.district[p]))
            else:
                self._place(sim, i, self._best_district(sim, i))
        for i in bad[pop.status[bad] == CHILD]:
            self._place_child(sim, int(i))

    # ------------------------------------------------------------------ effects of buildings
    def _amenity_effects(self, sim, adults, dist, rank, E) -> None:
        pop = sim.pop
        e = lambda k: E[dist, TI[k]]
        rich = (rank >= 0.8).astype(float)
        poor = 1 - rich
        dh = (0.03 * e("clinic") + 0.05 * e("private_clinic") * rich + 0.01 * e("park") - 0.03 * e("factory"))
        pop.health[adults] = np.clip(pop.health[adults] + 0.06 * dh, 0.03, 1.0)
        ren = pop.home[adults] == 0
        stress = ren & ((self.land[dist] - 1) * 0.06 * sim.econ.avg_wage > 0.08 * np.maximum(pop.income[adults], 1e-6))
        dhap = (0.04 * e("park") + 0.02 * e("mall") + 0.03 * e("community") + 0.03 * e("transit") * poor
                + 0.04 * e("golf") * rich + 0.03 * e("gated") * rich - 0.02 * e("gated") * poor
                - 0.03 * e("factory") + 0.02 * e("police") - 0.04 * stress)
        pop.happiness[adults] = np.clip(pop.happiness[adults] + 0.15 * dhap, 0, 1)
        believer = (pop.faith[adults] >= 0).astype(float) if hasattr(pop, "faith") else 0.0
        pop.happiness[adults] = np.clip(pop.happiness[adults] + 0.15 * 0.02 * e("temple") * believer, 0, 1)
        pop.civic[adults] = np.clip(pop.civic[adults] + 0.01 * 0.08 * (e("community") + e("temple")), 0, 1)
        pop.trust[adults] = np.clip(pop.trust[adults] - 0.002 * e("gated") * poor, 0, 1)

    def edu_bonus(self, sim, i: int) -> float:
        """Extra chance of university for a child coming of age, from local schools."""
        d = int(sim.pop.district[i])
        if d < 0:
            return 0.0
        E = self.eff()[d]
        pop = sim.pop
        parents = [p for p in (pop.mother[i], pop.father[i]) if p >= 0]
        rich = self._rank is not None and parents and max(self._rank[p] if p < len(self._rank) else 0.5 for p in parents) >= 0.75
        return float(0.1 * E[TI["school"]] - 0.04 + (0.2 * E[TI["private_school"]] if rich else 0.0))

    def job_access(self, sim, pool: np.ndarray, sector_name: str) -> np.ndarray:
        """Hiring weight multiplier: workplaces and transit near where people live."""
        d = sim.pop.district[pool]
        ok = d >= 0
        E = self.eff()
        m = np.ones(len(pool))
        dd = d[ok]
        boost = 0.5 * E[dd, TI["transit"]]
        if sector_name == "manufacturing":
            boost = boost + 1.0 * E[dd, TI["factory"]]
        elif sector_name in ("tech", "services"):
            boost = boost + 0.7 * E[dd, TI["offices"]] + (0.4 * E[dd, TI["mall"]] if sector_name == "services" else 0)
        m[ok] += boost
        return m

    # ------------------------------------------------------------------ where people live
    def _prefs(self, sim, i: int) -> np.ndarray:
        """How much person i values each building type nearby."""
        pop = sim.pop
        x = pop.issues[i]
        r = self._rank[i] if self._rank is not None and i < len(self._rank) else 0.5
        kids = pop.n_children[i] > 0 and pop.age[i] < 60
        old = pop.age[i] >= 62
        renter = pop.home[i] == 0
        u = dict(
            social_housing=0.6 * renter * (1 - r) + 0.4 * x[I_WEL] - 0.3 * r,
            school=0.9 * kids + 0.15 * x[I_PRO] + 0.15,
            clinic=0.5 * (1 - pop.health[i]) + 0.4 * old + 0.2 * x[I_WEL] + 0.15,
            park=0.45 * x[I_ENV] + 0.25 + 0.2 * r,
            transit=0.6 * (1 - r) + 0.2 * x[I_ENV] - 0.1,
            police=0.6 * x[I_SEC] + 0.25 * (sim.econ.region_crime[pop.region[i]] - 1),
            community=0.4 * pop.civic[i] + 0.4 * pop.religiosity[i] - 0.15 * x[I_PRO],
            luxury=0.9 * (r - 0.7), gated=0.8 * (r - 0.75) + 0.3 * x[I_SEC],
            private_school=1.0 * kids * (r - 0.6), private_clinic=0.8 * (r - 0.7) + 0.2 * old,
            golf=0.9 * (r - 0.8), offices=0.3 * (r - 0.5), mall=0.15 - 0.1 * r,
            factory=-0.4 - 0.4 * x[I_ENV] + 0.2 * (pop.status[i] == UNEMPLOYED) * (pop.education[i] <= 1),
            temple=0.6 * (getattr(pop, "faith", None) is not None and pop.faith[i] >= 0) * pop.religiosity[i] - 0.1,
        )
        return np.array([u[k] for k in TKEYS])

    def _district_utility(self, sim, i: int, ds: np.ndarray, E: np.ndarray, med_rank: np.ndarray) -> np.ndarray:
        pop = sim.pop
        aw = max(sim.econ.avg_wage, 1e-9)
        r = self._rank[i] if self._rank is not None and i < len(self._rank) else 0.5
        U = E[ds] @ self._prefs(sim, i) - 1.5 * np.abs(r - med_rank[ds])
        occ = getattr(self, "_occupancy", None)
        if occ is not None:
            U += np.clip(1.5 * (1 - occ[ds]), -2.5, 1.0)
        if pop.home[i] == 0:
            burden = self.rent(sim, ds, float(r < 0.5)) / max(pop.income[i], 0.45 * aw)
            U -= 6 * np.maximum(burden - 0.33, 0) + 1.5 * burden
        else:
            price = (sim.wealth.house_unit or 4 * aw) * sim.wealth.house_index * self.land[ds]
            U -= 3 * np.maximum(price * 0.5 - max(pop.wealth[i], 0), 0) / price
        return U

    def _median_rank(self, sim) -> np.ndarray:
        pop = sim.pop
        alive = pop.alive_idx()
        adults = alive[(pop.status[alive] != CHILD) & (pop.district[alive] >= 0)]
        adults = adults[adults < len(self._rank)]
        d = pop.district[adults]
        s = np.bincount(d, weights=self._rank[adults], minlength=self.D)
        n = np.bincount(d, minlength=self.D)
        return np.where(n > 0, s / np.maximum(n, 1), 0.5)

    def _best_district(self, sim, i: int) -> int:
        pop = sim.pop
        ds = np.flatnonzero(self.region == pop.region[i])
        if self._rank is None:
            return int(sim.rng.choice(ds))
        med = getattr(self, "_med_cache", None)
        if med is None:
            med = self._median_rank(sim)
        U = self._district_utility(sim, i, ds, self.eff(), med) + sim.rng.gumbel(0, 0.3, len(ds))
        return int(ds[np.argmax(U)])

    def _sort(self, sim, adults, rank, renters, burden) -> None:
        pop, rng = sim.pop, sim.rng
        E, med = self.eff(), self._median_rank(sim)
        heads = adults[(pop.partner[adults] < 0) | (pop.partner[adults] > adults)]
        p = np.where(pop.home[heads] == 1, 0.003, np.where(pop.age[heads] < 30, 0.04, 0.015))
        movers = set(heads[rng.random(len(heads)) < p].tolist())
        # displacement: renters whose rent eats too much of their income are pushed out
        pushed = set(renters[(burden > 0.6) & (rng.random(len(renters)) < 0.03)].tolist())
        for i in movers | pushed:
            cur = int(pop.district[i])
            ds = np.flatnonzero(self.region == pop.region[i])
            if len(ds) < 2:
                continue
            U = self._district_utility(sim, i, ds, E, med) + rng.gumbel(0, 0.25, len(ds))
            if i in pushed:
                U[ds == cur] = -1e9
            best = int(ds[np.argmax(U)])
            if best == cur or (i not in pushed and U.max() < U[ds == cur][0] + 0.15):
                continue
            self.move_household(sim, i, best)
            if i in pushed:
                self.displaced_year += 1
                self.displaced_total += 1
                sim.stats["displaced"] += 1

    def move_household(self, sim, i: int, d: int) -> None:
        pop = sim.pop
        members = [i]
        p = pop.partner[i]
        if p >= 0 and pop.alive[p] and pop.region[p] == pop.region[i]:
            members.append(int(p))
        kids = np.flatnonzero(((pop.view("mother") == i) | (pop.view("father") == i))
                              & (pop.view("alive") == 1) & (pop.view("status") == CHILD))
        for m in members + kids.tolist():
            if pop.region[m] == self.region[d]:
                self._place(sim, int(m), d)

    # ------------------------------------------------------------------ local democracy
    def cost(self, sim, d: int, t: str) -> float:
        n = max(int(np.sum((self.region_adults(sim)) == d)), 5)
        return TYPES[t]["cost"] * sim.econ.avg_wage * n

    def region_adults(self, sim) -> np.ndarray:
        pop = sim.pop
        alive = pop.alive_idx()
        return pop.district[alive[pop.status[alive] != CHILD]]

    def residents(self, sim, d: int) -> np.ndarray:
        pop = sim.pop
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        return adults[pop.district[adults] == d]

    def _council(self, sim, d: int) -> None:
        """Yearly council vote on what to build with the local budget (or to cut local taxes)."""
        pop = sim.pop
        res = self.residents(sim, d)
        if len(res) < 3:
            return
        C = self.counts()[d]
        # maintenance: public buildings cost upkeep; if the money runs out one closes
        upkeep = sum(0.08 * self.cost(sim, d, b["type"]) for b in self.buildings[d] if TYPES[b["type"]]["public"])
        self.budget[d] -= upkeep
        if self.budget[d] < 0:
            pubs = [k for k, b in enumerate(self.buildings[d]) if TYPES[b["type"]]["public"]]
            if pubs:
                k = int(sim.rng.choice(pubs))
                lost = self.buildings[d].pop(k)
                sim.add_event("district", f"🏚 {self.name[d]} ({self._rname(sim, d)}) cannot afford its "
                                          f"{TYPES[lost['type']]['label'].lower()}; it closes.", level=2)
            self.budget[d] = 0.0
            return
        opts = [t for t in PUBLIC if C[TI[t]] < MAX_PER_TYPE]
        if len(self.buildings[d]) >= PLOTS or not opts:
            if self.budget[d] > 4 * self.cost(sim, d, "school"):
                refund = 0.5 * self.budget[d]
                self.budget[d] -= refund
                ws = np.maximum(pop.wealth[res], 0) + 1e-6
                pop.wealth[res] += refund * ws / ws.sum()
                self.tax_cut[d] = 12
            return
        U = np.array([self._prefs(sim, int(i)) for i in res])
        cols = [TI[t] for t in opts]
        Uo = U[:, cols] * (0.55 ** C[cols]) if opts else np.zeros((len(res), 0))
        tax_pref = 0.5 * (-pop.issues[res, I_TAX]) + 0.6 * (self._rank[res] - 0.5) + 0.1
        Uo = np.column_stack([Uo, tax_pref])
        names = opts + ["cut_taxes"]
        Uo += sim.rng.gumbel(0, 0.15, Uo.shape)
        choice = Uo.argmax(axis=1)
        w = influence_weights(sim, res)
        equal = np.bincount(choice, minlength=len(names)) / len(res)
        weighted = np.bincount(choice, weights=w, minlength=len(names)) / w.sum()
        win_eq, win = int(np.argmax(equal)), int(np.argmax(weighted))
        winner = names[win]
        affordable = winner == "cut_taxes" or self.budget[d] >= self.cost(sim, d, winner)
        order = np.argsort(-weighted)[:4]
        rec = dict(month=sim.month, date=sim.date_str(), kind="council",
                   options=[dict(type=names[k], equal=round(float(equal[k]), 3), weighted=round(float(weighted[k]), 3))
                            for k in order],
                   majority=names[win_eq], winner=winner, money_decided=win != win_eq, built=False)
        lab = lambda t: "cutting local taxes" if t == "cut_taxes" else TYPES[t]["label"].lower()
        where = f"{self.name[d]} ({self._rname(sim, d)})"
        if winner == "cut_taxes":
            refund = 0.6 * self.budget[d]
            self.budget[d] -= refund
            ws = np.maximum(pop.wealth[res], 0) + 1e-6
            pop.wealth[res] += refund * ws / ws.sum()
            self.tax_cut[d] = 12
            rec["built"] = True
        elif affordable:
            self.budget[d] -= self.cost(sim, d, winner)
            self.buildings[d].append(dict(type=winner, month=sim.month, by="council"))
            rec["built"] = True
        if rec["money_decided"]:
            sim.add_event("district", f"💰 {where}: most residents wanted {lab(names[win_eq])}, but the "
                                      f"wealth-weighted council chose {lab(winner)}"
                                      f"{'' if rec['built'] else ' (saving up for it)'}.", level=2)
        elif rec["built"]:
            sim.add_event("district", f"{'💸' if winner == 'cut_taxes' else TYPES[winner]['icon']} {where} council votes for "
                                      f"{lab(winner)} ({weighted[win] * 100:.0f}% of the say).")
        self.votes[d] = rec
        self._log(sim, d, rec)

    def _log(self, sim, d: int, rec: dict) -> None:
        self.log.append(dict(rec, district=d))
        self.log = self.log[-120:]

    def _rname(self, sim, d: int) -> str:
        return sim.regions[self.region[d]]["name"]

    # ------------------------------------------------------------------ private development
    def _private_development(self, sim, adults, rank) -> None:
        pop, rng = sim.pop, sim.rng
        top = adults[rank >= 0.9]
        if len(top) == 0:
            return
        conf = sim.shocks.mods.get("confidence", 1.0)
        self.private_pool += 0.0004 * float(np.maximum(pop.wealth[top], 0).sum()) * conf * (1.1 - 0.4 * sim.econ.unemployment * 5)
        if sim.month % 3:
            return
        E, C = self.eff(), self.counts()
        med = self._median_rank(sim)
        trend = self.land - getattr(self, "_land_q", self.land)
        self._land_q = self.land.copy()
        mix = lambda d, s: sim.regions[self.region[d]]["mix"].get(s, 0.0)
        best, best_s = None, -1e9
        for d in range(self.D):
            urban = sim.regions[self.region[d]]["urban"]
            for t in PRIVATE:
                if C[d, TI[t]] >= MAX_PER_TYPE:
                    continue
                if t in ("luxury", "gated", "golf", "private_school", "private_clinic"):
                    s = 1.4 * med[d] + 0.8 * (self.land[d] - 1) + 8 * trend[d] + 0.3 * urban
                elif t == "offices":
                    s = 0.9 * urban + 0.6 * mix(d, "tech") * 4 + 0.4 * (self.land[d] - 1)
                elif t == "factory":
                    s = 0.8 * mix(d, "manufacturing") * 3 + 0.8 * (1 - self.land[d]) + 0.3 * (1 - med[d])
                else:
                    s = 0.5 + 0.2 * urban
                s -= 0.6 * C[d, TI[t]] + rng.gumbel(0, 0.35)
                if s > best_s:
                    best, best_s = (d, t), s
        if best is None:
            return
        d, t = best
        cost = self.cost(sim, d, t)
        self.private_pool = min(self.private_pool, 3 * cost)
        if self.private_pool < cost:
            return
        res = self.residents(sim, d)
        if len(res) < 3:
            return
        where = f"{self.name[d]} ({self._rname(sim, d)})"
        lab = TYPES[t]["label"].lower()
        # planning permission: residents vote; owners gain from rising land, renters fear rents
        land_up = TYPES[t]["land"]
        U = np.array([self._prefs(sim, int(i))[TI[t]] for i in res])
        U += np.where(pop.home[res] == 1, 2.5, -3.0) * land_up + 0.1 * (pop.status[res] == UNEMPLOYED)
        yes = U + rng.gumbel(0, 0.2, len(res)) > 0
        w = influence_weights(sim, res)
        eq_yes, w_yes = float(yes.mean()), float(w[yes].sum() / w.sum())
        demolished = None
        rec = dict(month=sim.month, date=sim.date_str(), kind="planning", type=t, equal_yes=round(eq_yes, 3),
                   weighted_yes=round(w_yes, 3), approved=w_yes > 0.5, money_decided=(eq_yes > 0.5) != (w_yes > 0.5))
        if w_yes <= 0.5:
            self.private_pool *= 0.8
            if rec["money_decided"]:
                sim.add_event("district", f"🚫 {where}: developers' {lab} blocked by wealthy residents, though most locals wanted it.")
            self._log(sim, d, rec)
            return
        if len(self.buildings[d]) >= PLOTS:
            cheap = [k for k, b in enumerate(self.buildings[d]) if b["type"] in ("social_housing", "community", "park", "factory")]
            if not cheap:
                return
            demolished = self.buildings[d].pop(cheap[0])["type"]
        top_w = np.maximum(pop.wealth[top], 0)
        investor = int(rng.choice(top, p=top_w / top_w.sum())) if top_w.sum() > 0 else int(top[0])
        self.private_pool -= cost
        self.buildings[d].append(dict(type=t, month=sim.month, by="private", investor=pop.names[investor], investor_id=investor))
        rec.update(investor=pop.names[investor], demolished=demolished)
        self._log(sim, d, rec)
        dem = f", demolishing the {TYPES[demolished]['label'].lower()}" if demolished else ""
        money = " Most residents were against it; the wealthy carried the vote." if rec["money_decided"] else ""
        sim.add_event("district", f"{TYPES[t]['icon']} {where}: {pop.names[investor]} finances new {lab}{dem}.{money}",
                      level=2 if (demolished or money) else 1)

    def build(self, sim, d: int, t: str, by: str = "you") -> str | None:
        """God-mode/government build. Paid by the national budget; returns an error message or None."""
        if t not in TYPES:
            return "unknown building type"
        if len(self.buildings[d]) >= PLOTS:
            return "this district has no free plots"
        if self.counts()[d, TI[t]] >= MAX_PER_TYPE:
            return "this district already has enough of these"
        cost = self.cost(sim, d, t)
        sim.econ.debt += cost
        self.buildings[d].append(dict(type=t, month=sim.month, by=by))
        sim.add_event("district", f"{TYPES[t]['icon']} The government builds {TYPES[t]['label'].lower()} in "
                                  f"{self.name[d]} ({self._rname(sim, d)}).")
        return None

    def demolish(self, sim, d: int, k: int) -> None:
        if 0 <= k < len(self.buildings[d]):
            b = self.buildings[d].pop(k)
            sim.add_event("district", f"🚧 {TYPES[b['type']]['label']} in {self.name[d]} is demolished.")

    # ------------------------------------------------------------------ statistics
    def _stats(self, sim, adults, rank, renters, burden) -> None:
        pop = sim.pop
        D = self.D
        d = pop.district[adults]
        n = np.bincount(d, minlength=D).astype(float)
        poor, rich = rank < 0.5, rank >= 0.8
        P, R = max(poor.sum(), 1), max(rich.sum(), 1)
        seg = 0.5 * np.abs(np.bincount(d[poor], minlength=D) / P - np.bincount(d[rich], minlength=D) / R).sum()
        E = self.eff()
        good_pub = E[:, [TI[k] for k in ("school", "clinic", "park", "transit")]].sum(axis=1)
        priv = E[:, [TI[k] for k in ("private_school", "private_clinic", "golf", "gated")]].sum(axis=1)
        amen = good_pub + priv
        gap = float(amen[d[rich]].mean() - amen[d[poor]].mean()) if poor.any() and rich.any() else 0.0
        w = influence_weights(sim, adults)
        top10 = rank >= 0.9
        lw = np.sort(self.land[n > 0])
        self.stats = dict(segregation=float(seg), amenity_gap=gap,
                          voice_top10=float(w[top10].sum() / max(w.sum(), 1e-9)),
                          voice_bottom50=float(w[poor].sum() / max(w.sum(), 1e-9)),
                          land_spread=float(lw[-1] / max(lw[0], 1e-9)) if len(lw) else 1.0,
                          rent_burden=float(np.median(burden)) if len(burden) else 0.0,
                          displaced_year=int(self.displaced_year), money_power=float(money_power(sim)))

    def report(self, sim) -> dict:
        pop = sim.pop
        PL = sim.econ.price_level
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        rank = self._rank[adults] if self._rank is not None and len(self._rank) >= pop.n else np.full(len(adults), 0.5)
        d = pop.district[adults]
        out = []
        for k in range(self.D):
            m = d == k
            wv = pop.wealth[adults[m]] / PL
            q = np.bincount(np.minimum((rank[m] * 5).astype(int), 4), minlength=5) / max(m.sum(), 1)
            out.append(dict(
                id=k, name=self.name[k], region=self._rname(sim, k), cx=round(float(self.cx[k]), 4), cy=round(float(self.cy[k]), 4),
                r=round(float(self.r[k]), 4), land=round(float(self.land[k]), 3), n=int(m.sum()),
                median_wealth=round(float(np.median(wv)), 1) if m.any() else 0.0,
                income=round(float(pop.income[adults[m]].mean() / PL), 1) if m.any() else 0.0,
                owners=round(float(pop.home[adults[m]].mean()), 2) if m.any() else 0.0,
                budget=round(float(self.budget[k] / PL), 1), tax_cut=int(self.tax_cut[k]),
                quintiles=[round(float(v), 3) for v in q],
                buildings=[dict(type=b["type"], by=b["by"], investor=b.get("investor"), year=sim.cfg["start_year"] + b["month"] // 12)
                           for b in self.buildings[k]],
                vote=self.votes[k], rent=round(float(self.rent(sim, np.array([k]))[0] / PL), 1),
            ))
        return dict(districts=out, stats={k: round(v, 4) if isinstance(v, float) else v for k, v in self.stats.items()},
                    log=self.log[-25:][::-1], plots=PLOTS,
                    types={k: dict(label=v["label"], icon=v["icon"], public=v["public"], desc=v["desc"]) for k, v in TYPES.items()},
                    private_pool=round(self.private_pool / PL, 1))


def _label(t: str) -> str:
    return "cutting local taxes" if t == "cut_taxes" else TYPES[t]["label"].lower()


def describe_for(sim, i: int) -> str | None:
    """One line about the person's neighbourhood, for prompts."""
    ds = getattr(sim, "districts", None)
    d = int(sim.pop.district[i]) if ds is not None else -1
    if d < 0:
        return None
    land = ds.land[d]
    kind = "an expensive, well-off" if land > 1.2 else "a cheap, working-class" if land < 0.85 else "a mixed"
    has = ", ".join(sorted({TYPES[b["type"]]["label"].lower() for b in ds.buildings[d]})[:6]) or "few amenities"
    line = f"Lives in {ds.name[d]}, {kind} district (has {has})."
    v = ds.votes[d]
    if v and sim.month - v["month"] <= 24:
        if v.get("money_decided"):
            line += f" The council chose {_label(v['winner'])} although most residents wanted {_label(v['majority'])}."
        else:
            line += f" The council recently voted for {_label(v['winner'])}."
    return line


def grievance(sim, i: int) -> list[str]:
    ds = getattr(sim, "districts", None)
    pop = sim.pop
    d = int(pop.district[i]) if ds is not None else -1
    if d < 0 or pop.status[i] == CHILD:
        return []
    out = []
    aw = sim.econ.avg_wage
    if pop.home[i] == 0 and ds.rent(sim, np.array([d]))[0] > 0.4 * max(pop.income[i], 0.45 * aw):
        out.append(f"struggling with the rent in {ds.name[d]}")
    v = ds.votes[d]
    rank = ds._rank[i] if ds._rank is not None and i < len(ds._rank) else 0.5
    if v and v.get("money_decided") and rank < 0.6 and sim.month - v["month"] <= 18 and v["majority"] != "cut_taxes":
        out.append(f"angry that the {ds.name[d]} council ignored residents who wanted {_label(v['majority'])}")
    return out
