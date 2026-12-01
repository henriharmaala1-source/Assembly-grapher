from __future__ import annotations

import numpy as np

from agents import personas as P
from politics.policy import platform_to_policy
from sim.constants import (TREND_KEYS, ISSUES, K, CHILD, EMPLOYED, UNEMPLOYED, STUDENT, I_TAX, I_WEL,
                           O, C, E, A, N)
from society.trends import TRENDS, TrendState, appeal, context_boost, features

ARCH_RELIGIOSITY = {
    "urban_professional": 0.2, "entrepreneur": 0.15, "small_business": 0.45, "industrial_worker": 0.4,
    "rural_traditionalist": 0.65, "public_servant": 0.3, "green_idealist": 0.12, "service_worker": 0.35,
    "religious_conservative": 0.88, "student": 0.2, "newcomer": 0.55,
}
GENERATIONS = [("Silent", -10_000, 1946), ("Boomers", 1946, 1965), ("Gen X", 1965, 1981), ("Millennials", 1981, 1997),
               ("Gen Z", 1997, 2013), ("Gen Alpha", 2013, 2029), ("Gen Beta", 2029, 2045), ("Gen Gamma", 2045, 2061),
               ("Gen Delta", 2061, 2077), ("Gen Epsilon", 2077, 10_000)]


def generation_of(birth_year: float) -> int:
    for g, (_, lo, hi) in enumerate(GENERATIONS):
        if lo <= birth_year < hi:
            return g
    return len(GENERATIONS) - 1


class Society:
    """Culture, social trends, wellbeing, protests and generations.

    Runs every month after the economy. Everything is numeric and rule-based; in later phases the
    LLM layer will narrate trends and protests and can seed new ones, using the same hooks.
    """

    def __init__(self, sim):
        sc = sim.cfg.get("society", {})
        self.trend_frequency = float(sc.get("trend_frequency", 1.0))
        self.protest_threshold = float(sc.get("protest_threshold", 0.02))
        self.real_population = int(sc.get("real_population", 5_500_000))
        self.trends = {k: TrendState(k) for k in TREND_KEYS}
        self.custom_specs: dict = {}
        self.n_seen = 0
        self.births_12m = [0] * 36
        self.protest = None
        self.protest_history: list[dict] = []
        self.wage_push = self.tech_bonus = self.trust_bonus = self.crime_add = self.approval_penalty = 0.0
        self.productivity_factor = 1.0
        self.fear = 0.0
        self.salience_bonus: dict = {}
        self.happy_bonus = None
        self.indicators: dict = {}

    def spec(self, key: str) -> dict:
        return self.custom_specs.get(key, TRENDS[key])

    def start_custom_trend(self, sim, spec: dict, strength: float = 1.0) -> str:
        """Register a Game-Master-designed product or movement in a free custom slot and seed it."""
        slots = [k for k in TREND_KEYS if k.startswith("custom")]
        free = [k for k in slots if not self.trends[k].active]
        key = free[0] if free else min(slots, key=lambda k: self.trends[k].start_month)
        if self.trends[key].active:
            self.stop_trend(sim, key)
        self.custom_specs[key] = dict(TRENDS[key], **spec, custom=True)
        self.trends[key] = TrendState(key)
        self.start_trend(sim, key, strength=strength)
        return key

    # ------------------------------------------------------------------ agent initialisation
    def _init_new_agents(self, sim) -> None:
        pop, rng = sim.pop, sim.rng
        start = self.n_seen
        for i in range(start, pop.n):
            parents = [p for p in (pop.mother[i], pop.father[i]) if p >= 0]
            if parents and pop.status[i] == CHILD:
                pop.religiosity[i] = np.clip(np.mean(pop.religiosity[parents]) + rng.normal(0, 0.08), 0, 1)
                pop.civic[i] = 0.2
                pop.online[i] = 0.1
            else:
                arch = P.ARCHETYPES[pop.archetype[i]]["key"] if pop.archetype[i] >= 0 else "service_worker"
                base = ARCH_RELIGIOSITY.get(arch, 0.35) + 0.004 * (pop.age[i] - 45)
                pop.religiosity[i] = np.clip(base + rng.normal(0, 0.15), 0, 1)
                pop.online[i] = np.clip(0.8 - 0.011 * max(pop.age[i] - 22, 0) + rng.normal(0, 0.1), 0.03, 0.95)
                pop.civic[i] = np.clip(self._civic_target(sim, np.array([i]))[0] + rng.normal(0, 0.08), 0, 1)
            pop.happiness[i] = 0.6
        self.n_seen = pop.n

    def _civic_target(self, sim, idx):
        pop = sim.pop
        return np.clip(0.05 + 0.3 * pop.big5[idx, A] + 0.15 * pop.big5[idx, C] + 0.2 * pop.religiosity[idx]
                       + 0.04 * pop.education[idx] + 0.1 * (pop.age[idx] > 50) - 0.12 * pop.online[idx], 0, 1)

    # ------------------------------------------------------------------ monthly step
    def step(self, sim) -> None:
        pop, rng = sim.pop, sim.rng
        self._init_new_agents(sim)
        self.births_12m = self.births_12m[1:] + [sim.stats.get("births", 0)]
        adults = pop.adults_idx(sim.cfg["politics"]["voting_age"])
        if len(adults) < 5:
            return
        pos = np.full(pop.n, -1, dtype=np.int64)
        pos[adults] = np.arange(len(adults))
        edges = sim.net.edge_array()
        if len(edges):
            eu, ev = pos[edges[:, 0]], pos[edges[:, 1]]
            ok = (eu >= 0) & (ev >= 0)
            eu, ev = eu[ok], ev[ok]
        else:
            eu = ev = np.zeros(0, dtype=np.int64)
        deg = np.bincount(eu, minlength=len(adults)) + np.bincount(ev, minlength=len(adults))
        self._edges, self._deg = (eu, ev), deg

        self._culture(sim, adults)
        self._trends(sim, adults)
        self._wellbeing(sim, adults)
        self._protests(sim, adults)
        self._indicators(sim, adults)

    def neighbor_mean(self, values: np.ndarray) -> np.ndarray:
        eu, ev = self._edges
        s = np.zeros(len(self._deg) if values.ndim == 1 else (len(self._deg), values.shape[1]))
        np.add.at(s, eu, values[ev])
        np.add.at(s, ev, values[eu])
        d = np.maximum(self._deg, 1)
        return s / (d if values.ndim == 1 else d[:, None])

    # ------------------------------------------------------------------ culture
    def _culture(self, sim, adults) -> None:
        pop = sim.pop
        years = sim.month / 12
        urban = np.array([r["urban"] for r in sim.regions])[pop.region[adults]]
        age = pop.age[adults]
        young = age < 26
        # secularisation happens mostly in the formative years: young adults drift below their parents
        crisis = 1.0 if {s.kind for s in sim.shocks.active} & {"war", "pandemic", "disaster"} else 0.0
        rel_target = pop.core[adults, 5] * -0.25 + 0.35 - 0.12 * urban - 0.03 * pop.education[adults]
        pop.religiosity[adults] += np.where(young, 0.01, 0.0015) * (rel_target - pop.religiosity[adults]) + 0.0008 * crisis
        online_target = np.clip(0.8 - 0.011 * np.maximum(age - 22, 0) + 0.004 * years + 0.15 * (pop.big5[adults, E] - 0.5), 0.03, 0.95)
        pop.online[adults] += 0.02 * (online_target - pop.online[adults])
        pop.civic[adults] += 0.01 * (self._civic_target(sim, adults) - pop.civic[adults])

    # ------------------------------------------------------------------ trends
    def _trends(self, sim, adults) -> None:
        pop, rng = sim.pop, sim.rng
        n = len(adults)
        f = features(sim, adults)
        adopt = pop.trends[adults]
        exposure = self.neighbor_mean(adopt)
        online = pop.online[adults]
        spend = np.ones(n)
        self.happy_bonus = np.zeros(n)
        agg = {}
        for t, key in enumerate(TREND_KEYS):
            spec, st = self.spec(key), self.trends[key]
            if spec.get("custom") and not st.active:
                continue
            ap = appeal(spec, f, n)
            if not st.active:
                p = self.trend_frequency * context_boost(sim, key) / (spec["years"] * 12)
                if rng.random() < p:
                    self.start_trend(sim, key, strength=1.0, spontaneous=True, _adults=adults, _appeal=ap)
                    adopt = pop.trends[adults]
                else:
                    continue
            share = adopt[:, t].mean()
            months = sim.month - st.start_month
            # only people the trend suits (appeal > 0.5) adopt; exposure comes from friends plus media/online buzz
            fit = np.clip((ap - 0.4) / 0.4, 0, 1)
            buzz = 0.5 * spec["media"] * share * (0.3 + 0.7 * online)
            p_adopt = np.clip(spec["rate"] * fit * (exposure[:, t] + buzz) + 0.0003 * fit, 0, 0.5)
            fatigue = spec["fad"] * np.clip((months - 18) / 30, 0, 1) * 0.06
            p_drop = np.clip(spec["decay"] + 0.04 * (ap < 0.4) + fatigue, 0, 0.6)
            r = rng.random(n)
            new = (adopt[:, t] == 0) & (r < p_adopt)
            drop = (adopt[:, t] == 1) & (r < p_drop)
            adopt[new, t] = 1
            adopt[drop, t] = 0
            pop.trends[adults, t] = adopt[:, t]
            st.prev_share, st.share = st.share, float(adopt[:, t].mean())
            st.peak = max(st.peak, st.share)
            self._milestones(sim, st, spec)
            if st.active and st.share < 0.003 and months > 6:
                st.active = False
                pop.trends[adults, t] = 0
                if st.peak > 0.03:
                    sim.add_event("society", f"{spec['icon']} {spec['label']} has faded away (peaked at {st.peak * 100:.0f}% of adults).")
                continue
            on = adults[adopt[:, t] == 1]
            if len(on):
                self._apply_effects(sim, key, spec, st, on, adopt[:, t] == 1, spend)
            agg[key] = st.share
        pop.spend_mult[pop.alive_idx()] = 1.0
        pop.spend_mult[adults] = spend
        self.wage_push = 0.06 * agg.get("labor_movement", 0.0)
        self.tech_bonus = 0.025 * agg.get("startup_culture", 0.0)
        civic_mean = float(pop.civic[adults].mean())
        self.trust_bonus = (0.2 * (civic_mean - 0.3) + 0.15 * agg.get("volunteering", 0.0)
                            - 0.3 * agg.get("conspiracy", 0.0) - 0.1 * max(float(online.mean()) - 0.6, 0))

    def _apply_effects(self, sim, key, spec, st, on, mask, spend) -> None:
        pop, rng = sim.pop, sim.rng
        for issue, d in spec.get("push", {}).items():
            k = ISSUES.index(issue)
            pop.issues[on, k] = np.clip(pop.issues[on, k] + d, -1, 1)
        if "rel" in spec:
            pop.religiosity[on] = np.clip(pop.religiosity[on] + spec["rel"], 0, 1)
        if "civic" in spec:
            pop.civic[on] = np.clip(pop.civic[on] + spec["civic"], 0, 1)
        if "online" in spec:
            pop.online[on] = np.clip(pop.online[on] + spec["online"], 0, 1)
        if "trust" in spec:
            pop.trust[on] = np.clip(pop.trust[on] + spec["trust"], 0, 1)
        if "health" in spec:
            pop.health[on] = np.clip(pop.health[on] + spec["health"], 0.03, 1)
        if "happy" in spec:
            self.happy_bonus[mask] += spec["happy"] * 10
        if "spend" in spec:
            spend[mask] *= spec["spend"]
        if "wealth" in spec:
            pop.wealth[on] += spec["wealth"] * np.maximum(pop.wealth[on], 0)
        if spec.get("bubble"):
            ph = st.phase()
            ret = 0.05 if ph in ("growing", "emerging", "mainstream") and st.share >= st.prev_share else -0.09
            stake = 0.25 * np.maximum(pop.wealth[on], 0)
            pop.wealth[on] += stake * ret * rng.uniform(0.3, 1.7, len(on))
        if spec.get("relocate"):
            urban = np.array([r["urban"] for r in sim.regions])
            movers = on[(urban[pop.region[on]] > 0.55) & (rng.random(len(on)) < spec["relocate"])]
            rural = np.flatnonzero(urban < 0.55)
            from agents.demographics import move_household
            for i in movers:
                move_household(sim, int(i), int(rng.choice(rural)))

    def _milestones(self, sim, st: TrendState, spec) -> None:
        def once(tag, text):
            if tag not in st.milestones:
                st.milestones.add(tag)
                sim.add_event("society", f"{spec['icon']} {text}")
        if st.share >= 0.05:
            once("5", f"{spec['label']} is catching on ({st.share * 100:.0f}% of adults).")
        if st.share >= 0.2:
            once("20", f"{spec['label']} goes mainstream ({st.share * 100:.0f}% of adults).")
        if st.peak >= 0.08 and st.share < st.peak * 0.6:
            once("fade", f"{spec['label']} is losing steam ({st.share * 100:.0f}%, down from {st.peak * 100:.0f}%).")
            if spec.get("bubble"):
                once("crash", "The crypto bubble bursts; speculators lose their savings.")

    def start_trend(self, sim, key: str, strength: float = 1.0, spontaneous: bool = False, _adults=None, _appeal=None) -> None:
        pop, rng = sim.pop, sim.rng
        spec, st = self.spec(key), self.trends[key]
        t = TREND_KEYS.index(key)
        adults = _adults if _adults is not None else pop.adults_idx(sim.cfg["politics"]["voting_age"])
        if len(adults) == 0:
            return
        ap = _appeal if _appeal is not None else appeal(spec, features(sim, adults), len(adults))
        if not st.active:
            st.active, st.start_month, st.peak, st.share, st.prev_share = True, sim.month, 0.0, 0.0, 0.0
            st.milestones = set()
            st.times += 1
        n_seed = max(2, int(len(adults) * 0.015 * strength))
        w = ap ** 3
        seed = rng.choice(adults, size=min(n_seed, len(adults)), replace=False, p=w / w.sum())
        pop.trends[seed, t] = 1
        st.share = float(pop.trends[adults, t].mean())
        who = self._describe_adopters(sim, seed)
        sim.add_event("society", f"{spec['icon']} New trend: {spec['label']} is emerging among {who}."
                      + ("" if spontaneous else " (injected)"))

    def stop_trend(self, sim, key: str) -> None:
        st = self.trends[key]
        st.active = False
        sim.pop.trends[:, TREND_KEYS.index(key)] = 0
        st.share = 0.0
        sim.add_event("society", f"{self.spec(key)['icon']} {self.spec(key)['label']} was suppressed.")

    def _describe_adopters(self, sim, idx) -> str:
        pop = sim.pop
        parts = []
        age = pop.age[idx].mean()
        parts.append("young" if age < 33 else "middle-aged" if age < 55 else "older")
        urban = np.array([r["urban"] for r in sim.regions])[pop.region[idx]].mean()
        parts.append("urban" if urban > 0.6 else "rural" if urban < 0.4 else "")
        arch = np.bincount(pop.archetype[idx][pop.archetype[idx] >= 0], minlength=len(P.ARCHETYPES)).argmax()
        label = P.ARCHETYPES[arch]["label"].lower()
        return " ".join(p for p in parts if p) + f" people, especially {label}s"

    # ------------------------------------------------------------------ wellbeing
    def _wellbeing(self, sim, adults) -> None:
        pop, econ = sim.pop, sim.econ
        prev = np.maximum(pop.prev_income[adults], 1e-3)
        income_change = np.clip((pop.income[adults] - prev) / prev, -0.5, 0.5)
        crime = econ.region_crime[pop.region[adults]]
        partnered = (pop.partner[adults] >= 0).astype(float)
        z = (1.0 * (pop.income_pct[adults] - 0.5) + 2.0 * (pop.health[adults] - 0.75) + 1.5 * income_change
             - 0.9 * (pop.status[adults] == UNEMPLOYED) + 0.35 * partnered + 0.3 * np.minimum(self._deg, 8) / 8
             + 0.6 * (pop.trust[adults] - 0.5) + 0.5 * pop.civic[adults] + 0.25 * pop.religiosity[adults]
             - 0.5 * np.maximum(crime - 1, 0) - 0.3 * np.maximum(pop.online[adults] - 0.7, 0)
             + 0.4 * (econ.env_quality - 0.6) + (self.happy_bonus if self.happy_bonus is not None else 0) + 0.25
             + 3 * sim.shocks.mods.get("happiness", 0.0)
             + (0.6 * sim.markets.bonus_for(sim, adults) if getattr(sim, "markets", None) is not None else 0.0))
        target = 1 / (1 + np.exp(-z))
        pop.happiness[adults] += 0.15 * (target - pop.happiness[adults])

    # ------------------------------------------------------------------ protests & movements
    def _protests(self, sim, adults) -> None:
        pop, rng, pol = sim.pop, sim.rng, sim.politics
        self.salience_bonus, self.approval_penalty, self.crime_add, self.productivity_factor = {}, 0.0, 0.0, 1.0
        self.fear = sim.regime.fear()
        pop.protesting[pop.alive_idx()] = -1
        if not pol.coalition:
            return
        prev = np.maximum(pop.prev_income[adults], 1e-3)
        drop = np.clip((prev - pop.income[adults]) / prev, 0, 0.5)
        consp = pop.trends[adults, TREND_KEYS.index("conspiracy")]
        g = np.clip(1.6 * (0.5 - pop.satisfaction[adults]) + 0.3 * (pop.status[adults] == UNEMPLOYED) + 1.2 * drop + 0.2 * consp
                    + 0.35 * (pop.suffering[adults] > 0), 0, 1)
        pop.grievance[adults] += 0.3 * (g - pop.grievance[adults])
        gov = pol.coalition_platform()
        gap = pop.salience[adults] * np.abs(pop.issues[adults] - gov)
        topic = gap.argmax(axis=1)
        threshold = 0.24 + 0.2 * pop.big5[adults, A] + 0.1 * pop.big5[adults, C] - 0.15 * pop.big5[adults, N] + self.fear
        drive = pop.grievance[adults] * (0.7 + 0.5 * pop.civic[adults] + 0.3 * pop.big5[adults, E])
        proof = self.neighbor_mean((pop.grievance[adults] > 0.4).astype(float))
        momentum = np.zeros(len(adults))
        if self.protest is not None:
            momentum = (topic == self.protest["topic"]) * min(self.protest["size"] * 1.5, 0.08)
        labor = pop.trends[adults, TREND_KEYS.index("labor_movement")] * np.isin(topic, [I_TAX, I_WEL]) * 0.15
        # only a fraction of willing people actually turn out in a given month
        joins = (drive + momentum + labor > threshold) & (proof + momentum > 0.2) & (rng.random(len(adults)) < 0.3)
        counts = np.bincount(topic[joins], minlength=K)
        k = int(counts.argmax())
        size = counts[k] / len(adults)
        if size < self.protest_threshold:
            if self.protest is not None:
                p = self.protest
                sim.add_event("society", f"Protests over {ISSUES[p['topic']]} die down after {p['months']} months "
                              f"(peak {p['peak'] * 100:.1f}% of adults).")
                self.protest_history.append(dict(p))
                self.protest = None
            self.indicators["protest_size"] = 0.0
            return
        part = adults[joins & (topic == k)]
        pop.protesting[part] = k
        side = float(pop.issues[part, k].mean())
        direction = ISSUES[k] if abs(side) < 0.05 else (
            {"taxes": ("against taxes", "for higher taxes on the rich"), "welfare": ("against welfare spending", "to defend welfare"),
             "immigration": ("against immigration", "for refugees and immigrants"), "environment": ("against green rules", "for climate action"),
             "security": ("against police powers", "for law and order"), "progress": ("for traditional values", "for equal rights"),
             "autonomy": ("for a strong central state", "for regional autonomy")}[ISSUES[k]][int(side > 0)])
        people = size * self.real_population * 0.8
        labor_share = self.trends["labor_movement"].share
        strike = k in (I_TAX, I_WEL) and labor_share > 0.08 and size > 0.03
        if self.protest is None or self.protest["topic"] != k:
            if self.protest is not None:
                self.protest_history.append(dict(self.protest))
            self.protest = dict(topic=k, start=sim.month, months=0, size=size, peak=size, side=side, label=direction)
            kind = "General strike" if strike else "Protests"
            sim.add_event("society", f"✊ {kind} {direction}: about {people / 1000:,.0f}k people ({size * 100:.1f}% of adults) take to the streets.")
        p = self.protest
        p["months"] += 1
        p["size"], p["side"], p["label"] = size, side, direction
        if size > p["peak"] * 1.5 and size > 0.04:
            sim.add_event("society", f"✊ Protests {direction} swell to {people / 1000:,.0f}k people ({size * 100:.1f}%).")
        p["peak"] = max(p["peak"], size)
        self.indicators["protest_size"] = size
        self.salience_bonus = {ISSUES[k]: 4 * size}
        self.approval_penalty = 2.0 * size
        self.crime_add = 1.5 * max(size - 0.04, 0)
        if strike:
            self.productivity_factor = 1 - min(0.5 * size, 0.06)
        # concession: the government's policy target bends toward protesters on that issue
        alt = gov.copy()
        alt[k] = side
        w = min(size * 0.8, 0.08)
        concession = platform_to_policy(alt)
        for lever, v in concession.items():
            pol.target_policy[lever] += w * (v - pol.target_policy[lever])
        if not sim.regime.is_democratic():
            # in a non-democracy protests don't bring the government down: they get repressed, unless they become a revolution
            sim.regime.handle_mass_protest(sim, size, p["months"], direction)
            return
        if (p["months"] >= 4 and size > 0.1 and pol.approval < 0.33 and sim.month - pol.formed_month > 18
                and pol.next_election - sim.month > 9 and sim.month - getattr(self, "last_collapse", -999) > 36
                and rng.random() < 0.25):
            self.last_collapse = sim.month
            sim.add_event("government", f"Government falls after mass protests {direction}; snap election called.")
            pol.hold_election(sim)

    # ------------------------------------------------------------------ indicators
    def _indicators(self, sim, adults) -> None:
        pop = sim.pop
        alive = pop.alive_idx()
        age = pop.age[alive]
        women = alive[(pop.sex[alive] == 1) & (age >= 15) & (age < 50)]
        urban = np.array([r["urban"] for r in sim.regions])
        working = alive[(age >= 25) & (age < 65)]
        mid = adults[(pop.age[adults] >= 25) & (pop.age[adults] < 60)]
        birth_year = sim.cfg["start_year"] + pop.birth_month[alive] / 12
        edges = np.array([g[2] for g in GENERATIONS[:-1]])
        gens = np.bincount(np.searchsorted(edges, birth_year, side="right"), minlength=len(GENERATIONS)) / max(len(alive), 1)
        ind = self.indicators
        ind.update(
            religiosity=float(pop.religiosity[adults].mean()), online=float(pop.online[adults].mean()),
            civic=float(pop.civic[adults].mean()), happiness=float(pop.happiness[adults].mean()),
            loneliness=float(((self._deg < 2) & (pop.partner[adults] < 0)).mean()),
            partnered=float((pop.partner[mid] >= 0).mean()) if len(mid) else 0.0,
            tfr=float(sum(self.births_12m) / 3 / max(len(women), 1) * 35),
            median_age=float(np.median(age)) if len(age) else 0.0,
            university=float((pop.education[working] == 3).mean()) if len(working) else 0.0,
            urban_share=float((urban[pop.region[alive]] > 0.55).mean()),
            immigrant_share=float(pop.immigrant[alive].mean()),
            mean_trust=float(pop.trust[adults].mean()),
        )
        ind.setdefault("protest_size", 0.0)
        for key in TREND_KEYS:
            ind[f"trend_{key}"] = self.trends[key].share
        for g, (name, _, _) in enumerate(GENERATIONS):
            ind[f"gen_{name}"] = float(gens[g])
        for k, issue in enumerate(ISSUES):
            ind[f"value_{issue}"] = float(pop.issues[adults, k].mean())
        sim.metrics["mean_trust"] = ind["mean_trust"]

    def snapshot(self) -> dict:
        trends = []
        for key in TREND_KEYS:
            st, spec = self.trends[key], self.spec(key)
            if spec.get("custom") and key not in self.custom_specs:
                continue
            trends.append(dict(key=key, label=spec["label"], icon=spec["icon"], desc=spec["desc"], active=st.active,
                               phase=st.phase(), share=round(st.share, 4), peak=round(st.peak, 4),
                               custom=bool(spec.get("custom"))))
        return dict(trends=trends, protest=self.protest, indicators={k: round(v, 4) for k, v in self.indicators.items()},
                    generations=[g[0] for g in GENERATIONS], trend_frequency=self.trend_frequency)
