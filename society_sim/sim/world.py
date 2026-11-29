from __future__ import annotations

import gzip
import pickle
from collections import defaultdict, deque
from pathlib import Path

import numpy as np

from agents import demographics, opinions
from agents import personas as P
from agents.network import SocialNetwork
from agents.population import Population
from economy.macro import Economy
from politics.government import Politics
from politics.policy import clamp
from sim.shocks import ShockManager
from society.core import Society, generation_of, GENERATIONS
from sim.constants import TREND_KEYS
from sim.constants import BIG5, EDU_NAMES, ISSUES, STATUS_NAMES, I_TAX, I_WEL, I_IMM, I_PRO, I_SEC, EMPLOYED

MONTHS = ["Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"]
FATES = ["alive", "died", "emigrated"]


class Simulation:
    """Owns the whole world state. Pure Python/numpy, no I/O: the GUI and (later) the LLM layer call into it."""

    def __init__(self, cfg: dict, seed: int | None = None, population: int | None = None):
        self.cfg = cfg
        if population:
            cfg["population"]["initial"] = int(population)
        self.seed = seed if seed is not None else cfg.get("seed")
        if self.seed is None:
            self.seed = int(np.random.SeedSequence().entropy % 2**31)
        self.rng = np.random.default_rng(self.seed)
        self.month = 0
        self.regions = cfg["regions"]
        self.sector_names = list(cfg["sectors"].keys())
        self.min_edu = {s: int(cfg["sectors"][s]["min_edu"]) for s in self.sector_names}
        self.policy = clamp(dict(cfg["policy"]))
        self.stats: dict = defaultdict(int)
        self.metrics: dict = {}
        self.events: deque = deque(maxlen=400)
        self.talk_log: deque = deque(maxlen=300)
        self.event_seq = 0
        self.shocks = ShockManager(cfg)
        self._flags: dict = {}

        self.pop = Population(capacity=max(256, int(cfg["population"]["initial"] * 2)))
        self.reveal_secrets = False
        self.econ = Economy(self)
        from politics.regime import Regime
        self.regime = Regime(self)
        self.politics = Politics(self)
        from politics.campaign import Campaign
        self.campaign = Campaign(self)
        self.async_jobs = False
        self.net = SocialNetwork(cfg)
        self.society = Society(self)
        demographics.create_initial_population(self)
        self.net.build(self)
        self.society._init_new_agents(self)
        self._update_metrics()
        self.econ.step(self)
        self.politics.initialise(self)
        self.society.step(self)
        self.politics.step(self)
        self._update_metrics()
        from sim.history import History
        self.history = History()
        self.history.record(self)

    # ------------------------------------------------------------------ time
    def date_str(self, month: int | None = None) -> str:
        m = self.month if month is None else month
        return f"{MONTHS[m % 12]} {self.cfg['start_year'] + m // 12}"

    def step_month(self) -> None:
        self.stats = defaultdict(int)
        self.shocks.step(self)
        demographics.step(self)
        self.econ.step(self)
        self.society.step(self)
        opinions.step(self)
        self._update_metrics()
        self.politics.step(self)
        if not self.async_jobs:
            self.campaign.process_sync(self)
        self.month += 1
        self.history.record(self)
        self._detect_events()

    def tick(self, months: int = 1) -> None:
        for _ in range(max(1, int(months))):
            self.step_month()

    def _update_metrics(self) -> None:
        alive = self.pop.alive_idx()
        self.metrics["population"] = int(len(alive))
        self.metrics["immigrant_share"] = float(self.pop.immigrant[alive].mean()) if len(alive) else 0.0
        self.metrics.update(opinions.polarization(self))

    def add_event(self, kind: str, text: str) -> None:
        self.event_seq += 1
        self.events.append(dict(id=self.event_seq, month=self.month, date=self.date_str(), kind=kind, text=text))

    def _detect_events(self) -> None:
        e, f = self.econ, self._flags
        if e.growth < -0.004 and not f.get("recession") and len(e.gdp_hist) == 13:
            f["recession"] = True
            self.add_event("economy", f"Recession: real GDP down {abs(e.growth) * 100:.1f}% year on year.")
        elif e.growth > 0.012 and f.get("recession"):
            f["recession"] = False
            self.add_event("economy", "The economy is growing again.")
        for level in (0.10, 0.15):
            key = f"u{level}"
            if e.unemployment > level and not f.get(key):
                f[key] = True
                self.add_event("economy", f"Unemployment passes {level * 100:.0f}%.")
            elif e.unemployment < level - 0.02:
                f[key] = False
        if e.inflation > 0.06 and not f.get("infl"):
            f["infl"] = True
            self.add_event("economy", f"Inflation surges to {e.inflation * 100:.1f}%.")
        elif e.inflation < 0.04:
            f["infl"] = False
        dr = e.fiscal.get("debt_ratio", 0)
        if dr > 1.0 and not f.get("debt"):
            f["debt"] = True
            self.add_event("economy", f"Public debt exceeds 100% of GDP ({dr * 100:.0f}%).")
        elif dr < 0.9:
            f["debt"] = False
        if self.metrics.get("dispersion", 1) < 0.18 and not f.get("consensus"):
            f["consensus"] = True
            self.add_event("society", "Warning: opinions are collapsing toward consensus (low polarization).")
        elif self.metrics.get("dispersion", 1) > 0.22:
            f["consensus"] = False

    # ------------------------------------------------------------------ GUI views
    def agents_payload(self) -> dict:
        pop = self.pop
        idx = pop.alive_idx()
        X = pop.issues[idx]
        econ_axis = X[:, [I_TAX, I_WEL]].mean(axis=1)
        social_axis = (X[:, I_IMM] + X[:, I_PRO] - X[:, I_SEC]) / 3
        P_ = self.econ.price_level
        return dict(
            id=idx.tolist(),
            x=np.round(pop.x[idx], 4).tolist(),
            y=np.round(pop.y[idx], 4).tolist(),
            party=pop.party[idx].tolist(),
            econ=np.round(econ_axis, 3).tolist(),
            social=np.round(social_axis, 3).tolist(),
            wealth=np.round(pop.wealth[idx] / P_, 1).tolist(),
            status=pop.status[idx].tolist(),
            trust=np.round(pop.trust[idx], 3).tolist(),
            rel=np.round(pop.religiosity[idx], 2).tolist(),
            online=np.round(pop.online[idx], 2).tolist(),
            happy=np.round(pop.happiness[idx], 2).tolist(),
            gen=[generation_of(self.cfg["start_year"] + b / 12) for b in pop.birth_month[idx]],
            trends=(pop.trends[idx] @ (1 << np.arange(len(TREND_KEYS)))).astype(int).tolist(),
            protest=pop.protesting[idx].tolist(),
            sat=np.round(pop.satisfaction[idx], 3).tolist(),
            age=np.round(pop.age[idx], 1).tolist(),
        )

    def agent_detail(self, i: int) -> dict:
        pop = self.pop
        if i < 0 or i >= pop.n:
            raise KeyError(i)
        arch = pop.archetype[i]
        label = P.ARCHETYPES[arch]["label"] if arch >= 0 else "Child"
        P_ = self.econ.price_level
        sector = self.sector_names[pop.sector[i]] if pop.sector[i] >= 0 and pop.status[i] == EMPLOYED else None
        rel = lambda j: (dict(id=int(j), name=pop.names[j], alive=bool(pop.alive[j])) if j >= 0 else None)
        kids = np.flatnonzero((pop.view("mother") == i) | (pop.view("father") == i))
        party = int(pop.party[i])
        return dict(
            id=int(i), name=pop.names[i], alive=bool(pop.alive[i]), fate=FATES[int(pop.fate[i])],
            age=round(float(pop.age[i]), 1), sex="female" if pop.sex[i] == 1 else "male",
            region=self.regions[pop.region[i]]["name"], archetype=label,
            persona=P.persona_text(pop, i, label) if arch >= 0 else "Child",
            immigrant=bool(pop.immigrant[i]), status=STATUS_NAMES[pop.status[i]], sector=sector,
            education=EDU_NAMES[pop.education[i]],
            wage=round(float(pop.wage[i] / P_), 1), income=round(float(pop.income[i] / P_), 1),
            wealth=round(float(pop.wealth[i] / P_), 1), taxes=round(float(pop.taxes_paid[i] / P_), 1),
            benefits=round(float(pop.benefits[i] / P_), 1), income_pct=round(float(pop.income_pct[i]), 2),
            health=round(float(pop.health[i]), 2), trust=round(float(pop.trust[i]), 2),
            satisfaction=round(float(pop.satisfaction[i]), 2), loyalty=round(float(pop.loyalty[i]), 2),
            party=self.politics.parties[party].short if party >= 0 else None,
            last_vote=self.politics.parties[pop.last_vote[i]].short if pop.last_vote[i] >= 0 else None,
            unemployed_months=int(pop.unemp_months[i]),
            big5={k: round(float(v), 2) for k, v in zip(BIG5, pop.big5[i])},
            issues={k: round(float(v), 2) for k, v in zip(ISSUES, pop.issues[i])},
            salience={k: round(float(v), 2) for k, v in zip(ISSUES, pop.salience[i])},
            anchor={k: round(float(v), 2) for k, v, w in zip(ISSUES, pop.anchor[i], pop.anchor_w[i]) if w > 0.05},
            partner=rel(pop.partner[i]), mother=rel(pop.mother[i]), father=rel(pop.father[i]),
            children=[rel(int(k)) for k in kids],
            neighbors=[int(j) for j in self.net.neighbors(i)],
            conversations=int(pop.conversations[i]),
            memory=pop.memory[i],
            generation=GENERATIONS[generation_of(self.cfg["start_year"] + pop.birth_month[i] / 12)][0],
            religiosity=round(float(pop.religiosity[i]), 2), online=round(float(pop.online[i]), 2),
            civic=round(float(pop.civic[i]), 2), happiness=round(float(pop.happiness[i]), 2),
            grievance=round(float(pop.grievance[i]), 2),
            protesting=ISSUES[pop.protesting[i]] if pop.protesting[i] >= 0 else None,
            trends=[TREND_KEYS[t] for t in np.flatnonzero(pop.trends[i] > 0)],
        )

    def summary(self) -> dict:
        return dict(
            month=self.month, date=self.date_str(), seed=self.seed, country=self.cfg["country_name"],
            population=self.metrics.get("population", 0), econ=self.econ.snapshot(),
            fiscal={k: float(v) for k, v in self.econ.fiscal.items()}, policy=dict(self.policy),
            politics=self.politics.snapshot(), metrics=dict(self.metrics),
            sector_employment=self._sector_employment(), shocks=self.shocks.snapshot(self),
            society=self.society.snapshot(), regime=self.regime.snapshot(), reveal=self.reveal_secrets,
            campaign=self.campaign.snapshot(self),
        )

    def _sector_employment(self) -> dict:
        pop = self.pop
        idx = pop.alive_idx()
        emp = idx[pop.status[idx] == EMPLOYED]
        counts = np.bincount(pop.sector[emp], minlength=len(self.sector_names))
        return {s: int(c) for s, c in zip(self.sector_names, counts)}

    # ------------------------------------------------------------------ persistence
    def save(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        with gzip.open(path, "wb") as f:
            pickle.dump(self, f, protocol=pickle.HIGHEST_PROTOCOL)

    @staticmethod
    def load(path: Path) -> "Simulation":
        with gzip.open(path, "rb") as f:
            sim = pickle.load(f)
        if not hasattr(sim, "campaign"):  # saves from before phase 3
            from politics.campaign import Campaign
            sim.campaign = Campaign(sim)
        sim.async_jobs = False
        return sim
