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
from llm import thoughts as thoughts_mod
from society.core import Society, generation_of, GENERATIONS
from sim.constants import TREND_KEYS
from sim.constants import BIG5, EDU_NAMES, ISSUES, STATUS_NAMES, I_TAX, I_WEL, I_IMM, I_PRO, I_SEC, EMPLOYED

MAJOR_WORDS = ("New government", "falls", "Revolution", "⚠️", "🔎", "🔥", "suspended", "refuses", "Recession:",
               "Unemployment passes", "Inflation surges", "exceeds 100%", "Coalition partners walk out", "crack down")
NOTABLE_WORDS = ("goes mainstream", "Protests", "strike", "Budget", "Programme", "Coalition agreement", "manifesto",
                 "TV debate", "Focus group", "faded away", "bubble bursts", "Manual policy", "becomes leader")


def event_level(kind: str, text: str) -> int:
    if kind == "shock" and (text.endswith("is over.") or "ended early" in text):
        return 1
    if kind in ("election", "shock", "gm"):
        return 3
    if any(w in text for w in MAJOR_WORDS):
        return 3
    if kind in ("review", "policy") or any(w in text for w in NOTABLE_WORDS):
        return 2
    return 1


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
        from economy.wealth import Wealth
        self.wealth = Wealth(self)
        from politics.regime import Regime
        self.regime = Regime(self)
        self.politics = Politics(self)
        from politics.power import Power
        self.power = Power(self)
        from politics.campaign import Campaign
        from sim.gamemaster import GameMaster
        self.campaign = Campaign(self)
        self.gamemaster = GameMaster(self)
        from sim.media import Media
        from sim.spotlight import Spotlight
        self.media = Media(self)
        self.spotlight = Spotlight(self)
        self.async_jobs = False
        self.net = SocialNetwork(cfg)
        self.society = Society(self)
        from sim.markets import Markets
        self.markets = Markets(self)
        demographics.create_initial_population(self)
        from society.districts import Districts
        self.districts = Districts(self)
        self.districts.initial_assign(self)
        self.net.build(self)
        self.society._init_new_agents(self)
        from society.movements import Movements
        self.movements = Movements(self)
        self.movements.initial(self)
        self._update_metrics()
        self.econ.step(self)
        self.politics.initialise(self)
        self.markets.step(self)
        self.markets.jobs.clear()
        self.spotlight.ensure(self)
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
        self.markets.step(self)
        self.districts.step(self)
        self.power.step(self)
        self.movements.step(self)
        opinions.step(self)
        self._update_metrics()
        self.politics.step(self)
        self.gamemaster.step(self)
        if not self.async_jobs:
            self.campaign.process_sync(self)
            self.gamemaster.process_sync(self)
        self.media.step(self)
        self.spotlight.step(self)
        if not self.async_jobs:
            self.media.process_sync(self)
            self.spotlight.process_sync(self)
            self.markets.process_sync(self)
            self.movements.process_sync(self)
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
        if getattr(self, "thoughts", None):
            self.metrics["mood_index"] = thoughts_mod.mood_summary(self).get("index")

    def add_event(self, kind: str, text: str, level: int | None = None) -> None:
        """level 3 = major (toast + optional auto-pause), 2 = notable, 1 = minor."""
        self.event_seq += 1
        if level is None:
            level = event_level(kind, text)
        self.events.append(dict(id=self.event_seq, month=self.month, date=self.date_str(), kind=kind, text=text, level=level))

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
            gen=np.searchsorted(np.array([g[2] for g in GENERATIONS[:-1]]), self.cfg["start_year"] + pop.birth_month[idx] / 12, side="right").tolist(),
            trends=(pop.trends[idx] @ (1 << np.arange(len(TREND_KEYS)))).astype(int).tolist(),
            protest=pop.protesting[idx].tolist(),
            outlet=pop.outlet[idx].tolist(),
            owns=self._owns_payload(idx),
            dist=pop.district[idx].tolist(),
            faith=pop.faith[idx].tolist(),
            mov=pop.movement[idx].tolist(),
            sat=np.round(pop.satisfaction[idx], 3).tolist(),
            age=np.round(pop.age[idx], 1).tolist(),
        )

    def _owns_payload(self, idx) -> dict:
        self.markets.ensure_owns(self)
        return {m: self.markets.owns[m][idx].tolist() for m in self.markets.owns}

    def _mv_name(self, k) -> str | None:
        if k < 0:
            return None
        m = self.movements.items[int(k)]
        return f"{m.spec['icon']} {m.name}"

    def _district_info(self, i: int) -> dict:
        from society.districts import TYPES, influence_weights
        d = int(self.pop.district[i])
        if d < 0 or self.pop.status[i] == 0 and self.pop.age[i] < 18:
            return dict(district=self.districts.name[d] if d >= 0 else None, district_id=d, influence=None)
        alive = self.pop.alive_idx()
        adults = alive[self.pop.status[alive] != 0]
        mean_w = float(influence_weights(self, adults).mean()) if len(adults) else 1.0
        return dict(district=self.districts.name[d], district_id=d,
                    influence=round(float(influence_weights(self, np.array([i]))[0]) / max(mean_w, 1e-9), 2),
                    nearby=[TYPES[b["type"]]["icon"] + " " + TYPES[b["type"]]["label"] for b in self.districts.buildings[d]])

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
            home_owner=bool(pop.home[i]), **self._district_info(i),
            faith=self._mv_name(pop.faith[i]), movement=self._mv_name(pop.movement[i]),
            faith_id=int(pop.faith[i]), movement_id=int(pop.movement[i]), suffering=int(pop.suffering[i]),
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
            thought=getattr(self, "last_thought", {}).get(int(i)),
            reads=self.media.outlets[pop.outlet[i]]["name"] if pop.outlet[i] >= 0 else None,
            owns=self.markets.owned_by(self, i),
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
            campaign=self.campaign.snapshot(self), gamemaster=self.gamemaster.snapshot(), media=self.media.snapshot(self),
            spotlight=self.spotlight.snapshot(self), markets=self.markets.snapshot(self),
            wealth=self.wealth.report(self), districts=self.districts.report(self), power=self.power.report(self),
            movements=self.movements.report(self),
            income_sources=getattr(self.econ, "income_sources", {}),
            situation=self.situation(), opinions=self.opinion_histograms(),
            thoughts=list(getattr(self, "thoughts", []))[-30:], mood=thoughts_mod.mood_summary(self),
        )

    def opinion_histograms(self, bins: int = 10) -> dict:
        adults = self.pop.adults_idx(self.cfg["politics"]["voting_age"])
        X = self.pop.issues[adults]
        edges = np.linspace(-1, 1, bins + 1)
        return {issue: np.histogram(X[:, k], bins=edges)[0].tolist() for k, issue in enumerate(ISSUES)}

    def situation(self) -> str:
        """One plain-language line: where things stand right now."""
        e, pol = self.econ, self.politics
        gov = " + ".join(pol.parties[c].short for c in pol.coalition) or "no government"
        econ = (f"economy {'growing' if e.growth > 0.005 else 'shrinking' if e.growth < -0.005 else 'flat'} "
                f"{e.growth * 100:+.1f}%, unemployment {e.unemployment * 100:.1f}%, inflation {e.inflation * 100:.1f}%")
        bits = [f"{gov} in power ({pol.approval * 100:.0f}% approval)", econ]
        if self.shocks.active:
            bits.append("crisis: " + ", ".join(s.label.lower() for s in self.shocks.active[:2]))
        if self.society.protest:
            bits.append(f"protests {self.society.protest['label']}")
        trends = sorted((s for s in self.society.trends.values() if s.active and s.share > 0.05), key=lambda s: -s.share)
        if trends:
            bits.append("trending: " + ", ".join(self.society.spec(s.key)["label"].lower() for s in trends[:2]))
        t = pol.next_election - self.month
        if 0 < t <= 8 and not self.regime.elections_suspended:
            bits.append(f"election in {t} months")
        if not self.regime.is_democratic():
            bits.append(self.regime.label().lower())
        return " · ".join(bits)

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
        sim.pop.upgrade()
        for k, v in (("wealth_tax", 0.0), ("inheritance_tax", 0.2)):
            sim.policy.setdefault(k, v)
            sim.politics.target_policy.setdefault(k, v)
        if not hasattr(sim, "wealth"):
            from economy.wealth import Wealth
            sim.wealth = Wealth(sim)
        if not hasattr(sim, "markets"):
            from sim.markets import Markets
            sim.markets = Markets(sim)
            sim.markets.step(sim)
        if not hasattr(sim, "spotlight"):
            from sim.spotlight import Spotlight
            sim.spotlight = Spotlight(sim)
            sim.spotlight.ensure(sim)
        if not hasattr(sim, "media"):
            from sim.media import Media
            sim.media = Media(sim)
        if not hasattr(sim, "gamemaster"):
            from sim.gamemaster import GameMaster
            sim.gamemaster = GameMaster(sim)
        for k, v in (("campaign_finance_limits", 0.5), ("district_equalisation", 0.4)):
            sim.policy.setdefault(k, v)
            sim.politics.target_policy.setdefault(k, v)
        if not hasattr(sim, "districts"):
            from society.districts import Districts
            sim.districts = Districts(sim)
            sim.districts.initial_assign(sim)
        if not hasattr(sim, "movements"):
            from society.movements import Movements
            sim.movements = Movements(sim)
            sim.movements.initial(sim)
        if not hasattr(sim, "power"):
            from politics.power import Power
            sim.power = Power(sim)
        sim.async_jobs = False
        return sim
