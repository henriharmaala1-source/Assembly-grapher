from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from sim.constants import I_ENV, I_IMM, I_SEC, I_WEL, I_AUT, I_TAX

# Every modifier is numeric: while active it scales economy/demography/opinion parameters.
# `strength` = intensity * time profile, so effects ramp down as the shock fades.
# Keys produced by `effects`:
#   confidence, foreign_demand, productivity  (multipliers, 1 = none)
#   inflation      (added to annual inflation)
#   mortality      (multiplier on all-age mortality)   mortality_old (extra annual death prob, 65+)
#   mortality_young_men (extra annual death prob, men 18-45)
#   gov_spending   (extra % of trend GDP)              immigration / emigration (multipliers)
#   tech_growth    (added annual productivity growth)  approval (added to satisfaction score)
#   trust          (monthly change in trust in government)
#   salience {issue: bonus}   opinion_push {issue: monthly shift}
SHOCKS = {
    "pandemic": dict(label="Pandemic / disease", icon="🦠", duration=18, profile="hump",
                     desc="Excess deaths (mostly elderly), sick workers, collapsing service demand, emergency health spending."),
    "market_crash": dict(label="Market crash", icon="📉", duration=24, profile="front",
                         desc="Asset values fall, wealthy households lose savings, business confidence and investment slump."),
    "inflation": dict(label="Energy / inflation shock", icon="⛽", duration=24, profile="front",
                      desc="Import prices jump; inflation rises, real wages fall, central bank hikes rates."),
    "war": dict(label="Major war", icon="⚔️", duration=36, profile="flat",
                desc="Conscript deaths, military spending, destroyed capital, trade disruption, rally-round-the-flag then war weariness."),
    "foreign_recession": dict(label="Global recession", icon="🌐", duration=24, profile="hump",
                              desc="Export demand collapses; manufacturing and tech hit hardest."),
    "disaster": dict(label="Natural disaster", icon="🌊", duration=12, profile="front",
                     desc="One region loses homes and capital; reconstruction spending; environment becomes salient."),
    "refugees": dict(label="Refugee wave", icon="🧳", duration=18, profile="hump",
                     desc="Large inflow of newcomers; immigration becomes the top issue."),
    "scandal": dict(label="Government scandal", icon="🗞️", duration=12, profile="front",
                    desc="Approval and trust in government collapse; the leading party loses loyal voters."),
    "tech_boom": dict(label="Technology boom", icon="🚀", duration=60, profile="flat",
                      desc="Faster productivity growth and higher confidence, especially in tech."),
    "crime_wave": dict(label="Crime wave", icon="🚨", duration=18, profile="hump",
                       desc="Crime rises sharply; security dominates the agenda."),
}

# Average years between random occurrences at frequency 1.0
RANDOM_RATE_YEARS = {
    "pandemic": 35, "market_crash": 14, "inflation": 15, "war": 70, "foreign_recession": 12,
    "disaster": 8, "refugees": 20, "scandal": 7, "tech_boom": 25, "crime_wave": 15,
}


@dataclass
class Shock:
    id: int
    kind: str
    intensity: float
    duration: int
    start_month: int
    region: int = -1
    elapsed: int = 0
    random: bool = False
    data: dict = field(default_factory=dict)

    @property
    def label(self) -> str:
        return self.data.get("label") or SHOCKS[self.kind]["label"]

    @property
    def icon(self) -> str:
        return self.data.get("icon") or SHOCKS.get(self.kind, {}).get("icon", "⚡")

    def strength(self) -> float:
        t = self.elapsed / max(self.duration, 1)
        prof = self.data.get("profile") or SHOCKS[self.kind]["profile"]
        if prof == "front":
            shape = 1.0 if t < 0.25 else max(0.0, 1 - (t - 0.25) / 0.75)
        elif prof == "hump":
            shape = min(1.0, t / 0.25) if t < 0.25 else max(0.0, 1 - (t - 0.25) / 0.75)
        else:
            shape = 1.0 if t < 0.85 else max(0.0, 1 - (t - 0.85) / 0.15)
        return self.intensity * shape

    def to_dict(self, sim) -> dict:
        return dict(id=self.id, kind=self.kind, label=self.label, icon=self.icon,
                    intensity=self.intensity, duration=self.duration, elapsed=self.elapsed,
                    remaining=self.duration - self.elapsed, strength=round(self.strength(), 3),
                    region=sim.regions[self.region]["name"] if self.region >= 0 else None, random=self.random)


MULTIPLIERS = ("confidence", "foreign_demand", "productivity", "mortality", "immigration", "emigration")


def effects(sim, s: Shock) -> dict:
    k, x = s.kind, s.strength()
    if k == "custom":
        out = {}
        for key, v in s.data.get("effects", {}).items():
            if isinstance(v, dict):
                out[key] = {kk: vv * x for kk, vv in v.items()}
            elif key in MULTIPLIERS:
                out[key] = 1 + (v - 1) * x
            else:
                out[key] = v * x
        return out
    if k == "pandemic":
        return dict(mortality_old=0.03 * x, mortality=1 + 0.3 * x, productivity=1 - 0.06 * x,
                    confidence=1 - 0.15 * x, gov_spending=0.02 * x, immigration=1 - 0.7 * min(x, 1),
                    salience={"welfare": 0.8 * x}, approval=-0.1 * x)
    if k == "market_crash":
        return dict(confidence=1 - 0.3 * x, salience={"taxes": 0.5 * x, "welfare": 0.5 * x}, approval=-0.15 * x)
    if k == "inflation":
        return dict(inflation=0.08 * x, confidence=1 - 0.08 * x, productivity=1 - 0.02 * x,
                    salience={"taxes": 0.8 * x, "welfare": 0.5 * x}, approval=-0.25 * x)
    if k == "war":
        t = s.elapsed
        rally = 0.5 * x if t < 8 else -0.25 * x * min((t - 8) / 12, 1)
        return dict(mortality_young_men=0.02 * x, gov_spending=0.06 * x, productivity=1 - 0.05 * x,
                    foreign_demand=1 - 0.25 * x, confidence=1 - 0.2 * x, inflation=0.04 * x,
                    emigration=1 + 2 * x, immigration=1 - 0.8 * min(x, 1), approval=rally,
                    trust=0.004 * x if t < 8 else -0.003 * x,
                    salience={"security": 2.0 * x, "immigration": 0.5 * x},
                    opinion_push={"security": 0.01 * x, "immigration": -0.006 * x, "progress": -0.004 * x})
    if k == "foreign_recession":
        return dict(foreign_demand=1 - 0.3 * x, confidence=1 - 0.1 * x, salience={"welfare": 0.4 * x})
    if k == "disaster":
        return dict(productivity=1 - 0.03 * x, gov_spending=0.025 * x, mortality=1 + 0.2 * x,
                    salience={"environment": 1.5 * x, "autonomy": 0.5 * x},
                    opinion_push={"environment": 0.006 * x})
    if k == "refugees":
        return dict(immigration=1 + 6 * x, gov_spending=0.006 * x,
                    salience={"immigration": 2.5 * x, "security": 0.5 * x}, approval=-0.08 * x)
    if k == "scandal":
        return dict(approval=-0.7 * x, trust=-0.01 * x)
    if k == "tech_boom":
        return dict(tech_growth=0.015 * x, confidence=1 + 0.1 * x, productivity=1 + 0.01 * x)
    if k == "crime_wave":
        return dict(crime=0.6 * x, salience={"security": 2.0 * x}, opinion_push={"security": 0.006 * x},
                    approval=-0.1 * x)
    return {}


def _on_start(sim, s: Shock) -> str:
    pop, rng = sim.pop, sim.rng
    alive = pop.alive_idx()
    x = s.intensity
    if s.kind == "market_crash":
        loss = min(0.35 * x, 0.8)
        rich = alive[pop.wealth[alive] > 0]
        # richer households hold more equities, so they lose a larger share
        share = loss * (0.4 + 0.6 * pop.income_pct[rich])
        pop.wealth[rich] *= 1 - share
        return f"Stock markets crash; household wealth falls up to {loss * 100:.0f}%."
    if s.kind == "disaster":
        if s.region < 0:
            s.region = int(rng.integers(len(sim.regions)))
        here = alive[pop.region[alive] == s.region]
        pop.wealth[here] *= 1 - min(0.25 * x, 0.7)
        pop.health[here] = np.clip(pop.health[here] - 0.1 * x, 0.03, 1)
        return f"Natural disaster strikes {sim.regions[s.region]['name']}; homes and businesses destroyed."
    if s.kind == "scandal":
        pm = sim.politics.pm
        if pm >= 0:
            sup = alive[pop.party[alive] == pm]
            pop.loyalty[sup] *= 1 - 0.4 * min(x, 1.5)
            return f"Scandal engulfs the {sim.politics.parties[pm].name}-led government."
        return "A political scandal erupts."
    if s.kind == "tech_boom":
        sim.econ.sectors.tech[sim.econ.sectors.names.index("tech")] *= 1 + 0.05 * x
        return "A wave of new technology lifts productivity."
    return {
        "pandemic": "A new disease spreads through the country.",
        "inflation": "Energy prices soar; inflation spikes.",
        "war": "The country is drawn into a major war.",
        "foreign_recession": "A global recession hits export markets.",
        "refugees": "A large wave of refugees arrives at the border.",
        "crime_wave": "A crime wave sweeps the cities.",
    }.get(s.kind, s.label)


class ShockManager:
    def __init__(self, cfg: dict):
        sc = cfg.get("shocks", {})
        self.random_enabled = bool(sc.get("random", False))
        self.frequency = float(sc.get("frequency", 1.0))
        self.active: list[Shock] = []
        self.past: list[dict] = []
        self.next_id = 1
        self.mods: dict = {}
        self.reset_mods()

    def reset_mods(self) -> None:
        self.mods = dict(confidence=1.0, foreign_demand=1.0, productivity=1.0, inflation=0.0, mortality=1.0,
                         mortality_old=0.0, mortality_young_men=0.0, gov_spending=0.0, immigration=1.0,
                         emigration=1.0, tech_growth=0.0, approval=0.0, trust=0.0, crime=0.0, happiness=0.0,
                         salience={}, opinion_push={}, sector_demand={})

    def trigger(self, sim, kind: str, intensity: float = 1.0, duration: int | None = None,
                region: int = -1, random: bool = False) -> Shock:
        if kind not in SHOCKS:
            raise KeyError(kind)
        intensity = float(np.clip(intensity, 0.1, 3.0))
        dur = int(duration or SHOCKS[kind]["duration"])
        s = Shock(self.next_id, kind, intensity, max(dur, 1), sim.month, region=region, random=random)
        self.next_id += 1
        self.active.append(s)
        text = _on_start(sim, s)
        tag = "" if not random else " (random event)"
        sim.add_event("shock", f"{SHOCKS[kind]['icon']} {text}{tag}")
        self.compute(sim)
        return s

    def add_custom(self, sim, label: str, icon: str, effects: dict, duration: int, profile: str = "front",
                   region: int = -1) -> Shock:
        s = Shock(self.next_id, "custom", 1.0, max(int(duration), 1), sim.month, region=region,
                  data=dict(label=label, icon=icon, effects=effects, profile=profile))
        self.next_id += 1
        self.active.append(s)
        self.compute(sim)
        return s

    def cancel(self, sim, shock_id: int) -> bool:
        for s in self.active:
            if s.id == shock_id:
                self.active.remove(s)
                sim.add_event("shock", f"{s.label} ended early.")
                self.compute(sim)
                return True
        return False

    def step(self, sim) -> None:
        if self.random_enabled:
            for kind, years in RANDOM_RATE_YEARS.items():
                if any(s.kind == kind for s in self.active):
                    continue
                if sim.rng.random() < self.frequency / (years * 12):
                    self.trigger(sim, kind, intensity=float(np.clip(sim.rng.lognormal(0, 0.35), 0.4, 2.0)), random=True)
        for s in list(self.active):
            s.elapsed += 1
            if s.elapsed >= s.duration:
                self.active.remove(s)
                self.past.append(dict(kind=s.kind, label=s.label, start=s.start_month, end=sim.month))
                sim.add_event("shock", f"{s.label} is over.")
        self.compute(sim)

    def compute(self, sim) -> None:
        self.reset_mods()
        m = self.mods
        for s in self.active:
            for key, v in effects(sim, s).items():
                if key in ("salience", "opinion_push", "sector_demand"):
                    for issue, b in v.items():
                        m[key][issue] = m[key].get(issue, 0.0) + b
                elif key in MULTIPLIERS:
                    m[key] *= max(v, 0.02)
                else:
                    m[key] += v

    def snapshot(self, sim) -> dict:
        return dict(active=[s.to_dict(sim) for s in self.active], random=self.random_enabled,
                    frequency=self.frequency,
                    mods={k: (round(v, 4) if isinstance(v, float) else v) for k, v in self.mods.items()
                          if k != "sector_demand"})


def catalog() -> list[dict]:
    return [dict(kind=k, label=v["label"], icon=v["icon"], duration=v["duration"], desc=v["desc"])
            for k, v in SHOCKS.items()]
