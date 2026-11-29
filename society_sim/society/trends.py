from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from sim.constants import (TREND_KEYS, ISSUES, EMPLOYED, UNEMPLOYED, RETIRED, STUDENT,
                           I_TAX, I_WEL, I_IMM, I_ENV, I_SEC, I_PRO, I_AUT, O, C, E, A, N)

# Social trends spread through the friendship network (complex contagion): adoption needs both
# personal appeal (who you are, your numbers) and exposure (friends who adopted + media/online buzz).
# Each trend changes numbers for adopters (views, health, wealth...) and some have society-wide effects.
#   appeal:   weights on standardised features (see features())
#   rate:     adoption speed           decay: base monthly abandon rate
#   fad:      fatigue after ~18 months (fads burn out)       media: weight of national buzz
#   years:    average years between spontaneous emergences (context can raise this, see context_boost)
TRENDS = {
    "green_living": dict(label="Green lifestyle", icon="🌱", rate=0.35, decay=0.006, fad=0.0, media=0.4, years=12,
                         appeal=dict(bias=-1.2, env=2.0, young=0.6, urban=0.6, edu=0.5, O=0.8),
                         desc="Eco-conscious consumption: adopters spend less and grow greener and more progressive.",
                         push={"environment": 0.004, "progress": 0.001}, spend=0.96, happy=0.01),
    "remote_work": dict(label="Remote work", icon="💻", rate=0.3, decay=0.004, fad=0.0, media=0.3, years=25,
                        appeal=dict(bias=-1.8, edu=1.2, tech=1.5, services=0.4, employed=0.8, online=0.8, young=0.3),
                        desc="Knowledge workers leave the office; some move to cheaper rural regions.",
                        push={"autonomy": 0.001}, relocate=0.004, happy=0.02),
    "religious_revival": dict(label="Religious revival", icon="⛪", rate=0.3, decay=0.005, fad=0.0, media=0.3, years=30,
                              appeal=dict(bias=-1.0, rel=2.2, prog=-1.0, O=-0.6, urban=-0.4, young=-0.2),
                              desc="Renewed faith: higher religiosity, more traditional values, larger families, more volunteering.",
                              push={"progress": -0.004, "security": 0.001}, rel=0.012, civic=0.003, happy=0.01),
    "fitness": dict(label="Fitness craze", icon="🏃", rate=0.45, decay=0.01, fad=0.6, media=0.6, years=10,
                    appeal=dict(bias=-0.9, young=0.9, income=0.6, C=0.8, E=0.4, online=0.3),
                    desc="Gyms, running clubs and wellness apps: adopters get healthier and happier.",
                    health=0.002, happy=0.01),
    "crypto": dict(label="Crypto mania", icon="🪙", rate=0.6, decay=0.01, fad=1.2, media=0.9, years=14,
                   appeal=dict(bias=-1.6, young=0.9, male=0.7, online=1.0, C=-0.5, E=0.4, tax=-0.5),
                   desc="Speculative bubble: adopters' savings boom while it spreads, then crash as it fades.",
                   push={"taxes": -0.002}, bubble=True),
    "conspiracy": dict(label="Conspiracy movement", icon="🕳️", rate=0.25, decay=0.01, fad=0.3, media=0.5, years=15,
                       appeal=dict(bias=-1.1, trust=-1.8, edu=-0.8, N=0.8, online=0.8, O=-0.2),
                       desc="Distrust spirals online: adopters lose trust in government and institutions and resist other views.",
                       push={"immigration": -0.002, "security": 0.001}, trust=-0.004, civic=-0.002, health=-0.0005),
    "labor_movement": dict(label="Labour movement", icon="✊", rate=0.35, decay=0.006, fad=0.0, media=0.3, years=18,
                           appeal=dict(bias=-1.4, income=-1.0, manufacturing=1.0, services=0.5, unemployed=0.6, tax=1.0, A=0.3),
                           desc="Union drives: adopters push for redistribution; strong movements raise wages and strike.",
                           push={"taxes": 0.003, "welfare": 0.003}, civic=0.003),
    "patriotic_revival": dict(label="Patriotic revival", icon="🏳️", rate=0.35, decay=0.006, fad=0.2, media=0.4, years=20,
                              appeal=dict(bias=-1.3, prog=-1.2, sec=1.0, imm=-1.0, urban=-0.4, O=-0.4),
                              desc="Flags and heritage: adopters harden on immigration and security.",
                              push={"immigration": -0.004, "security": 0.003, "progress": -0.002}),
    "new_platform": dict(label="New social platform", icon="📱", rate=0.7, decay=0.012, fad=0.8, media=1.0, years=7,
                         appeal=dict(bias=-0.6, young=1.6, online=1.2, E=0.6, O=0.3),
                         desc="A viral app: adopters go online more, meet strangers' views and polarize faster.",
                         online=0.02, happy=-0.004),
    "startup_culture": dict(label="Startup culture", icon="🚀", rate=0.4, decay=0.008, fad=0.3, media=0.4, years=16,
                            appeal=dict(bias=-1.8, young=0.8, edu=1.0, urban=0.8, tech=1.2, O=0.6, tax=-0.6),
                            desc="Founders and side hustles: adopters lean market-friendly; a strong scene speeds up innovation.",
                            push={"taxes": -0.003, "welfare": -0.002}, wealth=0.002),
    "volunteering": dict(label="Volunteering wave", icon="🤝", rate=0.3, decay=0.006, fad=0.2, media=0.3, years=14,
                         appeal=dict(bias=-1.2, A=1.2, civic=1.2, rel=0.5, retired=0.5, C=0.4),
                         desc="Neighbourhood help and clubs: adopters become more civic, trusting and happy.",
                         civic=0.006, trust=0.002, happy=0.012),
}
for _slot in TREND_KEYS[len(TRENDS):]:
    TRENDS[_slot] = dict(label="(free slot)", icon="✨", rate=0.4, decay=0.006, fad=0.0, media=0.6, years=10 ** 9,
                         appeal=dict(bias=-1.0), desc="", custom=True)
assert list(TRENDS) == TREND_KEYS

FEATURE_ALIASES = {  # friendly names the Game Master may use -> feature keys
    "young": "young", "urban": "urban", "educated": "edu", "rich": "income", "online": "online",
    "religious": "rel", "trusting": "trust", "civic": "civic", "male": "male", "employed": "employed",
    "unemployed": "unemployed", "retired": "retired", "student": "student", "green": "env",
    "progressive": "prog", "tough_on_crime": "sec", "pro_immigration": "imm", "pro_redistribution": "tax",
    "openness": "O", "conscientiousness": "C", "extraversion": "E", "agreeableness": "A", "neuroticism": "N",
}


def features(sim, idx: np.ndarray) -> dict:
    pop = sim.pop
    names = sim.sector_names
    urban = np.array([r["urban"] for r in sim.regions])[pop.region[idx]]
    status = pop.status[idx]
    sector = np.where(status == EMPLOYED, pop.sector[idx], -1)
    c = lambda v: (v - 0.5) * 2
    f = dict(
        young=np.clip((40 - pop.age[idx]) / 22, -1, 1), urban=c(urban), edu=(pop.education[idx] - 1.5) / 1.5,
        income=c(pop.income_pct[idx]), rel=c(pop.religiosity[idx]), online=c(pop.online[idx]),
        trust=c(pop.trust[idx]), civic=c(pop.civic[idx]), male=(pop.sex[idx] == 0).astype(float),
        employed=(status == EMPLOYED).astype(float), unemployed=(status == UNEMPLOYED).astype(float),
        retired=(status == RETIRED).astype(float), student=(status == STUDENT).astype(float),
        env=pop.issues[idx, I_ENV], prog=pop.issues[idx, I_PRO], sec=pop.issues[idx, I_SEC],
        imm=pop.issues[idx, I_IMM], tax=pop.issues[idx, I_TAX],
        O=c(pop.big5[idx, O]), C=c(pop.big5[idx, C]), E=c(pop.big5[idx, E]), A=c(pop.big5[idx, A]), N=c(pop.big5[idx, N]),
    )
    for s, name in enumerate(names):
        f[name] = (sector == s).astype(float)
    return f


def appeal(spec: dict, f: dict, n: int) -> np.ndarray:
    z = np.full(n, spec["appeal"].get("bias", 0.0))
    for k, w in spec["appeal"].items():
        if k != "bias":
            z = z + w * f[k]
    return 1 / (1 + np.exp(-z))


@dataclass
class TrendState:
    key: str
    active: bool = False
    start_month: int = 0
    peak: float = 0.0
    share: float = 0.0
    prev_share: float = 0.0
    milestones: set = field(default_factory=set)
    times: int = 0

    def phase(self) -> str:
        if not self.active:
            return "dormant"
        if self.share >= 0.2 and self.share >= self.peak * 0.85:
            return "mainstream"
        if self.peak > 0.04 and self.share < self.peak * 0.7:
            return "fading"
        if self.share > self.prev_share:
            return "growing"
        return "emerging"


def context_boost(sim, key: str) -> float:
    """Current conditions make some trends more likely to emerge."""
    e, m = sim.econ, sim.shocks.mods
    active = {s.kind for s in sim.shocks.active}
    mean_trust = float(sim.metrics.get("mean_trust", 0.5))
    boost = {
        "green_living": 1 + 3 * max(0.6 - e.env_quality, 0) + (2 if "disaster" in active else 0),
        "remote_work": (6 if "pandemic" in active else 1) * max(e.sectors.tech[e.sectors.names.index("tech")] - 1.0, 0.2),
        "religious_revival": 1 + (2 if active & {"war", "pandemic", "disaster"} else 0),
        "conspiracy": 1 + 4 * max(0.5 - mean_trust, 0) + (2 if "pandemic" in active else 0),
        "labor_movement": 1 + 15 * max(e.unemployment - 0.07, 0) + 6 * max(e.gini_income - 0.3, 0),
        "patriotic_revival": 1 + (3 if active & {"war", "refugees"} else 0),
        "crypto": 1 + (1.5 if e.policy_rate < 0.01 else 0),
        "startup_culture": 1 + 2 * max(m["tech_growth"], 0) * 50,
    }
    if key.startswith("custom"):
        return 0.0
    return boost.get(key, 1.0)
