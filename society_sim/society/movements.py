"""Religions and radical political movements founded by citizens, plus injected suffering.

Movements are founded by ordinary agents: charismatic seekers start faiths, aggrieved activists start radical
movements. Both spread through friendships (complex contagion: appeal x exposure) and change their
members' numbers. Faiths raise religiosity, community, family size and push values; members tithe, and
the money builds temples or (in a secretly exploitative cult) enriches the founder. Radical movements
pull members' views to the extremes, erode trust, march, and if grievance stays high turn militant:
riots, sabotage and attacks raise crime and security salience and draw police crackdowns or, under
authoritarian rule, bans that push them underground. A large movement can found a party.

Suffering can be injected: a group of people (existing or newly arrived) hit by job loss, debt, illness,
eviction, grief or discrimination. Cohorts are tracked so you can see who radicalises, converts, recovers.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from agents import personas as P
from sim.constants import (CHILD, EMPLOYED, UNEMPLOYED, ISSUES, K, I_TAX, I_WEL, I_IMM, I_ENV, I_SEC, I_PRO, I_AUT,
                           O, E, A, N)

ISS = {k: i for i, k in enumerate(ISSUES)}


def vec(**kw) -> np.ndarray:
    v = np.zeros(K)
    for k, x in kw.items():
        v[ISS[k]] = x
    return v


RELIGION_KINDS = {
    "church": dict(label="Established church", icon="⛪", color="#c9b79c", strict=0.35, tithe=0.005, rate=0.25,
                   doctrine=vec(progress=-0.35, welfare=0.25),
                   words=(["Old", "National", "Holy", "Ancient"], ["Church", "Communion", "Assembly"])),
    "revival": dict(label="Revival church", icon="✝️", color="#ffd166", strict=0.7, tithe=0.05, rate=0.6,
                    doctrine=vec(progress=-0.8, security=0.35, immigration=-0.25),
                    words=(["Living", "Free", "Risen", "Pentecost", "Shepherd's"], ["Chapel", "Fellowship", "Revival", "Flock"]),
                    tenets=["Salvation through personal rebirth", "Family and tradition are sacred", "Spread the word to every neighbour"]),
    "new_age": dict(label="Spiritual movement", icon="🔮", color="#c77dff", strict=0.25, tithe=0.01, rate=0.55,
                    doctrine=vec(environment=0.75, progress=0.55, immigration=0.3),
                    words=(["Inner", "Sacred", "Radiant", "Gaia", "Silent"], ["Circle", "Path", "Light", "Garden", "Way"]),
                    tenets=["The Earth is alive and holy", "Every soul finds its own path", "Meditate, heal, let go"]),
    "prosperity": dict(label="Prosperity church", icon="💰", color="#f4a261", strict=0.5, tithe=0.1, rate=0.55,
                       doctrine=vec(taxes=-0.7, welfare=-0.5, progress=-0.3),
                       words=(["Abundant", "Golden", "Victory", "Blessed"], ["Life Church", "Harvest", "Kingdom", "Ministry"]),
                       tenets=["Faith brings wealth and health", "Give generously and you will receive", "Poverty is a test to overcome"]),
    "apocalyptic": dict(label="Doomsday cult", icon="🕯️", color="#ff5f57", strict=0.9, tithe=0.2, rate=0.45,
                        doctrine=vec(security=0.5, progress=-0.5, immigration=-0.4, autonomy=0.6),
                        words=(["Last", "Seventh", "Final", "Burning", "Watchers of the"], ["Dawn", "Seal", "Remnant", "Ark", "Hour"]),
                        tenets=["The end of this corrupt world is near", "Only the faithful will be saved", "Cut ties with unbelievers"]),
    "newcomers": dict(label="Newcomers' faith", icon="🪔", color="#4fd1ff", strict=0.6, tithe=0.03, rate=0.3,
                      doctrine=vec(progress=-0.4, welfare=0.4, immigration=0.8),
                      words=(["Lantern"], ["Fellowship"])),
}
POLITICAL_KINDS = {
    "revolutionary": dict(label="Revolutionary left", icon="🚩", color="#e63946", rate=0.5,
                          doctrine=vec(taxes=1.0, welfare=1.0, security=-0.6, progress=0.4),
                          words=(["Red", "People's", "Workers'", "Rising"], ["Front", "Dawn", "Commune", "Brigade"]),
                          tenets=["Expropriate the billionaires", "All power to the workers", "Smash the bosses' state"],
                          tactics=["occupy a factory in {r}", "riot after a march in {r}; shops are looted", "sabotage a bank's headquarters in {r}",
                                   "torch luxury cars in {r}"], target="rich"),
    "nationalist": dict(label="Ultranationalist", icon="🏴", color="#6b4226", rate=0.5,
                        doctrine=vec(immigration=-1.0, security=0.9, progress=-0.9, autonomy=0.2),
                        words=(["Iron", "Homeland", "True", "Northern"], ["Guard", "Legion", "Brotherhood", "Defence"]),
                        tenets=["Our nation first, always", "Send the foreigners home", "Strength, order, tradition"],
                        tactics=["attack immigrants in {r}", "run vigilante 'patrols' that terrorise newcomers in {r}",
                                 "firebomb an asylum centre in {r}", "beat up counter-protesters in {r}"], target="immigrants"),
    "eco_radical": dict(label="Eco-radical", icon="🌋", color="#2a9d8f", rate=0.45,
                        doctrine=vec(environment=1.0, progress=0.6, taxes=0.4),
                        words=(["Earth", "Green", "Wild", "Last"], ["Uprising", "Rebellion", "Resistance", "Generation"]),
                        tenets=["Climate collapse justifies any action", "Shut down the polluters", "Civil disobedience is a duty"],
                        tactics=["blockade a motorway in {r}", "sabotage a factory in {r}", "glue themselves to the parliament gates",
                                 "wreck a mine's machinery in {r}"], target="industry"),
    "separatist": dict(label="Separatist", icon="🗺️", color="#e9c46a", rate=0.45,
                       doctrine=vec(autonomy=1.0, progress=-0.3),
                       words=(["Free", "Independent", "Sovereign"], ["{region}", "{region} Front", "{region} Movement"]),
                       tenets=["{region} must rule itself", "The capital steals our wealth", "Our language, our land"],
                       tactics=["burn national flags and block roads in {r}", "attack a government office in {r}",
                                "stage an illegal 'referendum' in {r}"], target="state"),
    "anti_system": dict(label="Anti-system", icon="🔥", color="#ff7b00", rate=0.5,
                        doctrine=vec(taxes=-0.3, security=-0.4, autonomy=0.6, immigration=-0.4),
                        words=(["Awake", "Free Citizens'", "Yellow", "Truth"], ["Movement", "Revolt", "Network", "Rising"]),
                        tenets=["The elites are lying to you", "No masters, no mandates", "Take back control from the system"],
                        tactics=["storm a town hall in {r}", "riot against 'the elites' in {r}", "harass politicians at their homes in {r}"],
                        target="state"),
}
SUFFERING = {
    "job_loss": "lose their jobs", "debt": "fall deep into debt", "illness": "fall seriously ill", "eviction": "are evicted",
    "grief": "lose a loved one", "discrimination": "face discrimination", "everything": "lose everything at once",
}
STAGES = ["fringe group", "movement", "militant"]


def the(name: str) -> str:
    return name if name.lower().startswith("the ") else "the " + name


def The(name: str) -> str:
    t = the(name)
    return t[0].upper() + t[1:]


@dataclass
class Movement:
    id: int
    cat: str                 # "religion" | "political"
    kind: str
    name: str
    founder: int
    leader: int
    founded: int
    doctrine: np.ndarray
    strict: float
    region: int = -1
    tenets: list = field(default_factory=list)
    creed: str = ""
    active: bool = True
    established: bool = False
    exploit: bool = False     # secretly exploitative (cult) or a grifter
    exposed: bool = False
    treasury: float = 0.0
    skimmed: float = 0.0
    militancy: float = 0.0
    stage: int = 0
    party: int = -1
    incidents: int = 0
    arrests: int = 0
    peak: float = 0.0
    share: float = 0.0
    source: str = "rules"
    planted: bool = False
    beliefs: str = ""
    endorse: int = -1
    ended: str = ""

    @property
    def spec(self) -> dict:
        return (RELIGION_KINDS if self.cat == "religion" else POLITICAL_KINDS)[self.kind]


class Movements:
    def __init__(self, sim):
        self.items: list[Movement] = []
        self.jobs: list = []
        self.inflight: set = set()
        self.next_job = 0
        self.crime_add = 0.0
        self.salience_bonus: dict = {}
        self.incidents_year = 0
        self.cohorts: list[dict] = []
        self._was_child = None
        self.religion_years = 9.0
        self.enabled = True

    # ------------------------------------------------------------------ setup
    def initial(self, sim) -> None:
        pop, rng = sim.pop, sim.rng
        old = self._add(sim, "religion", "church", "Old Church of " + sim.cfg["country_name"], -1, established=True)
        old.founded = -12 * 900
        chapel = self._add(sim, "religion", "revival", "Free Chapel", -1, established=True)
        chapel.founded = -12 * 140
        lantern = self._add(sim, "religion", "newcomers", "Lantern Fellowship", -1, established=True)
        lantern.founded = -12 * 30
        for m in (old, chapel, lantern):
            m.tenets = {"church": ["Baptism, marriage and burial in the parish", "Charity to the poor", "Respect for tradition"],
                        "revival": RELIGION_KINDS["revival"]["tenets"],
                        "newcomers": ["Light a lamp for the ancestors", "Help every newcomer", "Family and community above all"]}[m.kind]
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        urban = np.array([r["urban"] for r in sim.regions])[pop.region[adults]]
        r = pop.religiosity[adults]
        u = rng.random(len(adults))
        faith = np.full(len(adults), -1)
        faith[(r > 0.15) & (u < 0.55)] = old.id
        faith[(r > 0.3) & (u < 0.9)] = old.id
        faith[(r > 0.6) & (urban < 0.6) & (rng.random(len(adults)) < 0.3)] = chapel.id
        imm = pop.immigrant[adults] == 1
        faith[imm & (r > 0.2) & (rng.random(len(adults)) < 0.65)] = lantern.id
        pop.faith[adults] = faith
        self._children_follow(sim)

    def _add(self, sim, cat, kind, name, founder, **kw) -> Movement:
        spec = (RELIGION_KINDS if cat == "religion" else POLITICAL_KINDS)[kind]
        m = Movement(id=len(self.items), cat=cat, kind=kind, name=name, founder=founder, leader=founder, founded=sim.month,
                     doctrine=spec["doctrine"].copy(), strict=spec.get("strict", 0.6), **kw)
        self.items.append(m)
        return m

    def active(self, cat=None) -> list[Movement]:
        return [m for m in self.items if m.active and (cat is None or m.cat == cat)]

    # ------------------------------------------------------------------ job protocol (LLM names, tenets, creed)
    def queue(self, kind: str, **data) -> None:
        self.jobs.append(dict(id=self.next_job, kind=kind, **data))
        self.next_job += 1

    def take_jobs(self) -> list:
        jobs, self.jobs = self.jobs, []
        self.inflight.update(j["id"] for j in jobs)
        return jobs

    def process_sync(self, sim) -> None:
        for job in self.take_jobs():
            self.apply(sim, job, None)

    def apply(self, sim, job: dict, results) -> None:
        self.inflight.discard(job["id"])
        res = results[0] if isinstance(results, list) and results else results
        m = self.items[job["movement"]]
        if isinstance(res, dict) and res.get("name"):
            m.name = str(res["name"])[:40]
            m.tenets = [str(t)[:100] for t in (res.get("tenets") or [])][:3] or m.tenets
            m.creed = str(res.get("creed", ""))[:220] or m.creed
            pos = res.get("positions")
            if isinstance(pos, dict) and m.planted:
                v = np.array([float(np.clip(pos.get(i, 0.0), -1, 1)) for i in ISSUES])
                m.doctrine = np.clip(0.4 * m.doctrine + 0.6 * v, -1, 1)
            m.source = "llm"
        self._announce(sim, m)

    def _announce(self, sim, m: Movement) -> None:
        pop = sim.pop
        who = pop.names[m.founder] if m.founder >= 0 else "Unknown"
        age = int(pop.age[m.founder]) if m.founder >= 0 else 0
        if m.cat == "religion":
            text = f"{m.spec['icon']} New faith: {who} ({age}) founds {the(m.name)}" + (f" — “{m.creed}”" if m.creed else ".")
        else:
            where = f" in {sim.regions[m.region]['name']}" if m.region >= 0 else ""
            text = f"{m.spec['icon']} {who} ({age}) launches {m.name}, a {m.spec['label'].lower()} group{where}" + (f" — “{m.creed}”" if m.creed else ".")
        sim.add_event("movement", text, level=3 if (m.planted or m.cat == "political") else 2)

    # ------------------------------------------------------------------ features
    def _features(self, sim, adults) -> dict:
        pop = sim.pop
        soc = sim.society
        deg = soc._deg if getattr(soc, "_deg", None) is not None and len(soc._deg) == len(adults) else np.full(len(adults), 4)
        lonely = ((deg < 2) & (pop.partner[adults] < 0)).astype(float)
        urban = np.array([r["urban"] for r in sim.regions])[pop.region[adults]]
        return dict(griev=pop.grievance[adults], trust=pop.trust[adults], happy=pop.happiness[adults], lonely=lonely,
                    rel=pop.religiosity[adults], O=pop.big5[adults, O], E=pop.big5[adults, E], A=pop.big5[adults, A],
                    N=pop.big5[adults, N], young=(pop.age[adults] < 30).astype(float), inc=pop.income_pct[adults],
                    unemp=(pop.status[adults] == UNEMPLOYED).astype(float), imm=pop.immigrant[adults].astype(float),
                    urban=urban, uni=(pop.education[adults] == 3).astype(float), online=pop.online[adults],
                    male=(pop.sex[adults] == 0).astype(float), suffer=(pop.suffering[adults] > 0).astype(float),
                    region=pop.region[adults], issues=pop.issues[adults])

    def _appeal(self, m: Movement, F: dict) -> np.ndarray:
        d = m.doctrine
        w = np.abs(d)
        align = (F["issues"] * d).sum(axis=1) / max(w.sum(), 1e-6)
        if m.cat == "religion":
            seek = (1 - F["happy"]) + 0.6 * F["lonely"] + 0.4 * F["griev"]
            z = -3.4 + 1.6 * seek + 1.0 * align + 1.5 * F["suffer"]
            k = m.kind
            if k in ("church", "revival", "apocalyptic", "prosperity"):
                z += 2.0 * (F["rel"] - 0.3)
            if k == "revival":
                z += 0.5 * (1 - F["urban"])
            elif k == "new_age":
                z += 1.2 * (F["O"] - 0.5) + 0.5 * F["young"] + 0.4 * F["urban"] + 0.6 * F["rel"]
            elif k == "prosperity":
                z += 0.8 * (F["E"] - 0.5) + 0.8 * (1 - F["inc"])
            elif k == "apocalyptic":
                z += 1.4 * (F["N"] - 0.5) + 1.0 * (0.5 - F["trust"])
            elif k == "newcomers":
                z += 2.5 * F["imm"] - 2.5 * (1 - F["imm"])
        else:
            z = -3.6 + 2.8 * F["griev"] + 1.5 * align + 1.0 * (0.5 - F["trust"]) + 1.3 * F["suffer"] - 0.6 * (F["A"] - 0.5)
            k = m.kind
            if k == "revolutionary":
                z += 0.9 * (0.5 - F["inc"]) + 0.6 * F["unemp"] + 0.3 * F["young"]
            elif k == "nationalist":
                z += -3.0 * F["imm"] + 0.4 * (1 - F["urban"]) + 0.3 * F["male"] - 0.8 * (F["O"] - 0.5)
            elif k == "eco_radical":
                z += 0.8 * F["young"] + 0.5 * F["uni"] + 0.6 * (F["O"] - 0.5)
            elif k == "separatist":
                z += np.where(F["region"] == m.region, 1.5, -4.0)
            elif k == "anti_system":
                z += 0.9 * (F["N"] - 0.5) + 0.5 * F["online"] - 0.5 * F["uni"]
        return 1 / (1 + np.exp(-z))

    # ------------------------------------------------------------------ monthly
    def step(self, sim) -> None:
        pop, rng = sim.pop, sim.rng
        if not hasattr(pop, "faith"):
            pop.upgrade()
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        self.crime_add *= 0.7
        self.salience_bonus = {k: v * 0.8 for k, v in self.salience_bonus.items() if v > 0.02}
        if sim.month % 12 == 0:
            self.incidents_year = 0
        if len(adults) < 20:
            return
        n = len(adults)
        pop.suffering[alive] = np.maximum(pop.suffering[alive] - 1, 0)
        # dead founders/leaders, emigrated members
        for m in self.active():
            if m.leader >= 0 and not pop.alive[m.leader]:
                self._succession(sim, m)
        self._coming_of_age(sim)
        F = self._features(sim, adults)
        soc = sim.society
        has_net = getattr(soc, "_edges", None) is not None and len(soc._deg) == n
        for m in self.active():
            col = pop.faith if m.cat == "religion" else pop.movement
            member = col[adults] == m.id
            share = member.mean()
            appeal = self._appeal(m, F)
            expo = soc.neighbor_mean(member.astype(float)) if has_net else np.full(n, share)
            rate = m.spec["rate"] * (1.25 if m.stage >= 1 else 1.0) * (0.3 if m.exposed else 1.0) * (1.6 if m.planted else 1.0)
            if m.cat == "religion":
                if m.established:
                    rate *= 0.12
                    free = col[adults] < 0
                else:
                    # converts come from the unaffiliated and from lukewarm members of the old churches
                    est = np.array([self.items[f].established if f >= 0 else True for f in col[adults]])
                    free = (col[adults] < 0) | (est & (pop.religiosity[adults] < 0.35))
            else:
                free = col[adults] < 0
            youth = 1.0 if (m.established or sim.month - m.founded < 240) else 0.6
            if m.cat == "religion":
                p_join = rate * appeal * (0.12 * expo + 0.01 * share + 0.0006) * youth
            else:
                p_join = rate * appeal * (0.25 * expo + 0.02 * share + 0.001) * youth
            # recruiters seek out the desperate: suffering people are approached directly
            p_join = p_join + rate * appeal * 0.04 * F["suffer"] * (0.5 + min(share * 20, 1.0))
            join = free & ~member & (rng.random(n) < p_join)
            col[adults[join]] = m.id
            if m.cat == "religion" and m.established:
                # nominal membership is sticky: people drift away slowly as belief fades
                p_leave = 0.0008 + 0.003 * (pop.religiosity[adults] < 0.12)
            elif m.cat == "religion":
                p_leave = (0.003 + 0.015 * np.maximum(0.2 - appeal, 0) + 0.01 * (pop.religiosity[adults] < 0.12)
                           + (0.04 if m.exposed else 0))
            else:
                p_leave = 0.006 + 0.04 * np.maximum(0.35 - F["griev"], 0) + (0.03 if m.exposed else 0)
            leave = member & (rng.random(n) < p_leave)
            col[adults[leave]] = -1
            member = col[adults] == m.id
            m.share = float(member.mean())
            m.peak = max(m.peak, m.share)
            self._effects(sim, m, adults[member])
            if m.cat == "political":
                self._politics(sim, m, adults[member], n)
            if not m.established and member.sum() < 2 and sim.month - m.founded > (60 if m.planted else 24):
                m.active, m.ended = False, f"faded away ({sim.date_str()})"
                sim.add_event("movement", f"{m.spec['icon']} {The(m.name)} has faded away.")
        self._found(sim, adults, F)
        self._children_follow(sim)

    def _effects(self, sim, m: Movement, mem: np.ndarray) -> None:
        if len(mem) == 0:
            return
        pop, rng = sim.pop, sim.rng
        d = m.doctrine
        dims = np.abs(d) > 0.25
        if m.cat == "religion":
            target = 0.3 + 0.6 * m.strict
            pop.religiosity[mem] += (0.002 if m.established else 0.01) * (target - pop.religiosity[mem])
            pop.issues[np.ix_(mem, np.flatnonzero(dims))] += 0.003 * m.strict * (d[dims] - pop.issues[np.ix_(mem, np.flatnonzero(dims))])
            pop.happiness[mem] = np.clip(pop.happiness[mem] + 0.15 * 0.03, 0, 1)
            pop.civic[mem] = np.clip(pop.civic[mem] + 0.0006 * m.strict, 0, 1)
            if m.kind == "apocalyptic":
                pop.trust[mem] = np.clip(pop.trust[mem] - 0.003, 0, 1)
            tithe = m.spec["tithe"] * np.maximum(pop.income[mem], 0) / 12
            pop.wealth[mem] -= tithe
            flow = float(tithe.sum())
            if m.exploit and m.leader >= 0 and pop.alive[m.leader]:
                pop.wealth[m.leader] += 0.6 * flow
                m.skimmed += 0.6 * flow
                flow *= 0.4
            poor = mem[pop.income_pct[mem] < 0.35]
            if len(poor):
                pop.wealth[poor] += 0.7 * flow / len(poor)
                flow *= 0.3
            m.treasury += flow
            self._congregate(sim, mem, 0.004 + 0.006 * m.strict)
            self._build_temple(sim, m, mem)
            if not m.exploit or m.exposed:
                return
            press = sim.regime.inst.get("press_freedom", 0.8)
            if rng.random() < 0.012 * press * (1 + 4 * m.share):
                self._expose(sim, m)
        else:
            idx = np.flatnonzero(dims)
            pop.issues[np.ix_(mem, idx)] += 0.005 * (np.sign(d[idx]) * np.maximum(np.abs(d[idx]), 0.8) - pop.issues[np.ix_(mem, idx)])
            pop.issues[mem] = np.clip(pop.issues[mem], -1, 1)
            pop.trust[mem] = np.clip(pop.trust[mem] - 0.003, 0, 1)
            pop.grievance[mem] = np.clip(pop.grievance[mem] + 0.004, 0, 1)
            pop.civic[mem] = np.clip(pop.civic[mem] + 0.001, 0, 1)
            self._congregate(sim, mem, 0.006)
            if m.exploit and m.leader >= 0 and pop.alive[m.leader]:
                dues = 0.01 * np.maximum(pop.income[mem], 0) / 12
                pop.wealth[mem] -= dues
                pop.wealth[m.leader] += float(dues.sum())
                m.skimmed += float(dues.sum())

    def _congregate(self, sim, mem: np.ndarray, rate: float) -> None:
        """Members befriend each other: congregations and cells become dense social clusters."""
        rng = sim.rng
        k = rng.binomial(len(mem), rate) if len(mem) >= 2 else 0
        for _ in range(int(k)):
            a, b = rng.choice(mem, 2, replace=False)
            sim.net.link(int(a), int(b))

    def _build_temple(self, sim, m: Movement, mem: np.ndarray) -> None:
        ds = getattr(sim, "districts", None)
        if ds is None or m.treasury <= 0 or sim.month % 6:
            return
        from society.districts import PLOTS
        d_of = sim.pop.district[mem]
        d_of = d_of[d_of >= 0]
        if len(d_of) == 0:
            return
        d = int(np.bincount(d_of).argmax())
        cost = ds.cost(sim, d, "temple")
        if m.treasury < cost or len(ds.buildings[d]) >= PLOTS:
            return
        if sum(1 for b in ds.buildings[d] if b["type"] == "temple" and b.get("faith") == m.id):
            return
        m.treasury -= cost
        ds.buildings[d].append(dict(type="temple", month=sim.month, by="faith", investor=m.name, faith=m.id))
        sim.add_event("movement", f"{m.spec['icon']} {The(m.name)} opens a temple in {ds.name[d]} ({sim.regions[ds.region[d]]['name']}).")

    def _expose(self, sim, m: Movement) -> None:
        pop = sim.pop
        m.exposed = True
        who = pop.names[m.leader] if m.leader >= 0 else "its leader"
        sim.add_event("movement", f"🔎 Scandal: {who} of {the(m.name)} took {m.skimmed / max(sim.econ.price_level, 1e-9):.0f}k "
                                  f"from followers' donations. Members flee.", level=3)
        col = pop.faith if m.cat == "religion" else pop.movement
        mem = np.flatnonzero(col[: pop.n] == m.id)
        out = mem[sim.rng.random(len(mem)) < 0.5]
        col[out] = -1
        pop.trust[mem] = np.clip(pop.trust[mem] - 0.1, 0, 1)
        if sim.regime.is_democratic() and m.leader >= 0 and pop.alive[m.leader]:
            pop.wealth[m.leader] -= 0.8 * m.skimmed
            m.arrests += 1
            self._succession(sim, m, reason="is convicted")

    def _succession(self, sim, m: Movement, reason: str = "dies") -> None:
        pop, rng = sim.pop, sim.rng
        col = pop.faith if m.cat == "religion" else pop.movement
        mem = np.flatnonzero((col[: pop.n] == m.id) & (pop.alive[: pop.n] == 1) & (pop.age[: pop.n] >= 20))
        mem = mem[mem != m.leader]
        old = pop.names[m.leader] if m.leader >= 0 else None
        if len(mem) == 0:
            if not m.established:
                m.active, m.ended = False, f"collapsed after its leader {reason} ({sim.date_str()})"
                sim.add_event("movement", f"{m.spec['icon']} {The(m.name)} collapses after its leader {reason}.")
            m.leader = -1
            return
        score = pop.big5[mem, E] + 0.5 * pop.civic[mem] + rng.gumbel(0, 0.2, len(mem))
        m.leader = int(mem[np.argmax(score)])
        if m.established or old is None:
            return
        # contested successions can split a movement
        if len(mem) >= 8 and rng.random() < (0.3 if reason == "dies" else 0.15) and len(self.active()) < 14:
            rival = int(mem[np.argsort(-score)[1]])
            split = self._add(sim, m.cat, m.kind, self._split_name(m), rival, region=m.region,
                              tenets=list(m.tenets), exploit=bool(rng.random() < 0.2))
            split.doctrine = np.clip(m.doctrine + rng.normal(0, 0.2, K), -1, 1)
            split.strict = float(np.clip(m.strict + 0.15, 0, 1))
            go = mem[rng.random(len(mem)) < 0.4]
            col[go] = split.id
            col[rival] = split.id
            sim.add_event("movement", f"{m.spec['icon']} Schism: after {old} {reason}, {pop.names[rival]} breaks away "
                                      f"from {the(m.name)} to found the {split.name}.", level=2)
        else:
            sim.add_event("movement", f"{m.spec['icon']} {pop.names[m.leader]} takes over {the(m.name)} after {old} {reason}.")

    def _split_name(self, m: Movement) -> str:
        for pre in ("True ", "Reformed ", "Orthodox ", "Continuing ", "Pure "):
            cand = pre + m.name.replace("The ", "")
            if all(x.name != cand for x in self.items):
                return cand
        return m.name + " (split)"

    # ------------------------------------------------------------------ radical politics
    def _politics(self, sim, m: Movement, mem: np.ndarray, n_adults: int) -> None:
        pop, rng = sim.pop, sim.rng
        if len(mem) == 0:
            return
        grievance = float(pop.grievance[mem].mean())
        leader_radical = 0.0
        if m.leader >= 0:
            leader_radical = 0.5 - pop.big5[m.leader, A] + (0.3 if m.exploit else 0)
        repress = 0.0 if sim.regime.is_democratic() else 0.5
        crisis = 0.01 if sim.econ.unemployment > 0.12 or sim.shocks.active else 0.0
        suffering = float((pop.suffering[mem] > 0).mean())
        m.militancy = float(np.clip(m.militancy + 0.03 * (grievance - 0.3) + 0.01 * leader_radical + 0.01 * repress + crisis
                                    + 0.02 * suffering - (0.02 if m.party >= 0 else 0), 0, 1))
        stage = 0 if m.share < 0.012 else 1
        if m.militancy > 0.55 and len(mem) >= 4:
            stage = 2      # even a small cell can turn violent
        if stage != m.stage:
            if stage == 2:
                sim.add_event("movement", f"{m.spec['icon']} {The(m.name)} turns militant: its members now openly call for direct action.", level=3)
            elif stage == 1 and m.stage == 0:
                sim.add_event("movement", f"{m.spec['icon']} {The(m.name)} grows from a fringe group into a movement "
                                          f"({m.share * 100:.1f}% of adults).", level=2)
            m.stage = stage
        regions = np.bincount(pop.region[mem], minlength=len(sim.regions))
        r = int(regions.argmax())
        rname = sim.regions[r]["name"]
        size = len(mem)
        top = int(np.argmax(np.abs(m.doctrine)))
        if m.stage >= 1 and rng.random() < 0.06:
            k = int(min(size * rng.uniform(0.3, 0.8), size))
            sim.add_event("movement", f"{m.spec['icon']} {k / n_adults * 100:.1f}% of adults march with {the(m.name)} in {rname}.")
            self.salience_bonus[ISSUES[top]] = self.salience_bonus.get(ISSUES[top], 0) + 0.3 * m.share * 10
        if m.stage == 2 and rng.random() < min(0.6, 0.12 * np.sqrt(m.share * 100)):
            self._incident(sim, m, r, rname)
        # a big, non-violent movement in a democracy founds a party
        from politics.planting import MAX_PARTIES, add_party
        if (m.party < 0 and m.stage < 2 and m.share >= 0.05 and sim.regime.is_democratic()
                and len(sim.politics.parties) < MAX_PARTIES and m.leader >= 0):
            self._found_party(sim, m, mem, add_party)
        if m.share > 0.03 and sim.month % 12 == 0:
            # established parties drift toward a large movement's demands to win its supporters back
            plats = np.array([p.platform for p in sim.politics.parties])
            j = int(np.argmin(np.abs(plats - m.doctrine).mean(axis=1)))
            if j != m.party:
                p = sim.politics.parties[j]
                p.platform = np.clip(p.platform + 0.05 * (m.doctrine - p.platform), -1, 1)

    def _incident(self, sim, m: Movement, r: int, rname: str) -> None:
        pop, rng = sim.pop, sim.rng
        tactic = m.spec["tactics"][int(rng.integers(len(m.spec["tactics"])))].format(r=rname)
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        target = m.spec["target"]
        local = adults[pop.region[adults] == r]
        if target == "immigrants":
            pool = local[pop.immigrant[local] == 1]
        elif target == "rich":
            pool = local[pop.income_pct[local] > 0.85]
        else:
            pool = local
        hurt = rng.choice(pool, min(len(pool), int(rng.integers(0, 4))), replace=False) if len(pool) else np.array([], dtype=int)
        pop.health[hurt] = np.clip(pop.health[hurt] - 0.3, 0.03, 1)
        pop.happiness[hurt] = np.clip(pop.happiness[hurt] - 0.2, 0, 1)
        pop.grievance[hurt] = np.clip(pop.grievance[hurt] + 0.2, 0, 1)
        if target == "rich":
            rich = local[pop.income_pct[local] > 0.9]
            pop.wealth[rich] -= 0.01 * np.maximum(pop.wealth[rich], 0)
        if target == "immigrants":
            pop.trust[pool] = np.clip(pop.trust[pool] - 0.05, 0, 1)
        self.crime_add += 0.12
        self.salience_bonus["security"] = self.salience_bonus.get("security", 0) + 0.8
        pop.issues[adults, I_SEC] = np.clip(pop.issues[adults, I_SEC] + 0.004, -1, 1)
        m.incidents += 1
        self.incidents_year += 1
        sim.stats["political_violence"] += 1
        injured = f"; {len(hurt)} injured" if len(hurt) else ""
        sim.add_event("movement", f"{m.spec['icon']} Militants of {the(m.name)} {tactic}{injured}.", level=3 if len(hurt) else 2)
        # the state responds
        if sim.regime.is_democratic():
            if rng.random() < 0.25 + 0.3 * sim.regime.inst.get("judicial_independence", 0.7) * 0.5:
                if m.leader >= 0 and pop.alive[m.leader]:
                    m.arrests += 1
                    sim.add_event("movement", f"🚔 Police arrest {pop.names[m.leader]}, leader of {the(m.name)}.", level=2)
                    pop.grievance[np.flatnonzero(pop.movement[: pop.n] == m.id)] += 0.03
                    m.militancy = max(0.0, m.militancy - 0.2)
                    jailed = m.leader
                    self._succession(sim, m, reason="is arrested")
                    pop.movement[jailed] = -1
        else:
            mem = np.flatnonzero(pop.movement[: pop.n] == m.id)
            out = mem[rng.random(len(mem)) < 0.3]
            pop.movement[out] = -1
            m.militancy = min(1.0, m.militancy + 0.1)
            sim.regime.inst["civil_liberties"] = max(0.0, sim.regime.inst.get("civil_liberties", 0.5) - 0.01)
            sim.add_event("movement", f"⛓ The regime bans {the(m.name)}; {len(out)} members are detained. The rest go underground.", level=2)

    def _found_party(self, sim, m: Movement, mem, add_party) -> None:
        from politics.leaders import Leader
        pop, rng = sim.pop, sim.rng
        plat = np.clip(0.7 * m.doctrine + 0.3 * pop.issues[mem].mean(axis=0), -1, 1)
        short = "".join(w[0] for w in m.name.replace("'", "").split() if w[:1].isalpha())[:4] or "MOV"
        p = add_party(sim, m.name, short, m.spec["color"], plat)
        party = sim.politics.parties[p]
        i = m.leader
        party.leader = Leader(name=pop.names[i], party=p, age=float(pop.age[i]),
                              charisma=float(np.clip(0.4 + 0.6 * pop.big5[i, E], 0, 1)), competence=float(rng.uniform(0.3, 0.7)),
                              agenda="authoritarian" if m.kind in ("nationalist", "revolutionary") and rng.random() < 0.4 else "honest",
                              since_month=sim.month, sex="female" if pop.sex[i] == 1 else "male")
        m.party = p
        sw = mem[rng.random(len(mem)) < 0.6]
        pop.party[sw] = p
        pop.loyalty[sw] = 0.6
        sim.add_event("movement", f"{m.spec['icon']} {The(m.name)} becomes a political party, led by {pop.names[i]}.", level=3)

    def vote_bonus(self, sim, voters: np.ndarray, n_parties: int) -> np.ndarray | None:
        """Faith endorsements and movement parties tilt their members' votes."""
        pop = sim.pop
        B = None
        for m in self.active():
            col = pop.faith if m.cat == "religion" else pop.movement
            target = m.party if m.cat == "political" else m.endorse
            if target < 0 or target >= n_parties:
                continue
            mem = col[voters] == m.id
            if not mem.any():
                continue
            if B is None:
                B = np.zeros((len(voters), n_parties))
            B[mem, target] += (0.35 * m.strict) if m.cat == "religion" else 0.5
        return B

    def _endorsements(self, sim) -> None:
        plats = np.array([p.platform for p in sim.politics.parties])
        for m in self.active("religion"):
            if m.share < 0.04 or m.strict < 0.45:
                m.endorse = -1
                continue
            d = np.abs(plats - m.doctrine).mean(axis=1)
            j = int(np.argmin(d))
            if j != m.endorse and d[j] < 0.55:
                m.endorse = j
                sim.add_event("movement", f"{m.spec['icon']} {The(m.name)} tells its faithful to vote "
                                          f"{sim.politics.parties[j].short}.", level=2)

    # ------------------------------------------------------------------ founding
    def _found(self, sim, adults, F) -> None:
        if not self.enabled:
            return
        rng = sim.rng
        if sim.month % 12 == 6:
            self._endorsements(sim)
        crisis = bool({s.kind for s in sim.shocks.active} & {"war", "pandemic", "disaster", "recession", "market_crash"})
        seek = float(((1 - F["happy"]) + 0.6 * F["lonely"]).mean())
        hz = 1 / (12 * self.religion_years) * (2.5 if crisis else 1.0) * (1 + 3 * max(seek - 0.45, 0))
        if len(self.active("religion")) < 9 and rng.random() < hz:
            self.found(sim, "religion")
        gp = float((F["griev"] > 0.5).mean()) + 0.5 * float(F["suffer"].mean())
        hz = 0.003 + 0.12 * max(gp - 0.08, 0)
        if len(self.active("political")) < 6 and rng.random() < hz:
            self.found(sim, "political")

    def found(self, sim, cat: str, kind: str | None = None, founder: int | None = None, beliefs: str = "",
              name: str | None = None, intensity: float | None = None, planted: bool = False) -> Movement | None:
        pop, rng = sim.pop, sim.rng
        alive = pop.alive_idx()
        adults = alive[(pop.status[alive] != CHILD) & (pop.age[alive] >= 20)]
        if len(adults) < 10:
            return None
        F = self._features(sim, adults)
        kinds = {k: v for k, v in (RELIGION_KINDS if cat == "religion" else POLITICAL_KINDS).items()
                 if k not in ("church", "newcomers")}
        probe_region = int(rng.integers(len(sim.regions)))
        if kind is None and beliefs:
            from politics.planting import keyword_plan
            pos = keyword_plan(sim, beliefs)["positions"]
            v = np.array([pos[i] for i in ISSUES])
            if np.abs(v).sum() > 0:
                sims = {k: float(v @ kinds[k]["doctrine"]) / (np.linalg.norm(kinds[k]["doctrine"]) * np.linalg.norm(v) + 1e-9) for k in kinds}
                kind = max(sims, key=sims.get)
        if kind is None:
            fits = {}
            for k in kinds:
                tmp = Movement(-1, cat, k, "", -1, -1, sim.month, kinds[k]["doctrine"].copy(), kinds[k].get("strict", 0.6),
                               region=probe_region)
                fits[k] = float(np.sort(self._appeal(tmp, F))[-max(5, len(adults) // 20):].mean()) ** 2
            ks = list(fits)
            w = np.array([fits[k] for k in ks]) + 1e-9
            kind = ks[int(rng.choice(len(ks), p=w / w.sum()))]
        spec = kinds.get(kind) or (RELIGION_KINDS if cat == "religion" else POLITICAL_KINDS)[kind]
        region = -1
        if founder is None or not (0 <= founder < pop.n and pop.alive[founder]):
            tmp = Movement(-1, cat, kind, "", -1, -1, sim.month, spec["doctrine"].copy(), spec.get("strict", 0.6), region=probe_region)
            ap = self._appeal(tmp, F)
            busy = np.array([any(m.founder == i or m.leader == i for m in self.active()) for i in adults])
            score = ap + 0.6 * pop.big5[adults, E] + (0.3 * (0.5 - pop.big5[adults, A]) if cat == "political" else 0.3 * pop.big5[adults, O]) \
                + rng.gumbel(0, 0.1, len(adults)) - 5 * busy
            founder = int(adults[np.argmax(score)])
        if kind == "separatist":
            region = int(pop.region[founder])
        m = self._add(sim, cat, kind, name or self._name(sim, cat, kind, region), founder, region=region, planted=planted,
                      beliefs=beliefs[:600])
        base = spec["doctrine"]
        mine = pop.issues[founder]
        doc = 0.65 * base + 0.35 * mine * (np.abs(base) > 0.2) + rng.normal(0, 0.08, K)
        if beliefs:
            from politics.planting import keyword_plan
            pos = keyword_plan(sim, beliefs)["positions"]
            v = np.array([pos[i] for i in ISSUES])
            doc = np.where(np.abs(v) > 0, 0.4 * doc + 0.6 * v, doc)
        m.doctrine = np.clip(doc, -1, 1)
        if intensity is not None:
            m.strict = float(np.clip(intensity, 0, 1))
            if cat == "political":
                m.militancy = 0.3 * float(intensity)
        else:
            m.strict = float(np.clip(spec.get("strict", 0.6) + rng.normal(0, 0.1), 0.05, 1))
        m.exploit = bool(rng.random() < (0.35 if kind == "apocalyptic" else 0.2 if kind == "prosperity" else 0.1)) and not planted
        m.tenets = [t.format(region=sim.regions[region]["name"] if region >= 0 else "") for t in spec.get("tenets", [])]
        m.creed = self._creed(sim, m)
        col = pop.faith if cat == "religion" else pop.movement
        col[founder] = m.id
        # the founder's family and a few close friends join first
        for j in [pop.partner[founder]] + sim.net.neighbors(founder)[:4]:
            if j >= 0 and pop.alive[j] and pop.status[j] != CHILD and rng.random() < 0.5:
                col[j] = m.id
        self.queue("movement", movement=m.id)
        return m

    def _name(self, sim, cat, kind, region) -> str:
        rng = sim.rng
        spec = (RELIGION_KINDS if cat == "religion" else POLITICAL_KINDS)[kind]
        a, b = spec["words"]
        rn = sim.regions[region]["name"] if region >= 0 else sim.cfg["country_name"]
        for _ in range(20):
            nm = f"{a[int(rng.integers(len(a)))]} {b[int(rng.integers(len(b)))]}".replace("{region}", rn)
            if all(m.name != nm for m in self.items):
                return nm
        return nm + f" {len(self.items)}"

    def _creed(self, sim, m: Movement) -> str:
        if m.cat == "religion":
            return {"revival": "I was lost until the Lord found me. Now I must find you.",
                    "new_age": "The forest spoke to me. We are all one breath.",
                    "prosperity": "God wants you rich. Give, and it will come back tenfold.",
                    "apocalyptic": "The signs are everywhere. The end is coming; be ready.",
                    }.get(m.kind, "Come as you are.")
        return {"revolutionary": "They will never give us anything. We have to take it.",
                "nationalist": "This is our country. Nobody asked us before they gave it away.",
                "eco_radical": "Petitions failed. Marches failed. Now we stop the machines ourselves.",
                "separatist": "The capital has bled us dry for a hundred years. No more.",
                "anti_system": "They lie, they steal, they laugh at us. Wake up.",
                }.get(m.kind, "Enough.")

    # ------------------------------------------------------------------ families
    def _children_follow(self, sim) -> None:
        pop = sim.pop
        alive = pop.alive_idx()
        kids = alive[pop.status[alive] == CHILD]
        if len(kids) == 0:
            return
        mom, dad = pop.mother[kids], pop.father[kids]
        f = np.where(mom >= 0, pop.faith[np.maximum(mom, 0)], -1)
        f = np.where((f < 0) & (dad >= 0), pop.faith[np.maximum(dad, 0)], f)
        pop.faith[kids] = f

    def _coming_of_age(self, sim) -> None:
        pop, rng = sim.pop, sim.rng
        n = pop.n
        is_child = pop.status[:n] == CHILD
        prev = self._was_child
        if prev is not None and len(prev) <= n:
            grown = np.flatnonzero(prev & ~is_child[: len(prev)] & (pop.alive[: len(prev)] == 1))
            keep_p = 0.6 + 0.4 * pop.religiosity[grown]
            drop = grown[rng.random(len(grown)) > keep_p]
            pop.faith[drop] = -1
        self._was_child = is_child.copy()

    # ------------------------------------------------------------------ injected suffering
    def inject_suffering(self, sim, spec: dict) -> dict:
        pop, rng, econ = sim.pop, sim.rng, sim.econ
        kind = spec.get("kind", "job_loss")
        if kind not in SUFFERING:
            raise ValueError("unknown kind of suffering")
        count = int(np.clip(int(spec.get("count", 10)), 1, 80))
        where = str(spec.get("where", "random"))
        alive = pop.alive_idx()
        adults = alive[(pop.status[alive] != CHILD) & (pop.age[alive] < 80)]
        if where.startswith("region:"):
            adults = adults[pop.region[adults] == int(where.split(":")[1])]
        elif where.startswith("district:"):
            adults = adults[pop.district[adults] == int(where.split(":")[1])]
        if spec.get("newcomers"):
            ids = [self._newcomer(sim, where) for _ in range(count)]
            ids = np.array([i for i in ids if i is not None], dtype=int)
        else:
            if kind == "discrimination":
                imm = adults[pop.immigrant[adults] == 1]
                adults = imm if len(imm) >= count // 2 else adults
            if where == "poorest" and len(adults):
                adults = adults[np.argsort(pop.wealth[adults])[: max(count * 3, 10)]]
            ids = rng.choice(adults, min(count, len(adults)), replace=False) if len(adults) else np.array([], dtype=int)
        kinds = list(SUFFERING)[:-1] if kind == "everything" else [kind]
        aw = econ.avg_wage
        for k in kinds:
            if k == "job_loss":
                emp = ids[pop.status[ids] == EMPLOYED]
                pop.prev_income[emp] = np.maximum(pop.prev_income[emp], pop.income[emp])
                pop.status[emp], pop.sector[emp], pop.unemp_months[emp] = UNEMPLOYED, -1, 0
                pop.wealth[ids] *= 0.7
            elif k == "debt":
                pop.wealth[ids] = -rng.uniform(1, 3, len(ids)) * aw
            elif k == "illness":
                pop.health[ids] = np.minimum(pop.health[ids], rng.uniform(0.2, 0.4, len(ids)))
            elif k == "eviction":
                pop.home[ids] = 0
                pop.wealth[ids] -= 0.3 * aw
                ds = getattr(sim, "districts", None)
                if ds is not None:
                    for i in ids:
                        cand = np.flatnonzero(ds.region == pop.region[i])
                        ds.move_household(sim, int(i), int(cand[np.argmin(ds.land[cand])]))
            elif k == "grief":
                pop.happiness[ids] -= 0.2
            elif k == "discrimination":
                pop.trust[ids] -= 0.3
        pop.happiness[ids] = np.clip(pop.happiness[ids] - 0.25, 0, 1)
        pop.grievance[ids] = np.clip(pop.grievance[ids] + 0.4, 0, 1)
        pop.trust[ids] = np.clip(pop.trust[ids], 0, 1)
        pop.suffering[ids] = 36
        for i in ids:
            pop.memory[i] = (pop.memory[i] + f" {sim.date_str()}: I {SUFFERING[kind].replace('their', 'my')}.").strip()
        label = (spec.get("label") or "").strip()[:60] or f"{len(ids)} people {SUFFERING[kind]}"
        c = dict(id=len(self.cohorts), label=label, kind=kind, month=sim.month, date=sim.date_str(), ids=[int(i) for i in ids],
                 newcomers=bool(spec.get("newcomers")),
                 faith0={int(i): int(pop.faith[i]) for i in ids}, mov0={int(i): int(pop.movement[i]) for i in ids})
        self.cohorts.append(c)
        sim.add_event("society", f"😢 {label}" + (" (new arrivals)" if spec.get("newcomers") else "") + ".", level=2)
        return dict(cohort=c["id"], n=len(ids))

    def _newcomer(self, sim, where: str) -> int | None:
        from agents.demographics import _new_adult_traits
        pop, rng = sim.pop, sim.rng
        r = int(where.split(":")[1]) if where.startswith("region:") else int(rng.integers(len(sim.regions)))
        d = None
        if where.startswith("district:"):
            d = int(where.split(":")[1])
            r = int(sim.districts.region[d])
        reg = sim.regions[r]
        sex = int(rng.integers(2))
        age = float(np.clip(rng.normal(32, 9), 18, 70))
        t = _new_adult_traits(sim, P.NEWCOMER_ARCH)
        x, y = P.point_in_region(rng, reg)
        i = pop.add(P.random_name(rng, sex, immigrant=True), age=age, sex=sex, region=r, education=int(rng.integers(0, 3)),
                    edu_target=1, status=UNEMPLOYED, skill=float(rng.lognormal(-0.1, 0.2)), wealth=float(rng.uniform(0, 2)),
                    health=0.6, trust=0.4, loyalty=0.1, immigrant=1, arrival_month=sim.month,
                    birth_month=sim.month - int(age * 12), x=x, y=y, **t)
        sim.politics.assign_party(i)
        sim.net.add_agent(sim, i)
        if d is not None:
            sim.districts._place(sim, i, d)
        return i

    def cohort_report(self, sim) -> list:
        pop = sim.pop
        out = []
        for c in self.cohorts[-8:][::-1]:
            ids = np.array(c["ids"], dtype=int)
            if len(ids) == 0:
                continue
            alive = pop.alive[ids] == 1
            a = ids[alive]
            joined_f = sum(1 for i in a if pop.faith[i] >= 0 and pop.faith[i] != c["faith0"].get(int(i), -1))
            joined_m = sum(1 for i in a if pop.movement[i] >= 0)
            names = {}
            for i in a:
                if pop.movement[i] >= 0:
                    names[self.items[pop.movement[i]].name] = names.get(self.items[pop.movement[i]].name, 0) + 1
                if pop.faith[i] >= 0 and pop.faith[i] != c["faith0"].get(int(i), -1):
                    names[self.items[pop.faith[i]].name] = names.get(self.items[pop.faith[i]].name, 0) + 1
            out.append(dict(id=c["id"], label=c["label"], date=c["date"], n=len(ids), alive=int(alive.sum()),
                            died=int((pop.fate[ids] == 1).sum()), emigrated=int((pop.fate[ids] == 2).sum()),
                            religion=joined_f, radical=joined_m, protesting=int((pop.protesting[a] >= 0).sum()),
                            unemployed=int((pop.status[a] == UNEMPLOYED).sum()),
                            recovered=int(((pop.happiness[a] > 0.55) & (pop.grievance[a] < 0.3)).sum()),
                            grievance=round(float(pop.grievance[a].mean()), 2) if len(a) else 0.0,
                            happiness=round(float(pop.happiness[a].mean()), 2) if len(a) else 0.0,
                            joined=sorted(names.items(), key=lambda kv: -kv[1])[:4], sample=[int(i) for i in a[:6]]))
        return out

    # ------------------------------------------------------------------ reports
    def metrics(self, sim) -> dict:
        pop = sim.pop
        alive = pop.alive_idx()
        adults = alive[pop.status[alive] != CHILD]
        if len(adults) == 0:
            return {}
        out = dict(secular=float((pop.faith[adults] < 0).mean()), radical_share=float((pop.movement[adults] >= 0).mean()),
                   militant_share=float(sum(m.share for m in self.active("political") if m.stage == 2)),
                   new_faith_share=float(sum(m.share for m in self.active("religion") if not m.established)))
        for m in self.items:
            if m.active or m.share > 0:
                out[f"mv_{m.id}"] = m.share
        return out

    def report(self, sim) -> dict:
        pop = sim.pop
        PL = sim.econ.price_level
        reveal = sim.reveal_secrets
        items = []
        for m in sorted(self.items, key=lambda m: (not m.active, m.cat, -m.share)):
            if not m.active and sim.month - m.founded > 600:
                continue
            items.append(dict(
                id=m.id, cat=m.cat, kind=m.kind, kind_label=m.spec["label"], icon=m.spec["icon"], color=m.spec["color"], name=m.name,
                founder=m.founder, founder_name=pop.names[m.founder] if m.founder >= 0 else None,
                leader=m.leader, leader_name=pop.names[m.leader] if m.leader >= 0 else None,
                founded=sim.cfg["start_year"] + m.founded // 12 if m.founded >= 0 else None, established=m.established,
                share=round(m.share, 4), peak=round(m.peak, 4), strict=round(m.strict, 2), tenets=m.tenets, creed=m.creed,
                stage=STAGES[m.stage] if m.cat == "political" else None, militancy=round(m.militancy, 2), incidents=m.incidents,
                arrests=m.arrests, party=sim.politics.parties[m.party].short if 0 <= m.party < len(sim.politics.parties) else None,
                endorse=sim.politics.parties[m.endorse].short if 0 <= m.endorse < len(sim.politics.parties) else None,
                treasury=round(m.treasury / PL, 1), active=m.active, ended=m.ended, exposed=m.exposed, planted=m.planted,
                region=sim.regions[m.region]["name"] if m.region >= 0 else None, source=m.source,
                exploit=(m.exploit if (reveal or m.exposed) else None), skimmed=round(m.skimmed / PL, 1) if (reveal or m.exposed) else None,
                doctrine={ISSUES[k]: round(float(v), 2) for k, v in enumerate(m.doctrine) if abs(v) > 0.25},
            ))
        return dict(items=items, cohorts=self.cohort_report(sim), metrics={k: round(v, 4) for k, v in self.metrics(sim).items()
                                                                           if not k.startswith("mv_")},
                    incidents_year=self.incidents_year, kinds=dict(religion={k: v["label"] for k, v in RELIGION_KINDS.items() if k not in ("church", "newcomers")},
                                                                   political={k: v["label"] for k, v in POLITICAL_KINDS.items()}),
                    suffering=SUFFERING, enabled=self.enabled)

    def describe_for(self, sim, i: int) -> list[str]:
        pop = sim.pop
        out = []
        if pop.faith[i] >= 0:
            m = self.items[pop.faith[i]]
            lead = " (its founder)" if m.founder == i else " (its leader)" if m.leader == i else ""
            out.append(f"Member of {the(m.name)}, a {m.spec['label'].lower()}{lead}: {'; '.join(m.tenets[:2])}.")
        if pop.movement[i] >= 0:
            m = self.items[pop.movement[i]]
            lead = " (its founder)" if m.founder == i else " (its leader)" if m.leader == i else ""
            out.append(f"Active in {the(m.name)}, a radical {m.spec['label'].lower()} {STAGES[m.stage]}{lead}: {'; '.join(m.tenets[:2])}.")
        if pop.suffering[i] > 0:
            out.append("Has recently suffered a heavy blow and is struggling.")
        return out
