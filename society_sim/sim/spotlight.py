"""Two lives: follow two contrasting citizens through everyday life.

Life events are detected by comparing each followed citizen's state month to month (no hooks needed).
Every few months each writes a short diary entry about ordinary life (citizen LLM, or templates), with a
mood and a scene that the GUI turns into a pixel-art portrait.
"""
from __future__ import annotations

import re
from collections import deque

import numpy as np

from agents import personas as P
from sim.constants import (CHILD, STUDENT, EMPLOYED, UNEMPLOYED, RETIRED, ISSUES, TREND_KEYS, STATUS_NAMES, BIG5,
                           EDU_NAMES)

MOODS = ["happy", "content", "tired", "worried", "sad", "angry"]
MOOD_SCORE = {"happy": 1.0, "content": 0.5, "tired": 0.0, "worried": -0.5, "sad": -0.7, "angry": -1.0}
SCENES = ["home", "kitchen", "office", "factory", "farm", "shop", "cafe", "park", "street", "church", "hospital",
          "school", "protest", "bus"]
SEASONS = ["winter", "winter", "spring", "spring", "spring", "summer", "summer", "summer", "autumn", "autumn", "autumn", "winter"]


def portrait(sim, i: int, scene: str | None = None) -> dict:
    """Everything the GUI needs to draw someone's pixel portrait."""
    pop = sim.pop
    arch = P.ARCHETYPES[pop.archetype[i]]["key"] if pop.archetype[i] >= 0 else ""
    status = STATUS_NAMES[pop.status[i]]
    sector = sim.sector_names[pop.sector[i]] if pop.status[i] == EMPLOYED and pop.sector[i] >= 0 else None
    if scene is None:
        if pop.protesting[i] >= 0:
            scene = "protest"
        elif pop.status[i] == EMPLOYED:
            scene = {"manufacturing": "factory", "agriculture": "farm", "services": "shop", "tech": "office",
                     "public": "office"}.get(sector, "office")
        elif pop.status[i] == RETIRED:
            scene = "park" if pop.religiosity[i] < 0.6 else "church"
        elif pop.status[i] == STUDENT:
            scene = "school"
        else:
            scene = "home"
    party = int(pop.party[i])
    return dict(id=int(i), sex="female" if pop.sex[i] == 1 else "male", age=int(pop.age[i]), archetype=arch,
                status=status, sector=sector, scene=scene, immigrant=bool(pop.immigrant[i]),
                party_color=sim.politics.parties[party].color if party >= 0 else "#888",
                trends=[TREND_KEYS[t] for t in np.flatnonzero(pop.trends[i] > 0)])


class Spotlight:
    def __init__(self, sim):
        sc = sim.cfg.get("spotlight", {})
        self.every = int(sc.get("diary_every_months", 2))
        self.ids: list[int] = []
        self.diaries: dict = {}
        self.life: dict = {}
        self.prev: dict = {}
        self.last_diary: dict = {}
        self.jobs: list = []
        self.inflight: set = set()
        self.next_job = 1

    # ------------------------------------------------------------------ job protocol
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

    # ------------------------------------------------------------------ who we follow
    def _candidates(self, sim) -> np.ndarray:
        pop = sim.pop
        a = pop.adults_idx()
        return a[(pop.age[a] >= 22) & (pop.age[a] <= 70)]

    def pick_contrast(self, sim, other: int | None) -> int | None:
        pop, rng = sim.pop, sim.rng
        cand = self._candidates(sim)
        cand = cand[~np.isin(cand, self.ids)]
        if len(cand) == 0:
            return None
        if other is None:
            return int(cand[rng.integers(len(cand))])
        score = (np.abs(pop.issues[cand] - pop.issues[other]).mean(axis=1) * 2
                 + np.abs(pop.income_pct[cand] - pop.income_pct[other])
                 + (pop.archetype[cand] != pop.archetype[other]) * 0.5
                 + (pop.region[cand] != pop.region[other]) * 0.3
                 + rng.gumbel(0, 0.3, len(cand)))
        return int(cand[int(np.argmax(score))])

    def follow(self, sim, agent: int, slot: int | None = None) -> None:
        agent = int(agent)
        if agent in self.ids or not sim.pop.alive[agent] or sim.pop.age[agent] < 16:
            return
        if slot is None or slot >= len(self.ids):
            if len(self.ids) < 2:
                self.ids.append(agent)
            else:
                self.ids[1] = agent
        else:
            self.ids[slot] = agent
        self.diaries.setdefault(agent, deque(maxlen=40))
        self.life.setdefault(agent, deque(maxlen=40))
        self.prev[agent] = self._state(sim, agent)
        self.last_diary[agent] = -99
        self._life(sim, agent, "We start following their life.")

    def ensure(self, sim) -> None:
        pop = sim.pop
        for i in list(self.ids):
            if pop.alive[i] or i not in self.ids:
                continue
            slot = self.ids.index(i)
            fate = "died" if pop.fate[i] == 1 else "emigrated"
            name = pop.names[i]
            age = int(pop.age[i])
            kids = [int(k) for k in np.flatnonzero(((pop.view("mother") == i) | (pop.view("father") == i))
                                                    & (pop.view("alive") == 1) & (pop.view("age") >= 18))]
            text = (f"🕊️ {name}, one of the two lives we follow, has died at {age}." if fate == "died"
                    else f"✈️ {name}, one of the two lives we follow, has left the country.")
            sim.add_event("society", text, level=2)
            self.ids.pop(slot)
            successor = kids[0] if kids else self.pick_contrast(sim, self.ids[0] if self.ids else None)
            if successor is not None:
                self.follow(sim, successor, slot)
                if kids:
                    self._life(sim, successor, f"We now follow {pop.names[successor].split()[0]}, {name.split()[0]}'s child.")
        while len(self.ids) < 2:
            nxt = self.pick_contrast(sim, self.ids[0] if self.ids else None)
            if nxt is None:
                break
            self.follow(sim, nxt)

    # ------------------------------------------------------------------ life events by diffing state
    def _state(self, sim, i: int) -> dict:
        pop = sim.pop
        return dict(status=int(pop.status[i]), sector=int(pop.sector[i]), region=int(pop.region[i]),
                    partner=int(pop.partner[i]), kids=int(pop.n_children[i]), income=float(pop.income[i]),
                    protest=int(pop.protesting[i]), trends=pop.trends[i].copy(), party=int(pop.party[i]),
                    health=float(pop.health[i]), edu=int(pop.education[i]))

    def _life(self, sim, i: int, text: str) -> None:
        self.life.setdefault(i, deque(maxlen=40)).append(dict(month=sim.month, date=sim.date_str(), text=text))

    def _diff(self, sim, i: int) -> None:
        pop = sim.pop
        old, new = self.prev.get(i), self._state(sim, i)
        self.prev[i] = new
        if old is None:
            return
        sec = lambda s: sim.sector_names[s] if s >= 0 else "?"
        if new["status"] != old["status"] or (new["status"] == EMPLOYED and new["sector"] != old["sector"]):
            if new["status"] == EMPLOYED:
                self._life(sim, i, f"💼 Found a job in {sec(new['sector'])}.")
            elif new["status"] == UNEMPLOYED and old["status"] == EMPLOYED:
                self._life(sim, i, f"📦 Lost their job in {sec(old['sector'])}.")
            elif new["status"] == RETIRED:
                self._life(sim, i, "🎉 Retired.")
        if new["edu"] > old["edu"]:
            self._life(sim, i, f"🎓 Graduated ({EDU_NAMES[new['edu']].lower()}).")
        if new["region"] != old["region"]:
            self._life(sim, i, f"🚚 Moved to {sim.regions[new['region']]['name']}.")
        if new["partner"] != old["partner"]:
            if new["partner"] >= 0:
                self._life(sim, i, f"💍 Moved in with {pop.names[new['partner']]}.")
            elif old["partner"] >= 0:
                if not pop.alive[old["partner"]] and pop.fate[old["partner"]] == 1:
                    self._life(sim, i, f"🕯️ {pop.names[old['partner']].split()[0]}, their partner, died.")
                else:
                    self._life(sim, i, f"💔 Split up with {pop.names[old['partner']].split()[0]}.")
        if new["kids"] > old["kids"]:
            kids = np.flatnonzero((pop.view("mother") == i) | (pop.view("father") == i))
            if len(kids):
                k = int(kids[-1])
                self._life(sim, i, f"👶 {pop.names[k].split()[0]} was born.")
        if new["protest"] >= 0 and old["protest"] < 0:
            self._life(sim, i, f"✊ Joined the protests about {ISSUES[new['protest']]}.")
        if old["income"] > 0 and new["income"] < 0.85 * old["income"]:
            self._life(sim, i, f"📉 Income dropped {100 * (1 - new['income'] / old['income']):.0f}%.")
        for t in np.flatnonzero((new["trends"] > 0) & (old["trends"] <= 0)):
            spec = sim.society.spec(TREND_KEYS[t])
            self._life(sim, i, f"{spec['icon']} Got into {spec['label'].lower()}.")
        if new["party"] != old["party"] and new["party"] >= 0 and old["party"] >= 0:
            self._life(sim, i, f"🗳️ Switched from {sim.politics.parties[old['party']].short} to {sim.politics.parties[new['party']].short}.")
        if new["health"] < 0.4 <= old["health"]:
            self._life(sim, i, "🤒 Fell seriously ill.")

    def step(self, sim) -> None:
        self.ensure(sim)
        for i in self.ids:
            self._diff(sim, i)
            if sim.month - self.last_diary.get(i, -99) >= self.every and not any(
                    j["kind"] == "diary" and j["agent"] == i for j in self.jobs):
                self.last_diary[i] = sim.month
                self.queue("diary", agent=i)

    # ------------------------------------------------------------------ diary
    def apply(self, sim, job: dict, results) -> None:
        self.inflight.discard(job["id"])
        i = job["agent"]
        if i not in self.ids or not sim.pop.alive[i]:
            return
        res = results[0] if isinstance(results, list) and results else results
        source = "llm" if isinstance(res, dict) else "rules"
        if not isinstance(res, dict):
            res = fallback_diary(sim, i)
        pop = sim.pop
        mood = res.get("mood", "content")
        if mood in ("angry", "sad", "worried"):
            pop.grievance[i] = min(1.0, pop.grievance[i] + 0.03)
        elif mood == "happy":
            pop.happiness[i] = min(1.0, pop.happiness[i] + 0.02)
        self.diaries.setdefault(i, deque(maxlen=40)).append(dict(
            month=sim.month, date=sim.date_str(), text=res.get("diary", ""), activity=res.get("activity", ""),
            mood=mood, scene=res.get("scene", "home"), source=source))

    # ------------------------------------------------------------------ GUI
    def profile(self, sim, i: int) -> dict:
        pop = sim.pop
        P_ = sim.econ.price_level
        arch = P.ARCHETYPES[pop.archetype[i]] if pop.archetype[i] >= 0 else None
        kids = np.flatnonzero(((pop.view("mother") == i) | (pop.view("father") == i)) & (pop.view("alive") == 1))
        diary = list(self.diaries.get(i, []))
        last = diary[-1] if diary else None
        return dict(
            id=int(i), name=pop.names[i], age=int(pop.age[i]), sex="female" if pop.sex[i] == 1 else "male",
            archetype=arch["key"] if arch else "", archetype_label=arch["label"] if arch else "",
            status=STATUS_NAMES[pop.status[i]], sector=sim.sector_names[pop.sector[i]] if pop.status[i] == EMPLOYED and pop.sector[i] >= 0 else None,
            region=sim.regions[pop.region[i]]["name"], immigrant=bool(pop.immigrant[i]),
            party=sim.politics.parties[pop.party[i]].short if pop.party[i] >= 0 else None,
            party_color=sim.politics.parties[pop.party[i]].color if pop.party[i] >= 0 else "#888",
            income=round(float(pop.income[i] / P_), 1), wealth=round(float(pop.wealth[i] / P_), 1),
            income_pct=round(float(pop.income_pct[i]), 2), health=round(float(pop.health[i]), 2),
            happiness=round(float(pop.happiness[i]), 2), religiosity=round(float(pop.religiosity[i]), 2),
            online=round(float(pop.online[i]), 2), protesting=bool(pop.protesting[i] >= 0),
            partner=pop.names[pop.partner[i]] if pop.partner[i] >= 0 else None,
            children=[dict(name=pop.names[k].split()[0], age=int(pop.age[k])) for k in kids],
            trends=[TREND_KEYS[t] for t in np.flatnonzero(pop.trends[i] > 0)],
            big5={k: round(float(v), 2) for k, v in zip(BIG5, pop.big5[i])},
            mood=last["mood"] if last else "content", scene=last["scene"] if last else "home",
            diary=diary[-4:][::-1], life=list(self.life.get(i, []))[-6:][::-1])

    def snapshot(self, sim) -> list:
        return [self.profile(sim, i) for i in self.ids if sim.pop.alive[i]]


# ------------------------------------------------------------------ prompts & templates
DIARY_SYSTEM = ("You write the private diary of one ordinary person in a fictional European country. First person, present "
                "day, 2-4 short sentences (max 60 words) about EVERYDAY LIFE: work or job hunting, family, money, food, health, "
                "neighbours, weather, hobbies, small joys and worries. Mention politics or the news only if it touches their "
                "life. Concrete, warm or bitter as fits them; never preachy. Answer with JSON only.")
DIARY_SCHEMA = {"type": "object", "required": ["diary", "activity", "mood", "scene"], "properties": {
    "diary": {"type": "string", "maxLength": 420}, "activity": {"type": "string", "maxLength": 50},
    "mood": {"type": "string", "enum": MOODS}, "scene": {"type": "string", "enum": SCENES}}}


def diary_prompt(sim, i: int) -> str:
    from llm import prompts
    pop = sim.pop
    sp = sim.spotlight
    issue = ISSUES[int(np.argmax(pop.salience[i]))]
    kids = np.flatnonzero(((pop.view("mother") == i) | (pop.view("father") == i)) & (pop.view("alive") == 1))
    fam = []
    if pop.partner[i] >= 0:
        fam.append(f"lives with {pop.names[pop.partner[i]].split()[0]}")
    if len(kids):
        fam.append("children: " + ", ".join(f"{pop.names[k].split()[0]} ({int(pop.age[k])})" for k in kids[:4]))
    life = [e["text"] for e in list(sp.life.get(i, []))[-4:]]
    prev = [d["text"] for d in list(sp.diaries.get(i, []))[-2:]]
    news = [e["text"] for e in sim.events if e.get("level", 1) >= 3][-2:]
    return (f"It is {SEASONS[sim.month % 12]}, {sim.date_str()}.\n{prompts.persona(sim, i, issue)}\n"
            f"Family: {'; '.join(fam) if fam else 'lives alone'}. Health {pop.health[i] * 100:.0f}/100.\n"
            + (f"Recent life events: {' | '.join(life)}\n" if life else "")
            + (f"Earlier diary entries: {' | '.join(prev)}\n" if prev else "")
            + (f"In the news: {' | '.join(news)}\n" if news else "")
            + "Write today's diary entry, a short label for what they are doing today, their mood and where they are.")


WEATHER = {
    "winter": ["Cold and dark by four.", "Snow turned to slush by noon.", "Heating bill arrived. Ouch.", "Frost on the windows this morning."],
    "spring": ["First warm day in ages.", "Rain, then sun, then rain again.", "The cherry tree outside is blooming.", "Light evenings are back."],
    "summer": ["Too hot to sleep.", "Long bright evening on the balcony.", "Thunderstorm in the afternoon.", "Everyone seems to be on holiday but me."],
    "autumn": ["Leaves everywhere, rain all day.", "Grey and windy.", "The evenings are getting short.", "Wet socks all day."],
}
WORK = {
    "manufacturing": ["Long shift at the plant, the line broke down twice.", "Overtime again at the factory.", "New foreman, same old noise."],
    "agriculture": ["Up at five for the animals.", "Fixed the fence after the storm.", "Prices at the co-op barely cover the diesel."],
    "services": ["Busy day at the counter.", "Rude customer, kind customer, tired feet.", "Covered someone's shift again."],
    "tech": ["Too many meetings, too little coding.", "Shipped the release at last.", "Worked from the kitchen table all day."],
    "public": ["Short-staffed again at work.", "Paperwork until my eyes hurt.", "A good day: someone actually said thank you."],
}
SCENE_FOR = {"manufacturing": ["factory"], "agriculture": ["farm"], "services": ["shop", "cafe"], "tech": ["office", "home"],
             "public": ["school", "hospital", "office"]}


def fallback_diary(sim, i: int) -> dict:
    pop, rng = sim.pop, sim.rng
    pick = lambda xs: str(xs[int(rng.integers(len(xs)))])
    season = SEASONS[sim.month % 12]
    status = pop.status[i]
    partner = pop.names[pop.partner[i]].split()[0] if pop.partner[i] >= 0 else None
    kids = np.flatnonzero(((pop.view("mother") == i) | (pop.view("father") == i)) & (pop.view("alive") == 1) & (pop.view("age") < 18))
    kid = pop.names[int(kids[int(rng.integers(len(kids)))])].split()[0] if len(kids) else None
    sector = sim.sector_names[pop.sector[i]] if status == EMPLOYED and pop.sector[i] >= 0 else None
    poor = pop.income_pct[i] < 0.3
    parts = [pick(WEATHER[season])]
    if status == EMPLOYED:
        scene = pick(SCENE_FOR.get(sector, ["office"]))
        parts.append(pick(WORK.get(sector, ["Work was the same as always."])))
    elif status == UNEMPLOYED:
        scene = pick(["home", "bus", "street"])
        parts.append(pick([f"Another week of job applications. {pop.unemp_months[i]} months now.",
                           "Went to the job centre again. Nothing for someone like me.",
                           "Had an interview. They said they'd call. They won't."]))
    elif status == RETIRED:
        scene = pick(["park", "home", "church" if pop.religiosity[i] > 0.6 else "cafe", "kitchen"])
        parts.append(pick(["A slow morning with coffee and the paper.", "Walked to the market and back; the knees complained.",
                           "Visited the doctor. Waited two hours.", "Played cards with the neighbours."]))
    else:
        scene = "school"
        parts.append(pick(["Lectures in the morning, café shift in the evening.", "Exam next week and I've barely started.",
                           "Group project partners vanished again."]))
    fam = []
    if kid:
        fam += [f"{kid} needs new shoes again.", f"Helped {kid} with homework.", f"{kid} had a fever, so I stayed up."]
    if partner:
        fam += [f"Dinner with {partner}.", f"Argued with {partner} about money.", f"{partner} made soup; best part of the day."]
    if not fam:
        fam = ["Quiet evening alone.", "Called my sister.", "Watched a film and fell asleep halfway."]
    parts.append(pick(fam))
    parts.append(pick(["Counted every coin at the supermarket.", "Rent went up again.", "Skipped the meat this week."]
                      if poor else ["Put a little money aside this month.", "Treated myself to a good coffee.", "Booked a weekend away."]))
    life = [e for e in sim.spotlight.life.get(i, []) if sim.month - e["month"] <= 3]
    if life and rng.random() < 0.7:
        parts.append("Still thinking about it: " + life[-1]["text"].split(" ", 1)[-1].rstrip(".").lower() + ".")
    news = [e["text"] for e in sim.events if e.get("level", 1) >= 3 and sim.month - e["month"] <= 2]
    if news and rng.random() < 0.5:
        n = re.sub(r"^[^\w]+", "", news[-1])
        n = re.sub(r"^(Game Master|Election|Recession):\s*", "", n)
        n = re.sub(r"\s*\([^)]*\)", "", n).split(". ")[0].rstrip(". ")
        parts.append("Everyone is talking about it: " + n[0].lower() + n[1:] + ".")
    if pop.health[i] < 0.5 and rng.random() < 0.6:
        parts.append("My back is killing me.")
    happy = pop.happiness[i]
    mood = ("angry" if pop.grievance[i] > 0.6 else "worried" if status == UNEMPLOYED or poor else
            "happy" if happy > 0.75 else "content" if happy > 0.55 else "tired")
    if pop.protesting[i] >= 0:
        scene = "protest"
        parts.insert(1, f"Marched today about {ISSUES[pop.protesting[i]]}. My feet hurt, but it mattered.")
    return dict(diary=" ".join(parts[:5]), activity=parts[1].split(".")[0][:50], mood=mood, scene=scene)
