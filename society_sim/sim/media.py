"""Media: outlets with political slants, audiences by selective exposure, and framing of events.

Each month the most important new event is framed by every outlet (Game Master LLM or templates).
Framing changes numbers for that outlet's readers: the issue's salience, a small pull toward the
outlet's slant (only for readers already within reach: bounded confidence) and trust in government.
Press freedom matters: when it collapses, the public broadcaster becomes a government mouthpiece and
critical outlets are closed down.
"""
from __future__ import annotations

import re

import numpy as np

from sim.constants import ISSUES, K, O

OUTLETS = [
    dict(key="herald", name="Veldmark Herald", lean="centre-right broadsheet for business readers", style="sober, business-minded",
         slant=[-0.5, -0.4, 0.1, -0.1, 0.3, 0.0, -0.1], credibility=0.8),
    dict(key="voice", name="The People's Voice", lean="left-wing, union-backed daily", style="campaigning for workers",
         slant=[0.6, 0.7, 0.2, 0.3, -0.1, 0.3, 0.0], credibility=0.65),
    dict(key="nation", name="Nation Today", lean="populist nationalist tabloid", style="sensational, alarmist tabloid",
         slant=[0.0, 0.2, -0.8, -0.4, 0.7, -0.7, 0.4], credibility=0.5),
    dict(key="wire", name="GreenWire", lean="progressive online outlet for young readers", style="online, activist",
         slant=[0.3, 0.4, 0.7, 0.9, -0.4, 0.8, 0.1], credibility=0.6),
    dict(key="vbc", name="VBC Public Broadcaster", lean="neutral public service broadcaster", style="neutral, factual",
         slant=[0.0] * 7, credibility=0.9, public=True),
]
ANGLES = ["blame_government", "praise_government", "neutral", "alarm", "reassure"]
ISSUE_WORDS = {
    "taxes": r"tax|budget|deficit|debt", "welfare": r"unemploy|benefit|pension|welfare|job|factory|wage|strike|recession|economy",
    "immigration": r"immigra|refugee|migrant|border", "environment": r"climate|green|flood|storm|drought|pollut|environment|algae|heat",
    "security": r"crime|gang|war|attack|police|shooting|riot|terror|security", "progress": r"faith|religio|tradition|rights|culture",
    "autonomy": r"region|capital|autonomy",
}


class Media:
    def __init__(self, sim):
        self.outlets = [dict(o, slant=np.array(o["slant"], dtype=float), open=True) for o in OUTLETS]
        self.jobs: list = []
        self.inflight: set = set()
        self.next_job = 1
        self.front: list = []          # latest headline per outlet
        self.archive: list = []        # recent framed stories
        self.last_framed = 0
        self.last_assign = -999

    # ------------------------------------------------------------------ jobs (same protocol as Campaign)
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

    # ------------------------------------------------------------------ audiences
    def _state_capture(self, sim) -> None:
        pf = sim.regime.inst["press_freedom"]
        gov = sim.politics.coalition_platform() if sim.politics.coalition else np.zeros(K)
        for o in self.outlets:
            if o.get("public"):
                o["captured"] = bool(pf < 0.5)
                o["slant"] = gov.copy() if o["captured"] else np.zeros(K)
            else:
                was = o["open"]
                o["open"] = bool(pf >= 0.35 or np.abs(o["slant"] - gov).mean() < 0.45)
                if was and not o["open"]:
                    sim.add_event("government", f"⛔ {o['name']} is shut down by the authorities.", level=3)
                elif not was and o["open"]:
                    sim.add_event("society", f"📰 {o['name']} is back on the newsstands.", level=2)

    def assign_readers(self, sim, idx: np.ndarray) -> None:
        """Selective exposure: people read what agrees with them; the young read online, the old watch TV."""
        pop, rng = sim.pop, sim.rng
        if len(idx) == 0:
            return
        X = pop.issues[idx]
        logits = []
        for o in self.outlets:
            dist = np.abs(X - o["slant"]).mean(axis=1)
            l = -4.0 * dist + np.log(o["credibility"])
            if o["key"] == "wire":
                l += 1.5 * (pop.online[idx] - 0.5)
            if o.get("public"):
                l += 0.6 + 0.01 * (pop.age[idx] - 45) - (1.0 if o.get("captured") else 0.0)
            if o["key"] == "herald":
                l += 0.8 * (pop.income_pct[idx] - 0.5)
            if not o["open"]:
                l = l - 50
            logits.append(l)
        L = np.array(logits).T
        P = np.exp(L - L.max(axis=1, keepdims=True))
        P /= P.sum(axis=1, keepdims=True)
        u = rng.random(len(idx))[:, None]
        pop.outlet[idx] = (P.cumsum(axis=1) < u).sum(axis=1)

    # ------------------------------------------------------------------ monthly
    def step(self, sim) -> None:
        pop = sim.pop
        self._state_capture(sim)
        adults = pop.adults_idx()
        if sim.month - self.last_assign >= 12:
            self.last_assign = sim.month
            self.assign_readers(sim, adults)
        else:
            new = adults[pop.outlet[adults] < 0]
            closed = [i for i, o in enumerate(self.outlets) if not o["open"]]
            if closed:
                new = np.union1d(new, adults[np.isin(pop.outlet[adults], closed)])
            self.assign_readers(sim, new)
        # frame the most important new event this month
        fresh = [e for e in sim.events if e["id"] > self.last_framed and e.get("level", 1) >= 2
                 and e["kind"] not in ("review", "system", "campaign")]
        if fresh and not any(j["kind"] == "frame" for j in self.jobs):
            ev = max(fresh, key=lambda e: (e.get("level", 1), e["id"]))
            self.last_framed = max(e["id"] for e in sim.events)
            self.queue("frame", event=dict(ev))

    # ------------------------------------------------------------------ apply framing
    def apply(self, sim, job: dict, results) -> None:
        self.inflight.discard(job["id"])
        res = results[0] if isinstance(results, list) and results else results
        ev = job["event"]
        frames = (res or {}).get("frames") or {}
        source = "llm" if res else "rules"
        pop, oc = sim.pop, sim.cfg["opinion"]
        adults = pop.adults_idx()
        gov = sim.politics.coalition_platform() if sim.politics.coalition else np.zeros(K)
        stories = []
        for i, o in enumerate(self.outlets):
            if not o["open"]:
                continue
            f = frames.get(o["key"]) if isinstance(frames.get(o["key"]), dict) else None
            if not f:
                f, src = fallback_frame(sim, o, ev, gov), "rules"
            else:
                src = source
            k = ISSUES.index(f["issue"]) if f.get("issue") in ISSUES else guess_issue(ev["text"])
            readers = adults[pop.outlet[adults] == i]
            if len(readers):
                boost = 1.05 if f.get("angle") == "alarm" else 1.03
                pop.salience_base[readers, k] *= boost
                d = o["slant"][k] - pop.issues[readers, k]
                reach = np.abs(d) < oc["base_epsilon"] * (0.5 + pop.big5[readers, O]) * 1.3
                pop.issues[readers[reach], k] += 0.03 * o["credibility"] * d[reach]
                if f.get("angle") == "blame_government":
                    pop.trust[readers] = np.clip(pop.trust[readers] - 0.01, 0, 1)
                elif f.get("angle") in ("praise_government", "reassure"):
                    pop.trust[readers] = np.clip(pop.trust[readers] + 0.005, 0, 1)
            story = dict(outlet=o["name"], key=o["key"], lean=o["lean"] + (" (state-controlled)" if o.get("captured") else ""),
                         headline=f.get("headline", ev["text"])[:140], angle=f.get("angle", "neutral"), issue=ISSUES[k],
                         readers=int(len(readers)), date=sim.date_str(), month=sim.month, event=ev["text"][:200], source=src)
            stories.append(story)
        np.clip(pop.issues, -1, 1, out=pop.issues)
        if stories:
            self.front = stories
            self.archive = (self.archive + [dict(event=ev["text"][:200], date=sim.date_str(), stories=stories)])[-24:]

    def audience_shares(self, sim) -> dict:
        pop = sim.pop
        adults = pop.adults_idx()
        counts = np.bincount(pop.outlet[adults][pop.outlet[adults] >= 0], minlength=len(self.outlets))
        tot = max(counts.sum(), 1)
        return {o["key"]: float(c / tot) for o, c in zip(self.outlets, counts)}

    def snapshot(self, sim) -> dict:
        shares = self.audience_shares(sim)
        return dict(front=self.front, archive=self.archive[-6:],
                    outlets=[dict(key=o["key"], name=o["name"], lean=o["lean"], open=o["open"],
                                  captured=bool(o.get("captured")), share=round(shares[o["key"]], 3)) for o in self.outlets])


# ------------------------------------------------------------------ fallbacks
def guess_issue(text: str) -> int:
    t = text.lower()
    for issue, pat in ISSUE_WORDS.items():
        if re.search(pat, t):
            return ISSUES.index(issue)
    return ISSUES.index("welfare")


def fallback_frame(sim, outlet: dict, ev: dict, gov: np.ndarray) -> dict:
    friendly = np.abs(outlet["slant"] - gov).mean() < 0.35
    text = re.sub(r"^[^\w“]+", "", ev["text"])
    text = re.sub(r"^(Game Master|Manual policy change|Programme):\s*", "", text)
    text = re.sub(r"\s*\(keyword interpretation\).*$", "", text)
    text = re.sub(r"\s*\([^)]*\)", "", text).split(". ")[0].split(" — ")[0].rstrip(". ")
    if len(text) > 95:
        text = text[:92].rsplit(" ", 1)[0] + "…"
    k = guess_issue(text)
    bad = ev.get("kind") not in ("policy", "election") and bool(
        re.search(r"crisis|recession|falls|crash|scandal|protest|strike|flood|war|unemploy|inflation|closes|shut|shooting", text, re.I))
    if outlet.get("public") and not outlet.get("captured"):
        angle, head = "neutral", text
    elif bad:
        angle = "reassure" if friendly else ("alarm" if "tabloid" in outlet["lean"] else "blame_government")
        head = (f"Ministers: “we have it under control” — {text}" if friendly else
                f"{text.upper()}!" if "tabloid" in outlet["lean"] else f"{text} — and the government looks on")
    else:
        angle = "praise_government" if friendly else "neutral"
        head = text
    return dict(headline=head[:140], angle=angle, issue=ISSUES[k])
