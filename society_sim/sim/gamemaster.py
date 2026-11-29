"""Autonomous Game Master: invents events that follow from the current situation, and writes a
"year in review" every January.

With the LLM, the GM first decides what happens next (a short description), then compiles it into
effects through the same pipeline as "Describe anything". Without the LLM, situation-dependent
templates are used.
"""
from __future__ import annotations

import numpy as np


class GameMaster:
    def __init__(self, sim):
        gc = sim.cfg.get("gamemaster", {})
        self.autonomous = bool(gc.get("autonomous", True))
        self.months_between = float(gc.get("months_between_events", 18))
        self.jobs: list = []
        self.inflight: set = set()
        self.next_job = 1
        self.events: list = []
        self.reviews: list = []
        self.last_event_month = 0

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

    def step(self, sim) -> None:
        busy = any(j["kind"] == "gm_event" for j in self.jobs) or bool(self.inflight)
        if (self.autonomous and not busy and sim.month - self.last_event_month >= 3
                and sim.rng.random() < 1.0 / max(self.months_between, 1)):
            self.last_event_month = sim.month
            self.queue("gm_event")
        if sim.month > 0 and sim.month % 12 == 0:
            self.queue("review", year=sim.cfg["start_year"] + sim.month // 12 - 1)

    # ------------------------------------------------------------------ apply
    def apply(self, sim, job: dict, results) -> None:
        self.inflight.discard(job["id"])
        res = results[0] if isinstance(results, list) and results else results
        getattr(self, f"_apply_{job['kind']}")(sim, job, res)

    def _apply_gm_event(self, sim, job, res) -> None:
        from llm import director
        if res and res.get("plan"):
            plan, source, why = res["plan"], res.get("plan_source", "llm"), res.get("why", "")
            text = res.get("description", plan.get("headline", ""))
        else:
            text, why = fallback_event(sim, self.events)
            plan, source = director.keyword_plan(sim, text), "rules"
            scale_plan(plan, 0.6)  # template events are cruder: keep them mild
        plan.setdefault("effects", {})
        plan["policy_changes"] = {}  # events happen TO the country; policy is made by government, budgets and you
        plan.setdefault("spreading", None)
        if res and res.get("plan"):
            scale_plan(plan, {"minor": 0.4, "moderate": 0.7, "major": 1.0}.get(res.get("severity"), 0.7))
        out = director.apply_plan(sim, plan, source, tag="Game Master")
        self.events.append(dict(month=sim.month, date=sim.date_str(), description=text, why=why,
                                headline=plan.get("headline", text), source=source if res else "rules"))
        self.events = self.events[-30:]

    def _apply_review(self, sim, job, res) -> None:
        digest = year_digest(sim)
        text = (res or {}).get("review") or digest
        rec = dict(year=job["year"], month=sim.month, text=text, digest=digest, source="llm" if res else "rules")
        self.reviews.append(rec)
        self.reviews = self.reviews[-20:]
        sim.add_event("review", f"📅 {job['year']} in review: {text}", level=2)

    def snapshot(self) -> dict:
        return dict(autonomous=self.autonomous, months_between=self.months_between,
                    events=self.events[-6:], review=self.reviews[-1] if self.reviews else None,
                    pending=len(self.jobs) + len(self.inflight))


# ------------------------------------------------------------------ rule-based fallbacks
def scale_plan(plan: dict, f: float) -> None:
    eff = plan.get("effects", {})
    for k, v in list(eff.items()):
        if isinstance(v, dict):
            eff[k] = {kk: vv * f for kk, vv in v.items()}
        elif isinstance(v, (int, float)):
            eff[k] = v * f


def fallback_event(sim, history: list | None = None) -> tuple[str, str]:
    """Pick a plausible next event from the current situation (no template twice within 5 years)."""
    e, pol, rng = sim.econ, sim.politics, sim.rng
    names = [r["name"] for r in sim.regions]
    industrial = names[int(np.argmax([r["mix"].get("manufacturing", 0) for r in sim.regions]))]
    rural = names[int(np.argmin([r["urban"] for r in sim.regions]))]
    coastal = names[int(np.argsort([r["urban"] for r in sim.regions])[len(names) // 2])]
    capital = names[int(np.argmax([r["urban"] for r in sim.regions]))]
    options = [  # (weight, text, why)
        (3 * max(e.unemployment - 0.07, 0) * 20, f"A major factory in {industrial} closes after an investment collapse, a crash in local jobs",
         "unemployment is high"),
        (3 * max(e.inflation - 0.04, 0) * 25, "Fuel and energy prices spike again as suppliers raise prices",
         "inflation is already high"),
        (2 * max(0.4 - pol.approval, 0) * 10, "Leaked documents reveal a corruption scandal in a government ministry",
         "the government is unpopular"),
        (2 * max(0.5 - e.env_quality, 0) * 10, f"A toxic algae bloom and drought hit {coastal}",
         "environmental quality is poor"),
        (1.5 * max(e.crime - 1.1, 0) * 5, f"A gang shooting in {capital} shocks the country", "crime is rising"),
        (1.0 * max(e.sectors.tech.mean() - 1.1, 0) * 5 + 0.3, f"A startup in {capital} launches an AI assistant app that goes viral",
         "technology keeps advancing"),
        (0.5, f"A storm floods towns in {rural}", "bad luck"),
        (0.5, "Veldmark wins the European football championship; a boom in national pride", "good luck"),
        (0.5, "A tourism boom brings record visitors and investment", "good luck"),
        (0.5, f"A bumper harvest in {rural} lifts farm incomes", "good weather"),
        (0.5, "A peace deal abroad means prices fall for gas and fuel", "events abroad"),
        (0.4, f"A breakthrough at the university in {capital} attracts foreign investment", "research pays off"),
        (0.3, "The national summer festival draws huge crowds and celebrations", "the season"),
        (0.3, "A flu outbreak spreads in winter", "the season"),
        (0.3, "Refugees arrive after a war in a neighbouring country", "events abroad"),
    ]
    recent = {e["description"] for e in (history or []) if sim.month - e["month"] < 60}
    w = np.array([min(o[0], 2.0) * (0.0 if o[1] in recent else 1.0) for o in options], dtype=float)
    if w.sum() <= 0:
        w = np.ones(len(options))
    i = int(rng.choice(len(options), p=w / w.sum()))
    return options[i][1], options[i][2]


def year_digest(sim) -> str:
    h = sim.history.cols
    n = sim.history.length
    if n < 13:
        return "The first year of the simulation."
    a, b = n - 13, n - 1
    def v(k, i):
        return h[k][i] if h.get(k) and h[k][i] is not None else 0.0
    gdp = (v("gdp", b) / max(v("gdp", a), 1e-9) - 1) * 100
    du = (v("unemployment", b) - v("unemployment", a)) * 100
    pop = v("population", b) - v("population", a)
    gov = " + ".join(sim.politics.parties[c].short for c in sim.politics.coalition)
    parts = [f"the economy {'grew' if gdp >= 0 else 'shrank'} {abs(gdp):.1f}%",
             f"unemployment {'rose' if du > 0.3 else 'fell' if du < -0.3 else 'held'} at {v('unemployment', b) * 100:.1f}%",
             f"inflation {v('inflation', b) * 100:.1f}%", f"{gov} governed with {v('approval', b) * 100:.0f}% approval"]
    year_events = [x["text"] for x in sim.events if x["month"] > sim.month - 12 and x.get("level", 1) >= 3]
    if year_events:
        parts.append(f"{len(year_events)} major events")
    trends = [s for s in sim.society.trends.values() if s.active and s.share > 0.05]
    if trends:
        top = max(trends, key=lambda s: s.share)
        parts.append(f"the year's big trend was {sim.society.spec(top.key)['label'].lower()} ({top.share * 100:.0f}%)")
    parts.append(f"population {'grew' if pop >= 0 else 'shrank'} by {abs(pop):.0f}")
    return "; ".join(parts) + "."
