"""Election campaigns and government decisions: manifestos, speeches, TV debates, focus groups,
coalition agreements and annual budgets.

The numeric side lives here: scheduling, how each political act changes numbers, and rule-based
fallbacks. llm/political.py writes the words. Jobs are queued by the simulation and either processed
immediately with fallbacks (no LLM / headless) or by the async runner with the LLMs.
"""
from __future__ import annotations

from collections import deque

import numpy as np

from agents import personas as P
from politics.elections import eligible_voters, vote_utilities
from politics.policy import LEVERS, clamp, describe_change, platform_to_policy
from sim.constants import ISSUES, ISSUE_POLES, K

TONES = ["hopeful", "angry", "fearful", "technocratic", "populist"]


class Campaign:
    def __init__(self, sim):
        n = len(sim.politics.parties)
        self.manifestos: dict = {}
        self.speeches: deque = deque(maxlen=80)
        self.debates: list = []
        self.focus_groups: list = []
        self.agreements: list = []
        self.budgets: list = []
        self.momentum = np.zeros(n)
        self.focus_bonus = np.zeros(n)
        self.jobs: list = []
        self.inflight: set = set()
        self.next_job = 1
        self.done_for: dict = {}
        self.speaker_turn = 0

    # ------------------------------------------------------------------ scheduling
    def queue(self, kind: str, **data) -> None:
        self.jobs.append(dict(id=self.next_job, kind=kind, **data))
        self.next_job += 1

    def take_jobs(self) -> list:
        jobs, self.jobs = self.jobs, []
        self.inflight.update(j["id"] for j in jobs)
        return jobs

    def focus_pending(self) -> bool:
        return any(j["kind"] == "focus" for j in self.jobs) or bool(self.focus_inflight)

    @property
    def focus_inflight(self) -> set:
        return getattr(self, "_focus_ids", set()) & self.inflight

    def step(self, sim) -> None:
        pol, reg = sim.politics, sim.regime
        self.momentum *= 0.85
        if reg.elections_suspended or not pol.coalition:
            self._budget_check(sim)
            return
        E = pol.next_election
        t = E - sim.month
        n_parties = len(pol.parties)
        if t <= 8 and t > 2 and self.done_for.get("manifesto") != E:
            self.done_for["manifesto"] = E
            for p in range(n_parties):
                self.queue("manifesto", party=p, election=E)
        if 1 <= t <= 6:
            for _ in range(1 + (t <= 3)):
                p = self.speaker_turn % n_parties
                self.speaker_turn += 1
                self.queue("speech", party=p, election=E)
        if t <= 2 and t >= 1 and self.done_for.get("debate") != E:
            self.done_for["debate"] = E
            self.queue("debate", election=E)
        if t <= 1 and self.done_for.get("focus") != E:
            self.done_for["focus"] = E
            self.queue("focus", election=E, size=40)
            self._focus_ids = getattr(self, "_focus_ids", set()) | {self.next_job - 1}
        self._budget_check(sim)

    def _budget_check(self, sim) -> None:
        pol = sim.politics
        if (sim.month % 12 == 0 and pol.coalition and sim.month - pol.formed_month >= 6
                and pol.next_election - sim.month > 3 and self.done_for.get("budget") != sim.month):
            self.done_for["budget"] = sim.month
            self.queue("budget", year=sim.cfg["start_year"] + sim.month // 12)

    def after_election(self, sim) -> None:
        self.focus_bonus[:] = 0
        self.momentum[:] = 0
        self.queue("agreement", coalition=list(sim.politics.coalition), month=sim.month)

    def utility_bonus(self) -> np.ndarray:
        return self.momentum + self.focus_bonus

    def process_sync(self, sim) -> None:
        for job in self.take_jobs():
            self.apply(sim, job, None)

    # ------------------------------------------------------------------ apply (results=None -> fallback)
    def apply(self, sim, job: dict, results) -> None:
        self.inflight.discard(job["id"])
        res = results[0] if isinstance(results, list) and job["kind"] != "focus" and results else results
        handler = getattr(self, f"_apply_{job['kind']}")
        handler(sim, job, res)

    def _src(self, res) -> str:
        return "llm" if res else "rules"

    # manifestos -----------------------------------------------------------
    def _apply_manifesto(self, sim, job, res) -> None:
        pol = sim.politics
        p = job["party"]
        party = pol.parties[p]
        if not res:
            prev = self.manifestos.get(p)
            if getattr(party.leader, "planted", False) and prev:
                # a planted politician keeps their own slogan, pitch and promises
                res = dict(slogan=prev["slogan"], pitch=prev["pitch"], priorities=prev["priorities"], promises=prev["promises"])
            else:
                res = fallback_manifesto(sim, p)
        for issue, v in (res.get("positions") or {}).items():
            if issue in ISSUES:
                k = ISSUES.index(issue)
                party.platform[k] += float(np.clip(0.3 * (v - party.platform[k]), -0.15, 0.15))
        np.clip(party.platform, -1, 1, out=party.platform)
        promises = clamp({k: float(v) for k, v in (res.get("promises") or {}).items() if k in LEVERS})
        self.manifestos[p] = dict(party=p, short=party.short, slogan=res.get("slogan", ""), pitch=res.get("pitch", ""),
                                  priorities=[i for i in res.get("priorities", []) if i in ISSUES][:3], promises=promises,
                                  month=sim.month, date=sim.date_str(), source=self._src(res.get("_llm")))
        sim.add_event("campaign", f"📜 {party.short} manifesto: “{res.get('slogan', '')}”")

    # speeches --------------------------------------------------------------
    def _apply_speech(self, sim, job, res) -> None:
        pop, pol, oc = sim.pop, sim.politics, sim.cfg["opinion"]
        p = job["party"]
        party = pol.parties[p]
        if not res:
            res = fallback_speech(sim, p)
        k = ISSUES.index(res["issue"]) if res.get("issue") in ISSUES else 0
        adults = pop.adults_idx(sim.cfg["politics"]["voting_age"])
        target = res.get("target", "everyone")
        mask = target_mask(sim, adults, target)
        aud = adults[mask]
        charisma = party.leader.charisma
        if len(aud):
            pop.salience_base[aud, k] *= 1.04
            d = party.platform[k] - pop.issues[aud, k]
            eps = oc["base_epsilon"] * (0.5 + pop.big5[aud, 0]) * 1.2
            near = np.abs(d) < eps
            pop.issues[aud[near], k] += 0.03 * d[near] * (0.5 + charisma)
            if res.get("tone") in ("angry", "fearful", "populist"):
                far = np.abs(d) > oc["backfire_threshold"]
                pop.issues[aud[far], k] -= 0.01 * d[far]
            np.clip(pop.issues, -1, 1, out=pop.issues)
        self.momentum[p] += 0.03 * (0.5 + charisma) * (1.0 if target == "everyone" else 0.7)
        attack = res.get("attack", "none")
        shorts = [x.short for x in pol.parties]
        if attack in shorts and attack != party.short:
            a = shorts.index(attack)
            self.momentum[a] -= 0.02
            sup = adults[(pop.party[adults] == a) & (pop.loyalty[adults] < 0.4)]
            pop.loyalty[sup] *= 0.9
        ld = party.leader
        rec = dict(month=sim.month, date=sim.date_str(), party=p, short=party.short, leader=ld.name,
                   leader_sex=getattr(ld, "sex", "male"), leader_age=int(ld.age), party_color=party.color,
                   planted=bool(getattr(ld, "planted", False)),
                   headline=res.get("headline", ""), excerpt=res.get("excerpt", ""), target=target, issue=ISSUES[k],
                   tone=res.get("tone", "hopeful"), attack=attack, audience=int(mask.sum()), source=self._src(res.get("_llm")))
        self.speeches.append(rec)
        sim.add_event("campaign", f"🎤 {rec['headline']}")

    # debates ---------------------------------------------------------------
    def _apply_debate(self, sim, job, res) -> None:
        pol = sim.politics
        shorts = [x.short for x in pol.parties]
        if not res:
            res = fallback_debate(sim)
        scores = np.array([float((res.get("scores") or {}).get(s, 5.0)) for s in shorts]) / 10
        perf = np.array([0.5 * scores[i] + 0.3 * p.leader.charisma + 0.2 * p.leader.competence for i, p in enumerate(pol.parties)])
        self.momentum += 0.25 * (perf - perf.mean())
        winner = shorts[int(perf.argmax())]
        rec = dict(month=sim.month, date=sim.date_str(), summary=res.get("summary", ""), lines=res.get("lines", {}),
                   scores={s: round(float(v * 10), 1) for s, v in zip(shorts, scores)},
                   performance={s: round(float(v), 2) for s, v in zip(shorts, perf)}, winner=winner,
                   source=self._src(res.get("_llm")))
        self.debates.append(rec)
        self.debates = self.debates[-10:]
        sim.add_event("campaign", f"📺 TV debate: {winner} comes out on top. {rec['summary']}"[:300])

    # focus groups (LLM-informed voting) ---------------------------------------
    def _apply_focus(self, sim, job, results) -> None:
        pol = sim.politics
        voters = job.get("voters", [])
        shorts = [x.short for x in pol.parties]
        votes = []
        for i, r in zip(voters, results or [None] * len(voters)):
            if isinstance(r, dict) and r.get("vote") in shorts + ["abstain"]:
                votes.append(dict(agent=int(i), name=sim.pop.names[i], vote=r["vote"], reason=r.get("reason", ""),
                                  certainty=float(r.get("certainty", 0.5))))
        if not votes:
            return  # no LLM: the rule-based vote stands alone
        ids = np.array([v["agent"] for v in votes])
        alive = sim.pop.alive[ids] == 1
        U, _ = vote_utilities(sim, ids[alive], noise=0.0)
        rule = U.argmax(axis=1)
        n = len(rule)
        llm_choice = [shorts.index(v["vote"]) if v["vote"] != "abstain" else -1 for v, a in zip(votes, alive) if a]
        llm_share = np.array([sum(c == p for c in llm_choice) for p in range(len(shorts))]) / max(n, 1)
        rule_share = np.bincount(rule, minlength=len(shorts)) / max(n, 1)
        shrink = n / (n + 20)
        self.focus_bonus = np.clip(1.5 * (llm_share - rule_share) * shrink, -0.25, 0.25)
        for v, a in zip(votes, alive):
            v["rule_vote"] = shorts[rule[list(ids[alive]).index(v["agent"])]] if a else None
        rec = dict(month=sim.month, date=sim.date_str(), votes=votes,
                   llm_share={s: round(float(x), 3) for s, x in zip(shorts, llm_share)},
                   rule_share={s: round(float(x), 3) for s, x in zip(shorts, rule_share)},
                   bonus={s: round(float(x), 3) for s, x in zip(shorts, self.focus_bonus)})
        self.focus_groups.append(rec)
        self.focus_groups = self.focus_groups[-6:]
        quote = max(votes, key=lambda v: v["certainty"])
        sim.add_event("campaign", f"🗣️ Focus group of {len(votes)} voters: " +
                      ", ".join(f"{s} {x * 100:.0f}%" for s, x in zip(shorts, llm_share)) +
                      f". “{quote['reason']}” — {quote['name']} ({quote['vote']})")

    # coalition agreement -------------------------------------------------------
    def _apply_agreement(self, sim, job, res) -> None:
        pol = sim.politics
        if sorted(job["coalition"]) != sorted(pol.coalition):
            return
        rule = platform_to_policy(pol.coalition_platform())
        if not res:
            res = fallback_agreement(sim, rule)
        bounded = bound_to_platform(res.get("policy") or {}, rule, 0.2)
        old = dict(pol.target_policy)
        pol.target_policy.update(bounded)
        changes = describe_change(old, pol.target_policy, 0.05)
        rec = dict(month=sim.month, date=sim.date_str(), coalition=[pol.parties[c].short for c in pol.coalition],
                   headline=res.get("headline", ""), summary=res.get("summary", ""), policy=bounded, changes=changes,
                   source=self._src(res.get("_llm")))
        self.agreements.append(rec)
        self.agreements = self.agreements[-10:]
        sim.add_event("government", f"🤝 Coalition agreement: {rec['headline']}" + (f" — {'; '.join(changes[:3])}" if changes else ""))

    # annual budget ------------------------------------------------------------
    def _apply_budget(self, sim, job, res) -> None:
        pol = sim.politics
        if not pol.coalition:
            return
        rule = platform_to_policy(pol.coalition_platform())
        if not res:
            res = fallback_budget(sim, rule)
        changes = {}
        for k, v in (res.get("changes") or {}).items():
            if k not in LEVERS:
                continue
            lo, hi = LEVERS[k]["lo"], LEVERS[k]["hi"]
            step = 0.1 * (hi - lo)
            cur = pol.target_policy[k]
            v = float(np.clip(v, cur - step, cur + step))
            v = float(np.clip(v, rule[k] - 0.25 * (hi - lo), rule[k] + 0.25 * (hi - lo)))
            if abs(v - cur) > 1e-4:
                changes[k] = v
        yes = no = 0
        for i, party in enumerate(pol.parties):
            if i in pol.coalition:
                yes += party.seats
                continue
            own = platform_to_policy(party.platform)
            gain = sum((abs(pol.target_policy[k] - own[k]) - abs(v - own[k])) / (LEVERS[k]["hi"] - LEVERS[k]["lo"])
                       for k, v in changes.items())
            if gain > 0.03:  # oppositions only back budgets that clearly move their way
                yes += party.seats
            else:
                no += party.seats
        passed = yes > no
        human = describe_change({k: pol.target_policy[k] for k in changes}, changes, 0.0) if changes else []
        if passed:
            pol.target_policy.update(changes)
        rec = dict(month=sim.month, date=sim.date_str(), year=job.get("year"), headline=res.get("headline", ""),
                   justification=res.get("justification", ""), changes=changes, readable=human, yes=yes, no=no,
                   passed=passed, source=self._src(res.get("_llm")))
        self.budgets.append(rec)
        self.budgets = self.budgets[-10:]
        verdict = f"passes {yes}–{no}" if passed else f"is voted down {yes}–{no}"
        sim.add_event("policy", f"💶 Budget {job.get('year')} {verdict}: {rec['headline']}"
                      + (f" ({'; '.join(human[:3])})" if human and passed else ""))

    def snapshot(self, sim) -> dict:
        pol = sim.politics
        t = pol.next_election - sim.month
        phase = ("elections suspended" if sim.regime.elections_suspended else
                 "campaign" if 0 < t <= 6 else "manifestos" if 6 < t <= 8 else "governing")
        return dict(phase=phase, months_to_election=int(t) if not sim.regime.elections_suspended else None,
                    manifestos=[self.manifestos.get(p) for p in range(len(pol.parties))],
                    speeches=list(self.speeches)[-12:], debate=self.debates[-1] if self.debates else None,
                    focus=self.focus_groups[-1] if self.focus_groups else None,
                    agreement=self.agreements[-1] if self.agreements else None,
                    budgets=self.budgets[-3:], momentum=[round(float(x), 3) for x in self.utility_bonus()],
                    pending=len(self.jobs) + len(self.inflight))


# ------------------------------------------------------------------ helpers & fallbacks
def target_mask(sim, adults, target: str) -> np.ndarray:
    pop = sim.pop
    names = [r["name"] for r in sim.regions]
    if target in names:
        return pop.region[adults] == names.index(target)
    keys = [a["key"] for a in P.ARCHETYPES]
    if target in keys:
        return pop.archetype[adults] == keys.index(target)
    return np.ones(len(adults), dtype=bool)


def bound_to_platform(policy: dict, rule: dict, band: float) -> dict:
    out = {}
    for k, v in policy.items():
        if k in LEVERS:
            lo, hi = LEVERS[k]["lo"], LEVERS[k]["hi"]
            out[k] = float(np.clip(float(v), max(lo, rule[k] - band * (hi - lo)), min(hi, rule[k] + band * (hi - lo))))
    return out


def pole(issue: str, x: float) -> str:
    return ISSUE_POLES[issue][1 if x > 0 else 0]


def party_priorities(sim, p: int) -> list[str]:
    pop = sim.pop
    party = sim.politics.parties[p]
    adults = pop.adults_idx()
    sup = adults[pop.party[adults] == p]
    sal = pop.salience[sup].mean(axis=0) if len(sup) else np.ones(K)
    order = np.argsort(-(np.abs(party.platform) * sal))
    return [ISSUES[i] for i in order[:3]]


def fallback_manifesto(sim, p: int) -> dict:
    party = sim.politics.parties[p]
    pr = party_priorities(sim, p)
    poles = [pole(i, party.platform[ISSUES.index(i)]) for i in pr]
    target = platform_to_policy(party.platform)
    diffs = sorted(target, key=lambda k: -abs(target[k] - sim.policy[k]) / (LEVERS[k]["hi"] - LEVERS[k]["lo"]))
    return dict(slogan=f"{poles[0]}!", pitch=f"The {party.name} stands for {poles[0].lower()}, {poles[1].lower()} and {poles[2].lower()}.",
                priorities=pr, promises={k: target[k] for k in diffs[:2]})


def fallback_speech(sim, p: int) -> dict:
    pop, rng = sim.pop, sim.rng
    party = sim.politics.parties[p]
    pr = party_priorities(sim, p)
    issue = pr[int(rng.integers(len(pr)))]
    adults = pop.adults_idx()
    sup = adults[pop.party[adults] == p]
    region = sim.regions[int(np.bincount(pop.region[sup], minlength=len(sim.regions)).argmax())]["name"] if len(sup) else "everyone"
    in_gov = p in sim.politics.coalition
    tone = "hopeful" if in_gov else ("angry" if sim.politics.approval < 0.45 else "populist")
    slogan = pole(issue, party.platform[ISSUES.index(issue)])
    ideas = [x.strip() for x in __import__("re").split(r"[.;\n]", getattr(party.leader, "ideas", "") or "") if len(x.strip()) > 8]
    idea = ideas[int(rng.integers(len(ideas)))] if ideas else None
    where = "on national TV" if region == "everyone" else f"in {region}"
    return dict(headline=f"{party.leader.name} ({party.short}) {where}: “{idea or slogan}”"[:120], target=region, issue=issue, tone=tone,
                excerpt=(f"I say it plainly: {idea[0].lower() + idea[1:]}." if idea else
                         f"People {'everywhere' if region == 'everyone' else 'in ' + region} deserve {slogan.lower()}.") + (" We delivered and we will do more." if in_gov else " This government has failed you."),
                attack="none" if in_gov or not sim.politics.coalition else sim.politics.parties[sim.politics.pm].short)


def fallback_debate(sim) -> dict:
    rng = sim.rng
    pol = sim.politics
    scores = {p.short: float(np.clip(5 + 4 * (p.leader.charisma - 0.5) + rng.normal(0, 1.2), 0, 10)) for p in pol.parties}
    lines = {p.short: f"{p.leader.name}: “{pole(ISSUES[int(np.abs(p.platform).argmax())], p.platform[int(np.abs(p.platform).argmax())])}.”"
             for p in pol.parties}
    best = max(scores, key=scores.get)
    return dict(summary=f"A combative debate; {best} landed the clearest punches.", lines=lines, scores=scores)


def fallback_agreement(sim, rule: dict) -> dict:
    pol = sim.politics
    pm_promises = (sim.campaign.manifestos.get(pol.pm) or {}).get("promises", {})
    policy = dict(rule)
    policy.update(pm_promises)
    gov = " + ".join(pol.parties[c].short for c in pol.coalition)
    return dict(headline=f"{gov} sign a coalition agreement", summary="Policy follows the coalition's platforms.", policy=policy)


def fallback_budget(sim, rule: dict) -> dict:
    e, pol = sim.econ, sim.politics
    tp = pol.target_policy
    ch = {}
    if e.growth < 0 and e.fiscal.get("debt_ratio", 0) < 0.9:
        ch["spend_infrastructure"] = tp["spend_infrastructure"] + 0.004
        ch["unemployment_benefit"] = tp["unemployment_benefit"] + 0.03
        head = "Stimulus budget to fight the recession"
    elif e.inflation > 0.04:
        for k in ("spend_infrastructure", "spend_education", "spend_health"):
            ch[k] = tp[k] * 0.97
        head = "Belt-tightening budget to cool inflation"
    elif e.fiscal.get("balance_ratio", 0) < -0.04:
        ch["income_tax_high"] = tp["income_tax_high"] + 0.01
        ch["vat"] = tp["vat"] + 0.005
        head = "Budget raises taxes to close the deficit"
    else:
        for k in sorted(rule, key=lambda k: -abs(rule[k] - tp[k]) / (LEVERS[k]["hi"] - LEVERS[k]["lo"]))[:2]:
            ch[k] = tp[k] + 0.5 * (rule[k] - tp[k])
        head = "Steady-as-she-goes budget"
    return dict(headline=head, justification="Rule-based budget.", changes=ch)
