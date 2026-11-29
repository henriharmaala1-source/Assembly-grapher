"""Plant a politician: put your own leader, with your own campaign ideas, into an existing party or a
brand-new party. The Game Master LLM (or a keyword reader) turns the ideas into issue positions,
priorities, a slogan, a pitch and concrete promises; the campaign machinery then carries them.
"""
from __future__ import annotations

import re

import numpy as np

from agents.personas import random_name
from politics.leaders import AGENDAS, Leader
from politics.parties import Party
from politics.policy import LEVERS, clamp
from sim.constants import ISSUES, ISSUE_POLES

MAX_PARTIES = 8


def schema() -> dict:
    num = lambda lo, hi: {"type": "number", "minimum": lo, "maximum": hi}
    return {"type": "object", "required": ["positions", "priorities", "slogan", "pitch"], "properties": {
        "positions": {"type": "object", "properties": {i: num(-1, 1) for i in ISSUES}},
        "priorities": {"type": "array", "maxItems": 3, "items": {"type": "string", "enum": ISSUES}},
        "slogan": {"type": "string", "maxLength": 80},
        "pitch": {"type": "string", "maxLength": 420},
        "promises": {"type": "object", "properties": {k: num(v["lo"], v["hi"]) for k, v in LEVERS.items()}},
    }}


SYSTEM = ("You are a campaign strategist in a society simulation. Turn a politician's campaign ideas into a coherent "
          "platform: positions on each issue from -1 to 1, the 3 priority issues, a punchy slogan (max 8 words), a pitch "
          "(max 60 words, in the politician's voice) and up to 4 concrete policy promises as lever values. Stay faithful "
          "to the ideas; issues they don't mention stay near 0. Answer with JSON only.")


def prompt(sim, ideas: str, party_name: str) -> str:
    poles = "; ".join(f"{i}: -1 = {ISSUE_POLES[i][0]}, +1 = {ISSUE_POLES[i][1]}" for i in ISSUES)
    levers = ", ".join(f"{k} (now {sim.policy[k]:.3g}, {v['lo']}-{v['hi']})" for k, v in LEVERS.items())
    return (f"Country: {sim.cfg['country_name']}, {sim.date_str()}. Unemployment {sim.econ.unemployment * 100:.1f}%, "
            f"inflation {sim.econ.inflation * 100:.1f}%.\nParty: {party_name}.\nIssue scale: {poles}.\nLevers: {levers}.\n\n"
            f"CAMPAIGN IDEAS: {ideas.strip()}")


KEYWORDS = [  # (regex, issue, direction)
    (r"tax cut|cut taxes|lower tax|tax relief|less tax|abolish .*tax", "taxes", -0.7),
    (r"tax the rich|wealth tax|higher tax|raise tax|tax on (private|jets|billionaires|banks|corporations)|millionaire", "taxes", 0.7),
    (r"welfare|pension|benefit|free (school|care|health|public|transport|lunch)|basic income|social security|minimum wage", "welfare", 0.6),
    (r"cut (spending|welfare|benefits)|smaller state|red tape|deregulat|privati", "welfare", -0.6),
    (r"border|stop immigration|less immigration|deport|remigration|migrants out", "immigration", -0.8),
    (r"welcome refugees|open borders|more immigration|integration|asylum rights", "immigration", 0.7),
    (r"climate|green|renewable|solar|wind power|emission|nature|electric|public transport|cycling", "environment", 0.7),
    (r"cheap (fuel|petrol|diesel)|drill|coal|oil|cars first|scrap green", "environment", -0.6),
    (r"police|crime|law and order|tough|prison|security|army|defen[cs]e", "security", 0.7),
    (r"civil liberties|privacy|police reform|decriminali", "security", -0.6),
    (r"tradition|family values|faith|church|heritage|nation|patriot", "progress", -0.7),
    (r"equal|rights|lgbt|feminis|diversity|progress|modern", "progress", 0.6),
    (r"region|local|rural|countryside|decentrali|autonomy|villages", "autonomy", 0.7),
    (r"central government|national standards|unify", "autonomy", -0.5),
]
PROMISE_RULES = [
    (r"tax cut|cut taxes|lower tax", dict(income_tax_low=-0.03, income_tax_high=-0.04)),
    (r"tax the rich|wealth tax|tax on (private|jets|billionaires|banks|corporations)|millionaire", dict(income_tax_high=0.06, corporate_tax=0.04)),
    (r"basic income", dict(unemployment_benefit=0.2, child_benefit=0.03)),
    (r"pension", dict(pension=0.08)),
    (r"minimum wage", dict(min_wage=0.08)),
    (r"police|crime|law and order", dict(spend_security=0.008)),
    (r"climate|green|renewable|public transport|electric", dict(spend_environment=0.01)),
    (r"school|education|universit", dict(spend_education=0.01)),
    (r"health|hospital|care", dict(spend_health=0.01)),
    (r"road|rail|infrastructure|broadband|transport", dict(spend_infrastructure=0.008)),
    (r"border|stop immigration|less immigration", dict(immigration_quota=-3.0)),
    (r"welcome refugees|more immigration", dict(immigration_quota=3.0)),
]


def keyword_plan(sim, ideas: str) -> dict:
    t = ideas.lower()
    pos = {i: 0.0 for i in ISSUES}
    hits = {i: 0 for i in ISSUES}
    for pat, issue, d in KEYWORDS:
        if re.search(pat, t):
            pos[issue] += d
            hits[issue] += 1
    pos = {i: float(np.clip(v, -1, 1)) for i, v in pos.items()}
    prios = [i for i in sorted(ISSUES, key=lambda i: -abs(pos[i])) if hits[i]][:3] or ["welfare"]
    promises = {}
    for pat, ch in PROMISE_RULES:
        if re.search(pat, t):
            for k, dv in ch.items():
                promises[k] = sim.policy[k] + dv
    first = re.split(r"[.;\n]", ideas.strip())[0][:70]
    return dict(positions=pos, priorities=prios, slogan=first.capitalize() + "!", pitch=ideas.strip()[:400],
                promises=clamp(promises) if promises else {})


async def compile_ideas(sim, client, ideas: str, party_name: str) -> tuple[dict, str]:
    if client is not None and client.available("gm"):
        res = await client.chat_json("gm", SYSTEM, prompt(sim, ideas, party_name), schema(), purpose="plant", max_tokens=600)
        if res is not None:
            res.setdefault("promises", {})
            return res, "llm"
        client.fallbacks += 1
    return keyword_plan(sim, ideas), "keywords"


def _unique_short(sim, short: str) -> str:
    short = re.sub(r"[^A-Za-z0-9]", "", short or "").upper()[:5] or "NEW"
    taken = {p.short for p in sim.politics.parties}
    base, n = short, 2
    while short in taken:
        short, n = f"{base[:4]}{n}", n + 1
    return short


def add_party(sim, name: str, short: str, color: str, platform: np.ndarray) -> int:
    pol = sim.politics
    party = Party(name=name, short=_unique_short(sim, short), color=color, platform=platform.copy())
    party.founded_month = sim.month
    pol.parties.append(party)
    pol.months_in_power = np.append(pol.months_in_power, 0)
    pol.polls = np.append(pol.polls, 0.0)
    camp = sim.campaign
    camp.momentum = np.append(camp.momentum, 0.12)   # launch buzz
    camp.focus_bonus = np.append(camp.focus_bonus, 0.0)
    return len(pol.parties) - 1


def plant(sim, spec: dict, plan: dict, source: str) -> dict:
    """spec: name, sex, age, charisma, competence, agenda, ideas, mode ('lead'|'new'), party, new_party{name,short,color}."""
    pol, pop, rng = sim.politics, sim.pop, sim.rng
    positions = np.array([float(np.clip((plan.get("positions") or {}).get(i, 0.0), -1, 1)) for i in ISSUES])
    sex = 1 if spec.get("sex") == "female" else 0 if spec.get("sex") == "male" else int(rng.integers(2))
    name = (spec.get("name") or "").strip()[:40] or random_name(rng, sex)
    agenda = spec.get("agenda") if spec.get("agenda") in AGENDAS else "honest"
    if spec.get("mode") == "new":
        if len(pol.parties) >= MAX_PARTIES:
            raise ValueError(f"at most {MAX_PARTIES} parties")
        np_ = spec.get("new_party") or {}
        pname = (np_.get("name") or f"{name.split()[-1]} List").strip()[:40]
        color = np_.get("color") if re.fullmatch(r"#[0-9a-fA-F]{6}", np_.get("color") or "") else "#c77dff"
        p = add_party(sim, pname, np_.get("short") or pname[:3], color, positions)
        party = pol.parties[p]
    else:
        p = int(spec.get("party", 0))
        if not 0 <= p < len(pol.parties):
            raise ValueError("unknown party")
        party = pol.parties[p]
        shift = np.clip(0.5 * (positions - party.platform), -0.4, 0.4)
        party.platform = np.clip(party.platform + shift, -1, 1)
        adults = pop.adults_idx()
        sup = adults[pop.party[adults] == p]
        far = sup[np.abs(pop.issues[sup] - party.platform).mean(axis=1) > 0.6]
        pop.loyalty[far] *= 0.7
    old = party.leader
    leader = Leader(name=name, party=p, age=float(np.clip(spec.get("age", 45), 25, 85)),
                    charisma=float(np.clip(spec.get("charisma", 0.6), 0, 1)),
                    competence=float(np.clip(spec.get("competence", 0.6), 0, 1)), agenda=agenda, since_month=sim.month)
    leader.sex = "female" if sex == 1 else "male"
    leader.planted = True
    leader.ideas = (spec.get("ideas") or "").strip()[:600]
    party.leader = leader
    promises = clamp({k: float(v) for k, v in (plan.get("promises") or {}).items() if k in LEVERS})
    sim.campaign.manifestos[p] = dict(party=p, short=party.short, slogan=plan.get("slogan", ""), pitch=plan.get("pitch", ""),
                                      priorities=[i for i in plan.get("priorities", []) if i in ISSUES][:3], promises=promises,
                                      month=sim.month, date=sim.date_str(), source="llm" if source == "llm" else "rules")
    if spec.get("mode") == "new":
        sim.add_event("campaign", f"🌱 {name} launches a new party, the {party.name} ({party.short}): “{plan.get('slogan', '')}”", level=3)
    else:
        sim.add_event("campaign", f"🌱 {name} takes over the {party.name} from {old.name}: “{plan.get('slogan', '')}”", level=3)
        sim.campaign.momentum[p] += 0.06
    sim.campaign.queue("speech", party=p, election=pol.next_election)
    return dict(party=p, short=party.short, leader=name, positions={i: round(float(v), 2) for i, v in zip(ISSUES, positions)},
                plan=plan, source=source)
