"""Prompts and schemas for political LLM jobs (manifesto, speech, debate, focus group, coalition, budget).

prepare() runs synchronously on the current state and returns request tuples; fetch() runs them
concurrently; politics.campaign.Campaign.apply() turns the answers into numbers (or falls back to rules).
"""
from __future__ import annotations

import asyncio

import numpy as np

from agents import personas as P
from llm import prompts
from politics.leaders import AGENDAS
from politics.policy import LEVERS, platform_to_policy
from sim.constants import ISSUES
from politics.campaign import TONES, party_priorities

GM_SYSTEM = ("You write political content for a simulation of a fictional European democracy. Stay true to each "
             "party's ideology and its voters' material interests; be concrete, vivid and brief. Answer with JSON only.")


def num(lo, hi):
    return {"type": "number", "minimum": lo, "maximum": hi}


def issues_obj(lo=-1.0, hi=1.0):
    return {"type": "object", "properties": {i: num(lo, hi) for i in ISSUES}}


def levers_obj():
    return {"type": "object", "properties": {k: num(v["lo"], v["hi"]) for k, v in LEVERS.items()}}


def platform_text(platform) -> str:
    return "; ".join(f"{i}: {prompts.stance(i, float(platform[k]))}" for k, i in enumerate(ISSUES))


def state_text(sim) -> str:
    e = sim.econ
    pol = sim.politics
    gov = " + ".join(pol.parties[c].short for c in pol.coalition) or "none"
    polls = ", ".join(f"{p.short} {p.poll * 100:.0f}%" for p in pol.parties)
    events = [s.label.lower() for s in sim.shocks.active][:3]
    if sim.society.protest:
        events.append(f"protests {sim.society.protest['label']}")
    adults = sim.pop.adults_idx()
    sal = sim.pop.salience[adults].mean(axis=0) if len(adults) else np.ones(len(ISSUES))
    top = ", ".join(ISSUES[i] for i in np.argsort(-sal)[:3])
    return (f"{sim.date_str()}, {sim.cfg['country_name']} ({sim.regime.label().lower()}). Government: {gov}; approval "
            f"{pol.approval * 100:.0f}%. Polls: {polls}. Growth {e.growth * 100:.1f}%, unemployment {e.unemployment * 100:.1f}%, "
            f"inflation {e.inflation * 100:.1f}%, debt {e.fiscal.get('debt_ratio', 0) * 100:.0f}% of GDP. "
            f"Voters care most about: {top}." + (f" Ongoing: {', '.join(events)}." if events else ""))


def leader_text(party, private: bool) -> str:
    ld = party.leader
    txt = f"Leader {ld.name} (charisma {ld.charisma * 100:.0f}/100, competence {ld.competence * 100:.0f}/100)."
    if getattr(ld, "ideas", ""):
        txt += f" The leader's own campaign ideas (build on these): {ld.ideas}"
    if private and ld.agenda != "honest":
        txt += f" PRIVATE, never stated openly: the leader {AGENDAS[ld.agenda]['desc'].lower()}"
    return txt


def supporters_text(sim, p: int) -> str:
    pop = sim.pop
    adults = pop.adults_idx()
    sup = adults[pop.party[adults] == p]
    if len(sup) == 0:
        return "Few loyal supporters."
    arch = np.bincount(pop.archetype[sup][pop.archetype[sup] >= 0], minlength=len(P.ARCHETYPES))
    top = [P.ARCHETYPES[i]["label"].lower() + "s" for i in np.argsort(-arch)[:3] if arch[i] > 0]
    reg = np.bincount(pop.region[sup], minlength=len(sim.regions))
    return (f"Core voters: {', '.join(top)}; strongest in {sim.regions[int(reg.argmax())]['name']}; "
            f"median age {np.median(pop.age[sup]):.0f}.")


# ------------------------------------------------------------------ job builders
def manifesto(sim, job):
    pol = sim.politics
    party = pol.parties[job["party"]]
    levers = ", ".join(f"{k} (now {sim.policy[k]:.3g}, {v['lo']}-{v['hi']})" for k, v in LEVERS.items())
    user = (f"{state_text(sim)}\n\nPARTY: {party.name} ({party.short}), polling {party.poll * 100:.0f}%, "
            f"{'in government' if job['party'] in pol.coalition else 'in opposition'}. {leader_text(party, True)}\n"
            f"Ideology: {platform_text(party.platform)}.\n{supporters_text(sim, job['party'])}\n\n"
            f"Write the party's election manifesto: a slogan (max 8 words), a pitch (max 60 words), its position on each issue "
            f"from -1 to 1 (stay close to the party's tradition), its 3 priority issues, and up to 3 concrete promises as "
            f"policy lever values. Levers: {levers}.")
    schema = {"type": "object", "required": ["slogan", "pitch", "positions", "priorities"], "properties": {
        "slogan": {"type": "string", "maxLength": 80}, "pitch": {"type": "string", "maxLength": 420},
        "positions": issues_obj(), "priorities": {"type": "array", "maxItems": 3, "items": {"type": "string", "enum": ISSUES}},
        "promises": levers_obj()}}
    return [("gm", GM_SYSTEM, user, schema, 600)]


def speech(sim, job):
    pol = sim.politics
    p = job["party"]
    party = pol.parties[p]
    man = sim.campaign.manifestos.get(p) or {}
    targets = ["everyone"] + [r["name"] for r in sim.regions] + [a["key"] for a in P.ARCHETYPES if a["key"] != "student"]
    rivals = [x.short for i, x in enumerate(pol.parties) if i != p]
    user = (f"{state_text(sim)}\n\nCAMPAIGN SPEECH by {party.name} ({party.short}). {leader_text(party, True)}\n"
            f"Ideology: {platform_text(party.platform)}.\n{supporters_text(sim, p)}\n"
            f"Manifesto slogan: {man.get('slogan', '-')}; priorities: {', '.join(man.get('priorities') or party_priorities(sim, p))}.\n\n"
            f"Choose one audience (region or voter group) and one issue, then write the newspaper headline about the speech "
            f"and a short excerpt in the leader's voice (max 60 words). Pick a tone; you may attack one rival ({', '.join(rivals)}) or none.")
    schema = {"type": "object", "required": ["headline", "excerpt", "target", "issue", "tone", "attack"], "properties": {
        "headline": {"type": "string", "maxLength": 120}, "excerpt": {"type": "string", "maxLength": 420},
        "target": {"type": "string", "enum": targets}, "issue": {"type": "string", "enum": ISSUES},
        "tone": {"type": "string", "enum": TONES}, "attack": {"type": "string", "enum": ["none"] + rivals}}}
    return [("gm", GM_SYSTEM, user, schema, 400)]


def debate(sim, job):
    pol = sim.politics
    shorts = [p.short for p in pol.parties]
    parts = []
    for i, p in enumerate(pol.parties):
        man = sim.campaign.manifestos.get(i) or {}
        parts.append(f"- {p.short} ({p.name}), polling {p.poll * 100:.0f}%, {'governing' if i in pol.coalition else 'opposition'}. "
                     f"{leader_text(p, False)} Slogan: {man.get('slogan', '-')}. Stands for: {platform_text(p.platform)}.")
    user = (f"{state_text(sim)}\n\nTELEVISED LEADERS' DEBATE before the election. Participants:\n" + "\n".join(parts) +
            "\n\nWrite a journalist's summary (max 70 words), each leader's most memorable line (max 30 words), and score how "
            "persuasive each was to undecided voters (0-10). Judge performance, not ideology.")
    schema = {"type": "object", "required": ["summary", "lines", "scores"], "properties": {
        "summary": {"type": "string", "maxLength": 480},
        "lines": {"type": "object", "properties": {s: {"type": "string", "maxLength": 220} for s in shorts}},
        "scores": {"type": "object", "properties": {s: num(0, 10) for s in shorts}}}}
    return [("gm", GM_SYSTEM, user, schema, 700)]


FOCUS_SYSTEM = ("You are an ordinary citizen in a focus group before an election. Decide like this real person would: by your "
                "own situation, interests, values and grievances, not by what sounds nice. You may abstain. Answer with JSON only.")


def focus(sim, job):
    pop, rng, pol = sim.pop, sim.rng, sim.politics
    voters = __import__("politics.elections", fromlist=["eligible_voters"]).eligible_voters(sim)
    pick = rng.choice(voters, size=min(job.get("size", 40), len(voters)), replace=False) if len(voters) else []
    job["voters"] = [int(i) for i in pick]
    shorts = [p.short for p in pol.parties]
    offers = []
    for i, p in enumerate(pol.parties):
        man = sim.campaign.manifestos.get(i) or {}
        offers.append(f"- {p.short} ({p.name}, leader {p.leader.name}{', currently governing' if i in pol.coalition else ''}"
                      f"{', leader exposed in a scandal' if p.leader.exposed else ''}): “{man.get('slogan', '')}” "
                      f"{man.get('pitch', '')} Stands for: {platform_text(p.platform)}.")
    deb = sim.campaign.debates[-1]["summary"] if sim.campaign.debates else ""
    common = (f"{state_text(sim)}\n\nTHE PARTIES:\n" + "\n".join(offers) + (f"\nLast TV debate: {deb}" if deb else ""))
    schema = {"type": "object", "required": ["vote", "reason", "certainty"], "properties": {
        "vote": {"type": "string", "enum": shorts + ["abstain"]}, "reason": {"type": "string", "maxLength": 160},
        "certainty": num(0, 1)}}
    out = []
    for i in job["voters"]:
        adults_sal = pop.salience[i]
        issue = ISSUES[int(np.argmax(adults_sal))]
        user = (f"{common}\n\nYOU ARE:\n{prompts.persona(sim, i, issue)}\n\nWhich party do you vote for, why (max 25 words, "
                f"first person), and how sure are you (0-1)?")
        out.append(("citizen", FOCUS_SYSTEM, user, schema, 120))
    return out


def agreement(sim, job):
    pol = sim.politics
    rule = platform_to_policy(pol.coalition_platform())
    parts = []
    for c in pol.coalition:
        p = pol.parties[c]
        man = sim.campaign.manifestos.get(c) or {}
        parts.append(f"- {p.short} ({p.seats} seats): {platform_text(p.platform)}. Promised: {man.get('promises', {})}. {leader_text(p, True)}")
    levers = ", ".join(f"{k}: now {sim.policy[k]:.3g}, platforms imply {rule[k]:.3g} (range {v['lo']}-{v['hi']})" for k, v in LEVERS.items())
    user = (f"{state_text(sim)}\n\nCOALITION NEGOTIATION between:\n" + "\n".join(parts) +
            f"\n\nPolicy levers: {levers}.\nWrite the coalition agreement: headline (max 15 words), summary (max 70 words), and the "
            f"lever values they agree on (only levers they want to change). Bigger parties get more of their way.")
    schema = {"type": "object", "required": ["headline", "summary", "policy"], "properties": {
        "headline": {"type": "string", "maxLength": 120}, "summary": {"type": "string", "maxLength": 480}, "policy": levers_obj()}}
    return [("gm", GM_SYSTEM, user, schema, 700)]


def budget(sim, job):
    pol = sim.politics
    rule = platform_to_policy(pol.coalition_platform())
    gov = "; ".join(f"{pol.parties[c].short} ({pol.parties[c].seats} seats): {platform_text(pol.parties[c].platform)}. "
                    f"{leader_text(pol.parties[c], True)}" for c in pol.coalition)
    e = sim.econ
    levers = ", ".join(f"{k}: target {pol.target_policy[k]:.3g} (range {v['lo']}-{v['hi']})" for k, v in LEVERS.items())
    user = (f"{state_text(sim)} Budget balance {e.fiscal.get('balance_ratio', 0) * 100:.1f}% of GDP, crime index {e.crime:.2f}.\n\n"
            f"ANNUAL BUDGET {job.get('year')} of the government: {gov}\nCurrent policy targets: {levers}.\n\n"
            f"Write the finance minister's budget: headline (max 15 words), justification (max 60 words) and up to 5 lever changes "
            f"that fit the coalition's ideology AND respond to the current situation.")
    schema = {"type": "object", "required": ["headline", "justification", "changes"], "properties": {
        "headline": {"type": "string", "maxLength": 120}, "justification": {"type": "string", "maxLength": 420},
        "changes": levers_obj()}}
    return [("gm", GM_SYSTEM, user, schema, 500)]


GM_EVENT_SYSTEM = ("You are the Game Master of a living society simulation. Invent what happens next: ONE plausible, specific "
                   "event that follows from the current situation (consequences, surprises, news from abroad, scandals, "
                   "innovations, disasters at realistic frequency, sometimes good news). Avoid repeating recent events. "
                   "Answer with JSON only.")


def gm_event(sim, job):
    recent = [e["text"] for e in sim.events if e.get("level", 1) >= 2][-10:]
    past = [e["description"] for e in sim.gamemaster.events][-5:]
    regions = ", ".join(f"{r['name']} ({'urban' if r['urban'] > 0.6 else 'rural' if r['urban'] < 0.4 else 'mixed'})" for r in sim.regions)
    user = (f"{state_text(sim)}\nRegions: {regions}. Sectors: {', '.join(sim.sector_names)}.\nRecent news:\n- "
            + "\n- ".join(recent) + (f"\nYour previous events: {'; '.join(past)}" if past else "") +
            "\n\nDescribe the next event in 1-2 concrete sentences (who/where/what), why it happens now, and its severity.")
    schema = {"type": "object", "required": ["description", "why", "severity"], "properties": {
        "description": {"type": "string", "maxLength": 300}, "why": {"type": "string", "maxLength": 200},
        "severity": {"type": "string", "enum": ["minor", "moderate", "major"]}}}
    return [("gm", GM_EVENT_SYSTEM, user, schema, 300)]


def review(sim, job):
    from sim.gamemaster import year_digest
    events = [e["text"] for e in sim.events if e["month"] > sim.month - 13 and e.get("level", 1) >= 2][-25:]
    user = (f"{state_text(sim)}\nFacts for {job['year']}: {year_digest(sim)}\nKey events:\n- " + "\n- ".join(events) +
            f"\n\nWrite a newspaper's year-in-review for {job['year']} in 2-3 vivid sentences (max 70 words). Mention only the facts given.")
    schema = {"type": "object", "required": ["review"], "properties": {"review": {"type": "string", "maxLength": 480}}}
    return [("gm", GM_SYSTEM, user, schema, 250)]


def frame(sim, job):
    ev = job["event"]
    outs = [o for o in sim.media.outlets if o["open"]]
    gov = " + ".join(sim.politics.parties[c].short for c in sim.politics.coalition)
    lines = "\n".join(f"- {o['key']}: {o['name']}, {o['lean']}{' (now controlled by the government)' if o.get('captured') else ''}; "
                      f"style: {o['style']}; leans: {platform_text(o['slant'])}" for o in outs)
    user = (f"{state_text(sim)}\n\nNEWS EVENT ({ev['date']}): {ev['text']}\n\nOUTLETS:\n{lines}\n\n"
            f"For each outlet write its front-page headline about this event (max 14 words) in its own style and slant, the "
            f"issue it frames the story around, and its angle toward the {gov} government.")
    frame_schema = {"type": "object", "required": ["headline", "angle", "issue"], "properties": {
        "headline": {"type": "string", "maxLength": 140},
        "angle": {"type": "string", "enum": ["blame_government", "praise_government", "neutral", "alarm", "reassure"]},
        "issue": {"type": "string", "enum": ISSUES}}}
    schema = {"type": "object", "required": ["frames"], "properties": {
        "frames": {"type": "object", "properties": {o["key"]: frame_schema for o in outs}}}}
    return [("gm", GM_SYSTEM, user, schema, 600)]


def diary(sim, job):
    from sim.spotlight import DIARY_SCHEMA, DIARY_SYSTEM, diary_prompt
    return [("citizen", DIARY_SYSTEM, diary_prompt(sim, job["agent"]), DIARY_SCHEMA, 220)]


def innovation(sim, job):
    from sim.markets import MARKETS
    sp = job["spec"]
    m = MARKETS[sp["market"]]
    user = (f"{sim.date_str()}, {sim.cfg['country_name']}. A new product enters the {m['label'].lower()} market: a {sp.get('kind', 'product')}, "
            f"{'made by a domestic company' if sp['domestic'] else 'imported by a foreign company'}, "
            f"{'premium-priced' if sp['price'] > 1.5 else 'mid-priced'}, quality {sp['quality']:.2f} (higher than today's best), "
            f"green score {sp['eco']:.1f}/1.\nInvent a fictional, catchy product name (max 4 words, no real brands), the maker's name and a one-line tagline.")
    schema = {"type": "object", "required": ["name", "maker", "tagline"], "properties": {
        "name": {"type": "string", "maxLength": 40}, "maker": {"type": "string", "maxLength": 40},
        "tagline": {"type": "string", "maxLength": 140}}}
    return [("gm", GM_SYSTEM, user, schema, 150)]


def movement(sim, job):
    m = sim.movements.items[job["movement"]]
    i = m.founder
    what = "a new religion" if m.cat == "religion" else "a radical political movement"
    user = (f"{state_text(sim)}\n\nTHE FOUNDER:\n{prompts.persona(sim, i, ISSUES[int(np.argmax(np.abs(m.doctrine)))])}\n\n"
            f"This person is founding {what} ({m.spec['label'].lower()})"
            + (f" in the region of {sim.regions[m.region]['name']}" if m.region >= 0 else "") + ". "
            f"Its stance: {platform_text(m.doctrine)}."
            + (f"\nThe founder's own words about what they believe: {m.beliefs}" if m.beliefs else "") +
            "\n\nInvent a fictional name (max 5 words, not a real organisation), three short core tenets, the founder's "
            "creed as one vivid sentence in their own voice, and the positions (-1..1) the group takes on each issue.")
    schema = {"type": "object", "required": ["name", "tenets", "creed"], "properties": {
        "name": {"type": "string", "maxLength": 40},
        "tenets": {"type": "array", "items": {"type": "string", "maxLength": 100}, "minItems": 3, "maxItems": 3},
        "creed": {"type": "string", "maxLength": 220}, "positions": issues_obj()}}
    return [("gm", GM_SYSTEM, user, schema, 350)]


BUILDERS = dict(movement=movement, innovation=innovation, diary=diary, frame=frame, manifesto=manifesto, speech=speech, debate=debate, focus=focus, agreement=agreement, budget=budget,
                gm_event=gm_event, review=review)


def prepare(sim, job) -> list:
    return BUILDERS[job["kind"]](sim, job)


async def fetch(client, requests: list) -> list:
    async def one(req):
        role, system, user, schema, max_tokens = req
        if client is None or not client.available(role):
            return None
        res = await client.chat_json(role, system, user, schema, purpose="politics", max_tokens=max_tokens)
        if res is None:
            client.fallbacks += 1
            return None
        res["_llm"] = True
        return res
    return list(await asyncio.gather(*(one(r) for r in requests)))
