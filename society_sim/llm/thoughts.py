"""Agents' private thoughts: what ordinary people are thinking right now.

Each tick a few agents (biased toward people affected by events) voice a first-person thought with a
mood and their main concern. Moods feed back into numbers (anger raises grievance, hope raises trust),
so the "voices" stay linked to the simulation. Without an LLM, thoughts come from templates built from
the agent's own numbers.
"""
from __future__ import annotations

import asyncio
import re
from collections import deque

import numpy as np

from llm import prompts
from sim.constants import ISSUES, UNEMPLOYED
from agents import personas as P
from sim.spotlight import portrait

MOODS = ["hopeful", "content", "indifferent", "worried", "fearful", "angry"]
MOOD_SCORE = {"hopeful": 1.0, "content": 0.5, "indifferent": 0.0, "worried": -0.5, "fearful": -0.8, "angry": -1.0}
SCHEMA = {"type": "object", "required": ["thought", "mood", "concern"], "properties": {
    "thought": {"type": "string", "maxLength": 220},
    "mood": {"type": "string", "enum": MOODS},
    "concern": {"type": "string", "enum": ISSUES + ["personal"]}}}
SYSTEM = ("You voice the private thoughts of one ordinary citizen of a fictional European country. Write in first person, "
          "one or two sentences (max 35 words), specific to THEIR life, money, family and the news, in their own voice. "
          "Not everyone is political; some think about bills, kids or health. Answer with JSON only.")


def ensure(sim) -> None:
    if not hasattr(sim, "thoughts"):
        sim.thoughts = deque(maxlen=300)
        sim.last_thought = {}
        sim.thought_seq = 0


def select(sim, n: int) -> list[int]:
    pop, rng = sim.pop, sim.rng
    adults = pop.adults_idx()
    if len(adults) == 0 or n <= 0:
        return []
    w = (0.3 + pop.grievance[adults] + 0.8 * (pop.status[adults] == UNEMPLOYED) + 0.6 * (pop.protesting[adults] >= 0))
    k = min(n, len(adults))
    return [int(i) for i in rng.choice(adults, size=k, replace=False, p=w / w.sum())]


def build_prompt(sim, i: int) -> str:
    issue = ISSUES[int(np.argmax(sim.pop.salience[i]))]
    news = [e["text"] for e in sim.events if e.get("level", 1) >= 2][-3:]
    return (f"{prompts.context(sim, issue)}\nLatest news: " + " | ".join(news) +
            f"\n\nTHE CITIZEN:\n{prompts.persona(sim, i, issue)}\n\nWhat is on their mind right now?")


def first_person(text: str) -> str:
    for pat, rep in ((r"\bYOU\b", "me"), (r"\bYou are\b", "I am"), (r"\byou are\b", "I am"), (r"\bYou\b", "I"),
                     (r"\byou\b", "I"), (r"\bYour\b", "My"), (r"\byour\b", "my")):
        text = re.sub(pat, rep, text)
    return text


def fallback(sim, i: int) -> dict:
    pop = sim.pop
    issue = ISSUES[int(np.argmax(pop.salience[i]))]
    g = prompts.grievances(sim, i)
    sat = pop.satisfaction[i]
    mood = ("angry" if pop.grievance[i] > 0.6 else "worried" if g or sat < 0.4 else
            "hopeful" if sat > 0.65 else "content" if sat > 0.5 else "indifferent")
    if g:
        text = f"I'm {g[0]}. {prompts.stake(sim, i, issue)}"
    else:
        text = f"{prompts.stake(sim, i, issue)} I'm {prompts.stance(issue, pop.issues[i, ISSUES.index(issue)])}."
    return dict(thought=first_person(text)[:220], mood=mood, concern="personal" if g and "income" in g[0] else issue)


def commit(sim, picks: list[int], results: list) -> list[dict]:
    ensure(sim)
    pop = sim.pop
    out = []
    for i, r in zip(picks, results):
        if not pop.alive[i]:
            continue
        src = "llm"
        if not isinstance(r, dict):
            r, src = fallback(sim, i), "rules"
        mood = r["mood"]
        if mood in ("angry", "fearful"):
            pop.grievance[i] = min(1.0, pop.grievance[i] + 0.05)
        elif mood == "hopeful":
            pop.trust[i] = min(1.0, pop.trust[i] + 0.01)
        if r["concern"] in ISSUES:
            pop.salience_base[i, ISSUES.index(r["concern"])] *= 1.02
        arch = P.ARCHETYPES[pop.archetype[i]]["label"] if pop.archetype[i] >= 0 else "young adult"
        sim.thought_seq += 1
        rec = dict(seq=sim.thought_seq, month=sim.month, date=sim.date_str(), agent=int(i), name=pop.names[i],
                   age=int(pop.age[i]), archetype=arch, region=sim.regions[pop.region[i]]["name"],
                   party=sim.politics.parties[pop.party[i]].short if pop.party[i] >= 0 else None,
                   thought=r["thought"], mood=mood, concern=r["concern"], source=src,
                   portrait=portrait(sim, i))
        sim.thoughts.append(rec)
        sim.last_thought[int(i)] = rec
        out.append(rec)
    return out


def prepare(sim, n: int) -> tuple[list, list]:
    ensure(sim)
    picks = select(sim, n)
    return picks, [build_prompt(sim, i) for i in picks]


async def fetch(client, user_prompts: list[str]) -> list:
    if client is None or not client.available("citizen") or not user_prompts:
        return [None] * len(user_prompts)
    return await asyncio.gather(*(client.chat_json("citizen", SYSTEM, u, SCHEMA, purpose="thought", max_tokens=120)
                                  for u in user_prompts), return_exceptions=True)


def mood_summary(sim, last: int = 60) -> dict:
    ensure(sim)
    recent = list(sim.thoughts)[-last:]
    if not recent:
        return {}
    counts = {m: 0 for m in MOODS}
    for t in recent:
        counts[t["mood"]] += 1
    concerns: dict = {}
    for t in recent:
        concerns[t["concern"]] = concerns.get(t["concern"], 0) + 1
    return dict(moods={m: c / len(recent) for m, c in counts.items()},
                index=float(np.mean([MOOD_SCORE[t["mood"]] for t in recent])),
                concerns={k: v / len(recent) for k, v in sorted(concerns.items(), key=lambda kv: -kv[1])})
