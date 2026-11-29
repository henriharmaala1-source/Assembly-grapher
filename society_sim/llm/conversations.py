"""LLM conversations between linked agents, with rule-based fallback.

One call writes both sides of a short exchange plus each person's reaction label. The label, not the
model, decides the numbers: reactions are mapped onto bounded-confidence updates (a "persuaded" agent
only moves far if the other view was within their confidence radius; "hardened" pushes them away), so
language and numbers stay linked without letting an agreeable model collapse everyone into consensus.
"""
from __future__ import annotations

import asyncio
from collections import deque

import numpy as np

from llm import prompts
from sim.spotlight import portrait
from sim.constants import ISSUES, O, A, UNEMPLOYED

REACTIONS = ["hardened", "unmoved", "slightly_persuaded", "persuaded"]
TONES = ["friendly", "civil", "heated", "hostile"]
STEP = {"persuaded": 0.25, "slightly_persuaded": 0.1, "unmoved": 0.0, "hardened": -0.05}

SCHEMA = {
    "type": "object",
    "required": ["a_says", "b_says", "a_reaction", "b_reaction", "tone", "a_memory", "b_memory"],
    "properties": {
        "a_says": {"type": "string", "maxLength": 240},
        "b_says": {"type": "string", "maxLength": 240},
        "a_reaction": {"type": "string", "enum": REACTIONS},
        "b_reaction": {"type": "string", "enum": REACTIONS},
        "tone": {"type": "string", "enum": TONES},
        "a_memory": {"type": "string", "maxLength": 120},
        "b_memory": {"type": "string", "maxLength": 120},
    },
}

SYSTEM = (
    "You write short, realistic exchanges between two citizens of a fictional European country. "
    "Each person speaks in their own voice and argues from THEIR OWN situation, numbers and interests. "
    "People rarely change their minds: usually both stay 'unmoved'; when views are far apart they often "
    "become 'hardened'. Use 'persuaded' only if the other's argument clearly serves the listener's own "
    "interests. Each line is one or two sentences, max 35 words. Memories are first-person, max 15 words. "
    "Answer with JSON only."
)


def select_pairs(sim, n: int) -> list[tuple[int, int, int]]:
    """Pick socially meaningful conversations: salient disagreements and people hit by events."""
    pop, rng = sim.pop, sim.rng
    if n <= 0:
        return []
    edges = sim.net.edge_array()
    if len(edges) == 0:
        return []
    ok = (pop.age[edges[:, 0]] >= 18) & (pop.age[edges[:, 1]] >= 18)
    edges = edges[ok]
    if len(edges) == 0:
        return []
    edges = edges[rng.choice(len(edges), size=min(len(edges), 40 * n), replace=False)]
    a, b = edges[:, 0], edges[:, 1]
    d = np.abs(pop.issues[a] - pop.issues[b])
    weight = (pop.salience[a] + pop.salience[b]) * np.where(d > 0.1, np.minimum(d, 1.4), 0.05)
    k = (weight + rng.gumbel(0, 0.15, weight.shape)).argmax(axis=1)
    def event(x):
        return (((pop.status[x] == UNEMPLOYED) & (pop.unemp_months[x] <= 3)) | (pop.protesting[x] >= 0)
                | (pop.grievance[x] > 0.5)).astype(float)
    score = weight[np.arange(len(k)), k] + 0.6 * event(a) + 0.6 * event(b) + rng.gumbel(0, 0.3, len(k))
    chosen, used = [], set()
    for idx in np.argsort(-score):
        x, y = int(a[idx]), int(b[idx])
        if x in used or y in used:
            continue
        used.update((x, y))
        chosen.append((x, y, int(k[idx])))
        if len(chosen) >= n:
            break
    return chosen


def build_user_prompt(sim, a: int, b: int, k: int) -> str:
    issue = ISSUES[k]
    return (f"{prompts.context(sim, issue)}\n\n"
            f"PERSON A:\n{prompts.persona(sim, a, issue)}\n\n"
            f"PERSON B:\n{prompts.persona(sim, b, issue)}\n\n"
            f"They meet and talk about {issue}. A speaks first, B answers. Then rate how each was moved "
            f"by the other ({', '.join(REACTIONS)}), the tone, and what each will remember.")


def fallback(sim, a: int, b: int, k: int) -> dict:
    pop, rng, oc = sim.pop, sim.rng, sim.cfg["opinion"]
    issue = ISSUES[k]
    d = abs(pop.issues[a, k] - pop.issues[b, k])

    def line(i):
        return f"{prompts.stake(sim, i, issue)} So I'm {prompts.stance(issue, pop.issues[i, k])}."

    def react(i):
        eps = oc["base_epsilon"] * (0.5 + pop.big5[i, O])
        if d < eps:
            return "slightly_persuaded" if rng.random() < 0.5 + 0.4 * pop.big5[i, A] else "unmoved"
        if d > oc["backfire_threshold"] and rng.random() < 0.35:
            return "hardened"
        return "unmoved"

    other = lambda i: pop.names[i].split()[0]
    agree = "mostly agreed" if d < 0.4 else "disagreed"
    return dict(a_says=line(a), b_says=line(b), a_reaction=react(a), b_reaction=react(b),
                tone="heated" if d > 1.0 else "civil" if d > 0.3 else "friendly",
                a_memory=f"Talked {issue} with {other(b)}; we {agree}.",
                b_memory=f"Talked {issue} with {other(a)}; we {agree}.")


def remember(sim, i: int, text: str) -> None:
    pop = sim.pop
    lines = [s for s in pop.memory[i].split(" | ") if s]
    lines.append(f"{sim.date_str()}: {text.strip()}")
    pop.memory[i] = " | ".join(lines[-4:])


def apply(sim, a: int, b: int, k: int, r: dict, source: str) -> dict:
    pop, rng, oc = sim.pop, sim.rng, sim.cfg["opinion"]
    before = (float(pop.issues[a, k]), float(pop.issues[b, k]))
    shifts = []
    for me, other, reaction in ((a, b, r["a_reaction"]), (b, a, r["b_reaction"])):
        d = pop.issues[other, k] - pop.issues[me, k]
        eps = oc["base_epsilon"] * (0.5 + pop.big5[me, O])
        step = STEP[reaction]
        if step > 0 and abs(d) > 1.5 * eps:
            step *= 0.3  # bounded confidence: distant views barely move people even when "persuaded"
        pop.issues[me, k] = float(np.clip(pop.issues[me, k] + step * d, -1, 1))
        shifts.append(float(pop.issues[me, k]) - (before[0] if me == a else before[1]))
    if r["tone"] in ("heated", "hostile"):
        pop.salience_base[[a, b], k] *= 1.03
        family = {int(pop.partner[a]), int(pop.mother[a]), int(pop.father[a])}
        if r["tone"] == "hostile" and b not in family and rng.random() < 0.2:
            if sim.net.G.has_edge(a, b):
                sim.net.G.remove_edge(a, b)
                sim.net.version += 1
    remember(sim, a, r["a_memory"])
    remember(sim, b, r["b_memory"])
    pop.conversations[[a, b]] += 1
    rec = dict(month=sim.month, date=sim.date_str(), a=a, b=b, a_name=pop.names[a], b_name=pop.names[b],
               issue=ISSUES[k], a_says=r["a_says"], b_says=r["b_says"], a_reaction=r["a_reaction"],
               b_reaction=r["b_reaction"], tone=r["tone"], source=source,
               a_shift=round(shifts[0], 3), b_shift=round(shifts[1], 3),
               a_portrait=portrait(sim, a, "street" if r["tone"] == "hostile" else None), b_portrait=portrait(sim, b))
    sim.talk_seq = getattr(sim, "talk_seq", 0) + 1
    rec["seq"] = sim.talk_seq
    sim.talk_log.append(rec)
    return rec


def prepare(sim, n: int) -> tuple[list, list]:
    """Synchronous part: choose pairs and build prompts from the current state."""
    if not hasattr(sim, "talk_log"):
        sim.talk_log = deque(maxlen=300)
    pairs = select_pairs(sim, n)
    return pairs, [build_user_prompt(sim, a, b, k) for a, b, k in pairs]


async def fetch(client, user_prompts: list[str]) -> list:
    if client is None or not client.available("citizen") or not user_prompts:
        return [None] * len(user_prompts)
    tasks = [client.chat_json("citizen", SYSTEM, u, SCHEMA, purpose="conversation") for u in user_prompts]
    return await asyncio.gather(*tasks, return_exceptions=True)


def commit(sim, client, pairs: list, results: list) -> list[dict]:
    """Apply results (fallback for any failure). Safe to call months later: dead agents are skipped."""
    out = []
    for (a, b, k), res in zip(pairs, results):
        if not (sim.pop.alive[a] and sim.pop.alive[b]):
            continue
        if isinstance(res, dict):
            out.append(apply(sim, a, b, k, res, "llm"))
        else:
            if client is not None and client.enabled:
                client.fallbacks += 1
            out.append(apply(sim, a, b, k, fallback(sim, a, b, k), "rules"))
    return out


async def run(sim, client, n: int) -> list[dict]:
    """Blocking convenience: prepare, query concurrently, commit."""
    pairs, user_prompts = prepare(sim, n)
    if not pairs:
        return []
    results = await fetch(client, user_prompts)
    return commit(sim, client, pairs, results)
