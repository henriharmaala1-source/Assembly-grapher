import asyncio
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import mock_llm  # noqa: E402
from llm import political  # noqa: E402
from llm.client import LLMClient  # noqa: E402
from politics.policy import LEVERS, platform_to_policy  # noqa: E402
from sim.config import load_config  # noqa: E402
from sim.world import Simulation  # noqa: E402


def setup(seed=5, pop=200):
    cfg = load_config()
    cfg["llm"]["enabled"] = True
    sim = Simulation(cfg, seed=seed, population=pop)
    client = LLMClient(cfg, None, transport=mock_llm.transport(seed))
    return sim, client


def run_jobs(sim, client):
    async def go():
        for job in sim.campaign.take_jobs():
            reqs = political.prepare(sim, job)
            results = await political.fetch(client, reqs)
            sim.campaign.apply(sim, job, results)
    asyncio.run(go())


def advance_with_llm(sim, client, months):
    sim.async_jobs = True
    for _ in range(months):
        sim.step_month()
        run_jobs(sim, client)


def test_full_campaign_cycle_with_llm():
    sim, client = setup()
    advance_with_llm(sim, client, 50)  # through the first election
    c = sim.campaign
    assert len(c.manifestos) == len(sim.politics.parties)
    assert all(m["source"] == "llm" for m in c.manifestos.values())
    assert any(s["source"] == "llm" for s in c.speeches)
    assert c.debates and c.debates[-1]["source"] == "llm"
    assert c.focus_groups and len(c.focus_groups[-1]["votes"]) > 0
    assert c.agreements and c.agreements[-1]["source"] == "llm"
    assert len(sim.politics.elections) >= 2
    assert np.all(np.abs(c.focus_bonus) <= 0.25)


def test_platform_shift_is_bounded():
    sim, client = setup(seed=8)
    before = {i: p.platform.copy() for i, p in enumerate(sim.politics.parties)}
    for p in range(len(sim.politics.parties)):
        sim.campaign.queue("manifesto", party=p, election=48)
    run_jobs(sim, client)
    for i, p in enumerate(sim.politics.parties):
        assert np.all(np.abs(p.platform - before[i]) <= 0.15 + 1e-9)


def test_agreement_and_budget_stay_near_platform():
    sim, client = setup(seed=9)
    rule = platform_to_policy(sim.politics.coalition_platform())
    sim.campaign.queue("agreement", coalition=list(sim.politics.coalition), month=0)
    run_jobs(sim, client)
    for k, v in sim.campaign.agreements[-1]["policy"].items():
        rng = LEVERS[k]["hi"] - LEVERS[k]["lo"]
        assert abs(v - rule[k]) <= 0.2 * rng + 1e-9
    sim.campaign.queue("budget", year=2026)
    run_jobs(sim, client)
    b = sim.campaign.budgets[-1]
    assert b["yes"] + b["no"] == sum(p.seats for p in sim.politics.parties)


def test_rule_fallback_campaign_without_llm():
    sim = Simulation(load_config(), seed=4, population=150)
    sim.tick(50)
    c = sim.campaign
    assert c.manifestos and all(m["source"] == "rules" for m in c.manifestos.values())
    assert c.speeches and c.debates and c.agreements
    assert not c.focus_groups  # focus groups need the LLM


def test_unreachable_llm_falls_back():
    cfg = load_config()
    cfg["llm"]["enabled"] = True
    sim = Simulation(cfg, seed=6, population=150)
    import httpx
    def down(request):
        raise httpx.ConnectError("refused")
    client = LLMClient(cfg, None, transport=httpx.MockTransport(down))
    sim.campaign.queue("debate", election=48)
    run_jobs(sim, client)
    assert sim.campaign.debates[-1]["source"] == "rules"


def test_gm_media_thoughts_with_mock_llm():
    from llm import thoughts
    sim, client = setup(seed=12, pop=200)
    sim.async_jobs = True
    for _ in range(30):
        sim.step_month()
        for src in (sim.campaign, sim.gamemaster, sim.media):
            for job in src.take_jobs():
                reqs = political.prepare(sim, job)
                results = asyncio.run(political.fetch(client, reqs))
                if job["kind"] == "gm_event" and results and results[0]:
                    from llm import director
                    plan, how = asyncio.run(director.compile_text(sim, client, results[0]["description"]))
                    results[0]["plan"], results[0]["plan_source"] = plan, how
                src.apply(sim, job, results)
        picks, ups = thoughts.prepare(sim, 3)
        thoughts.commit(sim, picks, asyncio.run(thoughts.fetch(client, ups)))
    assert sim.media.front and all("headline" in s for s in sim.media.front)
    assert len(sim.thoughts) > 0 and any(t["source"] == "llm" for t in sim.thoughts)
    assert sim.gamemaster.reviews  # a January passed
    summ = sim.summary()
    import json
    json.dumps(summ, default=float)  # snapshot must be serialisable for the GUI


def test_gm_events_never_change_policy():
    sim = Simulation(load_config(), seed=3, population=150)
    sim.gamemaster.months_between = 2
    before = dict(sim.policy)
    sim.politics.manual = {}
    sim.tick(36)
    assert sim.gamemaster.events
    assert not any("Manual policy change" in e["text"] for e in sim.events)


def test_plant_new_party_and_lead_existing():
    from politics import planting
    sim = Simulation(load_config(), seed=13, population=300)
    sim.tick(3)
    ideas = "Free public transport paid by a tax on private jets. More police. Protect the countryside."
    plan = planting.keyword_plan(sim, ideas)
    assert plan["positions"]["security"] > 0 and plan["positions"]["environment"] > 0
    n = len(sim.politics.parties)
    out = planting.plant(sim, dict(name="Mira Holm", sex="female", age=39, charisma=0.9, competence=0.7, ideas=ideas,
                                   mode="new", new_party=dict(name="Movement", short="MOV", color="#ff8c00")), plan, "keywords")
    assert len(sim.politics.parties) == n + 1 and sim.politics.parties[-1].leader.planted
    sim.tick(60)  # through an election with 5 parties
    assert len(sim.campaign.momentum) == n + 1 and len(sim.politics.elections) >= 2
    assert sim.campaign.manifestos[out["party"]]["slogan"] == plan["slogan"]
    planting.plant(sim, dict(ideas="Tax cuts for families and tougher borders", mode="lead", party=0, agenda="authoritarian"),
                   planting.keyword_plan(sim, "Tax cuts for families and tougher borders"), "keywords")
    assert sim.politics.parties[0].leader.agenda == "authoritarian" and sim.politics.parties[0].leader.planted
    import json
    json.dumps(sim.summary())
    sim.tick(12)


def test_plant_with_mock_llm():
    from politics import planting
    sim, client = setup(seed=14)
    plan, source = asyncio.run(planting.compile_ideas(sim, client, "Universal basic income and a four-day week", "New Left"))
    assert source == "llm" and set(plan["positions"]) <= set(__import__("sim.constants", fromlist=["ISSUES"]).ISSUES)
    planting.plant(sim, dict(ideas="Universal basic income and a four-day week", mode="new", new_party=dict(name="New Left")), plan, source)
    advance_with_llm(sim, client, 6)
