import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from sim.config import load_config  # noqa: E402
from sim.shocks import SHOCKS  # noqa: E402
from sim.world import Simulation  # noqa: E402


def make(pop=150, seed=3):
    return Simulation(load_config(), seed=seed, population=pop)


def finite(sim):
    for k, col in sim.history.cols.items():
        vals = [v for v in col if isinstance(v, float)]
        assert np.all(np.isfinite(vals)), k


def test_long_run_is_stable():
    sim = make()
    sim.tick(600)
    finite(sim)
    e = sim.econ
    assert 0 <= e.unemployment < 0.4
    assert -0.1 < e.inflation < 0.3
    assert sim.metrics["population"] > 60
    assert len(sim.politics.elections) >= 12
    assert sim.metrics["dispersion"] > 0.15, "opinions collapsed into consensus"


def test_deterministic_with_seed():
    a, b = make(seed=9), make(seed=9)
    a.tick(36)
    b.tick(36)
    assert a.history.cols["gdp"] == b.history.cols["gdp"]


@pytest.mark.parametrize("kind", list(SHOCKS))
def test_each_shock_runs(kind):
    sim = make(pop=120)
    sim.tick(6)
    s = sim.shocks.trigger(sim, kind, 2.0)
    sim.tick(SHOCKS[kind]["duration"] + 2)
    finite(sim)
    assert s not in sim.shocks.active


def test_policy_changes_numbers():
    base, taxed = make(seed=5), make(seed=5)
    taxed.politics.set_manual(taxed, {"income_tax_low": 0.35, "income_tax_high": 0.6})
    base.tick(12)
    taxed.tick(12)
    assert taxed.econ.fiscal["rev_income"] > base.econ.fiscal["rev_income"] * 1.3


def test_save_load_roundtrip(tmp_path):
    sim = make(pop=100)
    sim.tick(5)
    p = tmp_path / "s.sim.gz"
    sim.save(p)
    loaded = Simulation.load(p)
    loaded.tick(5)
    assert loaded.month == 10


def test_gui_api():
    from fastapi.testclient import TestClient
    from gui.server import create_app

    cfg = load_config()
    cfg["population"]["initial"] = 80
    with TestClient(create_app(cfg)) as client:
        assert client.get("/").status_code == 200
        assert client.get("/static/vendor/chart.umd.min.js").status_code == 200
        assert client.post("/api/control", json={"action": "step"}).json()["ok"]
        assert client.post("/api/shock", json={"kind": "market_crash", "intensity": 1}).json()["ok"]
        assert client.post("/api/policy", json={"vat": 0.25}).json()["ok"]
        assert client.get("/api/agent/1").json()["id"] == 1
        with client.websocket_connect("/ws") as ws:
            assert ws.receive_json()["type"] == "init"
        assert client.get("/api/export/history.csv").text.startswith("month,")


def test_authoritarian_leader_and_trends():
    sim = make(pop=200, seed=11)
    pm = sim.politics.pm
    sim.politics.parties[pm].leader.agenda = "authoritarian"
    sim.society.start_trend(sim, "new_platform", 2.0)
    sim.tick(120)
    finite(sim)
    assert 0 <= sim.regime.index <= 1
    assert any(("block" in e["text"]) or ("⚠️" in e["text"]) or ("🔎" in e["text"]) for e in sim.events) or sim.politics.pm != pm
    assert "happiness" in sim.history.cols and sim.history.cols["happiness"][-1] > 0


def test_non_democracy_represses_instead_of_falling():
    sim = make(pop=200, seed=4)
    for k in sim.regime.inst:
        sim.regime.inst[k] = 0.2
    assert not sim.regime.is_democratic()
    assert sim.regime.fear() > 0
    sim.tick(24)
    assert not any("Government falls" in e["text"] for e in sim.events)


def test_spotlight_follows_two_lives():
    sim = make(pop=200, seed=21)
    sim.tick(60)
    people = sim.spotlight.snapshot(sim)
    assert len(people) == 2 and people[0]["id"] != people[1]["id"]
    assert all(p["diary"] for p in people)
    other = int(sim.pop.adults_idx()[0])
    sim.spotlight.follow(sim, other, 0)
    assert sim.spotlight.ids[0] == other
    import json
    json.dumps(sim.summary())


def test_markets_and_innovation():
    sim = make(pop=300, seed=31)
    sim.markets.frequency = 3.0
    sim.tick(120)
    mk = sim.markets
    assert len(mk.products) > 19  # innovations happened
    for m in ("food", "transport", "phones"):
        shares = [p.share for p in mk.in_market(m)]
        assert abs(sum(shares) - 1) < 0.05 and max(shares) < 0.95
    p = mk.launch(sim, dict(market="transport", name="Volt Kart", kind="electric car", domestic=True, price=0.9, quality=1.1, eco=1.0))
    sim.tick(36)
    assert p.share > 0
    assert sim.agent_detail(int(sim.pop.adults_idx()[0]))["owns"]
    import json
    json.dumps(sim.summary())


def test_population_outgrows_initial_capacity():
    """Regression: arrays sized at start-up must follow the population when it grows past capacity."""
    from agents import demographics
    sim = make(pop=120, seed=40)
    cap = sim.pop.capacity
    sim.policy["immigration_quota"] = 15.0
    sim.politics.manual["immigration_quota"] = 15.0
    while sim.pop.n <= cap + 5:
        demographics._immigration(sim)
        sim.policy["immigration_quota"] = 15.0
        for _ in range(20):
            demographics._immigration(sim)
    assert sim.pop.capacity > cap
    sim.tick(3)
    import json
    json.dumps(sim.agents_payload())
    json.dumps(sim.summary())
    sim.agent_detail(sim.pop.n - 1)


def test_brief_pause_on_big_news_resumes_by_itself():
    import asyncio
    from sim.engine import SimRunner
    cfg = load_config()
    cfg["llm"]["enabled"] = False
    cfg["population"]["initial"] = 80
    r = SimRunner(cfg)
    assert r.pause_on_major is False  # default: never stops by itself
    r.pause_on_major, r.major_pause_s, r.interval = True, 0.3, 0.01

    async def go():
        task = asyncio.create_task(r.run_forever())
        r.play()
        r.sim.add_event("election", "Test election")  # a major event
        r._check_major(r.sim.event_seq - 1)
        assert not r.running and r.resume_at is not None
        month0 = r.sim.month
        await asyncio.sleep(0.8)
        assert r.sim.month > month0  # resumed and kept going without pressing Play
        r.pause()
        assert r.resume_at is None and not r.running
        task.cancel()
    asyncio.run(go())
