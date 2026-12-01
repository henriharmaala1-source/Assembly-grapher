import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from sim.config import load_config  # noqa: E402
from sim.world import Simulation  # noqa: E402


def make(pop=300, seed=7):
    return Simulation(load_config(), seed=seed, population=pop)


def test_established_faiths_and_inheritance():
    sim = make()
    pop, mv = sim.pop, sim.movements
    alive = pop.alive_idx()
    assert 0.3 < (pop.faith[alive] >= 0).mean() < 0.9
    sim.tick(24)
    kids = alive[(pop.alive[alive] == 1) & (pop.status[alive] == 0)]
    moms = pop.mother[kids]
    ok = moms >= 0
    assert (pop.faith[kids[ok]] == pop.faith[moms[ok]]).mean() > 0.6
    assert mv.metrics(sim)["secular"] < 0.8


def test_found_spread_and_suffering_cohort():
    sim = make()
    sim.tick(12)
    mv = sim.movements
    out = mv.inject_suffering(sim, dict(count=40, kind="everything", where="poorest"))
    assert out["n"] == 40
    assert (sim.pop.suffering[sim.pop.alive_idx()] > 0).sum() >= 40
    rel = mv.found(sim, "religion", kind="apocalyptic", beliefs="the end is near, the sea is holy", planted=True)
    pol = mv.found(sim, "political", kind="revolutionary", beliefs="tax the rich", intensity=0.9, planted=True)
    mv.process_sync(sim)
    assert rel.founder >= 0 and sim.pop.faith[rel.founder] == rel.id
    assert sim.pop.movement[pol.founder] == pol.id
    sim.tick(60)
    rep = mv.report(sim)
    assert any(m["id"] == pol.id for m in rep["items"])
    c = rep["cohorts"][0]
    assert c["n"] == 40 and c["alive"] + c["died"] + c["emigrated"] == 40
    news = [e for e in sim.events if e["kind"] == "movement"]
    assert news


def test_newcomer_suffering_and_api():
    from fastapi.testclient import TestClient
    from gui.server import create_app

    cfg = load_config()
    cfg["population"]["initial"] = 80
    with TestClient(create_app(cfg)) as client:
        r = client.post("/api/suffering", json={"count": 5, "kind": "eviction", "newcomers": True, "where": "region:1"})
        assert r.json()["ok"] and r.json()["n"] == 5
        assert client.post("/api/suffering", json={"kind": "nope"}).status_code == 400
        r = client.post("/api/movement", json={"cat": "political", "kind": "eco_radical", "beliefs": "stop the mines"})
        assert r.json()["ok"]
        assert client.post("/api/movement", json={"cat": "religion", "kind": "church"}).status_code == 400
        assert client.post("/api/movement", json={"enabled": False}).json()["ok"]
        a = client.get("/api/agent/1").json()
        assert "faith" in a and "movement" in a
