import gzip
import pickle
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from sim.config import load_config  # noqa: E402
from sim.world import Simulation  # noqa: E402
from society.districts import TYPES  # noqa: E402


def make(pop=300, seed=5):
    return Simulation(load_config(), seed=seed, population=pop)


def test_everyone_lives_in_a_district_of_their_region():
    sim = make()
    sim.tick(30)
    pop, ds = sim.pop, sim.districts
    alive = pop.alive_idx()
    assert (pop.district[alive] >= 0).all()
    assert (ds.region[pop.district[alive]] == pop.region[alive]).all()
    assert len(ds.report(sim)["districts"]) == ds.D


def test_councils_vote_developers_build_and_money_buys_say():
    sim = make()
    before = sum(len(b) for b in sim.districts.buildings)
    sim.tick(120)
    ds, pw = sim.districts, sim.power
    assert sum(len(b) for b in ds.buildings) > before
    assert any(e["kind"] == "council" for e in ds.log)
    assert 0.1 < ds.stats["voice_top10"] < 0.5  # richest 10% have more than their numbers
    assert pw.metrics["power_top10"] > 0.1 and pw.metrics["power_bottom50"] < 0.5
    assert pw.donor_top10 > 0.3
    assert np.isfinite(ds.land).all() and ds.land.min() > 0.3


def test_finance_limits_reduce_money_power():
    sim = make(pop=200)
    sim.tick(24)
    sim.policy["campaign_finance_limits"] = 0.0
    sim.power.step(sim)
    loose = sim.power.capture
    sim.policy["campaign_finance_limits"] = 1.0
    sim.power.step(sim)
    assert sim.power.capture < loose


def test_build_api_and_old_save_without_districts(tmp_path):
    from fastapi.testclient import TestClient
    from gui.server import create_app

    cfg = load_config()
    cfg["population"]["initial"] = 80
    with TestClient(create_app(cfg)) as client:
        r = client.post("/api/district", json={"district": 1, "type": "park"})
        assert r.status_code in (200, 400)
        assert client.post("/api/district", json={"district": 999, "type": "park"}).status_code == 400
        assert client.post("/api/district", json={"district": 0, "action": "demolish", "index": 0}).json()["ok"]
        detail = client.get("/api/agent/1").json()
        assert "district" in detail
    sim = make(pop=100)
    sim.tick(3)
    del sim.districts, sim.power
    p = tmp_path / "old.sim.gz"
    with gzip.open(p, "wb") as f:
        pickle.dump(sim, f)
    loaded = Simulation.load(p)
    loaded.tick(3)
    assert (loaded.pop.district[loaded.pop.alive_idx()] >= 0).all()
    assert set(TYPES) >= {b["type"] for bl in loaded.districts.buildings for b in bl}
