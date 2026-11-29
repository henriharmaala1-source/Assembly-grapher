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
    sim.shocks.trigger(sim, kind, 2.0)
    sim.tick(SHOCKS[kind]["duration"] + 2)
    finite(sim)
    assert not sim.shocks.active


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
