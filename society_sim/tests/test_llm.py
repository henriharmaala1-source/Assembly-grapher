import asyncio
import json
import sys
from pathlib import Path

import httpx
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from llm import conversations, director  # noqa: E402
from llm.client import LLMClient, extract_json  # noqa: E402
from llm.servers import download, find_release_assets, pick_release_assets  # noqa: E402
from sim.config import load_config  # noqa: E402
from sim.world import Simulation  # noqa: E402

CONVO = {"a_says": "Taxes already eat my overtime.", "b_says": "Then who pays for your hospital?",
         "a_reaction": "unmoved", "b_reaction": "hardened", "tone": "heated",
         "a_memory": "Argued taxes with a neighbour.", "b_memory": "My neighbour wants to cut everything."}
PLAN = {"headline": "Voltra launches a cheap electric car", "summary": "A domestic EV maker undercuts imports.",
        "category": "product", "duration_months": 36, "region": "Kessenholm",
        "effects": {"business_confidence": 0.05, "sector_demand": {"manufacturing": 0.2}, "opinion_push": {"environment": 0.004}},
        "policy_changes": {}, "spreading": {"name": "Voltra EV", "emoji": "🚗", "who_adopts": {"green": 1.5, "urban": 0.8, "rich": 0.6},
                                            "speed": 0.6, "is_fad": False, "adopter_effects": {"happiness": 0.01, "spending": -0.03}}}


def chat_response(content: str):
    return httpx.Response(200, json={"choices": [{"message": {"content": content}}], "usage": {"total_tokens": 100}})


def make_transport(mode: str, calls: list):
    def handler(request: httpx.Request):
        if request.url.path.endswith("/health"):
            return httpx.Response(200, json={"status": "ok"})
        body = json.loads(request.content)
        calls.append(body)
        props = body["response_format"]["json_schema"]["schema"]["properties"]
        if mode == "down":
            raise httpx.ConnectError("refused")
        if mode == "garbage":
            return chat_response("I think they would probably disagree.")
        if mode == "retry" and len(calls) % 2 == 1:
            return chat_response("{not json")
        if "a_says" in props:
            return chat_response("<think>hmm</think>" + json.dumps(CONVO))
        return chat_response(json.dumps(PLAN))
    return httpx.MockTransport(handler)


def sim_and_client(mode: str, calls: list):
    cfg = load_config()
    cfg["llm"]["enabled"] = True
    sim = Simulation(cfg, seed=3, population=150)
    sim.tick(3)
    return sim, LLMClient(cfg, None, transport=make_transport(mode, calls))


def test_extract_json_strips_think_and_fences():
    assert extract_json('<think>x</think>```json\n{"a": 1}\n```') == {"a": 1}


def test_llm_conversations_apply_and_link_to_numbers():
    calls = []
    sim, client = sim_and_client("ok", calls)
    recs = asyncio.run(conversations.run(sim, client, 6))
    assert recs and all(r["source"] == "llm" for r in recs)
    assert calls[0]["chat_template_kwargs"] == {"enable_thinking": False}
    r = recs[0]
    assert r["a_shift"] == 0.0  # "unmoved" means no movement
    assert sim.pop.memory[r["a"]].endswith("Argued taxes with a neighbour.")
    assert len(sim.talk_log) == len(recs)


def test_retry_then_success():
    calls = []
    sim, client = sim_and_client("retry", calls)
    recs = asyncio.run(conversations.run(sim, client, 3))
    assert recs and all(r["source"] == "llm" for r in recs)
    assert client.status["citizen"].retries >= 1


def test_garbage_falls_back_to_rules():
    calls = []
    sim, client = sim_and_client("garbage", calls)
    recs = asyncio.run(conversations.run(sim, client, 4))
    assert recs and all(r["source"] == "rules" for r in recs)
    assert client.fallbacks == len(recs)


def test_unreachable_server_trips_breaker_and_sim_continues():
    calls = []
    sim, client = sim_and_client("down", calls)
    asyncio.run(conversations.run(sim, client, 4))
    assert client.status["citizen"].state == "unreachable"
    n = len(calls)
    asyncio.run(conversations.run(sim, client, 4))
    assert len(calls) == n  # breaker: no new calls while down
    sim.tick(2)


def test_bounded_confidence_limits_persuasion():
    sim, _ = sim_and_client("ok", [])
    a, b = [int(i) for i in sim.pop.adults_idx()[:2]]
    sim.pop.issues[a, 0], sim.pop.issues[b, 0] = -0.9, 0.9
    r = dict(CONVO, a_reaction="persuaded", b_reaction="persuaded")
    rec = conversations.apply(sim, a, b, 0, r, "llm")
    assert abs(rec["a_shift"]) < 0.25 * 1.8  # far views: persuasion damped


def test_gm_compiles_product_into_trend_and_shock():
    calls = []
    sim, client = sim_and_client("ok", calls)
    out = asyncio.run(director.describe(sim, client, "A cheap electric car launches"))
    assert out["source"] == "llm" and out["trend"].startswith("custom")
    assert any(s.kind == "custom" for s in sim.shocks.active)
    sim.tick(24)
    st = sim.society.trends[out["trend"]]
    assert st.share > 0
    assert any(t["label"] == "Voltra EV" for t in sim.society.snapshot()["trends"])


def test_keyword_fallback_without_llm():
    sim = Simulation(load_config(), seed=2, population=120)
    out = asyncio.run(director.describe(sim, None, "A huge flood hits Lindmoor"))
    assert out["source"] == "keywords" and out["plan"]["region"] == "Lindmoor"
    assert out["plan"]["effects"]["wealth_shock"] < 0
    out2 = asyncio.run(director.describe(sim, None, "Universal basic income is introduced"))
    assert sim.policy["unemployment_benefit"] == 0.8
    out3 = asyncio.run(director.describe(sim, None, "A new dance app craze"))
    assert out3["trend"] is not None
    sim.tick(6)


def test_pick_release_assets():
    names = ["llama-b7000-bin-win-cpu-x64.zip", "llama-b7000-bin-win-cuda-12.4-x64.zip",
             "llama-b7000-bin-win-cuda-13.1-x64.zip", "cudart-llama-bin-win-cuda-12.4-x64.zip",
             "cudart-llama-bin-win-cuda-13.1-x64.zip", "llama-b7000-bin-win-vulkan-x64.zip", "llama-b7000-bin-macos-arm64.zip"]
    assets = [{"name": n, "browser_download_url": "u/" + n} for n in names]
    got = [a["name"] for a in pick_release_assets(assets, "cuda")]
    assert got == ["llama-b7000-bin-win-cuda-12.4-x64.zip", "cudart-llama-bin-win-cuda-12.4-x64.zip"]
    assert [a["name"] for a in pick_release_assets(assets, "vulkan")] == ["llama-b7000-bin-win-vulkan-x64.zip"]


def test_download_resumes(tmp_path):
    payload = bytes(range(256)) * 4000
    def handler(request):
        rng = request.headers.get("range")
        start = int(rng.split("=")[1].split("-")[0]) if rng else 0
        return httpx.Response(206 if rng else 200, content=payload[start:], headers={"content-length": str(len(payload) - start)})
    dest = tmp_path / "m.gguf"
    (tmp_path / "m.gguf.part").write_bytes(payload[:5000])
    with httpx.Client(transport=httpx.MockTransport(handler)) as c:
        download("http://x/m.gguf", dest, "test", c)
    assert dest.read_bytes() == payload


def test_find_release_skips_non_build_latest():
    releases = [
        {"tag_name": "v1.1.0", "assets": [{"name": "something.tar.gz", "browser_download_url": "x"}]},
        {"tag_name": "b7200", "assets": [{"name": n, "browser_download_url": "u/" + n} for n in
                                         ["llama-b7200-bin-win-cuda-12.4-x64.zip", "cudart-llama-bin-win-cuda-12.4-x64.zip"]]},
    ]
    tag, assets = find_release_assets(releases, "cuda")
    assert tag == "b7200" and len(assets) == 2
    tag, assets = find_release_assets([releases[0]], "cuda")
    assert assets == []


def test_real_b12847_asset_names():
    names = ["llama-b12847-bin-win-cpu-arm64.zip", "llama-b12847-bin-win-cpu-x64.zip", "llama-b12847-bin-win-cuda-12.4-x64.zip",
             "llama-b12847-bin-win-cuda-13.5-arm64.zip", "llama-b12847-bin-win-cuda-13.5-x64.zip",
             "llama-b12847-bin-win-vulkan-arm64.zip", "llama-b12847-bin-win-vulkan-x64.zip",
             "cudart-llama-bin-win-cuda-12.4-x64.zip", "cudart-llama-bin-win-cuda-13.5-arm64.zip",
             "cudart-llama-bin-win-cuda-13.5-x64.zip", "llama-b12847-bin-ubuntu-cuda-12.8-x64.tar.gz"]
    rel = {"tag_name": "b12847", "prerelease": True, "assets": [{"name": n, "browser_download_url": n} for n in names]}
    tag, assets = find_release_assets([rel], "cuda")
    assert [a["name"] for a in assets] == ["llama-b12847-bin-win-cuda-12.4-x64.zip", "cudart-llama-bin-win-cuda-12.4-x64.zip"]
    assert [a["name"] for a in find_release_assets([rel], "vulkan")[1]] == ["llama-b12847-bin-win-vulkan-x64.zip"]
