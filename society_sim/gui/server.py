from __future__ import annotations

import asyncio
import re
from contextlib import asynccontextmanager
from datetime import datetime
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles

from agents.personas import ARCHETYPES
from politics.policy import LEVERS
from sim.config import data_dir
from sim.constants import ISSUE_POLES, ISSUES, STATUS_NAMES
from llm import director
from politics import planting
from sim.engine import SimRunner
from sim.shocks import catalog
from sim.constants import TREND_KEYS
from politics.leaders import AGENDAS
from sim.world import Simulation
from society.core import GENERATIONS

STATIC = Path(__file__).resolve().parent / "static"


def create_app(cfg: dict, llm_transport=None, servers=None) -> FastAPI:
    runner = SimRunner(cfg, llm_transport=llm_transport, servers=servers)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        tasks = [asyncio.create_task(runner.run_forever()), asyncio.create_task(runner.health_loop())]
        yield
        for t in tasks:
            t.cancel()
        await runner.llm.close()
        if servers is not None:
            servers.stop()

    app = FastAPI(title="Society Simulator", lifespan=lifespan, docs_url=None, redoc_url=None)
    app.state.runner = runner
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    def ok(**extra):
        return {"ok": True, **extra}

    @app.get("/")
    async def index():
        return FileResponse(STATIC / "index.html")

    @app.get("/api/meta")
    async def meta():
        sim = runner.sim
        return dict(
            country=cfg["country_name"], issues=ISSUES, issue_poles=ISSUE_POLES, status_names=STATUS_NAMES,
            regions=[dict(name=r["name"], x=r["x"], y=r["y"], r=r["r"], urban=r["urban"]) for r in sim.regions],
            sectors=sim.sector_names, levers=LEVERS, shocks=catalog(),
            archetypes=[a["label"] for a in ARCHETYPES],
            agendas={k: v["label"] for k, v in AGENDAS.items()},
            generations=[g[0] for g in GENERATIONS], trend_keys=TREND_KEYS,
        )

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()
        runner.clients.add(ws)
        try:
            await ws.send_json(runner.init_message())
            while True:
                await ws.receive_text()
        except WebSocketDisconnect:
            pass
        finally:
            runner.clients.discard(ws)

    # ---------------------------------------------------------------- controls
    @app.post("/api/control")
    async def control(body: dict = Body(...)):
        action = body.get("action")
        if action == "play":
            runner.play()
        elif action == "pause":
            runner.pause()
        elif action == "step":
            runner.pause()
            await runner.tick(wait_llm=True)
            return ok()
        elif action == "election":
            async with runner.lock:
                runner.sim.politics.hold_election(runner.sim)
        else:
            raise HTTPException(400, f"unknown action {action}")
        await runner.push_state()
        return ok()

    @app.post("/api/speed")
    async def speed(body: dict = Body(...)):
        if "interval_ms" in body:
            runner.interval = min(max(float(body["interval_ms"]), 20), 10000) / 1000
        if "months_per_tick" in body:
            runner.months_per_tick = min(max(int(body["months_per_tick"]), 1), 24)
        if "pause_on_major" in body:
            runner.pause_on_major = bool(body["pause_on_major"])
        await runner.push_state()
        return ok()

    @app.post("/api/reset")
    async def reset(body: dict = Body(default={})):
        seed = body.get("seed")
        seed = int(seed) if seed not in (None, "") else None
        pop = int(body.get("population") or cfg["population"]["initial"])
        pop = min(max(pop, 50), 10000)
        cfg["population"]["initial"] = pop
        cfg_seed = cfg.get("seed")
        if seed is None:
            cfg["seed"] = None
        async with runner.lock:
            sim = Simulation(cfg, seed=seed)
            cfg["seed"] = cfg_seed
            runner.replace_sim(sim)
        await runner.broadcast(runner.init_message())
        return ok(seed=sim.seed)

    # ---------------------------------------------------------------- policy
    @app.post("/api/policy")
    async def set_policy(body: dict = Body(...)):
        applied = runner.sim.politics.set_manual(runner.sim, body)
        await runner.push_state()
        return ok(applied=applied)

    @app.post("/api/policy/release")
    async def release_policy():
        runner.sim.politics.manual = {}
        runner.sim.add_event("policy", "Manual overrides lifted; the government sets policy again.")
        await runner.push_state()
        return ok()

    # ---------------------------------------------------------------- shocks
    @app.post("/api/shock")
    async def shock(body: dict = Body(...)):
        try:
            s = runner.sim.shocks.trigger(
                runner.sim, body["kind"], float(body.get("intensity", 1.0)),
                int(body["duration"]) if body.get("duration") else None, int(body.get("region", -1)))
        except KeyError:
            raise HTTPException(400, "unknown shock")
        await runner.push_state()
        return ok(id=s.id)

    @app.post("/api/shock/cancel")
    async def shock_cancel(body: dict = Body(...)):
        found = runner.sim.shocks.cancel(runner.sim, int(body["id"]))
        await runner.push_state()
        return ok(found=found)

    @app.post("/api/shocks/random")
    async def shocks_random(body: dict = Body(...)):
        sm = runner.sim.shocks
        if "enabled" in body:
            sm.random_enabled = bool(body["enabled"])
        if "frequency" in body:
            sm.frequency = min(max(float(body["frequency"]), 0.0), 10.0)
        await runner.push_state()
        return ok()

    # ---------------------------------------------------------------- agentic Game Master & LLM
    @app.post("/api/describe")
    async def describe(body: dict = Body(...)):
        text = (body.get("text") or "").strip()
        if not text:
            raise HTTPException(400, "describe something")
        sim = runner.sim
        if body.get("preview"):
            return await director.describe(sim, runner.llm, text[:1000], preview=True)
        if body.get("plan"):  # apply a previewed (possibly edited) plan as-is
            async with runner.lock:
                out = director.apply_plan(sim, body["plan"], body.get("source", "llm"))
        else:
            res = await director.describe(sim, runner.llm, text[:1000], preview=True)
            async with runner.lock:
                out = director.apply_plan(runner.sim, res["plan"], res["source"])
        await runner.push_state()
        return {"applied": True, **out}

    @app.post("/api/gm")
    async def gm_settings(body: dict = Body(...)):
        gm = runner.sim.gamemaster
        if "autonomous" in body:
            gm.autonomous = bool(body["autonomous"])
        if "months_between" in body:
            gm.months_between = min(max(float(body["months_between"]), 2), 120)
        if body.get("now"):
            async with runner.lock:
                gm.last_event_month = runner.sim.month
                gm.queue("gm_event")
                if not runner.sim.async_jobs or not runner.llm.enabled:
                    gm.process_sync(runner.sim)
        await runner.push_state()
        return ok()

    @app.post("/api/spotlight")
    async def spotlight(body: dict = Body(...)):
        sim = runner.sim
        slot = int(body.get("slot", 1))
        async with runner.lock:
            sp = sim.spotlight
            if body.get("action") == "shuffle":
                other = sp.ids[1 - slot] if len(sp.ids) == 2 else None
                agent = sp.pick_contrast(sim, other)
            else:
                agent = int(body["agent"])
            if agent is None or not (0 <= agent < sim.pop.n) or not sim.pop.alive[agent] or sim.pop.age[agent] < 16:
                raise HTTPException(400, "can only follow living adults")
            sp.follow(sim, agent, slot)
            sp.queue("diary", agent=agent)
            if not runner.llm.enabled:
                sp.process_sync(sim)
        await runner.push_state()
        return ok()

    @app.post("/api/politician")
    async def politician(body: dict = Body(...)):
        ideas = (body.get("ideas") or "").strip()
        if not ideas:
            raise HTTPException(400, "write some campaign ideas")
        sim = runner.sim
        pname = (body.get("new_party") or {}).get("name") if body.get("mode") == "new" else \
            sim.politics.parties[int(body.get("party", 0))].name
        plan, source = body.get("plan"), body.get("source", "llm")
        if not plan:
            plan, source = await planting.compile_ideas(sim, runner.llm, ideas[:1200], pname or "a new party")
        if body.get("preview"):
            return {"preview": True, "plan": plan, "source": source}
        async with runner.lock:
            try:
                out = planting.plant(runner.sim, body, plan, source)
            except ValueError as exc:
                raise HTTPException(400, str(exc))
            if not runner.llm.enabled:
                runner.sim.campaign.process_sync(runner.sim)
        await runner.push_state()
        return {"applied": True, **out}

    @app.post("/api/product")
    async def product(body: dict = Body(...)):
        from sim.markets import MARKETS
        sim = runner.sim
        m = body.get("market")
        if m not in MARKETS:
            raise HTTPException(400, "unknown market")
        name = (body.get("name") or "").strip()[:40]
        if not name:
            name, kind = sim.markets.gen_name(sim.rng, m)
        else:
            kind = (body.get("kind") or "").strip()[:30]
        spec = dict(market=m, name=name, kind=kind, maker=(body.get("maker") or "").strip()[:40] or None,
                    domestic=bool(body.get("domestic", True)), price=min(max(float(body.get("price", 1.2)), 0.2), 3.0),
                    quality=min(max(float(body.get("quality", 0.75)), 0.1), 1.5), eco=min(max(float(body.get("eco", 0.5)), 0), 1),
                    tagline=(body.get("tagline") or "").strip()[:140], planted=True)
        async with runner.lock:
            p = sim.markets.launch(sim, spec)
        await runner.push_state()
        return ok(id=p.id)

    @app.post("/api/movement")
    async def movement_found(body: dict = Body(...)):
        from society.movements import RELIGION_KINDS, POLITICAL_KINDS
        sim = runner.sim
        if "enabled" in body:
            sim.movements.enabled = bool(body["enabled"])
            await runner.push_state()
            return ok()
        cat = "political" if body.get("cat") == "political" else "religion"
        kinds = RELIGION_KINDS if cat == "religion" else POLITICAL_KINDS
        kind = body.get("kind") or None
        if kind is not None and (kind not in kinds or kind in ("church", "newcomers")):
            raise HTTPException(400, "unknown kind")
        founder = body.get("founder")
        founder = int(founder) if founder not in (None, "", -1) else None
        async with runner.lock:
            m = sim.movements.found(sim, cat, kind=kind, founder=founder, beliefs=(body.get("beliefs") or "").strip()[:600],
                                    name=(body.get("name") or "").strip()[:40] or None,
                                    intensity=float(body["intensity"]) if body.get("intensity") is not None else None, planted=True)
            if m is None:
                raise HTTPException(400, "not enough adults")
            if not runner.llm.enabled:
                sim.movements.process_sync(sim)
        await runner.push_state()
        return ok(id=m.id)

    @app.post("/api/suffering")
    async def suffering(body: dict = Body(...)):
        async with runner.lock:
            try:
                out = runner.sim.movements.inject_suffering(runner.sim, body)
            except ValueError as exc:
                raise HTTPException(400, str(exc))
        await runner.push_state()
        return ok(**out)

    @app.post("/api/district")
    async def district_action(body: dict = Body(...)):
        sim = runner.sim
        d = int(body.get("district", -1))
        if not 0 <= d < sim.districts.D:
            raise HTTPException(400, "unknown district")
        async with runner.lock:
            if body.get("action") == "demolish":
                sim.districts.demolish(sim, d, int(body.get("index", -1)))
            else:
                err = sim.districts.build(sim, d, str(body.get("type", "")))
                if err:
                    raise HTTPException(400, err)
        await runner.push_state()
        return ok()

    @app.post("/api/markets")
    async def markets_settings(body: dict = Body(...)):
        if "frequency" in body:
            runner.sim.markets.frequency = min(max(float(body["frequency"]), 0.0), 5.0)
        await runner.push_state()
        return ok()

    @app.post("/api/llm")
    async def llm_settings(body: dict = Body(...)):
        if "thoughts_per_tick" in body:
            runner.thoughts_per_tick = min(max(int(body["thoughts_per_tick"]), 0), 32)
        if "conversations_per_tick" in body:
            runner.conversations_per_tick = min(max(int(body["conversations_per_tick"]), 0), 64)
        if "enabled" in body:
            runner.llm.enabled = bool(body["enabled"])
        await runner.push_state()
        return ok()

    @app.get("/api/talk")
    async def talk(agent: int | None = None):
        items = list(runner.sim.talk_log)
        if agent is not None:
            items = [c for c in items if agent in (c["a"], c["b"])]
        return items[-50:]

    # ---------------------------------------------------------------- society & secrets
    @app.post("/api/trend")
    async def trend(body: dict = Body(...)):
        key = body.get("key")
        if key not in TREND_KEYS:
            raise HTTPException(400, "unknown trend")
        if body.get("action") == "stop":
            runner.sim.society.stop_trend(runner.sim, key)
        else:
            runner.sim.society.start_trend(runner.sim, key, strength=float(body.get("strength", 1.0)))
        await runner.push_state()
        return ok()

    @app.post("/api/society")
    async def society_settings(body: dict = Body(...)):
        if "trend_frequency" in body:
            runner.sim.society.trend_frequency = min(max(float(body["trend_frequency"]), 0.0), 10.0)
        await runner.push_state()
        return ok()

    @app.post("/api/reveal")
    async def reveal(body: dict = Body(...)):
        runner.sim.reveal_secrets = bool(body.get("enabled"))
        await runner.push_state()
        return ok()

    @app.post("/api/leader")
    async def set_leader(body: dict = Body(...)):
        sim = runner.sim
        p = int(body["party"])
        if not 0 <= p < len(sim.politics.parties):
            raise HTTPException(400, "unknown party")
        if body.get("action") == "expose":
            if sim.politics.parties[p].leader.agenda == "honest":
                sim.add_event("government", f"Investigators find nothing on {sim.politics.parties[p].leader.name}.")
            elif not sim.politics.parties[p].leader.exposed:
                sim.regime.expose(sim, p)
        elif body.get("action") == "replace":
            sim.politics.replace_leader(sim, p, "is replaced")
        elif body.get("agenda") in AGENDAS:
            sim.politics.parties[p].leader.agenda = body["agenda"]
            sim.politics.parties[p].leader.exposed = False
        await runner.push_state()
        return ok()

    # ---------------------------------------------------------------- inspection
    @app.get("/api/agent/{agent_id}")
    async def agent(agent_id: int):
        try:
            return runner.sim.agent_detail(agent_id)
        except KeyError:
            raise HTTPException(404, "no such agent")

    @app.get("/api/edges")
    async def edges():
        return dict(version=runner.sim.net.version, edges=runner.sim.net.edges())

    # ---------------------------------------------------------------- persistence
    def safe_name(name: str) -> str:
        name = re.sub(r"[^A-Za-z0-9_-]+", "_", name or "").strip("_")
        return name or datetime.now().strftime("save_%Y%m%d_%H%M%S")

    @app.get("/api/saves")
    async def saves():
        d = data_dir(cfg, "saves")
        files = sorted(d.glob("*.sim.gz"), key=lambda p: p.stat().st_mtime, reverse=True)
        return [dict(name=p.name[:-len(".sim.gz")], size_kb=round(p.stat().st_size / 1024),
                     modified=datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d %H:%M")) for p in files]

    @app.post("/api/save")
    async def save(body: dict = Body(default={})):
        name = safe_name(body.get("name", ""))
        path = data_dir(cfg, "saves") / f"{name}.sim.gz"
        runner.sim.save(path)
        runner.sim.add_event("system", f"Saved as '{name}'.")
        await runner.push_state()
        return ok(name=name)

    @app.post("/api/load")
    async def load(body: dict = Body(...)):
        path = data_dir(cfg, "saves") / f"{safe_name(body.get('name', ''))}.sim.gz"
        if not path.exists():
            raise HTTPException(404, "save not found")
        async with runner.lock:
            sim = Simulation.load(path)
            sim.add_event("system", f"Loaded '{path.name}'.")
            runner.replace_sim(sim)
        await runner.broadcast(runner.init_message())
        return ok()

    @app.get("/api/export/history.csv")
    async def export_csv():
        text = runner.sim.history.to_csv()
        out = data_dir(cfg, "exports") / f"history_seed{runner.sim.seed}_{datetime.now():%Y%m%d_%H%M%S}.csv"
        out.write_text(text, encoding="utf-8")
        return PlainTextResponse(text, media_type="text/csv",
                                 headers={"Content-Disposition": f'attachment; filename="{out.name}"'})

    return app
