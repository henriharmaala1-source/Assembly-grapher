from __future__ import annotations

import asyncio
import logging
import time

from sim.world import Simulation

log = logging.getLogger("society_sim")


class SimRunner:
    """Runs the simulation as an asyncio task and pushes updates to connected dashboards.

    Everything (ticks and control requests) runs on the single event loop, so no locks are needed
    around the numeric state. Phase 2 LLM calls will be awaited inside the tick.
    """

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.sim = Simulation(cfg)
        self.running = False
        self.interval = cfg["time"]["tick_interval_ms"] / 1000
        self.months_per_tick = int(cfg["time"]["months_per_tick"])
        self.clients: set = set()
        self._wake = asyncio.Event()
        self._hist_sent = self.sim.history.length
        self._event_sent = self.sim.event_seq
        self.last_tick_ms = 0.0
        self.errors: list[str] = []

    def replace_sim(self, sim: Simulation) -> None:
        self.sim = sim
        self.running = False
        self._hist_sent = sim.history.length
        self._event_sent = sim.event_seq

    async def run_forever(self) -> None:
        while True:
            if self.running:
                started = time.perf_counter()
                await self.tick()
                spent = time.perf_counter() - started
                await asyncio.sleep(max(self.interval - spent, 0.005))
            else:
                self._wake.clear()
                try:
                    await asyncio.wait_for(self._wake.wait(), timeout=1.0)
                except asyncio.TimeoutError:
                    pass

    def play(self) -> None:
        self.running = True
        self._wake.set()

    def pause(self) -> None:
        self.running = False

    async def tick(self) -> None:
        t0 = time.perf_counter()
        try:
            self.sim.tick(self.months_per_tick)
        except Exception as exc:  # keep the server alive; show the error in the GUI
            log.exception("simulation tick failed")
            self.running = False
            self.errors.append(f"{type(exc).__name__}: {exc}")
            self.errors = self.errors[-5:]
        self.last_tick_ms = (time.perf_counter() - t0) * 1000
        await self.broadcast(self.tick_message())

    # -------------------------------------------------------------- messages
    def init_message(self) -> dict:
        sim = self.sim
        return dict(type="init", summary=sim.summary(), history=sim.history.since(0),
                    events=list(sim.events), agents=sim.agents_payload(), net_version=sim.net.version,
                    runner=self.runner_state())

    def tick_message(self) -> dict:
        sim = self.sim
        start = self._hist_sent
        msg = dict(type="tick", summary=sim.summary(), history_start=start, history=sim.history.since(start),
                   events=[e for e in sim.events if e["id"] > self._event_sent], agents=sim.agents_payload(),
                   net_version=sim.net.version, runner=self.runner_state())
        self._hist_sent = sim.history.length
        self._event_sent = sim.event_seq
        return msg

    def runner_state(self) -> dict:
        return dict(running=self.running, interval_ms=int(self.interval * 1000), months_per_tick=self.months_per_tick,
                    last_tick_ms=round(self.last_tick_ms, 1), errors=self.errors,
                    llm=dict(enabled=bool(self.cfg.get("llm", {}).get("enabled")), status="not configured (phase 2)"))

    async def broadcast(self, msg: dict) -> None:
        dead = []
        for ws in list(self.clients):
            try:
                await ws.send_json(msg)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    async def push_state(self) -> None:
        """Push a non-tick update (after a control action) so the GUI refreshes immediately."""
        self._hist_sent = min(self._hist_sent, self.sim.history.length)
        await self.broadcast(self.tick_message())
