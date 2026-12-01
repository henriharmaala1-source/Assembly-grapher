from __future__ import annotations

import asyncio
import logging
import time

from llm import conversations, director, political, thoughts
from llm.client import LLMClient
from sim.config import data_dir
from sim.world import Simulation

log = logging.getLogger("society_sim")


class SimRunner:
    """Runs the simulation as an asyncio task and pushes updates to connected dashboards.

    Everything (ticks and control requests) runs on the single event loop, so no locks are needed
    around the numeric state. Phase 2 LLM calls will be awaited inside the tick.
    """

    def __init__(self, cfg: dict, llm_transport=None, servers=None):
        self.cfg = cfg
        self.sim = Simulation(cfg)
        self.lock = asyncio.Lock()
        self.llm = LLMClient(cfg, data_dir(cfg, "logs") / "llm_calls.jsonl", transport=llm_transport)
        self.conversations_per_tick = int(cfg.get("llm", {}).get("conversations_per_tick", 12))
        self.servers = servers
        self._llm_was_ok = False
        self._conv_task: asyncio.Task | None = None
        self._job_tasks: set = set()
        self._focus_task: asyncio.Task | None = None
        self.pause_on_major = bool(cfg["time"].get("pause_on_major_events", False))
        self.major_pause_s = float(cfg["time"].get("major_pause_seconds", 6))
        self.resume_at: float | None = None
        self.wait_for_llm = bool(cfg.get("llm", {}).get("wait_for_conversations", False))
        self.thoughts_per_tick = int(cfg.get("llm", {}).get("thoughts_per_tick", 4))
        self._thought_task: asyncio.Task | None = None
        self.running = False
        self.interval = cfg["time"]["tick_interval_ms"] / 1000
        self.months_per_tick = int(cfg["time"]["months_per_tick"])
        self.clients: set = set()
        self._wake = asyncio.Event()
        self._hist_sent = self.sim.history.length
        self._event_sent = self.sim.event_seq
        self._talk_sent = 0
        self.last_tick_ms = 0.0
        self.errors: list[str] = []

    def replace_sim(self, sim: Simulation) -> None:
        self.sim = sim
        if not hasattr(sim, "talk_log"):
            from collections import deque
            sim.talk_log = deque(maxlen=300)
        self._talk_sent = sim.talk_log[-1].get("seq", 0) if sim.talk_log else 0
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
                if self.resume_at is not None and time.monotonic() >= self.resume_at:
                    self.resume_at = None  # brief pause for big news is over: carry on by itself
                    self.running = True
                    await self.push_state()
                    continue
                self._wake.clear()
                try:
                    await asyncio.wait_for(self._wake.wait(), timeout=0.25)
                except asyncio.TimeoutError:
                    pass

    def play(self) -> None:
        self.resume_at = None
        self.running = True
        self._wake.set()

    def pause(self) -> None:
        self.resume_at = None  # a manual pause stays paused
        self.running = False

    async def _converse(self, sim, pairs, user_prompts) -> None:
        """Runs in the background: the numeric simulation keeps ticking while the LLM works."""
        try:
            results = await conversations.fetch(self.llm, user_prompts)
            async with self.lock:
                if sim is self.sim:
                    conversations.commit(sim, self.llm, pairs, results)
        except Exception:
            log.exception("conversation batch failed")

    async def _think(self, sim, picks, user_prompts) -> None:
        try:
            results = await thoughts.fetch(self.llm, user_prompts)
            async with self.lock:
                if sim is self.sim:
                    thoughts.commit(sim, picks, results)
        except Exception:
            log.exception("thought batch failed")

    async def _run_job(self, sim, source, job, requests) -> None:
        try:
            results = await political.fetch(self.llm, requests)
            if job["kind"] == "gm_event" and results and results[0]:
                # agentic two-step: the GM decided what happens; now compile it into effects
                plan, how = await director.compile_text(sim, self.llm, results[0]["description"])
                results[0]["plan"], results[0]["plan_source"] = plan, how
        except Exception:
            log.exception("LLM job failed")
            results = None
        async with self.lock:
            if sim is self.sim:
                before = sim.event_seq
                try:
                    source.apply(sim, job, results)
                except Exception:
                    log.exception("applying LLM job failed")
                self._check_major(before)

    def _check_major(self, before_seq: int) -> None:
        if self.pause_on_major and self.running and any(
                ev["id"] > before_seq and ev.get("level", 1) >= 3 for ev in self.sim.events):
            self.running = False
            self.resume_at = time.monotonic() + self.major_pause_s

    async def tick(self, wait_llm: bool = False) -> None:
        t0 = time.perf_counter()
        launch = None
        think = None
        # an election is due: give the LLM focus group (up to 90 s) the chance to report first
        pol = self.sim.politics
        if (self._focus_task is not None and not self._focus_task.done()
                and self.sim.month + self.months_per_tick >= pol.next_election):
            try:
                await asyncio.wait_for(asyncio.shield(self._focus_task), timeout=90)
            except asyncio.TimeoutError:
                pass
        async with self.lock:
            try:
                self.sim.async_jobs = self.llm.enabled
                before = self.sim.event_seq
                self.sim.tick(self.months_per_tick)
                self._check_major(before)
                if self.thoughts_per_tick > 0:
                    if not self.llm.enabled:
                        picks = thoughts.select(self.sim, max(1, self.thoughts_per_tick // 2))
                        thoughts.commit(self.sim, picks, [None] * len(picks))
                    elif self._thought_task is None or self._thought_task.done():
                        picks, ups = thoughts.prepare(self.sim, self.thoughts_per_tick)
                        think = (self.sim, picks, ups)
                busy = sum(1 for t in self._job_tasks if not t.done())
                jobs = [(self.sim.campaign, j) for j in self.sim.campaign.take_jobs()]
                jobs += [(self.sim.gamemaster, j) for j in self.sim.gamemaster.take_jobs()]
                jobs += [(self.sim.spotlight, j) for j in self.sim.spotlight.take_jobs()]
                jobs += [(self.sim.markets, j) for j in self.sim.markets.take_jobs()]
                jobs += [(self.sim.movements, j) for j in self.sim.movements.take_jobs()]
                media_busy = any(not t.done() for t in self._job_tasks if getattr(t, "kind", "") == "frame")
                for j in self.sim.media.take_jobs():
                    if media_busy:
                        self.sim.media.apply(self.sim, j, None)  # GM busy: frame with templates
                    else:
                        jobs.append((self.sim.media, j))
                for source, job in jobs:
                    if job["kind"] == "speech" and busy >= 3:
                        # keep the Game Master queue short: extra speeches use the rule-based writer
                        source.apply(self.sim, job, None)
                        continue
                    busy += 1
                    reqs = political.prepare(self.sim, job)
                    task = asyncio.create_task(self._run_job(self.sim, source, job, reqs))
                    task.kind = job["kind"]
                    self._job_tasks.add(task)
                    task.add_done_callback(self._job_tasks.discard)
                    if job["kind"] == "focus":
                        self._focus_task = task
                if self.llm.enabled and self.conversations_per_tick > 0 and (self._conv_task is None or self._conv_task.done()):
                    pairs, user_prompts = conversations.prepare(self.sim, self.conversations_per_tick)
                    if pairs:
                        launch = (self.sim, pairs, user_prompts)
            except Exception as exc:  # keep the server alive; show the error in the GUI
                log.exception("simulation tick failed")
                self.running = False
                self.errors.append(f"{type(exc).__name__}: {exc}")
                self.errors = self.errors[-5:]
        if launch:
            self._conv_task = asyncio.create_task(self._converse(*launch))
        if think and think[1]:
            self._thought_task = asyncio.create_task(self._think(*think))
        if (wait_llm or self.wait_for_llm) and self._conv_task is not None:
            await self._conv_task
        if wait_llm and self._job_tasks:
            await asyncio.gather(*list(self._job_tasks), return_exceptions=True)
        self.last_tick_ms = (time.perf_counter() - t0) * 1000
        await self.broadcast(self.tick_message())

    async def health_loop(self) -> None:
        """Poll the LLM servers so the GUI can show their state; announce when they come online."""
        while True:
            if self.llm.enabled:
                states = [await self.llm.health(r) for r in ("citizen", "gm")]
                ok = all(s == "ok" for s in states)
                if ok and not self._llm_was_ok:
                    self.sim.add_event("system", "Local LLMs are online: conversations and the Game Master are active.")
                self._llm_was_ok = ok
                if not self.running:
                    await self.broadcast(dict(type="status", runner=self.runner_state()))
            await asyncio.sleep(10 if self._llm_was_ok else 3)

    # -------------------------------------------------------------- messages
    def init_message(self) -> dict:
        sim = self.sim
        return dict(type="init", summary=sim.summary(), history=sim.history.since(0),
                    events=list(sim.events), agents=sim.agents_payload(), net_version=sim.net.version,
                    runner=self.runner_state(), talk=list(sim.talk_log)[-60:])

    def tick_message(self) -> dict:
        sim = self.sim
        start = self._hist_sent
        talk = [c for c in sim.talk_log if c.get("seq", 0) > self._talk_sent]
        msg = dict(type="tick", summary=sim.summary(), history_start=start, history=sim.history.since(start),
                   events=[e for e in sim.events if e["id"] > self._event_sent], agents=sim.agents_payload(),
                   net_version=sim.net.version, runner=self.runner_state(), talk=talk[-40:])
        self._talk_sent = sim.talk_log[-1].get("seq", 0) if sim.talk_log else 0
        self._hist_sent = sim.history.length
        self._event_sent = sim.event_seq
        return msg

    def runner_state(self) -> dict:
        llm = self.llm.snapshot()
        llm["conversations_per_tick"] = self.conversations_per_tick
        llm["thoughts_per_tick"] = self.thoughts_per_tick
        llm["servers"] = self.servers.message if self.servers else ""
        if self.servers and self.servers.crashed():
            llm["servers"] = "llama-server stopped unexpectedly: see data/logs/llama-*.log"
        return dict(running=self.running, interval_ms=int(self.interval * 1000), months_per_tick=self.months_per_tick,
                    pause_on_major=self.pause_on_major,
                    resume_in=round(max(self.resume_at - time.monotonic(), 0), 1) if self.resume_at else None,
                    last_tick_ms=round(self.last_tick_ms, 1), errors=self.errors, llm=llm)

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
