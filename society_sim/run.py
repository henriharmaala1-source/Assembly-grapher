"""Society Simulator entry point.

    python run.py                      start the dashboard at http://127.0.0.1:8765
    python run.py --headless 600       run 600 months without GUI and print a summary
    python run.py --population 2000 --seed 7
"""
from __future__ import annotations

import argparse
import logging
import sys
import threading
import time
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.config import data_dir, load_config  # noqa: E402

LOOPBACK = {"127.0.0.1", "localhost", "::1"}


def free_port(start: int, tries: int = 20) -> int:
    import socket
    for port in range(start, start + tries):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    raise SystemExit(f"No free port found between {start} and {start + tries - 1}.")


def headless(cfg: dict, months: int) -> None:
    from sim.world import Simulation

    t0 = time.perf_counter()
    sim = Simulation(cfg)
    print(f"Initialised {sim.metrics['population']} agents (seed {sim.seed}) in {time.perf_counter() - t0:.2f}s")
    t0 = time.perf_counter()
    for m in range(months):
        sim.step_month()
        if m % 60 == 59 or m == months - 1:
            e = sim.econ
            polls = " ".join(f"{p.short}:{p.poll * 100:.0f}%" for p in sim.politics.parties)
            gov = "+".join(sim.politics.parties[c].short for c in sim.politics.coalition)
            print(f"{sim.date_str():>9} pop {sim.metrics['population']:5d} | growth {e.growth * 100:5.1f}% "
                  f"unemp {e.unemployment * 100:5.1f}% infl {e.inflation * 100:5.1f}% gini {e.gini_income:.2f} | "
                  f"approval {sim.politics.approval:.2f} polariz {sim.metrics['dispersion']:.2f} | {polls} | gov {gov}")
    dt = time.perf_counter() - t0
    print(f"{months} months in {dt:.1f}s ({dt / months * 1000:.1f} ms/month)")
    out = data_dir(cfg, "exports") / f"headless_seed{sim.seed}.csv"
    out.write_text(sim.history.to_csv(), encoding="utf-8")
    print(f"History written to {out}")


def main() -> None:
    ap = argparse.ArgumentParser(description="Society Simulator")
    ap.add_argument("--config", type=Path, default=ROOT / "config.yaml")
    ap.add_argument("--port", type=int)
    ap.add_argument("--population", type=int)
    ap.add_argument("--seed", type=int)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--headless", type=int, metavar="MONTHS", help="run without GUI for N months")
    ap.add_argument("--no-llm", action="store_true", help="numbers only: do not download or start local LLMs")
    args = ap.parse_args()

    cfg = load_config(args.config)
    if args.no_llm:
        cfg.setdefault("llm", {})["enabled"] = False
    if args.population:
        cfg["population"]["initial"] = args.population
    if args.seed is not None:
        cfg["seed"] = args.seed

    log_file = data_dir(cfg, "logs") / "sim.log"
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s",
                        handlers=[logging.FileHandler(log_file, encoding="utf-8"), logging.StreamHandler()])
    logging.getLogger("httpx").setLevel(logging.WARNING)

    if args.headless:
        headless(cfg, args.headless)
        return

    import uvicorn
    from gui.server import create_app

    servers = None
    if cfg.get("llm", {}).get("enabled"):
        from llm.servers import ServerManager
        servers = ServerManager(cfg)
        print(servers.prepare_and_start())

    host = cfg["gui"].get("host", "127.0.0.1")
    if host not in LOOPBACK:
        logging.warning("gui.host=%s ignored: the dashboard only listens on 127.0.0.1", host)
    host = "127.0.0.1"
    wanted = args.port or int(cfg["gui"]["port"])
    port = free_port(wanted)
    if port != wanted:
        print(f"Port {wanted} is busy, using {port} instead.")
    url = f"http://{host}:{port}/"
    if cfg["gui"].get("open_browser", True) and not args.no_browser:
        threading.Timer(1.5, lambda: webbrowser.open(url)).start()
    print(f"Society Simulator dashboard: {url}  (Ctrl+C to stop)")
    # loop="asyncio" keeps behaviour identical on Windows (no uvloop there)
    try:
        uvicorn.run(create_app(cfg, servers=servers), host=host, port=port, loop="asyncio", log_level="warning")
    finally:
        if servers is not None:
            servers.stop()


if __name__ == "__main__":
    main()
