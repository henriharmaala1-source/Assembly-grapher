"""
Assembly Grapher — GUI entry point with demo data pre-loaded.

Usage:
    python gui_main.py          # open with demo assembly + fasteners
    python gui_main.py --empty  # open empty (load files manually)
"""

import argparse
import os
import sys
import tempfile


def _ensure_error_log() -> None:
    """
    pythonw.exe (used by the .vbs / .pyw / .bat launchers) has no console:
    sys.stderr is None, so every traceback would vanish. Send stdout/stderr
    to a log file next to the app instead (temp dir if that is read-only).
    """
    if sys.stderr is not None and sys.stdout is not None:
        return
    here = os.path.dirname(os.path.abspath(__file__))
    for folder in (here, tempfile.gettempdir()):
        try:
            log = open(os.path.join(folder, "assembly_grapher_errors.log"),
                       "a", encoding="utf-8", buffering=1)
            break
        except OSError:
            continue
    else:
        return
    if sys.stderr is None:
        sys.stderr = log
    if sys.stdout is None:
        sys.stdout = log


def main() -> None:
    _ensure_error_log()
    parser = argparse.ArgumentParser(description="Assembly Grapher GUI")
    parser.add_argument("--empty", action="store_true",
                        help="Start with empty workspace")
    args = parser.parse_args()

    from gui.app import App
    from dfma.analyzer import analyze

    app = App()

    if not args.empty:
        # Pre-load the demo assembly and fasteners so the GUI shows real data
        from dfma_demo import build_pneumatic_valve, build_fasteners
        assembly  = build_pneumatic_valve()
        fasteners = build_fasteners()
        result    = analyze(assembly, fasteners=fasteners)

        # Push data into panels via the event bus
        app.bus.publish("assembly_loaded",  assembly)
        app.bus.publish("fasteners_loaded", fasteners)
        app.bus.publish("warnings_updated", result)

        # Resource calculator
        from dfma.rules.resource_calculator import calculate_resources
        resources = calculate_resources(fasteners)
        app.bus.publish("resources_updated", resources)

        # Run the full assembly planner and pre-populate graph + sequence tabs
        try:
            from graph_demo import build_planner
            planner = build_planner()
            plan    = planner.plan(sa_iterations=2000)
            app._plan = plan

            app.bus.publish("plan_ready",     plan)
            app.bus.publish("sequence_ready", {
                "steps":        plan.optimized_steps(),
                "cost_summary": plan.optimized_sequence.summary(),
            })
        except Exception as exc:
            # Fallback: simple BOM-order sequence without full planning
            from dfma.rules.geometry_scorer import estimate_total_time
            steps = [
                {
                    "part_id":        p.id,
                    "part_name":      p.name,
                    "direction":      "—",
                    "tools":          "—",
                    "subassembly_id": "—",
                    "time_s":         estimate_total_time(p.geometry) * p.quantity,
                }
                for p in assembly.all_parts()
            ]
            app.bus.publish("sequence_ready", steps)
            print(f"[gui_main] Planner fallback: {exc}")

        # Set status bar
        e = len(result.errors())
        w = len(result.warnings_only())
        i = len(result.infos())
        app._set_status(
            f"Demo assembly loaded — "
            f"{e} error(s), {w} warning(s), {i} info(s) | "
            f"DFA Index: {result.dfa_index:.1%}"
        )

    app.mainloop()


if __name__ == "__main__":
    main()
