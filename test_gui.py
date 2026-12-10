"""
test_gui.py — drives the real Tk GUI end to end, the way a user does:
  load a STEP file → Run DFMA → Generate Sequence → click rows in the tables.

The other test files exercise the analysis code directly and never open the
window, so bugs in the event wiring between panels went unnoticed. This file
catches those.

Needs a display (on Linux CI: `xvfb-run python test_gui.py`) plus cadquery.

Run:
    python test_gui.py
"""

from __future__ import annotations
import os, sys, tempfile, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

_results: list[tuple[str, bool | None, str]] = []

def check(name, cond, detail=""):
    _results.append((name, bool(cond), detail))
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))

def section(t):
    print(f"\n{'─'*64}\n  {t}\n{'─'*64}")


try:
    import tkinter as tk
    import tkinter.messagebox as messagebox
    import cadquery as cq
    _root = tk.Tk(); _root.destroy()
except Exception as exc:   # no tkinter, no display, or no cadquery
    print(f"  [SKIP] GUI tests — {exc}")
    sys.exit(0)

# Record dialogs instead of blocking on them
_dialogs: list[tuple] = []
for _name in ("showerror", "showinfo", "showwarning"):
    setattr(messagebox, _name, lambda *a, _n=_name, **k: _dialogs.append((_n,) + a))

from gui.app import App


def _make_cad_step() -> str:
    """Named parts, a shared part placed 4×, and a nested sub-assembly —
    the structure SolidWorks / NX assembly exports have."""
    bolt = (cq.Workplane("XY").polygon(6, 16).extrude(6)
            .faces("<Z").workplane().circle(4).extrude(-30))
    motor_unit = (cq.Assembly(name="Motor_Unit")
                  .add(cq.Workplane("XY").circle(35).extrude(90), name="Motor")
                  .add(cq.Workplane("XY").box(90, 90, 8), name="Motor_Flange",
                       loc=cq.Location((0, 0, -4))))
    asm = (cq.Assembly(name="Pump_Assembly")
           .add(cq.Workplane("XY").box(200, 120, 12), name="Base_Plate")
           .add(cq.Workplane("XY").box(80, 80, 60).faces(">Z").hole(40),
                name="Bearing_Housing", loc=cq.Location((0, 0, 36)))
           .add(cq.Workplane("XY").circle(19.5).extrude(140),
                name="Drive_Shaft", loc=cq.Location((0, 0, 6))))
    for i, (x, y) in enumerate([(-30, -30), (30, -30), (-30, 30), (30, 30)]):
        asm.add(bolt, name=f"M8_Bolt_{i + 1}", loc=cq.Location((x, y, 66)))
    asm.add(motor_unit, name="Motor_Unit", loc=cq.Location((0, 0, 150)))
    fd, path = tempfile.mkstemp(suffix=".step"); os.close(fd)
    asm.export(path) if hasattr(asm, "export") else asm.save(path)
    return path


def _run(app: App, steps: list, timeout_s: float = 120.0) -> None:
    """Run `steps` (callables returning a 'done?' predicate or None) inside mainloop."""
    deadline = time.time() + timeout_s
    queue = list(steps)

    def tick(pending=None):
        if time.time() > deadline:
            check("scenario finished before timeout", False, f"{timeout_s}s")
            app.destroy(); return
        if pending is not None and not pending():
            app.after(50, lambda: tick(pending)); return
        if not queue:
            app.destroy(); return
        app.after(50, lambda: tick(queue.pop(0)()))

    app.after(100, tick)
    app.mainloop()


def _loaded(app):  return lambda: app._assembly is not None and not app.load_tab._loading
def _rows(tree):   return tree.get_children()


STEP = _make_cad_step()

# ──────────────────────────────────────────────────────────────────────────────
section("1 — STEP load → DFMA → sequence (real buttons)")
app = App()
seq_tab = app.seq_tab.seq_panel
names: list = []

def load():
    app.load_tab._load_path(STEP); return _loaded(app)

def after_load():
    parts = app._assembly.all_parts()
    check("9 parts imported (4 bolt instances)", len(parts) == 9, len(parts))
    check("real part names from STEP", {"Base_Plate", "M8_Bolt_3", "Motor"} <= {p.name for p in parts})
    check("sub-assembly kept", [s.name for s in app._assembly.subassemblies] == ["Motor_Unit"])
    check("bolts detected as fasteners",
          sum(p.geometry.is_fastener for p in parts) == 4)
    check("liaison matrix reached the app", app._liaison is not None)
    check("BOM table filled", len(_rows(app.dfma_tab.bom_panel.table)) == 9)
    _click_button(app.dfma_tab, "Run DFMA")
    return lambda: app._result is not None

def after_dfma():
    check("DFMA ran", app._result is not None)
    check("DFA index within 0–100 %", 0 < app._result.dfa_index <= 1.0, app._result.dfa_index)
    check("warnings listed", len(_rows(app.dfma_tab.warning_panel.wtree)) > 0)
    _click_button(app.seq_tab, "Generate")
    return lambda: app._plan is not None

def after_seq():
    names[:] = [seq_tab.table.item(i, "values")[1] for i in _rows(seq_tab.table)]
    check("sequence table shows all parts", len(names) == 9, len(names))
    check("sequence uses part names", "Drive_Shaft" in names)
    nodes = app.graph_tab._nodes.values()
    check("graph keeps DFMA colours after plan", any(n["severity"] != "OK" for n in nodes))
    xs = [n["x"] for n in nodes]
    check("graph laid out (not collapsed)", max(xs) - min(xs) > 50, f"{min(xs):.0f}..{max(xs):.0f}")
    return None

def _click_button(root, text):
    from tkinter import ttk
    for w in root.winfo_children():
        if isinstance(w, (ttk.Button, tk.Button)) and text.lower() in str(w.cget("text")).lower():
            w.invoke(); return True
        if _click_button(w, text):
            return True
    return False

_run(app, [load, after_load, after_dfma, after_seq])

# ──────────────────────────────────────────────────────────────────────────────
section("2 — clicking table rows does not freeze the UI")
app = App()
counts = {"sel": 0, "tick": 0}
app.bus.subscribe("part_selected", lambda _p: counts.__setitem__("sel", counts["sel"] + 1))

def click(tree, iid):
    tree.focus(iid); tree.selection_set(iid)    # what a mouse click does

def start_clicks():
    seq = app.seq_tab.seq_panel.table
    wt  = app.dfma_tab.warning_panel.wtree
    bom = app.dfma_tab.bom_panel.table
    click(seq, _rows(seq)[2])
    app.after(300, lambda: click(wt, _rows(wt)[1]))
    app.after(600, lambda: click(bom, _rows(bom)[0]))
    def tick(): counts["tick"] += 1; app.after(100, tick)
    tick()
    t0 = time.time()
    return lambda: time.time() - t0 > 2.0

def check_clicks():
    check("one event per click (no feedback loop)", counts["sel"] <= 5, counts["sel"])
    check("UI stayed responsive", counts["tick"] >= 10, f"{counts['tick']} ticks in 2 s")
    return None

_run(app, [load, lambda: (app._run_all(), (lambda: app._plan is not None))[1],
           start_clicks, check_clicks])

# ──────────────────────────────────────────────────────────────────────────────
section("3 — demo data does not leak into a loaded STEP file")
app = App()

def demo():
    app.load_tab._load_demo(); app._run_all(); return lambda: app._plan is not None

def load_step_after_demo():
    check("demo produced a sequence", len(_rows(app.seq_tab.seq_panel.table)) > 0)
    return load()

def after_step():
    check("old sequence cleared on load", len(_rows(app.seq_tab.seq_panel.table)) == 0)
    check("old warnings cleared on load", len(_rows(app.dfma_tab.warning_panel.wtree)) == 0)
    check("demo fasteners dropped", app._fasteners == [])
    app._run_all(); return lambda: app._plan is not None

def after_step_run():
    ids = {p.id for p in app._assembly.all_parts()} | {app._assembly.id}
    stray = {w.part_id for w in app._result.warnings} - ids
    check("no demo warnings in STEP results", not stray, sorted(stray))
    return None

_run(app, [demo, load_step_after_demo, after_step, after_step_run])

# ──────────────────────────────────────────────────────────────────────────────
section("4 — analysis errors reach the user")
import dfma.analyzer as _an
_real_analyze = _an.analyze
_an.analyze = lambda *a, **k: (_ for _ in ()).throw(RuntimeError("simulated crash"))
app = App()
_dialogs.clear()

def fail_dfma():
    app.bus.publish("run_dfma", None); t0 = time.time()
    return lambda: not app._dfma_running or time.time() - t0 > 5

def after_fail():
    check("status shows the error", "simulated crash" in app._status_var.get(), app._status_var.get())
    check("error dialog shown", any("simulated crash" in str(d) for d in _dialogs))
    check("DFMA button usable again", app._dfma_running is False)
    return None

_run(app, [load, fail_dfma, after_fail])
_an.analyze = _real_analyze
os.remove(STEP)

# ── summary ───────────────────────────────────────────────────────────────────
n_pass = sum(1 for _, ok, _ in _results if ok)
n_fail = sum(1 for _, ok, _ in _results if ok is False)
print(f"\n{'═'*64}\n  RESULTS: {n_pass}/{n_pass + n_fail} passed"
      f"{'  — all passed' if not n_fail else f'  — {n_fail} FAILED'}\n{'═'*64}")
sys.exit(1 if n_fail else 0)
