"""
test_brep_features.py — checks the B-rep measurements the DFM rules rely on
(wall thickness, holes, internal fillet radius, sharp internal corners)
against parts with known answers, and that the rules fire on them.

Run:
    python test_brep_features.py
"""

from __future__ import annotations
import os, sys, tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

_results: list[bool] = []

def check(name, cond, detail=""):
    _results.append(bool(cond))
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))

try:
    import cadquery as cq
    from assembly_graph.importers.brep_features import measure
except ImportError as exc:
    print(f"  [SKIP] B-rep feature tests — {exc}")
    sys.exit(0)

from assembly_graph.importers import load_assembly
from dfma.analyzer import analyze

block = lambda x, y, z: cq.Workplane("XY").box(x, y, z)

f = measure(block(100, 100, 3).val().wrapped)
check("3 mm plate → wall ≈ 3 mm", 2.5 < f.wall_mm < 3.2, f"{f.wall_mm:.2f}")

f = measure(block(40, 40, 50).faces(">Z").workplane().hole(10).val().wrapped)
check("Ø10 through hole found", [(round(d), round(l)) for d, l in f.holes] == [(10, 50)], f.holes)

f = measure(block(40, 40, 60).faces(">Z").workplane().hole(6, 45).val().wrapped)
check("blind hole depth ratio 7.5", abs(f.max_hole_depth_ratio - 7.5) < 0.1, f.max_hole_depth_ratio)

sharp_pocket = block(60, 60, 30).faces(">Z").workplane().rect(30, 30).cutBlind(-15)
f = measure(sharp_pocket.val().wrapped)
check("sharp pocket → 4 sharp internal corners", f.sharp_internal_corners == 4, f.sharp_internal_corners)
check("sharp pocket → no internal fillet", f.min_internal_radius == 0)

round_pocket = block(60, 60, 30).cut(block(30, 30, 16).edges("|Z").fillet(3).translate((0, 0, 7.5)))
f = measure(round_pocket.val().wrapped)
check("R3 pocket → internal radius 3", abs(f.min_internal_radius - 3) < 1e-3, f.min_internal_radius)
check("R3 pocket → no sharp corners", f.sharp_internal_corners == 0, f.sharp_internal_corners)

f = measure(block(60, 40, 30).cut(block(30, 40, 15).translate((15, 0, 7.5))).val().wrapped)
check("open step (L-notch) → no sharp corners", f.sharp_internal_corners == 0, f.sharp_internal_corners)

shaft = cq.Workplane("XY").circle(10).extrude(50)
f = measure(shaft.val().wrapped)
check("convex shaft is not a hole", f.holes == [] and f.min_internal_radius == 0, f.holes)

# ── through the importer and rules ───────────────────────────────────────────
fd, path = tempfile.mkstemp(suffix=".step"); os.close(fd)
deep = block(30, 30, 120).faces(">Z").workplane().hole(8, 100)
asm = cq.Assembly(name="Test").add(sharp_pocket, name="Pocket_Block") \
                              .add(deep, name="Manifold", loc=cq.Location((100, 0, 0)))
asm.export(path) if hasattr(asm, "export") else asm.save(path)
result = load_assembly(path)
os.remove(path)
parts = {p.name: p for p in result.assembly.all_parts()}
check("imported geometry carries sharp corners",
      parts["Pocket_Block"].geometry.sharp_internal_corners == 4)
rules = {(w.rule_id, w.part_id) for w in analyze(result.assembly).warnings}
check("DFM-008 flags the sharp pocket", ("DFM-008", parts["Pocket_Block"].id) in rules)
check("DFM-007 flags the 12.5×D hole", ("DFM-007", parts["Manifold"].id) in rules)

n_fail = _results.count(False)
print(f"\n  RESULTS: {len(_results) - n_fail}/{len(_results)} passed"
      + ("  — all passed" if not n_fail else f"  — {n_fail} FAILED"))
sys.exit(1 if n_fail else 0)
