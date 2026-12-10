"""
step_importer.py — parse STEP AP214 / AP242 assemblies via pythonOCC or OCP.

Supports two OCC Python backends (tried in order):
  1. OCP  — cadquery-ocp (pip install cadquery)
  2. OCC  — pythonocc-core (conda install -c conda-forge pythonocc-core)

Extracted data
──────────────
  • Individual solid bodies from the STEP file
  • Bounding box → Geometry (length, width, height in mm)
  • Volume → mass_grams estimate (requires a density map or defaults to steel)
  • Shape objects stored in ImportResult.shapes for downstream collision checks

Mate / contact data
───────────────────
  STEP AP214 does NOT carry constraint/mate information.
  The returned LiaisonMatrix is populated via bounding-box proximity;
  you may need to prune false positives or add contacts manually.

Usage
─────
    from assembly_graph.importers import load_assembly
    result = load_assembly("my_part.step")
"""

from __future__ import annotations

# ── arm faulthandler BEFORE any OCC/OCP imports ───────────────────────────────
from assembly_graph.importers._debug import dbg

dbg("step_importer.py: module loading...")

import re
from pathlib import Path
from typing import Any, Callable

from dfma.models.part import (
    Assembly, Part, Geometry,
    ManufacturingProcess, Material,
)
from assembly_graph.liaison_matrix import LiaisonMatrix
from .base    import ImportResult, ImportError, PartPose
from .mappings import map_process_from_geometry


# ── OCC/OCP backend — try OCP (cadquery-ocp) first, then pythonocc-core ───────

_OCC_AVAILABLE = False
_OCC_ERROR     = ""
_OCC_BACKEND   = ""   # "ocp" or "occ"

# These callables wrap the one API difference between backends:
#   OCP  uses class-level static methods: BRepBndLib.Add_s(shape, box)
#   OCC  uses module-level singletons:    brepbndlib.Add(shape, box)
_brepbndlib_add:    Callable | None = None
_brepgprop_volume:  Callable | None = None

dbg("step_importer.py: trying OCP backend...")
try:
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopExp       import TopExp_Explorer
    from OCP.TopAbs       import TopAbs_SOLID
    from OCP.BRepBndLib   import BRepBndLib  as _BRepBndLib
    from OCP.Bnd          import Bnd_Box
    from OCP.BRepGProp    import BRepGProp   as _BRepGProp
    from OCP.GProp        import GProp_GProps
    from OCP.BRepCheck    import BRepCheck_Analyzer

    def _brepbndlib_add(shape: Any, box: Any) -> None:   # type: ignore[misc]
        _BRepBndLib.Add_s(shape, box)

    def _brepgprop_volume(shape: Any, props: Any) -> None:  # type: ignore[misc]
        _BRepGProp.VolumeProperties_s(shape, props)

    _OCC_AVAILABLE = True
    _OCC_BACKEND   = "ocp"
    dbg("step_importer.py: OCP backend loaded OK (cadquery-ocp)")

except ImportError as _ocp_err:
    dbg(f"step_importer.py: OCP not available ({_ocp_err}), trying OCC...")
    try:
        from OCC.Core.STEPControl import STEPControl_Reader   # type: ignore[no-redef]
        from OCC.Core.TopExp       import TopExp_Explorer     # type: ignore[no-redef]
        from OCC.Core.TopAbs       import TopAbs_SOLID        # type: ignore[no-redef]
        from OCC.Core.BRepBndLib   import brepbndlib  as _brepbndlib
        from OCC.Core.Bnd          import Bnd_Box             # type: ignore[no-redef]
        from OCC.Core.BRepGProp    import brepgprop   as _brepgprop
        from OCC.Core.GProp        import GProp_GProps        # type: ignore[no-redef]
        from OCC.Core.BRepCheck    import BRepCheck_Analyzer  # type: ignore[no-redef]

        def _brepbndlib_add(shape: Any, box: Any) -> None:   # type: ignore[misc]
            _brepbndlib.Add(shape, box)

        def _brepgprop_volume(shape: Any, props: Any) -> None:  # type: ignore[misc]
            _brepgprop.VolumeProperties(shape, props)

        _OCC_AVAILABLE = True
        _OCC_BACKEND   = "occ"
        dbg("step_importer.py: OCC backend loaded OK (pythonocc-core)")

    except ImportError as _occ_err:
        _OCC_ERROR = f"OCP: {_ocp_err} | OCC: {_occ_err}"
        dbg(f"step_importer.py: neither backend available — {_OCC_ERROR}")

# Keep backward-compat alias so load_tab.py can still import _dbg from here.
_dbg = dbg


# ── default density table (g/mm³) ─────────────────────────────────────────────

_DEFAULT_DENSITIES: dict[str, float] = {
    "steel":    7.85e-3,
    "stainless":8.00e-3,
    "iron":     7.87e-3,
    "alumin":   2.70e-3,
    "copper":   8.96e-3,
    "brass":    8.50e-3,
    "bronze":   8.80e-3,
    "titanium": 4.51e-3,
    "zinc":     7.13e-3,
    "abs":      1.05e-3,
    "nylon":    1.14e-3,
    "pp":       0.90e-3,
    "pe":       0.95e-3,
    "pvc":      1.38e-3,
    "rubber":   1.20e-3,
    "epdm":     1.25e-3,
    "default":  7.85e-3,
}


def _lookup_density(material_name: str, density_map: dict[str, float]) -> float:
    merged = {**_DEFAULT_DENSITIES, **(density_map or {})}
    lower  = material_name.lower()
    for key, rho in merged.items():
        if key != "default" and key in lower:
            return rho
    return merged.get("default", 7.85e-3)


# ── public entry point ────────────────────────────────────────────────────────

def import_step(
    path: str,
    density_map:    dict[str, float] | None = None,
    infer_contacts: bool = True,
    contact_gap_mm: float = 0.1,
) -> ImportResult:
    """
    Import a STEP AP214 / AP242 file.

    Supports both the OCP backend (cadquery-ocp, pip install cadquery)
    and the OCC backend (pythonocc-core, conda install pythonocc-core).

    Parameters
    ----------
    path            : path to the .step / .stp file
    density_map     : maps keyword → g/mm³ (substring match, case-insensitive)
    infer_contacts  : if True, infer contacts from bounding-box proximity
    contact_gap_mm  : clearance threshold for proximity-based contact inference
    """
    dbg("=" * 60)
    dbg(f"import_step called: path={path}  backend={_OCC_BACKEND!r}")

    if not _OCC_AVAILABLE:
        raise ImportError(
            "No OCC backend found. Install one of:\n"
            "  pip install cadquery          (recommended — OCP backend)\n"
            "  conda install -c conda-forge pythonocc-core  (OCC backend)\n"
            f"\nDetected error: {_OCC_ERROR}"
        )

    p = Path(path)
    if not p.exists():
        raise ImportError(f"File not found: {path}")

    dbg(f"  file size: {p.stat().st_size} bytes")
    warnings: list[str] = []

    # ── read bodies: XCAF (names + hierarchy) first, plain reader as fallback ─
    bodies: list[tuple[str, Any, tuple[str, ...]]] = []
    if _OCC_BACKEND == "ocp":
        try:
            bodies = _read_bodies_xcaf(str(p), warnings)
        except Exception as exc:
            dbg(f"  XCAF read failed, falling back to STEPControl_Reader: {exc}")
            bodies = []
    if not bodies:
        bodies = _read_bodies_plain(str(p), path, warnings)

    # ── build parts ───────────────────────────────────────────────────────────
    assembly = Assembly(id="ROOT", name=p.stem)
    subasm_by_path: dict[tuple[str, ...], Assembly] = {(): assembly}
    poses:  dict[str, PartPose] = {}
    shapes: dict[str, Any]      = {}
    bboxes: dict[str, tuple]    = {}
    counter = 0

    for name, solid, sub_path in bodies:
        counter += 1
        part_id = f"P{counter:04d}"
        name    = name or f"Part_{counter}"
        bbox_mm = _compute_bbox_mm(solid, counter)
        geom    = _bbox_to_geometry(solid, bbox_mm, density_map or {}, counter)
        geom.is_fastener = _looks_like_fastener(name)
        _apply_brep_features(geom, solid)

        dbg(f"  [{counter}]   name={name!r}  L={geom.length} W={geom.width} H={geom.height}  mass={geom.mass_grams}g")

        proc = map_process_from_geometry(
            Material.UNKNOWN,
            geom.min_wall_thickness,
            geom.tolerance,
            geom.draft_angle,
            geom.is_fastener,
        )

        _subassembly_for(sub_path, subasm_by_path).parts.append(Part(
            id=part_id, name=name,
            geometry=geom, material=Material.UNKNOWN, process=proc,
        ))
        shapes[part_id] = solid
        bboxes[part_id] = bbox_mm
        # Store bbox centre as world-space position so AABB collision
        # checking works correctly on multi-body STEP assemblies.
        xmn, ymn, zmn, xmx, ymx, zmx = bbox_mm
        poses[part_id] = PartPose(
            part_id=part_id,
            position=(
                (xmn + xmx) / 2.0,
                (ymn + ymx) / 2.0,
                (zmn + zmx) / 2.0,
            ),
        )

    if counter == 0:
        raise ImportError(
            f"No solid bodies found in '{path}'.\n"
            "The file may contain only surfaces, wireframes, or assembly references."
        )

    warnings.insert(0,
        f"Loaded {counter} body/bodies via {_OCC_BACKEND.upper()} backend."
    )

    # ── build liaison matrix ──────────────────────────────────────────────────
    dbg("LiaisonMatrix + contact inference...")
    part_ids = [pt.id for pt in assembly.all_parts()]
    liaison  = LiaisonMatrix(part_ids)

    if infer_contacts:
        _infer_contacts_from_aabb(poses, bboxes, liaison, contact_gap_mm, warnings)

    result = ImportResult(
        assembly=assembly,
        liaison=liaison,
        poses=poses,
        shapes=shapes,
        warnings=warnings,
        source="step",
    )
    dbg("import_step COMPLETE")
    return result


# ── body extraction ────────────────────────────────────────────────────────────

# Names STEP writers emit when the CAD model carried none.
_PLACEHOLDER_NAME = re.compile(
    r"^(\d+|=>\[.*\]|open cascade step translator.*|nauo\d*|(solid|body|compound|shell|face|brep|manifold_solid_brep|shape)[ _-]?\d*)$",
    re.IGNORECASE,
)
_FASTENER_NAME = re.compile(
    r"bolt|screw|\bnut\b|^nut|washer|rivet|stud|dowel|\bpin\b|^pin|"
    r"\bm\d{1,2}\b|^m\d{1,2}[ x_-]|din\s?9\d\d|iso\s?4\d{3}|iso\s?7\d{3}|clip",
    re.IGNORECASE,
)


def _clean_name(name: str) -> str:
    name = (name or "").strip()
    return "" if _PLACEHOLDER_NAME.match(name) else name


def _looks_like_fastener(name: str) -> bool:
    return bool(_FASTENER_NAME.search(name or ""))


def _subassembly_for(
    sub_path: tuple[str, ...],
    by_path: dict[tuple[str, ...], Assembly],
) -> Assembly:
    """Return (creating as needed) the nested Assembly for a STEP sub-assembly path."""
    if sub_path in by_path:
        return by_path[sub_path]
    parent = _subassembly_for(sub_path[:-1], by_path)
    leaf = sub_path[-1]
    name = leaf[0] if isinstance(leaf, tuple) else leaf
    sub = Assembly(id=f"SA{len(by_path):03d}", name=name or f"Subassembly_{len(by_path)}")
    parent.subassemblies.append(sub)
    by_path[sub_path] = sub
    return sub


def _bodies_in(shape: Any) -> tuple[list[Any], bool]:
    """Solids in a shape; if it has none, its free shells (surface bodies)."""
    from OCP.TopAbs import TopAbs_SHELL
    found = []
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        if not exp.Current().IsNull():
            found.append(exp.Current())
        exp.Next()
    if found:
        return found, False
    exp = TopExp_Explorer(shape, TopAbs_SHELL)
    while exp.More():
        if not exp.Current().IsNull():
            found.append(exp.Current())
        exp.Next()
    return found, True


def _read_bodies_xcaf(
    path: str, warnings: list[str],
) -> list[tuple[str, Any, tuple[str, ...]]]:
    """
    Walk the STEP product structure (NEXT_ASSEMBLY_USAGE_OCCURRENCE tree) via
    XCAF, returning (instance name, placed body, sub-assembly path) per body.
    Shared parts placed several times (e.g. 4× the same bolt) yield one body
    per placement, each moved to its world location.
    """
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDocStd        import TDocStd_Document
    from OCP.TCollection    import TCollection_ExtendedString
    from OCP.XCAFDoc        import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
    from OCP.TDF            import TDF_LabelSequence, TDF_Label
    from OCP.TDataStd       import TDataStd_Name
    from OCP.TopLoc         import TopLoc_Location
    from OCP.IFSelect       import IFSelect_RetDone

    dbg("STEPCAFControl_Reader (XCAF) ...")
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise ImportError(
            f"Could not read STEP file '{path}'.\n"
            "The file may be corrupt or use an unsupported STEP dialect."
        )
    reader.Transfer(doc)
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def label_name(label: Any) -> str:
        attr = TDataStd_Name()
        if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
            return attr.Get().ToExtString()
        return ""

    bodies: list[tuple[str, Any, tuple]] = []
    n_surface = 0
    n_instances = 0

    def components(label: Any) -> list[tuple[Any, Any, str]]:
        """(component label, referred label, component name) per component."""
        comps = TDF_LabelSequence()
        XCAFDoc_ShapeTool.GetComponents_s(label, comps, False)
        out = []
        for i in range(1, comps.Length() + 1):
            comp = comps.Value(i)
            ref  = TDF_Label()
            XCAFDoc_ShapeTool.GetReferredShape_s(comp, ref)
            out.append((comp, ref, _clean_name(label_name(comp)) or _clean_name(label_name(ref))))
        return out

    def is_part(label: Any) -> bool:
        """
        A product whose components are only unnamed bodies is one part, not a
        sub-assembly: NX and Pro/E write every part this way ("SOLID",
        "=>[0:1:1:2]" components under a named product).
        """
        if not XCAFDoc_ShapeTool.IsAssembly_s(label):
            return True
        return all(not XCAFDoc_ShapeTool.IsAssembly_s(ref) and not name
                   for _c, ref, name in components(label))

    def emit(name: str, found: list, sub_path: tuple) -> None:
        for k, body in enumerate(found, start=1):
            label_ = name if len(found) == 1 or not name else f"{name} (body {k})"
            bodies.append((label_, body, sub_path))

    def leaf_bodies(label: Any, loc: Any) -> list:
        nonlocal n_surface
        shape = XCAFDoc_ShapeTool.GetShape_s(label)
        if shape.IsNull():
            return []
        found, is_surface = _bodies_in(shape.Moved(loc))
        n_surface += len(found) if is_surface else 0
        return found

    def walk(label: Any, loc: Any, sub_path: tuple, inst_name: str) -> None:
        nonlocal n_instances
        name = inst_name or _clean_name(label_name(label))
        if not XCAFDoc_ShapeTool.IsAssembly_s(label):
            emit(name, leaf_bodies(label, loc), sub_path)
            return
        if is_part(label):
            found = []
            for comp, ref, _n in components(label):
                found += leaf_bodies(ref, loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(comp)))
            emit(name, found, sub_path)
            return
        for comp, ref, child_name in components(label):
            child_loc  = loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(comp))
            child_path = sub_path
            if not is_part(ref):
                # one sub-assembly per placed instance (a sub-assembly used
                # 3× in the file gives 3 sub-assemblies, not one merged one)
                n_instances += 1
                child_path = sub_path + ((child_name or f"Subassembly_{n_instances}", n_instances),)
            walk(ref, child_loc, child_path, child_name)

    roots = TDF_LabelSequence()
    shape_tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        root = roots.Value(i)
        # The top-level assembly is the file itself — its parts go at ROOT level.
        walk(root, TopLoc_Location(), (), _clean_name(label_name(root)))

    if n_surface:
        warnings.append(
            f"{n_surface} surface body/bodies (no closed solid) imported; "
            "their mass and volume are estimates."
        )
    dbg(f"  XCAF: {len(bodies)} body/bodies")
    return bodies


def _read_bodies_plain(
    path: str, display_path: str, warnings: list[str],
) -> list[tuple[str, Any, tuple[str, ...]]]:
    """Fallback: flat list of solids via STEPControl_Reader (no names/hierarchy)."""
    dbg("STEPControl_Reader().ReadFile()...")
    reader = STEPControl_Reader()
    status = reader.ReadFile(path)
    # Status is an enum in OCP, an int in OCC — check both ways
    ok = (status == 1) or (hasattr(status, 'name') and 'Done' in status.name)
    if not ok:
        raise ImportError(
            f"STEPControl_Reader failed (status={status}) reading '{display_path}'.\n"
            "The file may be corrupt or use an unsupported STEP dialect."
        )
    reader.TransferRoots()
    compound = reader.OneShape()
    if compound.IsNull():
        raise ImportError(f"STEP file produced no geometry: '{display_path}'")

    bodies = []
    explorer = TopExp_Explorer(compound, TopAbs_SOLID)
    while explorer.More():
        if not explorer.Current().IsNull():
            bodies.append(("", explorer.Current(), ()))
        explorer.Next()
    return bodies


# ── geometry helpers ──────────────────────────────────────────────────────────

def _apply_brep_features(geom: Geometry, solid: Any) -> None:
    """Replace bounding-box guesses with values measured on the B-rep."""
    if _OCC_BACKEND != "ocp":
        return
    from .brep_features import measure
    feats = measure(solid)
    if feats is None:
        return
    if feats.wall_mm > 0:
        geom.min_wall_thickness = round(min(geom.min_wall_thickness or feats.wall_mm,
                                            feats.wall_mm), 3)
    geom.fillet_radius          = round(feats.min_internal_radius, 3)
    geom.hole_count             = len(feats.holes)
    geom.max_hole_depth_ratio   = round(feats.max_hole_depth_ratio, 2)
    geom.sharp_internal_corners = feats.sharp_internal_corners


def _is_shape_valid(shape: Any) -> bool:
    """True if BRepCheck_Analyzer passes. Errors treated as invalid."""
    try:
        return bool(BRepCheck_Analyzer(shape).IsValid())
    except Exception as exc:
        dbg(f"    BRepCheck_Analyzer: {exc}")
        return False


def _compute_bbox_mm(
    shape: Any, idx: int = 0,
) -> tuple[float, float, float, float, float, float]:
    """Return (xmin,ymin,zmin,xmax,ymax,zmax) in mm."""
    try:
        box = Bnd_Box()
        dbg(f"    [{idx}] brepbndlib_add...")
        _brepbndlib_add(shape, box)  # type: ignore[misc]
        dbg(f"    [{idx}] brepbndlib_add OK  IsVoid={box.IsVoid()}")
        if box.IsVoid():
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        return tuple(box.Get())  # type: ignore[return-value]
    except Exception as exc:
        dbg(f"    [{idx}] _compute_bbox_mm: {exc}")
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def _bbox_to_geometry(
    shape: Any,
    bbox_mm: tuple,
    density_map: dict[str, float],
    idx: int = 0,
) -> Geometry:
    xmn, ymn, zmn, xmx, ymx, zmx = bbox_mm
    length = max(xmx - xmn, 0.0)
    width  = max(ymx - ymn, 0.0)
    height = max(zmx - zmn, 0.0)

    # Default: half of bounding-box volume (conservative hollow estimate)
    volume_mm3 = length * width * height * 0.5

    if shape is not None:
        dbg(f"    [{idx}] shape validity check...")
        valid = _is_shape_valid(shape)
        dbg(f"    [{idx}]   valid={valid}")
        if valid:
            try:
                props = GProp_GProps()
                dbg(f"    [{idx}] VolumeProperties_s...")
                _brepgprop_volume(shape, props)  # type: ignore[misc]
                volume_mm3 = abs(props.Mass())
                dbg(f"    [{idx}]   volume={volume_mm3:.3f} mm³")
            except Exception as exc:
                dbg(f"    [{idx}] VolumeProperties: {exc}")

    density = _lookup_density("", density_map)
    mass_g  = volume_mm3 * density
    min_dim = min((d for d in (length, width, height) if d > 0), default=0)

    return Geometry(
        length=round(length, 3),
        width=round(width,   3),
        height=round(height, 3),
        min_wall_thickness=round(min_dim / 2.0, 3),
        mass_grams=round(mass_g, 3),
        tolerance=0.1,
    )


# ── proximity-based contact inference ─────────────────────────────────────────

def _infer_contacts_from_aabb(
    poses:    dict[str, PartPose],
    bboxes:   dict[str, tuple],
    liaison:  LiaisonMatrix,
    gap_mm:   float,
    warnings: list[str],
) -> None:
    ids   = list(bboxes.keys())
    added = 0
    for i in range(len(ids)):
        for j in range(i + 1, len(ids)):
            a, b = ids[i], ids[j]
            if not liaison.has_contact(a, b) and _aabb_overlap(bboxes[a], bboxes[b], gap_mm):
                try:
                    liaison.add_contact(a, b, contact_type="face", strength="rigid")
                    added += 1
                except KeyError:
                    pass
    if added:
        warnings.append(
            f"Inferred {added} liaison contact(s) from bounding-box proximity "
            f"(gap ≤ {gap_mm} mm). Review and remove false positives."
        )


def _aabb_overlap(
    a: tuple[float, float, float, float, float, float],
    b: tuple[float, float, float, float, float, float],
    gap: float,
) -> bool:
    for i in range(3):
        if a[i + 3] + gap < b[i] or b[i + 3] + gap < a[i]:
            return False
    return True
