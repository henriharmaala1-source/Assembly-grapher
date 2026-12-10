"""
B-rep feature measurement for imported STEP solids (OCP backend).

Measures what the DFM rules need but a bounding box cannot give:

  wall_mm               mean wall thickness  ≈ 2·V / A  (exact for plates/shells)
  min_internal_radius   smallest concave fillet (partial cylinder / torus)
  holes                 concave full cylinders → (diameter, depth)
  sharp_internal_corners
                        vertices where three concave plane–plane edges meet:
                        a fully enclosed sharp corner that no milling setup
                        can produce (needs EDM or a corner radius)

Concavity is decided by point classification against the solid, so it does
not depend on how a CAD system orients its faces.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from ._debug import dbg


@dataclass
class BRepFeatures:
    wall_mm:                float = 0.0
    min_internal_radius:    float = 0.0          # 0 = no internal fillets found
    holes:                  list[tuple[float, float]] = field(default_factory=list)
    sharp_internal_corners: int = 0
    sharp_corner_points:    list[tuple[float, float, float]] = field(default_factory=list)

    @property
    def max_hole_depth_ratio(self) -> float:
        return max((depth / dia for dia, depth in self.holes if dia > 0), default=0.0)


def measure(solid: Any) -> BRepFeatures | None:
    """Return measured features, or None if the shape cannot be analysed."""
    try:
        return _measure(solid)
    except Exception as exc:          # never let feature analysis break an import
        dbg(f"    brep_features.measure failed: {exc}")
        return None


def _measure(solid: Any) -> BRepFeatures:
    from OCP.BRep           import BRep_Tool
    from OCP.BRepAdaptor    import BRepAdaptor_Surface, BRepAdaptor_Curve
    from OCP.BRepClass3d    import BRepClass3d_SolidClassifier
    from OCP.BRepGProp      import BRepGProp
    from OCP.GProp          import GProp_GProps
    from OCP.GeomAbs        import (GeomAbs_Cylinder, GeomAbs_Torus,
                                    GeomAbs_Plane, GeomAbs_Line)
    from OCP.TopAbs         import (TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX,
                                    TopAbs_IN, TopAbs_OUT, TopAbs_REVERSED)
    from OCP.TopExp         import TopExp, TopExp_Explorer
    from OCP.TopTools       import TopTools_IndexedDataMapOfShapeListOfShape
    from OCP.TopoDS         import TopoDS
    from OCP.gp             import gp_Pnt

    feats = BRepFeatures()

    # ── mean wall thickness ───────────────────────────────────────────────────
    vp, sp = GProp_GProps(), GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, vp)
    BRepGProp.SurfaceProperties_s(solid, sp)
    volume, area = abs(vp.Mass()), sp.Mass()
    if volume > 0 and area > 0:
        feats.wall_mm = 2.0 * volume / area

    classifier = BRepClass3d_SolidClassifier(solid)

    def state(p: Any) -> Any:
        classifier.Perform(p, 1e-7)
        return classifier.State()

    def toward(p: Any, target: Any, dist: float) -> Any:
        dx, dy, dz = target.X() - p.X(), target.Y() - p.Y(), target.Z() - p.Z()
        n = math.sqrt(dx * dx + dy * dy + dz * dz) or 1.0
        return gp_Pnt(p.X() + dx / n * dist, p.Y() + dy / n * dist, p.Z() + dz / n * dist)

    # ── curved faces: holes and internal fillets ─────────────────────────────
    # key → [radius, total arc (deg), depth]; a hole is often split in 2 faces
    cyl_groups: dict[tuple, list[float]] = {}
    exp = TopExp_Explorer(solid, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        exp.Next()
        ad = BRepAdaptor_Surface(face)
        kind = ad.GetType()
        if kind not in (GeomAbs_Cylinder, GeomAbs_Torus):
            continue
        u0, u1 = ad.FirstUParameter(), ad.LastUParameter()
        v0, v1 = ad.FirstVParameter(), ad.LastVParameter()
        p = ad.Value((u0 + u1) / 2, (v0 + v1) / 2)

        if kind == GeomAbs_Cylinder:
            cyl = ad.Cylinder()
            r = cyl.Radius()
            ax = cyl.Axis(); d = ax.Direction(); o = ax.Location()
            t = (p.X() - o.X()) * d.X() + (p.Y() - o.Y()) * d.Y() + (p.Z() - o.Z()) * d.Z()
            centre = gp_Pnt(o.X() + t * d.X(), o.Y() + t * d.Y(), o.Z() + t * d.Z())
        else:
            tor = ad.Torus()
            r = tor.MinorRadius()
            # centre of the tube cross-section nearest to p
            ax = tor.Axis(); o = ax.Location(); d = ax.Direction()
            t = (p.X() - o.X()) * d.X() + (p.Y() - o.Y()) * d.Y() + (p.Z() - o.Z()) * d.Z()
            foot = gp_Pnt(p.X() - t * d.X(), p.Y() - t * d.Y(), p.Z() - t * d.Z())
            ring = toward(o, foot, tor.MajorRadius())
            centre = gp_Pnt(ring.X() + t * d.X(), ring.Y() + t * d.Y(), ring.Z() + t * d.Z())

        if r <= 0:
            continue
        # Concave (hole / internal fillet) ⇔ just inside the surface toward the
        # centre of curvature is empty space.
        if state(toward(p, centre, min(0.05, r * 0.02))) != TopAbs_OUT:
            continue

        arc = math.degrees(abs(u1 - u0))
        if kind == GeomAbs_Torus:
            _add_radius(feats, r)
            continue
        key = (round(r, 3),
               round(abs(d.X()), 3), round(abs(d.Y()), 3), round(abs(d.Z()), 3),
               # axis position, projected to remove the along-axis component
               *(round(c, 2) for c in _axis_foot(o, d)))
        g = cyl_groups.setdefault(key, [r, 0.0, 0.0])
        g[1] += arc
        g[2] = max(g[2], abs(v1 - v0))

    for r, arc, depth in cyl_groups.values():
        if arc >= 359.0:
            feats.holes.append((2.0 * r, depth))
        else:
            _add_radius(feats, r)

    # ── sharp internal corners ───────────────────────────────────────────────
    edge_faces = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(solid, TopAbs_EDGE, TopAbs_FACE, edge_faces)

    def plane_normal(face: Any) -> tuple[float, float, float] | None:
        ad = BRepAdaptor_Surface(face)
        if ad.GetType() != GeomAbs_Plane:
            return None
        n = ad.Plane().Axis().Direction()
        s = -1.0 if face.Orientation() == TopAbs_REVERSED else 1.0
        return (s * n.X(), s * n.Y(), s * n.Z())

    concave_edges = []
    for i in range(1, edge_faces.Extent() + 1):
        edge = TopoDS.Edge_s(edge_faces.FindKey(i))
        faces = list(edge_faces.FindFromIndex(i))
        if len(faces) != 2:
            continue
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() != GeomAbs_Line:
            continue
        n1 = plane_normal(TopoDS.Face_s(faces[0]))
        n2 = plane_normal(TopoDS.Face_s(faces[1]))
        if n1 is None or n2 is None:
            continue
        if abs(n1[0] * n2[0] + n1[1] * n2[1] + n1[2] * n2[2]) > 0.999:
            continue          # coplanar / tangent split, not a corner
        m = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2)
        eps = 0.01
        # Concave edge ⇔ stepping off it along (n1 − n2) stays inside material
        q = gp_Pnt(m.X() + eps * (n1[0] - n2[0]),
                   m.Y() + eps * (n1[1] - n2[1]),
                   m.Z() + eps * (n1[2] - n2[2]))
        if state(q) == TopAbs_IN:
            concave_edges.append(edge)

    if concave_edges:
        vertex_edges = TopTools_IndexedDataMapOfShapeListOfShape()
        TopExp.MapShapesAndAncestors_s(solid, TopAbs_VERTEX, TopAbs_EDGE, vertex_edges)
        for i in range(1, vertex_edges.Extent() + 1):
            n = sum(1 for e in vertex_edges.FindFromIndex(i)
                    if any(e.IsSame(c) for c in concave_edges))
            if n >= 3:
                feats.sharp_internal_corners += 1
                v = BRep_Tool.Pnt_s(TopoDS.Vertex_s(vertex_edges.FindKey(i)))
                feats.sharp_corner_points.append((v.X(), v.Y(), v.Z()))

    return feats


def _add_radius(feats: BRepFeatures, r: float) -> None:
    if feats.min_internal_radius == 0 or r < feats.min_internal_radius:
        feats.min_internal_radius = r


def _axis_foot(o: Any, d: Any) -> tuple[float, float, float]:
    """Point of the axis line closest to the origin (identifies the axis)."""
    t = o.X() * d.X() + o.Y() * d.Y() + o.Z() * d.Z()
    return (o.X() - t * d.X(), o.Y() - t * d.Y(), o.Z() - t * d.Z())
