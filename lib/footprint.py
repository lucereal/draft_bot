"""Shape-agnostic Footprint contract (Layer 1) supporting Tiers 1, 2, and 3.

Implements the 6-method contract from modular_3d_printing_theory.md (Block 1):
  1. outer_face()         -> closed 2D build123d Face on Z=0
  2. inner_cavity(wall_t) -> offset(outer_face, -wall_t)
  3. seam_midline(wall_t) -> outer Wire of offset(outer_face, -wall_t / 2)
  4. fastener_sites(...)  -> list[(x, y)] bolt locations
  5. wall_location(anc)   -> outward-facing Location on any wall (+Z outward, +Y up)
  6. bbox()               -> (min_x, min_y, max_x, max_y)

Supported YAML tiers:
  Tier 1 (primitives): rect, pill, circle, polygon (supports size: auto)
  Tier 2 (2D CSG)    : hull, union
  Tier 3 (external)  : svg, dxf
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from build123d import (
    BuildSketch,
    Circle,
    Edge,
    Face,
    GeomType,
    Kind,
    Location,
    Locations,
    Plane,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    SlotOverall,
    Vector,
    Wire,
    import_dxf,
    import_svg,
    make_face,
    make_hull,
    offset,
)

from .contracts import Contracts, load_contracts


@dataclass(frozen=True)
class WallAnchor:
    """Resolved anchor on a Footprint perimeter wall."""
    location: Location       # origin on outer wall at Z=0; +Z outward, +Y world +Z
    point: tuple[float, float]
    normal: tuple[float, float]
    tangent: tuple[float, float]
    is_curved: bool
    edge_index: int


def _snap_up(val: float, quantum: float = 5.0) -> float:
    return math.ceil(val / quantum - 1e-9) * quantum


def _ensure_single_face(shape, label: str) -> Face:
    faces = shape.faces() if hasattr(shape, "faces") else [shape]
    if not faces:
        raise ValueError(f"{label}: produced empty 2D region")
    if len(faces) > 1:
        # Fuse coplanar overlapping faces if possible
        fused = faces[0]
        for other in faces[1:]:
            fused = fused + other
        faces = fused.faces() if hasattr(fused, "faces") else [fused]
    if len(faces) != 1:
        raise ValueError(
            f"{label}: expected 1 connected 2D region, got {len(faces)}"
        )
    f = faces[0]
    # Guarantee outward +Z normal on XY plane
    if f.normal_at().Z < 0:
        f = -f
    return f


def _extract_outer_wire(face: Face) -> Wire:
    return face.outer_wire()


def _sample_wire_points(wire: Wire, count: int) -> list[tuple[float, float]]:
    pts = []
    for i in range(count):
        p = wire.position_at(i / count)
        pts.append((float(p.X), float(p.Y)))
    return pts


def _make_primitive_face(spec: dict[str, Any], contracts: Contracts,
                         fastener_tier: str,
                         required_bbox: tuple[float, float] | None = None) -> Face:
    kind = spec["kind"]
    at = spec.get("at", [0.0, 0.0])
    tx, ty = float(at[0]), float(at[1])
    rot = float(spec.get("rotation", 0.0))

    with BuildSketch(Plane.XY) as sk:
        with Locations((tx, ty)):
            if kind == "rect":
                if spec.get("size") == "auto":
                    if required_bbox is None:
                        raise ValueError("rect with size='auto' requires required_bbox")
                    margin = float(spec.get("margin", 6.0))
                    w = _snap_up(required_bbox[0] + 2.0 * margin, 5.0)
                    h = _snap_up(required_bbox[1] + 2.0 * margin, 5.0)
                else:
                    w = float(spec["w"])
                    h = float(spec["h"])
                default_r = contracts.corner_radius_for_tier(fastener_tier)
                r = float(spec.get("r", default_r))
                r = min(r, min(w, h) / 2.0 - 0.1)
                if r > 0.01:
                    RectangleRounded(w, h, r, rotation=rot)
                else:
                    Rectangle(w, h, rotation=rot)

            elif kind == "pill":
                if spec.get("size") == "auto":
                    if required_bbox is None:
                        raise ValueError("pill with size='auto' requires required_bbox")
                    margin = float(spec.get("margin", 6.0))
                    h = _snap_up(required_bbox[1] + 2.0 * margin, 5.0)
                    w = _snap_up(max(h + 5.0, required_bbox[0] + 2.0 * margin), 5.0)
                else:
                    w = float(spec["w"])
                    h = float(spec["h"])
                if w < h:
                    SlotOverall(h, w, rotation=rot + 90.0)
                else:
                    SlotOverall(w, h, rotation=rot)

            elif kind == "circle":
                if spec.get("size") == "auto":
                    if required_bbox is None:
                        raise ValueError("circle with size='auto' requires required_bbox")
                    margin = float(spec.get("margin", 6.0))
                    diag = math.hypot(required_bbox[0], required_bbox[1])
                    d = _snap_up(diag + 2.0 * margin, 5.0)
                elif "d" in spec:
                    d = float(spec["d"])
                else:
                    d = 2.0 * float(spec["r"])
                Circle(d / 2.0)

            elif kind == "polygon":
                sides = int(spec["sides"])
                if sides < 3:
                    raise ValueError(f"polygon sides must be >= 3, got {sides}")
                if "d" in spec:
                    r = float(spec["d"]) / 2.0
                elif "flat_to_flat" in spec:
                    f2f = float(spec["flat_to_flat"])
                    r = (f2f / 2.0) / math.cos(math.pi / sides)
                else:
                    r = float(spec["r"])
                RegularPolygon(radius=r, side_count=sides, rotation=rot)
            else:
                raise ValueError(f"Unsupported primitive footprint kind: {kind!r}")
    return _ensure_single_face(sk.sketch, f"Footprint({kind})")


def _build_face_from_spec(spec: dict[str, Any], contracts: Contracts,
                          fastener_tier: str, base_dir: Path | None,
                          required_bbox: tuple[float, float] | None) -> Face:
    kind = spec["kind"]
    if kind in ("rect", "pill", "circle", "polygon"):
        return _make_primitive_face(spec, contracts, fastener_tier, required_bbox)

    if kind == "hull":
        children = spec.get("shapes", [])
        if len(children) < 2:
            raise ValueError("hull footprint requires at least 2 shapes")
        edges = []
        for ch in children:
            cf = _build_face_from_spec(ch, contracts, fastener_tier, base_dir, None)
            edges.extend(cf.edges())
        return _ensure_single_face(make_hull(edges), "Footprint(hull)")

    if kind == "union":
        children = spec.get("shapes", [])
        if len(children) < 2:
            raise ValueError("union footprint requires at least 2 shapes")
        acc = _build_face_from_spec(children[0], contracts, fastener_tier, base_dir, None)
        for ch in children[1:]:
            acc = acc + _build_face_from_spec(ch, contracts, fastener_tier, base_dir, None)
        return _ensure_single_face(acc, "Footprint(union)")

    if kind in ("svg", "dxf"):
        raw_path = Path(spec["path"])
        fpath = raw_path if raw_path.is_absolute() else ((base_dir or Path.cwd()) / raw_path)
        if not fpath.exists():
            raise FileNotFoundError(f"Footprint {kind} file not found: {fpath}")
        scale = float(spec.get("scale", 1.0))
        if kind == "svg":
            imported = import_svg(str(fpath))
            # import_svg may return ShapeList of Faces/Wires
            faces = list(imported.faces()) if hasattr(imported, "faces") else []
            if not faces:
                wires = list(imported.wires()) if hasattr(imported, "wires") else []
                faces = [make_face(w) for w in wires if w.is_closed]
        else:
            imported = import_dxf(str(fpath))
            faces = list(imported.faces()) if hasattr(imported, "faces") else []
            if not faces:
                wires = list(imported.wires()) if hasattr(imported, "wires") else []
                faces = [make_face(w) for w in wires if w.is_closed]
        if not faces:
            raise ValueError(f"No closed 2D loop found in {fpath}")
        # Choose largest outer face by area
        face = max(faces, key=lambda f: f.area)
        if abs(scale - 1.0) > 1e-9:
            face = face.scale(scale)
        if spec.get("center", True):
            bb = face.bounding_box()
            cx = (bb.min.X + bb.max.X) / 2.0
            cy = (bb.min.Y + bb.max.Y) / 2.0
            face = face.moved(Location((-cx, -cy, 0.0)))
        return _ensure_single_face(face, f"Footprint({kind})")

    raise ValueError(f"Unknown footprint kind: {kind!r}")


@dataclass
class Footprint:
    """Shape-agnostic 2D enclosure footprint obeying the 6-method contract."""
    _face: Face
    kind: str
    spec: dict[str, Any] = field(default_factory=dict)
    fastener_tier: str = "M3"
    contracts: Contracts = field(default_factory=load_contracts)

    # ---- Constructors -------------------------------------------------------
    @classmethod
    def from_spec(cls, spec: dict[str, Any], *,
                  fastener_tier: str = "M3",
                  contracts: Contracts | None = None,
                  base_dir: Path | None = None,
                  required_bbox: tuple[float, float] | None = None) -> "Footprint":
        c = contracts or load_contracts()
        face = _build_face_from_spec(spec, c, fastener_tier, base_dir, required_bbox)
        return cls(_face=face, kind=spec["kind"], spec=dict(spec),
                   fastener_tier=fastener_tier, contracts=c)

    @classmethod
    def from_face(cls, face: Face, *, kind: str = "custom",
                  spec: dict[str, Any] | None = None,
                  fastener_tier: str = "M3",
                  contracts: Contracts | None = None) -> "Footprint":
        return cls(
            _face=_ensure_single_face(face, f"Footprint({kind})"),
            kind=kind,
            spec=dict(spec or {"kind": kind}),
            fastener_tier=fastener_tier,
            contracts=contracts or load_contracts(),
        )

    def scaled_y(self, sy: float, *, kind_suffix: str = "_proj") -> "Footprint":
        """Return a new Footprint scaled in Y around its bbox center (used by Wedge)."""
        import OCP.gp
        from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform
        bb = self.bbox()
        cy = (bb[1] + bb[3]) / 2.0
        moved = self._face.moved(Location((0.0, -cy, 0.0)))
        trsf = OCP.gp.gp_GTrsf()
        trsf.SetVectorialPart(OCP.gp.gp_Mat(1.0, 0.0, 0.0,
                                            0.0, sy, 0.0,
                                            0.0, 0.0, 1.0))
        scaled = Face(BRepBuilderAPI_GTransform(moved.wrapped, trsf, True).Shape())
        scaled = scaled.moved(Location((0.0, cy, 0.0)))
        return Footprint.from_face(
            scaled, kind=f"{self.kind}{kind_suffix}",
            spec=self.spec, fastener_tier=self.fastener_tier,
            contracts=self.contracts,
        )

    # ---- 6-Method Shape-Agnostic Contract -----------------------------------
    def outer_face(self) -> Face:
        """1. Closed 2D outer Face on Z=0."""
        return self._face

    def inner_cavity(self, wall_t: float) -> Face:
        """2. Inward-offset 2D cavity Face: offset(outer_face, -wall_t)."""
        if wall_t <= 0:
            raise ValueError(f"wall_t must be > 0, got {wall_t}")
        res = offset(self._face, amount=-wall_t, kind=Kind.ARC)
        faces = res.faces() if hasattr(res, "faces") else [res]
        if not faces:
            raise ValueError(
                f"wall_t={wall_t:.2f} mm collapses {self.kind} footprint cavity"
            )
        return _ensure_single_face(res, f"inner_cavity(wall_t={wall_t})")

    def seam_midline(self, wall_t: float) -> Wire:
        """3. Outer Wire along offset(outer_face, -wall_t / 2)."""
        if wall_t <= 0:
            raise ValueError(f"wall_t must be > 0, got {wall_t}")
        res = offset(self._face, amount=-wall_t / 2.0, kind=Kind.ARC)
        face = _ensure_single_face(res, f"seam_midline(wall_t={wall_t})")
        return _extract_outer_wire(face)

    def fastener_sites(self, wall_t: float | None = None, *,
                       preset: str | None = None,
                       distribute: int | None = None,
                       avoid: list[tuple[tuple[float, float], float]] | None = None,
                       inset_override: float | None = None) -> list[tuple[float, float]]:
        """4. Return list of (x, y) fastener sites (auto-derived or explicit)."""
        if "bosses" in self.spec and self.spec["bosses"]:
            return [(float(p[0]), float(p[1])) for p in self.spec["bosses"]]

        p_name = preset or f"{self.fastener_tier}_std"
        p_info = self.contracts.resolve_preset(p_name)
        fast = p_info["fastener"]
        boss_od = float(fast["recommended_boss_od_mm"])
        corner_r = float(fast["footprint_corner_radius_mm"])
        wt = wall_t if wall_t is not None else self.contracts.wall_thickness("K1C_Structural")

        # Guarantee full boss_od clears inner wall cavity (wt) around all corners/curves
        default_inset = max(corner_r, wt + boss_od / 2.0 + 0.20)
        inset = float(inset_override) if inset_override is not None else default_inset

        n_dist = distribute if distribute is not None else self.spec.get("distribute")
        x0, y0, x1, y1 = self.bbox()
        w, h = x1 - x0, y1 - y0
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0

        sites: list[tuple[float, float]] = []

        if n_dist is not None:
            inset_face = _ensure_single_face(
                offset(self._face, amount=-inset, kind=Kind.ARC),
                "fastener_inset",
            )
            sites = _sample_wire_points(inset_face.outer_wire(), int(n_dist))
        elif self.kind == "rect" and abs(float(self.spec.get("rotation", 0.0))) < 1e-6:
            ix = max(0.0, w / 2.0 - inset)
            iy = max(0.0, h / 2.0 - inset)
            xs = [-ix, ix] if w <= 130.0 else [-ix, 0.0, ix]
            ys = [-iy, iy] if h <= 130.0 else [-iy, 0.0, iy]
            for sx in xs:
                for sy in ys:
                    if sx == 0.0 and sy == 0.0:
                        continue  # perimeter only
                    sites.append((cx + sx, cy + sy))
        elif self.kind == "pill" and abs(float(self.spec.get("rotation", 0.0))) < 1e-6:
            if w >= h:
                straight_half = max(boss_od * 0.6, (w - h) / 2.0)
                iy = max(0.0, h / 2.0 - inset)
                sites = [
                    (cx - straight_half, cy - iy),
                    (cx + straight_half, cy - iy),
                    (cx + straight_half, cy + iy),
                    (cx - straight_half, cy + iy),
                ]
            else:
                straight_half = max(boss_od * 0.6, (h - w) / 2.0)
                ix = max(0.0, w / 2.0 - inset)
                sites = [
                    (cx - ix, cy - straight_half),
                    (cx + ix, cy - straight_half),
                    (cx + ix, cy + straight_half),
                    (cx - ix, cy + straight_half),
                ]
        elif self.kind == "circle":
            rad = max(0.0, min(w, h) / 2.0 - inset)
            n = int(self.spec.get("fastener_count", 4))
            for i in range(n):
                ang = math.radians(45.0 + 360.0 * i / n)
                sites.append((cx + rad * math.cos(ang), cy + rad * math.sin(ang)))
        elif self.kind == "polygon":
            n_sides = int(self.spec["sides"])
            n = int(self.spec.get("fastener_count", min(n_sides, 6)))
            inset_face = _ensure_single_face(
                offset(self._face, amount=-inset, kind=Kind.ARC),
                "fastener_inset",
            )
            sites = _sample_wire_points(inset_face.outer_wire(), n)
        else:
            # Tier 2 (hull, union) & Tier 3 (svg, dxf): default to 4 evenly spaced sites
            inset_face = _ensure_single_face(
                offset(self._face, amount=-inset, kind=Kind.ARC),
                "fastener_inset",
            )
            n = int(self.spec.get("fastener_count", 4))
            sites = _sample_wire_points(inset_face.outer_wire(), n)

        if avoid:
            filtered = []
            for sx, sy in sites:
                if all(math.hypot(sx - ax, sy - ay) >= r for (ax, ay), r in avoid):
                    filtered.append((sx, sy))
            sites = filtered
        return sites

    def wall_info(self, anchor: str | int | float,
                  *, offset_along: float = 0.0) -> WallAnchor:
        """Detailed wall anchor (location, point, normal, tangent, is_curved, edge_index)."""
        edges = list(self._face.outer_wire().edges())
        x0, y0, x1, y1 = self.bbox()
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0

        # Resolve target edge & parameter
        if isinstance(anchor, int):
            idx = anchor % len(edges)
            edge = edges[idx]
            u_mid = 0.5
            pt = edge.position_at(u_mid)
            tang3 = edge.tangent_at(u_mid).normalized()
            if abs(offset_along) > 1e-6:
                du = offset_along / max(edge.length, 1e-6)
                u_t = max(0.05, min(0.95, u_mid + du))
                pt = edge.position_at(u_t)
                tang3 = edge.tangent_at(u_t).normalized()
            is_curved = edge.geom_type != GeomType.LINE
            normal = self._outward_normal(pt, tang3)
            return self._pack_anchor(pt, normal, tang3, is_curved, idx)

        if isinstance(anchor, str):
            a_map = {"E": 0.0, "N": 90.0, "W": 180.0, "S": 270.0}
            key = anchor.upper()
            if key not in a_map:
                raise ValueError(f"Unknown wall anchor {anchor!r}; use N/S/E/W, angle deg, or edge index")
            angle_deg = a_map[key]
        else:
            angle_deg = float(anchor)

        rad = math.radians(angle_deg)
        ray_dir = Vector(math.cos(rad), math.sin(rad), 0.0)
        # Cast long line from centroid outward; pick farthest intersection on outer wire
        ray_len = max(x1 - x0, y1 - y0) * 2.0 + 10.0
        ray = Edge.make_line(Vector(cx, cy, 0.0), Vector(cx, cy, 0.0) + ray_dir * ray_len)

        best_dist = -1.0
        best_hit: tuple[Vector, int, Edge, float] | None = None
        for idx, edge in enumerate(edges):
            hits = edge.intersect(ray)
            if not hits:
                continue
            hit_iter = hits if hasattr(hits, "__iter__") else [hits]
            for h in hit_iter:
                if hasattr(h, "X") and hasattr(h, "Y"):
                    hp = Vector(float(h.X), float(h.Y), float(h.Z))
                elif hasattr(h, "position"):
                    p = h.position
                    hp = Vector(float(p.X), float(p.Y), float(p.Z))
                else:
                    continue
                d = (hp - Vector(cx, cy, 0.0)).length
                if d > best_dist:
                    u = edge.param_at_point(hp)
                    best_dist = d
                    best_hit = (hp, idx, edge, u)

        if best_hit is None:
            raise ValueError(f"Ray at angle={angle_deg} did not intersect footprint outer wire")

        hp, idx, edge, u = best_hit
        tang3 = edge.tangent_at(u).normalized()
        if abs(offset_along) > 1e-6:
            # Shift along the wire tangent from hp and re-project to edge param
            u_shifted = max(0.0, min(1.0, u + offset_along / max(edge.length, 1e-6)))
            hp = edge.position_at(u_shifted)
            tang3 = edge.tangent_at(u_shifted).normalized()

        is_curved = edge.geom_type != GeomType.LINE
        normal = self._outward_normal(hp, tang3)
        return self._pack_anchor(hp, normal, tang3, is_curved, idx)

    def wall_location(self, anchor: str | int | float,
                      *, offset_along: float = 0.0) -> Location:
        """5. Outward-facing Location on any wall (+Z outward, +Y world +Z)."""
        return self.wall_info(anchor, offset_along=offset_along).location

    def bbox(self) -> tuple[float, float, float, float]:
        """6. Return (min_x, min_y, max_x, max_y)."""
        bb = self._face.bounding_box()
        return (float(bb.min.X), float(bb.min.Y), float(bb.max.X), float(bb.max.Y))

    # ---- Convenience & Topology Helpers -------------------------------------
    def size(self) -> tuple[float, float]:
        x0, y0, x1, y1 = self.bbox()
        return (x1 - x0, y1 - y0)

    def center(self) -> tuple[float, float]:
        x0, y0, x1, y1 = self.bbox()
        return ((x0 + x1) / 2.0, (y0 + y1) / 2.0)

    def validate_bed(self) -> tuple[bool, tuple[float, float]]:
        env = self.contracts.safe_envelope_mm
        w, h = self.size()
        return (w <= env[0] and h <= env[1]), (w, h)

    def parallel_rail_pair(self, rail_edges: tuple[int, int] | None = None
                           ) -> tuple[tuple[int, Edge], tuple[int, Edge]]:
        """Return two opposite parallel straight outer wall edges (for Channel & Frame).

        Raises ValueError on footprints without parallel straight segments (e.g. circle).
        """
        edges = list(self._face.outer_wire().edges())
        straight = [
            (i, e) for i, e in enumerate(edges)
            if e.geom_type == GeomType.LINE and e.length >= 4.0
        ]
        if rail_edges is not None:
            i0, i1 = int(rail_edges[0]) % len(edges), int(rail_edges[1]) % len(edges)
            e0, e1 = edges[i0], edges[i1]
            if e0.geom_type != GeomType.LINE or e1.geom_type != GeomType.LINE:
                raise ValueError(
                    f"rail_edges=({i0}, {i1}) must both be straight LINE segments"
                )
            d0 = e0.tangent_at(0.5).normalized()
            d1 = e1.tangent_at(0.5).normalized()
            if abs(d0.dot(d1)) < 0.998:
                raise ValueError(f"rail_edges=({i0}, {i1}) are not parallel")
            return ((i0, e0), (i1, e1))

        best_score = -1.0
        best_pair: tuple[tuple[int, Edge], tuple[int, Edge]] | None = None
        for a in range(len(straight)):
            i0, e0 = straight[a]
            d0 = e0.tangent_at(0.5).normalized()
            p0 = e0.position_at(0.5)
            n0 = self._outward_normal(p0, d0)
            for b in range(a + 1, len(straight)):
                i1, e1 = straight[b]
                d1 = e1.tangent_at(0.5).normalized()
                if abs(d0.dot(d1)) < 0.998:
                    continue
                p1 = e1.position_at(0.5)
                n1 = self._outward_normal(p1, d1)
                # Must face opposite directions
                if n0.dot(n1) > -0.95:
                    continue
                score = min(e0.length, e1.length)
                if score > best_score:
                    best_score = score
                    best_pair = ((i0, e0), (i1, e1))

        if best_pair is None:
            raise ValueError(
                f"Footprint kind={self.kind!r} has no two parallel straight wall segments; "
                "Channel/Frame topologies require rect, pill, even polygon, or explicit straight rail_edges."
            )
        return best_pair

    # ---- Internal geometry helpers ------------------------------------------
    def _outward_normal(self, pt: Vector, tang: Vector) -> Vector:
        # Candidate normal perpendicular to tangent in XY plane
        cand = Vector(tang.Y, -tang.X, 0.0).normalized()
        # Probe a tiny step inward/outward using face containment check
        eps = 0.05
        probe_out = pt + cand * eps
        if self._face.is_inside(probe_out):
            cand = -cand
        return cand

    @staticmethod
    def _pack_anchor(pt: Vector, normal: Vector, tang: Vector,
                     is_curved: bool, edge_index: int) -> WallAnchor:
        # Guarantee right-handed frame with local +Y = world +Z and local +Z = outward normal
        y_dir = Vector(0.0, 0.0, 1.0)
        x_dir = y_dir.cross(normal).normalized()
        plane = Plane(origin=Vector(pt.X, pt.Y, 0.0), x_dir=x_dir, z_dir=normal)
        return WallAnchor(
            location=Location(plane),
            point=(float(pt.X), float(pt.Y)),
            normal=(float(normal.X), float(normal.Y)),
            tangent=(float(x_dir.X), float(x_dir.Y)),
            is_curved=is_curved,
            edge_index=edge_index,
        )
