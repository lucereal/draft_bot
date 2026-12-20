"""The 5 irreducible structural atoms (Layer 2) from modular_3d_printing_theory.md.

Every atom builds on a shape-agnostic Footprint and exposes typed mating ports:
  plate   : flat solid sheet (Faceplate, Base, Lid, Bulkhead, Backcap)
  ring    : closed hollow perimeter wall (Spacer, Tub Wall, Bezel, Outer Sleeve)
  channel : ring with 1 or 2 opposite flat ends omitted (requires parallel straight walls)
  wedge   : hollow lofted body whose top port is pitched at angle_deg (reuses flat Plate!)
  frame   : open internal debug sled / rail truss sized to inner_cavity - slip clearance
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from build123d import (
    Align,
    Box,
    Edge,
    Face,
    Kind,
    Location,
    Part,
    Pos,
    Rot,
    Vector,
    extrude,
    loft,
    offset,
)

from .contracts import Contracts, load_contracts
from .footprint import Footprint


@dataclass
class AtomPart:
    """Compiled structural atom with typed ports and manufacturing metadata."""
    name: str
    atom: str
    solid: Part
    footprint: Footprint
    wall_t: float
    height: float
    profile: str
    material: str
    print_face: str = "bottom"
    ports: dict[str, Location] = field(default_factory=dict)
    base_footprint: Footprint | None = None
    metadata: dict[str, Any] = field(default_factory=dict)

    def moved(self, loc: Location) -> "AtomPart":
        return AtomPart(
            name=self.name,
            atom=self.atom,
            solid=self.solid.moved(loc),
            footprint=self.footprint,
            wall_t=self.wall_t,
            height=self.height,
            profile=self.profile,
            material=self.material,
            print_face=self.print_face,
            ports={k: loc * v for k, v in self.ports.items()},
            base_footprint=self.base_footprint,
            metadata=dict(self.metadata),
        )


def _resolve_wall_t(wall_t: float | None, profile: str, role: str,
                    contracts: Contracts) -> float:
    return float(wall_t) if wall_t is not None else contracts.wall_thickness(profile, role)


def make_plate(footprint: Footprint, *,
               thickness: float = 2.8,
               name: str = "plate",
               profile: str = "K1C_Cosmetic",
               material: str = "PLA",
               print_face: str = "bottom",
               contracts: Contracts | None = None) -> AtomPart:
    """Solid flat sheet spanning Z = 0 .. thickness."""
    if thickness <= 0:
        raise ValueError(f"plate thickness must be > 0, got {thickness}")
    solid = extrude(footprint.outer_face(), amount=thickness)
    cx, cy = footprint.center()
    ports = {
        "bottom": Location((cx, cy, 0.0)),
        "top": Location((cx, cy, thickness)),
    }
    return AtomPart(
        name=name,
        atom="plate",
        solid=solid,
        footprint=footprint,
        wall_t=thickness,
        height=thickness,
        profile=profile,
        material=material,
        print_face=print_face,
        ports=ports,
    )


def make_ring(footprint: Footprint, *,
              height: float = 15.0,
              wall_t: float | None = None,
              wall_role: str = "standard_shell",
              name: str = "ring",
              profile: str = "K1C_Structural",
              material: str = "PLA",
              print_face: str = "bottom",
              contracts: Contracts | None = None) -> AtomPart:
    """Closed hollow perimeter wall spanning Z = 0 .. height."""
    c = contracts or load_contracts()
    wt = _resolve_wall_t(wall_t, profile, wall_role, c)
    if height <= 0:
        raise ValueError(f"ring height must be > 0, got {height}")
    outer = extrude(footprint.outer_face(), amount=height)
    inner = Pos(0.0, 0.0, -0.1) * extrude(
        footprint.inner_cavity(wt), amount=height + 0.2
    )
    solid = outer - inner
    cx, cy = footprint.center()
    ports = {
        "bottom": Location((cx, cy, 0.0)),
        "top": Location((cx, cy, height)),
        "cavity": Location((cx, cy, 0.0)),
    }
    return AtomPart(
        name=name,
        atom="ring",
        solid=solid,
        footprint=footprint,
        wall_t=wt,
        height=height,
        profile=profile,
        material=material,
        print_face=print_face,
        ports=ports,
    )


def _rail_frame(footprint: Footprint, rail_edges: tuple[int, int] | None):
    """Compute rail-aligned axes (origin, u_dir along rail, v_dir across rails, span metrics)."""
    (i0, e0), (i1, e1) = footprint.parallel_rail_pair(rail_edges)
    u_dir = e0.tangent_at(0.5).normalized()
    u_dir = Vector(u_dir.X, u_dir.Y, 0.0).normalized()
    v_dir = Vector(-u_dir.Y, u_dir.X, 0.0).normalized()

    p0 = e0.position_at(0.5)
    p1 = e1.position_at(0.5)
    # Orient v_dir from e0 toward e1
    if (p1 - p0).dot(v_dir) < 0:
        v_dir = -v_dir
        u_dir = -u_dir

    rail_gap_outer = abs((p1 - p0).dot(v_dir))
    v_mid = ((p0 + p1) * 0.5).dot(v_dir)

    # Sample outer wire bounds in (u, v) frame
    wire = footprint.outer_face().outer_wire()
    pts = [wire.position_at(i / 120.0) for i in range(120)]
    u_vals = [p.dot(u_dir) for p in pts]
    u_min, u_max = min(u_vals), max(u_vals)

    # Project rail endpoints onto u_dir
    e0_us = [e0.position_at(0.0).dot(u_dir), e0.position_at(1.0).dot(u_dir)]
    e1_us = [e1.position_at(0.0).dot(u_dir), e1.position_at(1.0).dot(u_dir)]
    rail_u_lo = max(min(e0_us), min(e1_us))
    rail_u_hi = min(max(e0_us), max(e1_us))

    # Origin sits centered between rails at u_mid = (u_min + u_max) / 2
    u_mid = (u_min + u_max) / 2.0
    origin = u_dir * u_mid + v_dir * v_mid
    return {
        "rail_edges": (i0, i1),
        "origin": origin,
        "u_dir": u_dir,
        "v_dir": v_dir,
        "rail_gap_outer": rail_gap_outer,
        "u_lo": u_min - u_mid,
        "u_hi": u_max - u_mid,
        "rail_u_lo": rail_u_lo - u_mid,
        "rail_u_hi": rail_u_hi - u_mid,
    }


def make_channel(footprint: Footprint, *,
                 height: float = 25.0,
                 wall_t: float | None = None,
                 wall_role: str = "standard_shell",
                 open_ends: int = 2,
                 rail_edges: tuple[int, int] | None = None,
                 name: str = "channel",
                 profile: str = "K1C_Structural",
                 material: str = "PLA",
                 print_face: str = "bottom",
                 contracts: Contracts | None = None) -> AtomPart:
    """Ring with 1 or 2 opposite end walls removed (requires parallel straight rails)."""
    if open_ends not in (1, 2):
        raise ValueError(f"channel open_ends must be 1 or 2, got {open_ends}")
    c = contracts or load_contracts()
    wt = _resolve_wall_t(wall_t, profile, wall_role, c)
    rf = _rail_frame(footprint, rail_edges)

    ring = make_ring(
        footprint, height=height, wall_t=wt, name=name,
        profile=profile, material=material, print_face=print_face, contracts=c,
    )
    inner_gap = rf["rail_gap_outer"] - 2.0 * wt
    if inner_gap <= 2.0:
        raise ValueError(f"channel inner gap too narrow ({inner_gap:.2f} mm)")

    # Build cutter boxes in the rail-aligned frame (local X=u_dir, Y=v_dir, Z=+Z)
    ang_deg = math.degrees(math.atan2(rf["u_dir"].Y, rf["u_dir"].X))
    frame_loc = Location((rf["origin"].X, rf["origin"].Y, 0.0), (0.0, 0.0, ang_deg))

    solid = ring.solid
    cut_w = inner_gap - 0.02
    # Positive-u end cut
    cut_len_hi = (rf["u_hi"] - rf["rail_u_hi"]) + wt + 3.0
    u_start_hi = rf["rail_u_hi"] - wt - 0.5
    c_hi = frame_loc * Pos(u_start_hi + cut_len_hi / 2.0, 0.0, height / 2.0) * Box(
        cut_len_hi, cut_w, height + 0.4
    )
    solid = solid - c_hi

    if open_ends == 2:
        cut_len_lo = (rf["rail_u_lo"] - rf["u_lo"]) + wt + 3.0
        u_end_lo = rf["rail_u_lo"] + wt + 0.5
        c_lo = frame_loc * Pos(u_end_lo - cut_len_lo / 2.0, 0.0, height / 2.0) * Box(
            cut_len_lo, cut_w, height + 0.4
        )
        solid = solid - c_lo

    cx, cy = footprint.center()
    ports = {
        "bottom": Location((cx, cy, 0.0)),
        "top": Location((cx, cy, height)),
        "open": frame_loc * Location((rf["u_hi"], 0.0, height / 2.0)),
    }
    return AtomPart(
        name=name,
        atom="channel",
        solid=solid,
        footprint=footprint,
        wall_t=wt,
        height=height,
        profile=profile,
        material=material,
        print_face=print_face,
        ports=ports,
        metadata={"rail_frame": rf, "open_ends": open_ends},
    )


def make_wedge(footprint: Footprint, *,
               angle_deg: float = 28.0,
               back_height: float | None = None,
               front_height: float | None = None,
               wall_t: float | None = None,
               wall_role: str = "standard_shell",
               name: str = "wedge",
               profile: str = "K1C_Structural",
               material: str = "PLA",
               print_face: str = "bottom",
               contracts: Contracts | None = None) -> AtomPart:
    """Hollow lofted console body with pre-tilted 'top' port matching unscaled footprint.

    Faces the user at -Y (front edge lower, rear +Y edge higher).
    The base footprint at Z=0 is the vertical projection footprint.scaled_y(cos(angle))
    so all outer side walls remain vertical (0 deg overhang, zero supports).
    """
    if not (0.0 < angle_deg < 60.0):
        raise ValueError(f"wedge angle_deg must be in (0, 60), got {angle_deg}")
    c = contracts or load_contracts()
    wt = _resolve_wall_t(wall_t, profile, wall_role, c)

    rad = math.radians(angle_deg)
    cos_a, sin_a = math.cos(rad), math.sin(rad)
    _, y0, _, y1 = footprint.bbox()
    cx, cy = footprint.center()
    half_y = (y1 - y0) / 2.0

    if back_height is not None:
        c_top_z = float(back_height) - half_y * sin_a
    elif front_height is not None:
        c_top_z = float(front_height) + half_y * sin_a
    else:
        c_top_z = 12.0 + half_y * sin_a

    f_h = c_top_z - half_y * sin_a
    b_h = c_top_z + half_y * sin_a
    if f_h < 6.0:
        raise ValueError(
            f"wedge front_height={f_h:.2f} mm is too shallow (< 6.0 mm); "
            f"increase back_height (currently {b_h:.1f} mm) or lower angle_deg"
        )

    # Rotate footprint around its center (cx, cy) by +angle_deg about X
    top_loc = Location((cx, cy, c_top_z)) * Rot(angle_deg, 0.0, 0.0) * Location((-cx, -cy, 0.0))
    top_port = Location((cx, cy, c_top_z), (angle_deg, 0.0, 0.0))

    base_fp = footprint.scaled_y(cos_a, kind_suffix="_wedge_base")

    outer_bot_face = base_fp.outer_face()
    outer_top_face = top_loc * footprint.outer_face()
    outer_solid = loft([outer_bot_face, outer_top_face], ruled=True)

    # Overshoot inner loft slightly along Z / tilted normal for clean open hollow body
    inner_bot_face = Pos(0.0, 0.0, -0.5) * base_fp.inner_cavity(wt)
    top_normal = Vector(0.0, -sin_a, cos_a)
    inner_top_face = (Location(top_normal * 0.5) * top_loc) * footprint.inner_cavity(wt)
    inner_solid = loft([inner_bot_face, inner_top_face], ruled=True)

    solid = outer_solid - inner_solid
    bx0, by0, bx1, by1 = base_fp.bbox()
    ports = {
        "bottom": Location((cx, cy, 0.0)),
        "top": top_port,
        "rear": Location((cx, by1, b_h / 2.0), (-90.0, 0.0, 0.0)),
    }
    return AtomPart(
        name=name,
        atom="wedge",
        solid=solid,
        footprint=footprint,
        base_footprint=base_fp,
        wall_t=wt,
        height=b_h,
        profile=profile,
        material=material,
        print_face=print_face,
        ports=ports,
        metadata={
            "angle_deg": angle_deg,
            "front_height_mm": f_h,
            "back_height_mm": b_h,
            "top_center_z_mm": c_top_z,
        },
    )


def make_frame(footprint: Footprint, *,
               height: float = 4.0,
               shell_wall_t: float | None = None,
               rail_w: float = 5.0,
               beam_w: float = 4.0,
               fit: str | float = "slip",
               rail_edges: tuple[int, int] | None = None,
               name: str = "frame",
               profile: str = "K1C_Structural",
               material: str = "PETG",
               print_face: str = "bottom",
               contracts: Contracts | None = None) -> AtomPart:
    """Open internal rail truss / 360-deg debug sled sized to inner_cavity - slip."""
    c = contracts or load_contracts()
    shell_wt = _resolve_wall_t(shell_wall_t, "K1C_Structural", "standard_shell", c)
    c_fit = c.fit_clearance(fit)

    # Enforce parallel-rail topology compatibility (fails on pure circle)
    rf = _rail_frame(footprint, rail_edges)

    cavity = footprint.inner_cavity(shell_wt)
    sled_face = offset(cavity, amount=-c_fit, kind=Kind.ARC)
    sled_outer_fp = Footprint.from_face(sled_face, kind=f"{footprint.kind}_sled", contracts=c)
    sled_envelope = extrude(sled_outer_fp.outer_face(), amount=height)

    # Measure sled span in rail-aligned coordinates
    u_dir, v_dir = rf["u_dir"], rf["v_dir"]
    ang_deg = math.degrees(math.atan2(u_dir.Y, u_dir.X))
    frame_loc = Location((rf["origin"].X, rf["origin"].Y, 0.0), (0.0, 0.0, ang_deg))

    sw = sled_outer_fp.outer_face().outer_wire()
    pts = [sw.position_at(i / 120.0) for i in range(120)]
    u_vals = [(p - rf["origin"]).dot(u_dir) for p in pts]
    v_vals = [(p - rf["origin"]).dot(v_dir) for p in pts]
    u_min, u_max = min(u_vals), max(u_vals)
    v_min, v_max = min(v_vals), max(v_vals)
    u_span = u_max - u_min
    v_span = v_max - v_min

    # Two outer side rails (running along u_dir)
    rail_pos = frame_loc * Pos((u_min + u_max) / 2.0, v_max - rail_w / 2.0, height / 2.0) * Box(
        u_span + 2.0, rail_w, height
    )
    rail_neg = frame_loc * Pos((u_min + u_max) / 2.0, v_min + rail_w / 2.0, height / 2.0) * Box(
        u_span + 2.0, rail_w, height
    )
    truss = rail_pos + rail_neg

    # End cross-beams + optional mid beam for spans > 70 mm
    beam_us = [u_min + beam_w / 2.0, u_max - beam_w / 2.0]
    if u_span > 70.0:
        beam_us.append((u_min + u_max) / 2.0)
    for bu in beam_us:
        truss = truss + frame_loc * Pos(bu, (v_min + v_max) / 2.0, height / 2.0) * Box(
            beam_w, v_span + 2.0, height
        )

    hit = truss.intersect(sled_envelope)
    solids = hit.solids() if hasattr(hit, "solids") else (list(hit) if isinstance(hit, list) else [hit])
    if not solids:
        raise ValueError("frame truss intersection with sled envelope is empty")
    solid = solids[0]
    for other in solids[1:]:
        solid = solid + other
    cx, cy = sled_outer_fp.center()
    ports = {
        "deck_bottom": Location((cx, cy, 0.0)),
        "deck_top": Location((cx, cy, height)),
        "front": frame_loc * Location((u_max, (v_min + v_max) / 2.0, height / 2.0)),
    }
    return AtomPart(
        name=name,
        atom="frame",
        solid=solid,
        footprint=sled_outer_fp,
        wall_t=rail_w,
        height=height,
        profile=profile,
        material=material,
        print_face=print_face,
        ports=ports,
        metadata={"clearance_per_side_mm": c_fit, "shell_wall_t_mm": shell_wt},
    )
