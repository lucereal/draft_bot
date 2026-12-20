"""The 7 edge & seam modifiers (Layer 3) + curved-wall FlatLanding helper.

Every modifier generates matched male/female geometry from Layer 0 contracts
(printer.yaml & hardware.yaml) using the one-sided hole-basis tolerance law:
  1. apply_shadow_gap       : 45 deg outer rim bevel hiding print variance
  2. apply_rabbet_lip       : self-centering perimeter lip + support-free tapered groove
  3. apply_kinematic_pins   : 1 round datum pin/hole + 1 radial slot (zero shrinkage bind)
  4. apply_slide_track      : paired internal guide ribs in Channel/Sleeve + bulkhead sizer
  5. make_dovetail_rail_and_slot : 45 deg interlocking slide rail & slot (prints flat)
  6. apply_gasket_groove    : raw 1.75 mm TPU filament press-in O-ring perimeter channel
  7. apply_boss_column      : stacked counterbore -> loose clearance -> 4-zone blind insert
                              + BoltStackResult BOM solver
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from build123d import (
    Align,
    Box,
    Cone,
    Cylinder,
    Face,
    Kind,
    Location,
    Part,
    Plane,
    Polygon,
    Pos,
    SlotOverall,
    Vector,
    extrude,
    loft,
    make_face,
    offset,
)

from .atoms import AtomPart, make_plate
from .contracts import Contracts, load_contracts
from .footprint import Footprint


def _single_face(shape) -> Face:
    faces = shape.faces() if hasattr(shape, "faces") else [shape]
    if not faces:
        raise ValueError("offset produced empty face")
    return max(faces, key=lambda f: f.area)


def _offset_band(outer_face: Face, r_in: float, r_out: float) -> Face:
    """Annular 2D band between offset(outer_face, r_in) and offset(outer_face, r_out)."""
    f_out = _single_face(offset(outer_face, amount=r_out, kind=Kind.ARC))
    f_in = _single_face(offset(outer_face, amount=r_in, kind=Kind.ARC))
    return f_out - f_in


def _port_z_range(part: AtomPart, edge: str) -> float:
    """Return local Z height of a part's top/bottom mating plane."""
    return part.height if edge == "top" else 0.0


def _local_outer_bevel_cutter(outer_face: Face, z_face: float, bevel: float,
                              *, on_top: bool) -> Part:
    """Robust 45 deg outer-perimeter bevel cutter (works on curved/Tier-2/3 shapes)."""
    pad = 1.0
    if on_top:
        keep_base = Pos(0.0, 0.0, z_face - bevel - 0.2) * extrude(outer_face, 0.2)
        keep = loft([
            Pos(0.0, 0.0, z_face - bevel) * outer_face,
            Pos(0.0, 0.0, z_face) * _single_face(offset(outer_face, -bevel, kind=Kind.ARC)),
        ], ruled=True)
        keep_top_cap = Pos(0.0, 0.0, z_face) * extrude(
            _single_face(offset(outer_face, -bevel, kind=Kind.ARC)), 0.2
        )
        slab = Pos(0.0, 0.0, z_face - bevel - 0.02) * extrude(
            _single_face(offset(outer_face, pad, kind=Kind.ARC)), bevel + 0.22
        )
        return slab - (keep_base + keep + keep_top_cap)
    else:
        keep_top = Pos(0.0, 0.0, z_face + bevel) * extrude(outer_face, 0.2)
        keep = loft([
            Pos(0.0, 0.0, z_face) * _single_face(offset(outer_face, -bevel, kind=Kind.ARC)),
            Pos(0.0, 0.0, z_face + bevel) * outer_face,
        ], ruled=True)
        keep_bot_cap = Pos(0.0, 0.0, z_face - 0.2) * extrude(
            _single_face(offset(outer_face, -bevel, kind=Kind.ARC)), 0.2
        )
        slab = Pos(0.0, 0.0, z_face - 0.2) * extrude(
            _single_face(offset(outer_face, pad, kind=Kind.ARC)), bevel + 0.22
        )
        return slab - (keep_top + keep + keep_bot_cap)


# ---- 1. shadow_gap ----------------------------------------------------------
def apply_shadow_gap(lower: AtomPart, upper: AtomPart, *,
                     bevel_mm: float | None = None,
                     contracts: Contracts | None = None) -> tuple[AtomPart, AtomPart]:
    """Apply a matched 45 deg shadow-gap bevel on both mating outer rims."""
    c = contracts or load_contracts()
    b = float(bevel_mm) if bevel_mm is not None else c.shadow_gap_bevel_mm

    # Cut upper edge of lower in lower's top-port frame if tilted (e.g. Wedge)
    if lower.atom == "wedge":
        cx, cy = lower.footprint.center()
        to_local = lower.ports["top"] * Location((-cx, -cy, 0.0))
        cutter_lo = to_local * _local_outer_bevel_cutter(
            lower.footprint.outer_face(), 0.0, b, on_top=True
        )
    else:
        cutter_lo = _local_outer_bevel_cutter(
            lower.footprint.outer_face(), lower.height, b, on_top=True
        )
    cutter_up = _local_outer_bevel_cutter(
        upper.footprint.outer_face(), 0.0, b, on_top=False
    )

    lower.solid = lower.solid - cutter_lo
    upper.solid = upper.solid - cutter_up
    return lower, upper


# ---- 2. rabbet_lip ----------------------------------------------------------
def apply_rabbet_lip(lower: AtomPart, upper: AtomPart, *,
                     depth: float = 1.4,
                     lip_width: float | None = None,
                     fit: str | float = "snug",
                     contracts: Contracts | None = None) -> tuple[AtomPart, AtomPart]:
    """Self-centering 45 deg perimeter lip on lower + tapered groove in upper."""
    c = contracts or load_contracts()
    c_fit = c.fit_clearance(fit)
    wt = min(lower.wall_t, upper.wall_t)
    nom_w = float(lip_width) if lip_width is not None else max(1.0, min(1.4, wt * 0.48))
    male_w = nom_w - 2.0 * c_fit
    if male_w < 0.55:
        raise ValueError(
            f"rabbet_lip male width ({male_w:.2f} mm) too thin for wall_t={wt:.2f} mm & fit={fit}"
        )

    outer = lower.footprint.outer_face()
    mid_off = -wt / 2.0
    lead = min(0.35, male_w * 0.30, depth * 0.40)

    # Male lip sitting on Z = 0 .. depth (centered on seam_midline)
    m_base = _offset_band(outer, mid_off - male_w / 2.0, mid_off + male_w / 2.0)
    lip_body = Pos(0.0, 0.0, -0.15) * extrude(m_base, depth - lead + 0.15)
    # Build tapered top lead-in cleanly as outer-loft minus inner-loft
    lip_lead_out = loft([
        Pos(0.0, 0.0, depth - lead) * _single_face(offset(outer, mid_off + male_w / 2.0, kind=Kind.ARC)),
        Pos(0.0, 0.0, depth) * _single_face(offset(outer, mid_off + male_w / 2.0 - lead, kind=Kind.ARC)),
    ], ruled=True)
    lip_lead_in = loft([
        Pos(0.0, 0.0, depth - lead - 0.05) * _single_face(offset(outer, mid_off - male_w / 2.0, kind=Kind.ARC)),
        Pos(0.0, 0.0, depth + 0.05) * _single_face(offset(outer, mid_off - male_w / 2.0 + lead, kind=Kind.ARC)),
    ], ruled=True)
    lip = lip_body + (lip_lead_out - lip_lead_in)

    # Female groove cut upward into upper from Z = 0 (extra 0.25 mm axial clearance)
    g_depth = depth + 0.25
    g_band = _offset_band(outer, mid_off - nom_w / 2.0, mid_off + nom_w / 2.0)
    groove_body = Pos(0.0, 0.0, -0.1) * extrude(g_band, g_depth + 0.1)
    # Support-free 45 deg roof taper (capped cleanly if thin upper plate)
    max_roof = max(0.0, upper.height - c.min_blind_floor_mm - g_depth)
    roof_h = min(nom_w / 2.0 - 0.05, max_roof)
    if roof_h > 0.15:
        r_shrink = roof_h
        g_roof_out = loft([
            Pos(0.0, 0.0, g_depth) * _single_face(offset(outer, mid_off + nom_w / 2.0, kind=Kind.ARC)),
            Pos(0.0, 0.0, g_depth + roof_h) * _single_face(offset(outer, mid_off + nom_w / 2.0 - r_shrink, kind=Kind.ARC)),
        ], ruled=True)
        g_roof_in = loft([
            Pos(0.0, 0.0, g_depth - 0.05) * _single_face(offset(outer, mid_off - nom_w / 2.0, kind=Kind.ARC)),
            Pos(0.0, 0.0, g_depth + roof_h + 0.05) * _single_face(offset(outer, mid_off - nom_w / 2.0 + r_shrink, kind=Kind.ARC)),
        ], ruled=True)
        groove = groove_body + (g_roof_out - g_roof_in)
    else:
        groove = groove_body

    # Check blind wall safety on upper
    if g_depth > upper.height - c.min_blind_floor_mm + 1e-6:
        raise ValueError(
            f"rabbet_lip groove ({g_depth:.2f} mm) violates min_blind_floor "
            f"({c.min_blind_floor_mm:.2f} mm) on upper height={upper.height:.2f} mm"
        )

    if lower.atom == "wedge":
        cx, cy = lower.footprint.center()
        lip = (lower.ports["top"] * Location((-cx, -cy, 0.0))) * lip
    else:
        lip = Pos(0.0, 0.0, lower.height) * lip

    lower.solid = lower.solid + lip
    upper.solid = upper.solid - groove
    return lower, upper


# ---- 3. kinematic_pins ------------------------------------------------------
def apply_kinematic_pins(lower: AtomPart, upper: AtomPart, *,
                         d: float = 3.0,
                         height: float = 2.4,
                         slot_extra: float = 1.2,
                         fit: str | float = "snug",
                         sites: tuple[tuple[float, float], tuple[float, float]] | None = None,
                         contracts: Contracts | None = None) -> tuple[AtomPart, AtomPart]:
    """1 round datum pin/hole + 1 radial slot aligned pin->pin (zero shrinkage bind)."""
    c = contracts or load_contracts()
    c_fit = c.fit_clearance(fit)
    pin_d = d - 2.0 * c_fit

    if sites is None:
        mid = lower.footprint.seam_midline(min(lower.wall_t, upper.wall_t))
        p_a = mid.position_at(0.12)
        p_b = mid.position_at(0.62)
        site_a = (float(p_a.X), float(p_a.Y))
        site_b = (float(p_b.X), float(p_b.Y))
    else:
        site_a, site_b = sites

    ang_deg = math.degrees(math.atan2(site_b[1] - site_a[1], site_b[0] - site_a[0]))
    hole_h = height + 0.40
    if hole_h > upper.height - c.min_blind_floor_mm + 1e-6:
        raise ValueError(
            f"kinematic_pins hole depth ({hole_h:.2f} mm) violates min_blind_floor "
            f"on upper height={upper.height:.2f} mm"
        )

    def _make_pin(xy: tuple[float, float]) -> Part:
        cham = min(0.35, pin_d * 0.2)
        cyl = Pos(0.0, 0.0, -0.15) * Cylinder(
            pin_d / 2.0, height - cham + 0.15,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        cone = Pos(0.0, 0.0, height - cham) * Cone(
            bottom_radius=pin_d / 2.0,
            top_radius=max(0.4, pin_d / 2.0 - cham),
            height=cham,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        # Small backing pad so pin fuses cleanly into thin walls
        pad = Pos(0.0, 0.0, -0.2) * Cylinder(
            d / 2.0 + 0.4, 0.25, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        return Pos(xy[0], xy[1], 0.0) * (cyl + cone + pad)

    pins = _make_pin(site_a) + _make_pin(site_b)
    if lower.atom == "wedge":
        cx, cy = lower.footprint.center()
        pins = (lower.ports["top"] * Location((-cx, -cy, 0.0))) * pins
    else:
        pins = Pos(0.0, 0.0, lower.height) * pins

    hole_a = Pos(site_a[0], site_a[1], -0.1) * Cylinder(
        d / 2.0, hole_h + 0.1, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    slot_face = SlotOverall(d + slot_extra, d, rotation=ang_deg)
    hole_b = Pos(site_b[0], site_b[1], -0.1) * extrude(slot_face, amount=hole_h + 0.1)

    lower.solid = lower.solid + pins
    upper.solid = upper.solid - (hole_a + hole_b)
    return lower, upper


# ---- 4. slide_track ---------------------------------------------------------
def apply_slide_track(channel: AtomPart, *,
                      plate_t: float = 2.0,
                      fit: str | float = "slip",
                      inset_from_end: float = 4.0,
                      rib_depth: float = 2.0,
                      rib_w: float = 2.0,
                      open_end: str = "both",
                      contracts: Contracts | None = None) -> AtomPart:
    """Add paired internal vertical guide ribs on parallel rail walls of a Channel."""
    if channel.atom != "channel":
        raise ValueError(f"apply_slide_track requires a 'channel' atom, got {channel.atom!r}")
    c = contracts or load_contracts()
    c_fit = c.fit_clearance(fit)
    rf = channel.metadata["rail_frame"]
    wt = channel.wall_t
    inner_gap = rf["rail_gap_outer"] - 2.0 * wt
    slot_w = plate_t + 2.0 * c_fit

    ang_deg = math.degrees(math.atan2(rf["u_dir"].Y, rf["u_dir"].X))
    frame_loc = Location((rf["origin"].X, rf["origin"].Y, 0.0), (0.0, 0.0, ang_deg))

    ends: list[float] = []
    if open_end in ("both", "high", "+"):
        ends.append(rf["rail_u_hi"] - inset_from_end)
    if open_end in ("both", "low", "-") and channel.metadata.get("open_ends", 2) == 2:
        ends.append(rf["rail_u_lo"] + inset_from_end)

    solid = channel.solid
    half_v_inner = inner_gap / 2.0
    for u_slot in ends:
        for side in (-1.0, 1.0):
            # Fuse slightly (+0.2) into inner rail wall so ribs form one solid
            vy = side * (half_v_inner - rib_depth / 2.0 + 0.1)
            for du in (-(slot_w / 2.0 + rib_w / 2.0), +(slot_w / 2.0 + rib_w / 2.0)):
                rib = frame_loc * Pos(u_slot + du, vy, channel.height / 2.0) * Box(
                    rib_w, rib_depth + 0.2, channel.height
                )
                solid = solid + rib

    channel.solid = solid
    channel.metadata["slide_track"] = {
        "plate_t_mm": plate_t,
        "slot_w_mm": slot_w,
        "fit_per_side_mm": c_fit,
        "inner_gap_mm": inner_gap,
        "rib_depth_mm": rib_depth,
        "rib_w_mm": rib_w,
        "u_slots": ends,
    }
    return channel


def size_bulkhead_for_track(channel: AtomPart, *,
                            name: str = "bulkhead",
                            profile: str = "K1C_Structural",
                            material: str = "PETG",
                            contracts: Contracts | None = None) -> AtomPart:
    """Create a flat drop-in bulkhead Plate sized for channel's slide_track slots."""
    if "slide_track" not in channel.metadata:
        raise ValueError("Call apply_slide_track(channel, ...) before size_bulkhead_for_track")
    st = channel.metadata["slide_track"]
    c_fit = float(st["fit_per_side_mm"])
    plate_t = float(st["plate_t_mm"])
    # Ribs protrude inward from the inner rail walls, so the bulkhead spans the
    # clear inner_gap between walls minus one-sided slip clearance per side.
    bh_w = float(st["inner_gap_mm"]) - 2.0 * c_fit
    bh_h = channel.height - c_fit
    fp = Footprint.from_spec(
        {"kind": "rect", "w": bh_w, "h": bh_h, "r": 0.4},
        contracts=contracts,
    )
    return make_plate(fp, thickness=plate_t, name=name, profile=profile, material=material, contracts=contracts)


# ---- 5. dovetail_rail -------------------------------------------------------
def make_dovetail_rail_and_slot(*,
                                length: float = 40.0,
                                width: float = 10.0,
                                depth: float = 3.0,
                                angle_deg: float = 45.0,
                                fit: str | float = "slip",
                                contracts: Contracts | None = None) -> tuple[Part, Part]:
    """Return (male_rail, female_slot_cutter) extruded along +Y, flat on Z=0.

    Male tapers outward (wider at top Z=depth) so both rail & slot print flat
    with zero supports at 45 deg. One-sided hole-basis clearance on male flanks.
    """
    c = contracts or load_contracts()
    c_fit = c.fit_clearance(fit)
    dx = depth / math.tan(math.radians(angle_deg))
    half_top_f = width / 2.0
    half_bot_f = width / 2.0 - dx
    if half_bot_f <= 1.0:
        raise ValueError(
            f"dovetail width={width} too narrow for depth={depth} at {angle_deg} deg"
        )

    def _trap(half_bot: float, half_top: float, z0: float, z1: float) -> Part:
        poly = Polygon(
            (-half_bot, z0),
            ( half_bot, z0),
            ( half_top, z1),
            (-half_top, z1),
            align=None,
        )
        return extrude(Plane.XZ * make_face(poly), amount=length)

    male = _trap(half_bot_f - c_fit, half_top_f - c_fit, 0.0, depth - c_fit * 0.5)
    female = _trap(half_bot_f, half_top_f, -0.1, depth + 0.1)
    # Center along Y=0
    male = Pos(0.0, length / 2.0, 0.0) * male
    female = Pos(0.0, length / 2.0, 0.0) * female
    return male, female


# ---- 6. gasket_groove -------------------------------------------------------
def apply_gasket_groove(part: AtomPart, *,
                        face: str = "top",
                        wall_t: float | None = None,
                        groove_w: float | None = None,
                        groove_d: float | None = None,
                        contracts: Contracts | None = None) -> AtomPart:
    """Cut a perimeter press-in TPU filament O-ring channel along seam_midline."""
    c = contracts or load_contracts()
    gg = c.gasket_groove
    gw = float(groove_w) if groove_w is not None else gg["width_mm"]
    gd = float(groove_d) if groove_d is not None else gg["depth_mm"]
    wt = float(wall_t) if wall_t is not None else part.wall_t
    if wt < gw + 0.8:
        raise ValueError(
            f"wall_t={wt:.2f} mm too thin for gasket_groove width={gw:.2f} mm"
        )

    mid_off = -wt / 2.0
    band = _offset_band(part.footprint.outer_face(), mid_off - gw / 2.0, mid_off + gw / 2.0)

    if face == "top":
        if part.atom == "wedge":
            cx, cy = part.footprint.center()
            cutter = (part.ports["top"] * Location((-cx, -cy, 0.0))) * (
                Pos(0.0, 0.0, -gd) * extrude(band, gd + 0.1)
            )
        else:
            cutter = Pos(0.0, 0.0, part.height - gd) * extrude(band, gd + 0.1)
    elif face == "bottom":
        cutter = Pos(0.0, 0.0, -0.1) * extrude(band, gd + 0.1)
    else:
        raise ValueError(f"gasket_groove face must be 'top' or 'bottom', got {face!r}")

    part.solid = part.solid - cutter
    return part


# ---- 7. boss_column + BoltStackResult BOM solver ----------------------------
@dataclass(frozen=True)
class BoltStackResult:
    preset: str
    insert: str
    thread: str
    site_count: int
    total_stack_mm: float
    through_height_mm: float
    cbore_depth_mm: float
    insert_length_mm: float
    sump_depth_mm: float
    needed_screw_min_mm: float
    max_screw_before_bottom_mm: float
    recommended_screw_mm: float | None
    fits_range: bool
    blind_floor_mm: float


def apply_boss_column(parts_in_order: list[AtomPart], *,
                      preset: str = "M3_std",
                      sites: list[tuple[float, float]] | None = None,
                      blind_top: bool = True,
                      supportless_cbore: bool = False,
                      contracts: Contracts | None = None) -> BoltStackResult:
    """Thread fasteners through a stacked list of parts [bottom, ..., top].

    Assumes parts are already oriented in stack order from bottom entry (i=0)
    to blind heat-set termination (i=n-1). Supports arbitrary heights including
    hybrid Ring-Stacks and Wedge bases (where top part's local coordinates align
    with wedge.ports['top']).
    """
    if len(parts_in_order) < 2:
        raise ValueError("apply_boss_column requires at least 2 stacked parts")
    c = contracts or load_contracts()
    r = c.resolve_preset(preset)
    ins = r["insert"]
    pre = r["preset"]
    fast = r["fastener"]
    defs = r["defaults"]

    thread = pre["thread"]
    ins_l = float(ins["length_mm"])
    sump_d = float(pre.get("sump_depth_mm", defs["sump_depth_default_mm"]))
    cb_depth = float(fast["cbore_depth_mm"])
    boss_od = float(fast["recommended_boss_od_mm"])
    clr_loose = float(fast["loose_clearance_d_mm"])
    min_floor = c.min_blind_floor_mm

    base = parts_in_order[0]
    top = parts_in_order[-1]
    bolt_sites = sites if sites is not None else top.footprint.fastener_sites(
        wall_t=top.wall_t, preset=preset
    )

    # Required depth inside the blind top part
    blind_hole_total = ins_l + sump_d
    needed_top_boss_h = max(top.height, blind_hole_total + min_floor)
    boss_stub_h = max(0.0, needed_top_boss_h - top.height)

    # 1. Bottom entry part: ensure flange above universal cbore, then cut cbore
    base_pad_h = max(0.0, (cb_depth + c.min_blind_floor_mm) - base.height)
    cb_total_h = base.height + base_pad_h
    cb_cutter = c.make_universal_cbore_solid(thread, cb_total_h, supportless=supportless_cbore)
    for sx, sy in bolt_sites:
        if base_pad_h > 0.01:
            pad = Pos(sx, sy, base.height - 0.1) * Cylinder(
                boss_od / 2.0, base_pad_h + 0.1,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
            base.solid = base.solid + pad
        base.solid = base.solid - Pos(sx, sy, 0.0) * cb_cutter

    # 2. Intermediate rings / wedges: fused cylindrical boss column + structural wall web
    #    (bottom ring clears base_pad_h; top ring clears top boss_stub_h so zero overlap!)
    through_h = base.height
    mids = parts_in_order[1:-1]
    for idx, mid in enumerate(mids):
        col_z0 = base_pad_h if idx == 0 else 0.0
        col_z1 = mid.height - boss_stub_h if idx == len(mids) - 1 else mid.height
        col_h = col_z1 - col_z0
        through_h += mid.height
        inner_wire = mid.footprint.inner_cavity(mid.wall_t).outer_wire()
        for sx, sy in bolt_sites:
            if col_h > 0.05:
                col = Pos(sx, sy, col_z0) * Cylinder(
                    boss_od / 2.0, col_h,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
                # Short structural web tying boss column solidly into inner wall face
                # (stops clear of seam_midline so rabbet_lip & gasket_groove stay unobstructed!)
                from build123d import Vertex
                _, p_wall, _ = inner_wire.distance_to_with_closest_points(Vertex(sx, sy, 0.0))
                dv = Vector(p_wall.X - sx, p_wall.Y - sy, 0.0)
                if dv.length > 0.1:
                    ang = math.degrees(math.atan2(dv.Y, dv.X))
                    web_len = dv.length + 0.30
                    web_w = max(2.2, mid.wall_t * 0.9)
                    web = Location(
                        (sx + dv.X * 0.5 + (dv.X / dv.length) * 0.10,
                         sy + dv.Y * 0.5 + (dv.Y / dv.length) * 0.10,
                         col_z0 + col_h * 0.5),
                        (0.0, 0.0, ang),
                    ) * Box(web_len, web_w, col_h)
                    col = col + web
                mid.solid = mid.solid + col
            hole = Pos(sx, sy, -0.1) * Cylinder(
                clr_loose / 2.0, mid.height + 0.2,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
            mid.solid = mid.solid - hole

    # 3. Top blind termination part: optional downward boss stub + 4-zone heat-set bore
    bore_cutter = c.make_4zone_bore_solid(preset, z_entry=-boss_stub_h, enter_from="bottom")
    for sx, sy in bolt_sites:
        if boss_stub_h > 0.01:
            stub = Pos(sx, sy, -boss_stub_h) * Cylinder(
                boss_od / 2.0, boss_stub_h + 0.2,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
            top.solid = top.solid + stub
        top.solid = top.solid - Pos(sx, sy, 0.0) * bore_cutter

    # 4. Solve bolt length BOM
    # Screw enters at base bottom cbore floor (z = cb_depth), spans through middle rings
    # (minus boss_stub_h if stub projects into upper cavity!), engages >= 0.75 * ins_l,
    # and must stop short of (ins_l + sump_d - 0.5).
    clamp_span = (through_h - cb_depth) - boss_stub_h
    needed_min = clamp_span + 0.75 * ins_l
    max_safe = clamp_span + ins_l + sump_d - 0.5
    rec_len, ok = c.pick_screw_length(thread, needed_min, max_mm=max_safe)
    blind_floor = (top.height + boss_stub_h) - blind_hole_total

    return BoltStackResult(
        preset=preset,
        insert=pre["insert"],
        thread=thread,
        site_count=len(bolt_sites),
        total_stack_mm=through_h + top.height,
        through_height_mm=through_h,
        cbore_depth_mm=cb_depth,
        insert_length_mm=ins_l,
        sump_depth_mm=sump_d,
        needed_screw_min_mm=needed_min,
        max_screw_before_bottom_mm=max_safe,
        recommended_screw_mm=rec_len,
        fits_range=ok,
        blind_floor_mm=blind_floor,
    )


# ---- Curved-Wall Tangent FlatLanding Helper ---------------------------------
def make_flat_landing(footprint: Footprint, anchor: str | int | float, *,
                      width: float,
                      height: float,
                      depth: float = 2.5,
                      z_base: float = 0.0,
                      offset_along: float = 0.0) -> tuple[Part | None, Location]:
    """Return a local tangent flat boss pad when anchor lands on a curved wall.

    Always returns the resolved outward wall Location; returns None for the solid
    when the wall segment is already flat.
    """
    info = footprint.wall_info(anchor, offset_along=offset_along)
    loc = Location((info.point[0], info.point[1], z_base)) * Location(
        (0.0, 0.0, 0.0)
    )
    # Reuse exact right-handed wall_info location shifted up to z_base + height/2
    shifted_loc = Location(
        Plane(
            origin=Vector(info.point[0], info.point[1], z_base + height / 2.0),
            x_dir=Vector(info.tangent[0], info.tangent[1], 0.0),
            z_dir=Vector(info.normal[0], info.normal[1], 0.0),
        )
    )
    if not info.is_curved:
        return None, shifted_loc

    # Local pad extends slightly inward (-depth) to fuse into curved wall and +0.6 outward
    # so the flat tangent face sits cleanly proud for flush connector seating.
    out_proud = 0.6
    pad_t = depth + out_proud
    pad = shifted_loc * Pos(0.0, 0.0, (out_proud - depth) / 2.0) * Box(width, height, pad_t)
    return pad, Location(
        Plane(
            origin=Vector(
                info.point[0] + info.normal[0] * out_proud,
                info.point[1] + info.normal[1] * out_proud,
                z_base + height / 2.0,
            ),
            x_dir=Vector(info.tangent[0], info.tangent[1], 0.0),
            z_dir=Vector(info.normal[0], info.normal[1], 0.0),
        )
    )
