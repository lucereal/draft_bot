"""Layer 4 — Feature Atoms (3-Solid + Surface-Mask contract) & Surface Fields.

Every mountable feature returns FeatureGeometry in local coordinates:
  additive      : standoffs, collars, FlatLanding pads
  subtractive   : openings, chamfers, bevels, vent slots
  keepout       : physical COTS body + PCB + plug/boot clearance behind the wall
  driver_access : tool reach tunnel (hex key / soldering iron clearance)
  surface_mask  : 2D exclusion Face on the outer cosmetic face (masks out textures!)

Faceplate feature frame (apply_face_features):
  Origin at (x, y, z_outer) where z_outer = plate.height, XY unmirrored so
  spec.yaml coordinates ([34, 12] = top-right) match front view intuitively.
  Local depth d > 0 cuts downward (-Z) into the plate; keepouts extend further -Z.

Wall feature frame (apply_wall_features):
  Uses Footprint.wall_info + make_flat_landing so curved walls automatically
  receive a tangent flat boss pad. Local +Z points outward from the wall.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Cylinder,
    Face,
    Kind,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    Polygon,
    Pos,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    Rot,
    SlotOverall,
    Text,
    extrude,
    loft,
    offset,
)

from .atoms import AtomPart
from .contracts import Contracts, load_contracts
from .seams import make_flat_landing


@dataclass
class FeatureGeometry:
    name: str
    additive: Part | None = None
    subtractive: Part | None = None
    keepout: Part | None = None
    driver_access: Part | None = None
    surface_mask: Face | None = None
    metadata: dict[str, Any] | None = None


def _single_face(shape) -> Face:
    faces = shape.faces() if hasattr(shape, "faces") else [shape]
    if not faces:
        raise ValueError("Expected non-empty 2D Face")
    return max(faces, key=lambda f: f.area)


def _rect_mask(w: float, h: float, r: float, margin: float, xy: tuple[float, float]) -> Face:
    with BuildSketch(Plane.XY) as sk:
        with Locations(xy):
            RectangleRounded(w + 2.0 * margin, h + 2.0 * margin, max(0.5, r + margin * 0.5))
    return _single_face(sk.sketch)


def _circle_mask(d: float, margin: float, xy: tuple[float, float]) -> Face:
    with BuildSketch(Plane.XY) as sk:
        with Locations(xy):
            Circle(d / 2.0 + margin)
    return _single_face(sk.sketch)


# ---- Faceplate Feature Builders (z_outer = plate.height, cuts go -Z) --------
def _feat_oled_24_inch(spec: dict[str, Any], plate: AtomPart,
                       contracts: Contracts) -> FeatureGeometry:
    """2.42-inch OLED (SSD1309 class): beveled window + glass/PCB keepout."""
    x, y = float(spec["at"][0]), float(spec["at"][1])
    z_out = plate.height
    t = plate.height
    win_w = float(spec.get("win_w", 55.0))
    win_h = float(spec.get("win_h", 27.5))
    bevel = float(spec.get("bevel", 0.8))
    mask_m = float(spec.get("mask_margin", 1.8))
    pcb_w = float(spec.get("pcb_w", 61.0))
    pcb_h = float(spec.get("pcb_h", 37.0))
    pcb_depth = float(spec.get("depth", 6.0))

    # Through-opening from z_out down past Z=0
    with BuildPart() as cut_bp:
        with BuildSketch(Plane.XY.offset(-0.2)):
            with Locations((x, y)):
                RectangleRounded(win_w, win_h, 1.0)
        extrude(amount=t + 0.4)
    # 45 deg outer bezel chamfer at z_out (zero flat overhang when flipped to Z=0!)
    with BuildSketch(Plane.XY.offset(z_out - bevel)) as sk_b:
        with Locations((x, y)):
            RectangleRounded(win_w, win_h, 1.0)
    with BuildSketch(Plane.XY.offset(z_out + 0.05)) as sk_t:
        with Locations((x, y)):
            RectangleRounded(win_w + 2.0 * (bevel + 0.05), win_h + 2.0 * (bevel + 0.05), 1.0 + bevel)
    bevel_cut = loft([_single_face(sk_b.sketch), _single_face(sk_t.sketch)], ruled=True)
    sub = cut_bp.part + bevel_cut

    # Rear module envelope keepout sitting directly behind plate underside (Z < 0)
    keep = Pos(x, y, -pcb_depth / 2.0 - 0.1) * Box(pcb_w, pcb_h, pcb_depth)
    mask = _rect_mask(win_w + 2.0 * bevel, win_h + 2.0 * bevel, 1.0 + bevel, mask_m, (x, y))
    return FeatureGeometry(name="oled_24_inch", subtractive=sub, keepout=keep, surface_mask=mask)


def _feat_encoder_ec11(spec: dict[str, Any], plate: AtomPart,
                       contracts: Contracts) -> FeatureGeometry:
    """EC11 rotary encoder: shaft collar bore + chamfer + body keepout."""
    x, y = float(spec["at"][0]), float(spec["at"][1])
    z_out = plate.height
    t = plate.height
    bore_d = float(spec.get("bore_d", 7.4))       # M7 bushing + clearance
    cham = 0.4
    knob_mask_d = float(spec.get("mask_d", 16.0))
    mask_m = float(spec.get("mask_margin", 1.5))

    cyl = Pos(x, y, -0.2) * Cylinder(
        bore_d / 2.0, t + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    with BuildSketch(Plane.XY.offset(z_out - cham)) as sb:
        with Locations((x, y)):
            Circle(bore_d / 2.0)
    with BuildSketch(Plane.XY.offset(z_out + 0.05)) as st:
        with Locations((x, y)):
            Circle(bore_d / 2.0 + cham + 0.05)
    sub = cyl + loft([_single_face(sb.sketch), _single_face(st.sketch)], ruled=True)
    # EC11 body (12.5 x 13.5 x 6.5) + rear pins keepout
    keep = Pos(x, y, -6.5) * Box(13.0, 14.0, 12.6)
    mask = _circle_mask(knob_mask_d, mask_m, (x, y))
    return FeatureGeometry(name="encoder_ec11", subtractive=sub, keepout=keep, surface_mask=mask)


def _feat_button_12mm(spec: dict[str, Any], plate: AtomPart,
                      contracts: Contracts) -> FeatureGeometry:
    """Round 12 mm panel-mount pushbutton (matches cad/parts/common.py BTN_HOLE_D=12.2)."""
    x, y = float(spec["at"][0]), float(spec["at"][1])
    z_out = plate.height
    t = plate.height
    hole_d = float(spec.get("hole_d", 12.2))
    cham = 0.4
    bezel_d = float(spec.get("bezel_d", 15.0))
    mask_m = float(spec.get("mask_margin", 1.5))

    cyl = Pos(x, y, -0.2) * Cylinder(
        hole_d / 2.0, t + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    with BuildSketch(Plane.XY.offset(z_out - cham)) as sb:
        with Locations((x, y)):
            Circle(hole_d / 2.0)
    with BuildSketch(Plane.XY.offset(z_out + 0.05)) as st:
        with Locations((x, y)):
            Circle(hole_d / 2.0 + cham + 0.05)
    sub = cyl + loft([_single_face(sb.sketch), _single_face(st.sketch)], ruled=True)
    keep = Pos(x, y, -7.5) * Cylinder(
        7.8, 14.5, align=(Align.CENTER, Align.CENTER, Align.CENTER)
    )
    mask = _circle_mask(bezel_d, mask_m, (x, y))
    return FeatureGeometry(name="button_12mm", subtractive=sub, keepout=keep, surface_mask=mask)


def _feat_bumpon_pocket(spec: dict[str, Any], plate: AtomPart,
                        contracts: Contracts) -> FeatureGeometry:
    """Recessed rubber bumpon feet pocket(s) on underside of base plate."""
    b_cfg = contracts.hardware["cots_hardware"]["rubber_bumpon_default"]
    d = float(spec.get("d", b_cfg["pocket_d_mm"]))
    depth = float(spec.get("depth", b_cfg["pocket_depth_mm"]))
    # Guard against punching through thin plates
    depth = min(depth, max(0.4, plate.height - contracts.min_blind_floor_mm))

    at = spec.get("at", "corners_inset")
    if at == "corners_inset":
        inset = float(spec.get("inset", d / 2.0 + 4.0))
        x0, y0, x1, y1 = plate.footprint.bbox()
        pts = [
            (x0 + inset, y0 + inset),
            (x1 - inset, y0 + inset),
            (x1 - inset, y1 - inset),
            (x0 + inset, y1 - inset),
        ]
    else:
        pts = [(float(at[0]), float(at[1]))]

    sub = None
    for px, py in pts:
        # Bumpon sits on the BOTTOM (outer) face of base (Z = 0 .. depth)
        c_p = Pos(px, py, -0.1) * Cylinder(
            d / 2.0, depth + 0.1, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        sub = c_p if sub is None else (sub + c_p)
    return FeatureGeometry(name="bumpon_pocket", subtractive=sub)


# ---- Wall Feature Builders (local +Z outward from outer wall face) ----------
def _wall_feat_usbc_panel(spec: dict[str, Any], atom: AtomPart,
                          contracts: Contracts) -> FeatureGeometry:
    """Panel USB-C port with automatic tangent FlatLanding on curved walls."""
    wall = spec["wall"]
    off_along = float(spec.get("offset", 0.0))
    z_center = float(spec.get("z", atom.height / 2.0))
    open_w = float(spec.get("open_w", 9.6))
    open_h = float(spec.get("open_h", 3.8))
    land_w = open_w + 6.0
    land_h = min(atom.height - 1.2, open_h + 4.5)
    wt = atom.wall_t

    use_landing = spec.get("flat_landing", "auto")
    pad: Part | None = None
    if use_landing in ("auto", True):
        pad, wloc = make_flat_landing(
            atom.footprint, wall,
            width=land_w, height=land_h, depth=wt * 0.9,
            z_base=z_center - land_h / 2.0, offset_along=off_along,
        )
    else:
        info = atom.footprint.wall_info(wall, offset_along=off_along)
        wloc = Location(
            Plane(
                origin=(info.point[0], info.point[1], z_center),
                x_dir=(info.tangent[0], info.tangent[1], 0.0),
                z_dir=(info.normal[0], info.normal[1], 0.0),
            )
        )

    # Pill cutout through wall (+ chamfer on outer side)
    cut_depth = wt + 4.5
    with BuildSketch(Plane.XY) as sk:
        SlotOverall(open_w, open_h)
    sub = wloc * Pos(0.0, 0.0, -cut_depth + 1.0) * extrude(_single_face(sk.sketch), cut_depth + 1.0)
    # 45 deg teardrop/bevel lead-in on outer face
    with BuildSketch(Plane.XY) as sk_o:
        SlotOverall(open_w + 1.0, open_h + 1.0)
    cham = wloc * Pos(0.0, 0.0, -0.45) * loft([
        _single_face(sk.sketch),
        Pos(0.0, 0.0, 0.65) * _single_face(sk_o.sketch),
    ], ruled=True)
    sub = sub + cham

    # Internal USB-C plug/receptacle keepout behind curved wall sagitta & FlatLanding
    curv_clear = 1.6 if pad is not None else 0.4
    keep_offset = wt + curv_clear + 4.25
    keep = wloc * Pos(0.0, 0.0, -keep_offset) * Box(12.0, 8.0, 8.5)
    return FeatureGeometry(
        name="usbc_panel", additive=pad, subtractive=sub, keepout=keep,
        metadata={"had_flat_landing": pad is not None},
    )


def _wall_feat_chevron_vent(spec: dict[str, Any], atom: AtomPart,
                            contracts: Contracts) -> FeatureGeometry:
    """Support-free 45 deg chevron/angled louver vent slots on any wall."""
    wall = spec["wall"]
    off_along = float(spec.get("offset", 0.0))
    w = float(spec.get("w", 28.0))
    h = float(spec.get("h", min(8.0, atom.height - 4.0)))
    slot_w = float(spec.get("slot_w", 2.0))
    pitch = float(spec.get("pitch", 4.6))
    z_center = float(spec.get("z", atom.height / 2.0))
    wt = atom.wall_t

    info = atom.footprint.wall_info(wall, offset_along=off_along)
    wloc = Location(
        Plane(
            origin=(info.point[0], info.point[1], z_center),
            x_dir=(info.tangent[0], info.tangent[1], 0.0),
            z_dir=(info.normal[0], info.normal[1], 0.0),
        )
    )
    n_slots = max(2, int(w // pitch))
    x_start = -(n_slots - 1) * pitch / 2.0
    sub = None
    cut_d = wt + 3.0
    for i in range(n_slots):
        sx = x_start + i * pitch
        # Diamond/45-deg slanted slot (zero horizontal ceiling!)
        s_h = h
        half_w = slot_w / 2.0
        half_h = s_h / 2.0
        poly = Polygon(
            (sx - half_w, -half_h + half_w),
            (sx,          -half_h),
            (sx + half_w, -half_h + half_w),
            (sx + half_w,  half_h - half_w),
            (sx,           half_h),
            (sx - half_w,  half_h - half_w),
            align=None,
        )
        from build123d import make_face
        slot = wloc * Pos(0.0, 0.0, -cut_d + 1.0) * extrude(make_face(poly), cut_d + 1.0)
        sub = slot if sub is None else (sub + slot)
    return FeatureGeometry(name="chevron_vent", subtractive=sub)


FACE_FEATURES = {
    "oled_24_inch": _feat_oled_24_inch,
    "encoder_ec11": _feat_encoder_ec11,
    "button_12mm": _feat_button_12mm,
    "bumpon_pocket": _feat_bumpon_pocket,
}

WALL_FEATURES = {
    "usbc_panel": _wall_feat_usbc_panel,
    "chevron_vent": _wall_feat_chevron_vent,
}


def build_face_feature(spec: dict[str, Any], plate: AtomPart,
                       contracts: Contracts | None = None) -> FeatureGeometry:
    c = contracts or load_contracts()
    kind = spec["kind"]
    if kind not in FACE_FEATURES:
        raise ValueError(f"Unknown face feature {kind!r}; valid: {sorted(FACE_FEATURES)}")
    return FACE_FEATURES[kind](spec, plate, c)


def build_wall_feature(spec: dict[str, Any], atom: AtomPart,
                       contracts: Contracts | None = None) -> FeatureGeometry:
    c = contracts or load_contracts()
    kind = spec["kind"]
    if kind not in WALL_FEATURES:
        raise ValueError(f"Unknown wall feature {kind!r}; valid: {sorted(WALL_FEATURES)}")
    return WALL_FEATURES[kind](spec, atom, c)


# ---- Pluggable Surface Fields (applied on outer cosmetic face at z_outer) ---
def apply_surface_field(plate: AtomPart, surf_spec: dict[str, Any],
                        masks: list[Face] | None = None,
                        *, on_face: str = "top",
                        contracts: Contracts | None = None) -> Part | None:
    """Apply a pluggable surface field strictly outside union(surface_masks).

    Returns an optional aligned flush_inlay solid when kind == 'flush_inlay'.
    For 'v_groove_hex' & 'v_groove_ribs', walls are exact 45 deg (zero bridging
    when flipped to Z=0 on the K1C bed) and masked islands stay solid flat!
    """
    c = contracts or load_contracts()
    kind = surf_spec["kind"]
    dfm = c.dfm
    angle_deg = float(surf_spec.get("angle", dfm["v_groove_angle_deg"]))
    max_d = float(dfm["v_groove_max_depth_mm"])

    if kind == "part_stamp":
        label = str(surf_spec.get("text", f"{plate.name} {plate.profile} {plate.material}"))
        depth = min(0.40, max_d)
        # Interior back face (Z=0 when on_face='top')
        z_face = 0.0 if on_face == "top" else plate.height
        z_start = -0.05 if on_face == "top" else z_face - depth
        with BuildPart() as tb:
            with BuildSketch(Plane.XY.offset(z_start)):
                Text(label, font_size=float(surf_spec.get("size", 3.2)),
                     align=(Align.CENTER, Align.CENTER))
            extrude(amount=depth + 0.05)
        plate.solid = plate.solid - tb.part
        return None

    if kind == "flush_inlay":
        inlay_t = float(surf_spec.get("thickness", 0.40))
        border = float(surf_spec.get("border_margin", 2.0))
        region = _single_face(offset(plate.footprint.outer_face(), -border, kind=Kind.ARC))
        if masks:
            for m in masks:
                region = region - m
        z_outer = plate.height if on_face == "top" else 0.0
        z_inlay = z_outer - inlay_t if on_face == "top" else 0.0
        inlay = Pos(0.0, 0.0, z_inlay) * extrude(region, inlay_t)
        # Pocket cut in plate (0.02 mm deeper overshoot past outer surface)
        pocket = Pos(0.0, 0.0, z_inlay - (0.0 if on_face == "top" else 0.05)) * extrude(
            region, inlay_t + 0.05
        )
        plate.solid = plate.solid - pocket
        return inlay

    if kind not in ("v_groove_hex", "v_groove_ribs"):
        raise ValueError(
            f"Unknown surface kind {kind!r}; valid: v_groove_hex, v_groove_ribs, flush_inlay, part_stamp"
        )

    pitch = float(surf_spec.get("pitch", 7.0))
    gap = float(surf_spec.get("gap", 1.0))
    border = float(surf_spec.get("border_margin", 2.0))
    depth = (gap / 2.0) / math.tan(math.radians(angle_deg))
    if depth > max_d + 1e-6:
        raise ValueError(
            f"{kind} depth {depth:.2f} mm exceeds printer.yaml v_groove_max_depth_mm={max_d}"
        )
    if plate.height - depth < c.min_blind_floor_mm:
        raise ValueError(
            f"{kind} depth {depth:.2f} mm leaves less than {c.min_blind_floor_mm:.2f} mm "
            f"solid backing on plate thickness={plate.height:.2f} mm"
        )

    x0, y0, x1, y1 = plate.footprint.bbox()
    cx_mid, cy_mid = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    # Active texture area strictly inside border margin of ANY footprint tier!
    active_region = _single_face(offset(plate.footprint.outer_face(), -border, kind=Kind.ARC))
    groove_region = active_region
    if masks:
        for m in masks:
            groove_region = groove_region - m

    # Build grooves in local Z = 0 .. d_cut (0 = outer cosmetic face, +Z = inward).
    # Keeping d_cut = depth - 0.015 prevents adjacent frustums/bars from touching
    # (0.03 mm apex flat << 0.40 mm nozzle -> zero bridging AND 50x faster OCCT fuse!).
    d_cut = max(0.05, depth - 0.015)

    def _safe_faces(sh):
        if hasattr(sh, "faces"):
            return list(sh.faces())
        return [sh]

    if kind == "v_groove_hex":
        inner_r = (pitch - gap) / math.sqrt(3.0)
        dx = pitch
        dy = pitch * math.sqrt(3.0) / 2.0
        n_cols = int(math.ceil((x1 - x0) / dx)) + 2
        n_rows = int(math.ceil((y1 - y0) / dy)) + 2
        base_tile = RegularPolygon(radius=inner_r, side_count=6, rotation=30)
        one_frustum = extrude(base_tile, amount=d_cut, taper=-angle_deg)
        kept = []
        for row in range(-n_rows, n_rows + 1):
            cy = cy_mid + row * dy
            xs = (dx / 2.0) if (row % 2) else 0.0
            for col in range(-n_cols, n_cols + 1):
                cx = cx_mid + col * dx + xs
                if (x0 + border - pitch / 2 <= cx <= x1 - border + pitch / 2) and (
                    y0 + border - pitch / 2 <= cy <= y1 - border + pitch / 2
                ):
                    f2d = Pos(cx, cy, 0.0) * base_tile
                    if groove_region.intersect(f2d):
                        kept.append(Pos(cx, cy, 0.0) * one_frustum)
    else:
        rib_w = pitch - gap
        n_cols = int(math.ceil((x1 - x0) / pitch)) + 2
        base_tile = Rectangle(rib_w, (y1 - y0) + 2.0 * pitch)
        one_frustum = extrude(base_tile, amount=d_cut, taper=-angle_deg)
        kept = []
        for i in range(-n_cols, n_cols + 1):
            cx = cx_mid + i * pitch
            if x0 + border - pitch / 2 <= cx <= x1 - border + pitch / 2:
                f2d = Pos(cx, cy_mid, 0.0) * base_tile
                if groove_region.intersect(f2d):
                    kept.append(Pos(cx, cy_mid, 0.0) * one_frustum)

    # Batch-fuse: backing slab (Z=d_cut..H) + solid border/masks (Z=0..d_cut) + disjoint tiles!
    slab_base = Pos(0.0, 0.0, d_cut) * extrude(plate.footprint.outer_face(), plate.height - d_cut)
    border_mask_2d = plate.footprint.outer_face() - groove_region
    border_solids = [
        extrude(bf, d_cut + 0.05) for bf in _safe_faces(border_mask_2d) if bf.area > 1e-4
    ]
    textured = slab_base.fuse(*border_solids, *kept)
    # Clip strictly to plate outer footprint so edge tiles never overhang past perimeter
    env = extrude(plate.footprint.outer_face(), plate.height + 0.1)
    clipped = textured.intersect(env)
    if isinstance(clipped, list):
        solids = [s for s in clipped if getattr(s, "volume", 0) > 1e-6]
        textured = solids[0]
        for other in solids[1:]:
            textured = textured + other

    if on_face == "top":
        # Reflect across Z=0 then lift to plate.height so X/Y stay UNMIRRORED!
        import OCP.gp
        from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
        ax_z0 = OCP.gp.gp_Ax2(OCP.gp.gp_Pnt(0.0, 0.0, 0.0), OCP.gp.gp_Dir(0.0, 0.0, 1.0))
        trsf0 = OCP.gp.gp_Trsf()
        trsf0.SetMirror(ax_z0)
        mirrored = Part(BRepBuilderAPI_Transform(textured.wrapped, trsf0, True).Shape())
        plate.solid = Pos(0.0, 0.0, plate.height) * mirrored
    else:
        plate.solid = textured
    return None
