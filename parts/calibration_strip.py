"""v0.1 Creality K1C 15-minute calibration strip generator.

Reads all tolerances, wall/chamfer constants, and 4-zone heat-set bore dimensions
directly from ../printer.yaml and ../hardware.yaml (no magic numbers).

Tests in one zero-support print on Z = 0:
  1. Hole-basis 4-fit check: one exact 10.0 x 10.0 mm (R0.8) socket + 4 labeled
     male plugs (P=press, S=snug, L=slip, F=free).
  2. M3 & M4 4-zone heat-set insert bores: M3S (M3X3), M3 (M3X5), M4S (M4X6),
     M4 (M4X8) with melt-trap, pilot, tapered melt zone, sump, and >=1.2 mm floor.
  3. Supportless universal SHCS/BHCS counterbores (CB3, CB4) opening at Z = 0
     with a 0.20 mm sacrificial 1-layer bridge film.
  4. 45-degree V-groove hex cosmetic swatch (pitch 7.0, gap 1.0, depth 0.50 mm)
     printed face-down on Z = 0 on a 3.0 mm faceplate-thickness tab.

Usage (from cadski/):
    .venv/Scripts/python.exe parts/calibration_strip.py
"""
from __future__ import annotations

import math
from pathlib import Path

import trimesh
import yaml
from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Compound,
    Cylinder,
    Locations,
    Mesher,
    Mode,
    Plane,
    Polygon,
    Pos,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    Rot,
    Text,
    Unit,
    chamfer,
    export_step,
    extrude,
    make_face,
    revolve,
)

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "out"

# ---- Layout parameters (mm) -------------------------------------------------
BASE_T = 6.0                 # main deck height
CB4_PAD_T = 7.0              # local riser so CB4 keeps >= 2.5 mm flange above 4.3 cbore
STRIP_Y = 32.0               # Y depth of main strip
STRIP_X0, STRIP_X1 = -73.0, 73.0
DECK_X1 = 39.0               # deck ends where the 3.0 mm hex swatch begins
HEX_T = 3.0                  # mimics a real cosmetic faceplate thickness
HEX_BORDER = 2.0             # solid frame around the Z=0 hex patch
HEX_PITCH = 7.0              # flat-to-flat hex pitch (matches theory spec example)
HEX_GAP = 1.0                # groove width at Z=0 -> 45 deg depth = 0.50 mm

SOCKET_NOM = 10.0            # nominal female fit socket size (X and Y)
SOCKET_CORNER_R = 0.8        # relieves corner bulge so flats govern the fit
SOCKET_XY = (-61.0, 0.0)

PLUG_H = 8.0                 # 2 mm taller than deck for easy grip/removal
PLUG_Y = 25.0                # parked beside the main strip on Z=0
PLUG_PITCH_X = 16.0

CB3_XY = (-41.5, 0.0)
CB4_XY = (-26.5, 0.0)

BOSS_SITES = [
    ("M3S", "M3_short", -10.5),
    ("M3",  "M3_std",     2.0),
    ("M4S", "M4_short",  16.0),
    ("M4",  "M4_std",    30.0),
]

MIN_BLIND_FLOOR_MM = 1.20
TEXT_DEPTH = 0.60            # 3 layers deboss on top surface
LABEL_SIZE = 4.2


# ---- Config loaders ---------------------------------------------------------
def load_contracts() -> tuple[dict, dict]:
    with (ROOT / "printer.yaml").open("r", encoding="utf-8") as f:
        printer = yaml.safe_load(f)
    with (ROOT / "hardware.yaml").open("r", encoding="utf-8") as f:
        hardware = yaml.safe_load(f)
    return printer, hardware


# ---- Geometry helpers -------------------------------------------------------
def chamfer_bottom_edges(part, z_tol: float, dist: float):
    """Apply a 45 deg elephant's-foot chamfer to outer edges lying on Z=0."""
    edges = [e for e in part.edges() if abs(e.bounding_box().max.Z) < z_tol]
    if edges:
        part = chamfer(edges, length=dist)
    return part


def make_4zone_bore(insert: dict, preset: dict, defaults: dict, sump_d: float, z_top: float):
    """Return a revolved solid representing the 4-zone heat-set insert bore.

    Zones (from top entry Z=z_top downward):
      1. melt_trap : depth = melt_trap_depth_mm,  D = OD + melt_trap_d_offset_mm
      2. pilot     : depth = pilot_depth_mm,      D = OD + pilot_d_offset_mm
      3. melt_zone : to insert_length_mm, tapering (OD + top_off) -> (OD + bot_off)
      4. sump      : depth = sump_depth_mm,       D = sump_d
    """
    od = float(insert["od_mm"])
    ins_l = float(insert["length_mm"])

    t_depth = float(preset.get("melt_trap_depth_mm", defaults["melt_trap_depth_mm"]))
    p_depth = float(preset.get("pilot_depth_mm", defaults["pilot_depth_mm"]))
    s_depth = float(preset.get("sump_depth_mm", defaults["sump_depth_default_mm"]))

    r_trap = (od + float(defaults["melt_trap_d_offset_mm"])) / 2.0
    r_pilot = (od + float(defaults["pilot_d_offset_mm"])) / 2.0
    r_mz_top = (od + float(defaults["melt_zone_top_offset_mm"])) / 2.0
    r_mz_bot = (od + float(defaults["melt_zone_d_offset_mm"])) / 2.0
    r_sump = sump_d / 2.0

    z1 = z_top - t_depth
    z2 = z1 - p_depth
    z3 = z_top - ins_l
    z4 = z3 - s_depth

    if z3 >= z2:
        raise ValueError(
            f"Preset {preset.get('insert')} leaves no melt-zone grip "
            f"(insert L={ins_l} <= trap+pilot={t_depth + p_depth})"
        )

    # Slight overshoot above z_top guarantees a clean Boolean subtraction
    pts = [
        (0.0, z_top + 0.1),
        (r_trap, z_top + 0.1),
        (r_trap, z1),
        (r_pilot, z1),
        (r_pilot, z2),
        (r_mz_top, z2),
        (r_mz_bot, z3),
        (r_sump, z3),
        (r_sump, z4),
        (0.0, z4),
    ]
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            Polygon(*pts, align=None)
        revolve(axis=Axis.Z)
    return bp.part


def make_supportless_cbore(fastener: dict, total_h: float, xy: tuple[float, float]):
    """Counterbore opening at Z=0 with a sacrificial 1-layer bridge at cbore roof."""
    cb_d = float(fastener["cbore_d_mm"])
    cb_h = float(fastener["cbore_depth_mm"])
    bridge_t = float(fastener["supportless_cbore_bridge_mm"])
    clr_d = float(fastener["clearance_d_mm"])

    lower = Pos(xy[0], xy[1], -0.1) * Cylinder(
        cb_d / 2.0, cb_h + 0.1, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    upper = Pos(xy[0], xy[1], cb_h + bridge_t) * Cylinder(
        clr_d / 2.0, total_h - (cb_h + bridge_t) + 0.2,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    return lower + upper


def make_v_groove_hex_patch(x0: float, x1: float, y0: float, y1: float,
                            thickness: float, border: float,
                            pitch: float, gap: float, angle_deg: float):
    """Build a faceplate-thickness swatch with 45 deg V-grooves on Z=0.

    Each hex tile starts at Z=0 with flat-to-flat = (pitch - gap) and tapers
    outward at angle_deg up to Z = depth = (gap / 2) / tan(angle_deg), merging
    into the solid backing slab above Z = depth. Zero flat bridging at Z > 0.
    """
    tan_a = math.tan(math.radians(angle_deg))
    depth = (gap / 2.0) / tan_a
    # Slight overlap of frustum tops into backing slab avoids coplanar face glitches
    overlap = 0.02
    inner_f2f = pitch - gap
    # Outer circumradius for a pointy-top hexagon given flat-to-flat distance
    inner_r = inner_f2f / math.sqrt(3.0)

    # Active inner patch rectangle (inside solid border)
    ix0, ix1 = x0 + border, x1 - border
    iy0, iy1 = y0 + border, y1 - border
    cx_mid, cy_mid = (ix0 + ix1) / 2.0, (iy0 + iy1) / 2.0

    # Generate hex centers covering the inner rectangle with margin
    dx = pitch
    dy = pitch * math.sqrt(3.0) / 2.0
    n_cols = int(math.ceil((ix1 - ix0) / dx)) + 2
    n_rows = int(math.ceil((iy1 - iy0) / dy)) + 2

    centers = []
    for row in range(-n_rows, n_rows + 1):
        cy = cy_mid + row * dy
        x_shift = (dx / 2.0) if (row % 2) else 0.0
        for col in range(-n_cols, n_cols + 1):
            cx = cx_mid + col * dx + x_shift
            if (ix0 - pitch <= cx <= ix1 + pitch) and (iy0 - pitch <= cy <= iy1 + pitch):
                centers.append((cx, cy))

    # Build backing slab (Z = depth .. thickness)
    slab_w = x1 - x0
    slab_d = y1 - y0
    slab = Pos((x0 + x1) / 2.0, (y0 + y1) / 2.0, depth) * Box(
        slab_w, slab_d, thickness - depth,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )

    # Build tapered hex tiles at Z = 0 .. depth + overlap (outward taper = -angle_deg)
    with BuildPart() as tiles_bp:
        with BuildSketch(Plane.XY):
            with Locations(*centers):
                RegularPolygon(radius=inner_r, side_count=6, rotation=30)
        extrude(amount=depth + overlap, taper=-angle_deg)

    # Clip tiles strictly to the inner patch box so grooves stay crisp inside border
    inner_clip = Pos(cx_mid, cy_mid, -0.1) * Box(
        ix1 - ix0, iy1 - iy0, depth + overlap + 0.2,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    tiles = tiles_bp.part.intersect(inner_clip)

    # Solid perimeter frame from Z = 0 .. depth + overlap around the inner rectangle
    with BuildPart() as frame_bp:
        with BuildSketch(Plane.XY):
            with Locations(((x0 + x1) / 2.0, (y0 + y1) / 2.0)):
                Rectangle(slab_w, slab_d)
                Rectangle(ix1 - ix0, iy1 - iy0, mode=Mode.SUBTRACT)
        extrude(amount=depth + overlap)

    return slab + tiles + frame_bp.part, depth


def deboss_text(label: str, xy: tuple[float, float], z_top: float,
                size: float = LABEL_SIZE, depth: float = TEXT_DEPTH):
    """Return a solid to subtract from the top surface at z_top."""
    with BuildPart() as tb:
        with BuildSketch(Plane.XY.offset(z_top - depth)):
            with Locations(xy):
                Text(label, font_size=size, align=(Align.CENTER, Align.CENTER))
        extrude(amount=depth + 0.2)
    return tb.part


def make_fit_plug(label: str, c_fit: float, x_pos: float, chamfer_mm: float):
    """Male plug for the nominal 10.0 x 10.0 (R0.8) socket using hole-basis law."""
    size = SOCKET_NOM - 2.0 * c_fit
    corner_r = max(0.3, SOCKET_CORNER_R - c_fit)
    with BuildPart() as bp:
        with BuildSketch(Plane.XY):
            RectangleRounded(size, size, corner_r)
        extrude(amount=PLUG_H)
    plug = chamfer_bottom_edges(bp.part, z_tol=0.05, dist=chamfer_mm)
    # Top edge light chamfer makes insertion self-guiding
    top_edges = [e for e in plug.edges() if abs(e.bounding_box().min.Z - PLUG_H) < 0.05]
    if top_edges:
        plug = chamfer(top_edges, length=0.35)
    plug = plug - deboss_text(label, (0.0, 0.0), PLUG_H, size=5.2, depth=TEXT_DEPTH)
    return Pos(x_pos, PLUG_Y, 0.0) * plug


# ---- Main builder -----------------------------------------------------------
def build_strip():
    printer, hardware = load_contracts()
    dfm = printer["dfm_rules"]
    ef_chamfer = float(dfm["elephants_foot_chamfer_mm"])
    v_angle = float(dfm["v_groove_angle_deg"])
    v_max_d = float(dfm["v_groove_max_depth_mm"])
    fits = printer["tolerances"]["fits_per_side_mm"]

    inserts = hardware["inserts"]
    presets = hardware["presets"]
    bore_defs = hardware["heat_set_bore_defaults"]
    fasteners = hardware["fasteners"]

    # Validate V-groove depth contract
    expected_v_depth = (HEX_GAP / 2.0) / math.tan(math.radians(v_angle))
    assert expected_v_depth <= v_max_d + 1e-6, (
        f"V-groove depth {expected_v_depth:.2f} mm exceeds v_groove_max_depth_mm={v_max_d}"
    )

    # 1. Main structural deck (X = -73 .. +39, Z = 0 .. 6.0)
    deck_w = DECK_X1 - STRIP_X0
    deck_cx = (STRIP_X0 + DECK_X1) / 2.0
    with BuildPart() as deck_bp:
        with BuildSketch(Plane.XY):
            with Locations((deck_cx, 0.0)):
                RectangleRounded(deck_w, STRIP_Y, 2.0)
        extrude(amount=BASE_T)
    body = deck_bp.part

    # 2. Local CB4 riser pad so CB4 keeps >= 2.5 mm flange above the 4.3 mm cbore
    cb4_pad = Pos(CB4_XY[0], CB4_XY[1], BASE_T - 0.1) * Cylinder(
        float(fasteners["M4"]["recommended_boss_od_mm"]) / 2.0 + 1.0,
        CB4_PAD_T - BASE_T + 0.1,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    body = body + cb4_pad

    # 3. Raised cylindrical boss islands for the 4-zone heat-set bores
    boss_info = []
    for label, preset_name, bx in BOSS_SITES:
        preset = presets[preset_name]
        ins = inserts[preset["insert"]]
        fast = fasteners[preset["thread"]]
        boss_od = float(fast["recommended_boss_od_mm"])
        t_d = float(preset["melt_trap_depth_mm"])
        p_d = float(preset["pilot_depth_mm"])
        s_d = float(preset["sump_depth_mm"])
        hole_depth = float(ins["length_mm"]) + s_d
        boss_h = max(BASE_T, hole_depth + MIN_BLIND_FLOOR_MM)
        # Snap boss height up to 0.20 mm layer multiple
        boss_h = math.ceil(boss_h / 0.20 - 1e-9) * 0.20

        if boss_h > BASE_T + 1e-6:
            riser = Pos(bx, 0.0, BASE_T - 0.1) * Cylinder(
                boss_od / 2.0, boss_h - BASE_T + 0.1,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
            body = body + riser
        boss_info.append((label, preset_name, bx, boss_h, boss_od, ins, preset, fast))

    # 4. Subtract features from deck BEFORE joining the hex patch so Z=0
    #    chamfers stay on clean, isolated solid boundaries.
    with BuildPart() as sock_bp:
        with BuildSketch(Plane.XY.offset(-0.1)):
            with Locations(SOCKET_XY):
                RectangleRounded(SOCKET_NOM, SOCKET_NOM, SOCKET_CORNER_R)
        extrude(amount=BASE_T + 0.2)
    body = body - sock_bp.part

    body = body - make_supportless_cbore(fasteners["M3"], BASE_T, CB3_XY)
    body = body - make_supportless_cbore(fasteners["M4"], CB4_PAD_T, CB4_XY)

    # Bottom 45 deg elephant's-foot chamfer on deck perimeter, socket & cbores
    body = chamfer_bottom_edges(body, z_tol=0.05, dist=ef_chamfer)

    # 5. Join the 3.0 mm faceplate-thickness 45 deg V-groove hex swatch
    hex_patch, hex_depth = make_v_groove_hex_patch(
        x0=DECK_X1 - 0.5, x1=STRIP_X1,
        y0=-STRIP_Y / 2.0, y1=STRIP_Y / 2.0,
        thickness=HEX_T, border=HEX_BORDER,
        pitch=HEX_PITCH, gap=HEX_GAP, angle_deg=v_angle,
    )
    body = body + hex_patch

    # Subtract 4-zone heat-set bores last (clean top rim entry)
    for label, preset_name, bx, boss_h, boss_od, ins, preset, fast in boss_info:
        bore = make_4zone_bore(
            insert=ins,
            preset=preset,
            defaults=bore_defs,
            sump_d=float(fast["sump_d_mm"]),
            z_top=boss_h,
        )
        body = body - Pos(bx, 0.0, 0.0) * bore

    # 6. Top-surface labels (0.60 mm deboss, clear of bosses and Z=0 hex)
    body = body - deboss_text("FIT 10", (SOCKET_XY[0], 11.2), BASE_T, size=3.4)
    body = body - deboss_text("CB3", (CB3_XY[0], 11.2), BASE_T, size=3.6)
    body = body - deboss_text("CB4", (CB4_XY[0], 11.2), BASE_T, size=3.6)
    body = body - deboss_text("K1C v0.1", (-34.0, -11.2), BASE_T, size=3.6)
    for label, _, bx, boss_h, *_ in boss_info:
        y_lab = 11.4 if label in ("M3S", "M4S") else -11.4
        body = body - deboss_text(label, (bx, y_lab), BASE_T, size=3.6)
    body = body - deboss_text("HEX 7/1", ((DECK_X1 + STRIP_X1) / 2.0, 0.0), HEX_T, size=4.0, depth=0.45)

    # 7. Build the 4 labeled hole-basis fit plugs
    fit_order = [("P", "press"), ("S", "snug"), ("L", "slip"), ("F", "free")]
    plugs = []
    plug_meta = []
    for i, (ltr, fit_name) in enumerate(fit_order):
        c_fit = float(fits[fit_name]["value"])
        px = (i - 1.5) * PLUG_PITCH_X
        plugs.append(make_fit_plug(ltr, c_fit, px, ef_chamfer))
        plug_meta.append((ltr, fit_name, c_fit, SOCKET_NOM - 2.0 * c_fit))

    return body, plugs, {
        "safe_envelope_mm": printer["machine"]["safe_envelope_mm"],
        "hex_depth_mm": hex_depth,
        "boss_info": boss_info,
        "plug_meta": plug_meta,
    }


def analyze_mesh(stl_path: Path, label: str) -> trimesh.Trimesh:
    m = trimesh.load(str(stl_path))
    bodies = m.split(only_watertight=False)
    normals = m.face_normals
    centroids = m.triangles_center
    areas = m.area_faces

    # Downward faces above Z = 0.05 mm
    mask_down = (normals[:, 2] < -0.71) & (centroids[:, 2] > 0.05)  # steeper than ~45 deg
    mask_flat = (normals[:, 2] < -0.95) & (centroids[:, 2] > 0.05)
    print(f"\n[{label}] {stl_path.name}")
    print(f"  bodies      : {len(bodies)} (all watertight: {all(b.is_watertight for b in bodies)})")
    print(f"  volume      : {sum(abs(b.volume) for b in bodies):,.1f} mm^3")
    print(f"  bbox mm     : {m.extents[0]:.2f} x {m.extents[1]:.2f} x {m.extents[2]:.2f}")
    print(f"  overhang >45: {areas[mask_down].sum():.1f} mm^2  (flat bridges nz<-0.95: {areas[mask_flat].sum():.1f} mm^2)")
    if areas[mask_flat].sum() > 0:
        zs = sorted({round(float(z), 2) for z in centroids[mask_flat, 2]})
        print(f"    flat bridge Z heights (expected CB3@3.3, CB4@4.3): {zs}")
    return m


def export_multibody_3mf(shapes: list, names: list[str], path: Path) -> None:
    """Export all bodies as separate named objects in a single .3mf via lib3mf."""
    exporter = Mesher(unit=Unit.MM)
    for shp, name in zip(shapes, names):
        shp.label = name
        exporter.add_shape(shp, linear_deflection=0.01, angular_deflection=0.1)
    exporter.write(str(path))


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    body, plugs, info = build_strip()

    all_shapes = [body, *plugs]
    all_names = ["calibration_strip", "plug_P_press", "plug_S_snug", "plug_L_slip", "plug_F_free"]
    assy = Compound(children=all_shapes)

    step_path = OUT_DIR / "calibration_strip_v01.step"
    threemf_path = OUT_DIR / "calibration_strip_v01.3mf"
    export_step(assy, str(step_path))
    export_multibody_3mf(all_shapes, all_names, threemf_path)

    # Check bed bounds & print summary
    bb = assy.bounding_box()
    env = info["safe_envelope_mm"]
    fits_bed = bb.size.X <= env[0] and bb.size.Y <= env[1] and bb.size.Z <= env[2]

    print("=== cadski v0.1 K1C Calibration Strip ===")
    print(f"  STEP        : {step_path}")
    print(f"  3MF         : {threemf_path}")
    print(f"  STEP valid  : {assy.is_valid}")
    print(f"  total bbox  : {bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f} mm  "
          f"(safe K1C {env[0]:.0f}x{env[1]:.0f}x{env[2]:.0f}: {'PASS' if fits_bed else 'FAIL'})")
    print(f"  min Z       : {bb.min.Z:.4f} mm")
    print(f"  V-hex depth : {info['hex_depth_mm']:.3f} mm (45 deg walls, Z=0 cosmetic face)")

    print("\n--- Fit Plugs (socket = 10.00 x 10.00 mm nominal, R0.8) ---")
    for ltr, name, c_fit, sz in info["plug_meta"]:
        print(f"  {ltr} ({name:5s}): c_fit={c_fit:.2f}/side -> plug {sz:.2f} x {sz:.2f} mm")

    print("\n--- 4-Zone Heat-Set Bores ---")
    for label, preset_name, bx, boss_h, boss_od, ins, preset, fast in info["boss_info"]:
        floor = boss_h - (float(ins["length_mm"]) + float(preset["sump_depth_mm"]))
        print(
            f"  {label:3s} ({preset_name:8s} -> {ins['thread']}X{int(ins['length_mm'])}): "
            f"boss OD={boss_od:.1f} H={boss_h:.2f} mm, blind floor={floor:.2f} mm"
        )

    # Verify individual meshes for watertightness, overhangs, and collisions
    import tempfile
    from build123d import export_stl

    geoms: dict[str, trimesh.Trimesh] = {}
    with tempfile.TemporaryDirectory() as tmp:
        for shp, name in zip(all_shapes, all_names):
            tmp_stl = Path(tmp) / f"{name}.stl"
            export_stl(shp, str(tmp_stl), tolerance=0.01, angular_tolerance=0.1)
            geoms[name] = trimesh.load(str(tmp_stl))

    total_vol = 0.0
    print("\n--- Mesh & Overhang Verification ---")
    for gname, gm in geoms.items():
        n = gm.face_normals
        c = gm.triangles_center
        a = gm.area_faces
        over45 = a[(n[:, 2] < -0.71) & (c[:, 2] > 0.05)].sum()
        flat_mask = (n[:, 2] < -0.95) & (c[:, 2] > 0.05)
        flat_area = a[flat_mask].sum()
        zs = sorted({round(float(z), 2) for z in c[flat_mask, 2]}) if flat_area > 0 else []
        total_vol += abs(gm.volume)
        print(
            f"  {gname:18s}: watertight={str(gm.is_watertight):5s}  "
            f"vol={abs(gm.volume):7.1f} mm^3  overhang>45={over45:5.1f} mm^2  "
            f"flat={flat_area:5.1f} mm^2  flat_Z={zs}"
        )
    print(f"\n  total solid volume: {total_vol:,.1f} mm^3 (~{total_vol / 1000 * 1.24:.1f} g @ 100% PLA)")

    # Collision check between all parts using manifold3d
    items = list(geoms.items())
    hits = 0
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            hit = items[i][1].intersection(items[j][1], engine="manifold")
            v = abs(hit.volume) if hit is not None and not hit.is_empty else 0.0
            if v > 1e-6:
                print(f"  COLLISION: {items[i][0]} <-> {items[j][0]} ({v:.3f} mm^3)")
                hits += 1
    print(f"  inter-body overlap: {'NONE (CLEAR)' if hits == 0 else f'{hits} COLLISIONS'}")
    print(f"  3MF size          : {threemf_path.stat().st_size:,} bytes")
    return 0 if (assy.is_valid and fits_bed and hits == 0) else 1


if __name__ == "__main__":
    raise SystemExit(main())
