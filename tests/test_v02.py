"""Comprehensive verification suite for cadski v0.2 (Footprint + 5 Atoms + 7 Seams).

Validates:
  - Layer 0 contract loading
  - Footprint Tiers 1 (rect, pill, circle, polygon, size:auto), 2 (hull, union),
    3 (svg, dxf) and all 6 contract methods
  - Footprint x Topology compatibility errors (Channel/Frame reject circle)
  - All 5 structural atoms (plate, ring, channel, wedge, frame)
  - All 7 seam modifiers + curved-wall FlatLanding
  - Assembled-state manifold3d zero-collision checks for all 5 canonical topologies
    + Hybrid Angled Ring-Stack
  - Exports v02_ring_stack_demo.{3mf,step} & v02_angled_console_demo.{3mf,step}

Usage (from cadski/):
    .venv/Scripts/python.exe tests/test_v02.py
"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

import ezdxf
import trimesh
from build123d import Compound, Location, Mesher, Unit, export_step, export_stl

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from lib import (  # noqa: E402
    Footprint,
    apply_boss_column,
    apply_gasket_groove,
    apply_kinematic_pins,
    apply_rabbet_lip,
    apply_shadow_gap,
    apply_slide_track,
    load_contracts,
    make_channel,
    make_dovetail_rail_and_slot,
    make_flat_landing,
    make_frame,
    make_plate,
    make_ring,
    make_wedge,
    size_bulkhead_for_track,
)


def to_trimesh(shape, tmp_dir: Path, name: str) -> trimesh.Trimesh:
    p = tmp_dir / f"{name}.stl"
    export_stl(shape, str(p), tolerance=0.05, angular_tolerance=0.2)
    return trimesh.load(str(p))


def assert_pair_clear(a_shape, b_shape, tmp_dir: Path, label: str) -> None:
    ma = to_trimesh(a_shape, tmp_dir, f"{label}_a")
    mb = to_trimesh(b_shape, tmp_dir, f"{label}_b")
    assert ma.is_watertight, f"{label}: part A is not watertight"
    assert mb.is_watertight, f"{label}: part B is not watertight"
    hit = ma.intersection(mb, engine="manifold")
    vol = abs(hit.volume) if hit is not None and not hit.is_empty else 0.0
    assert vol < 1e-2, f"{label}: collision detected ({vol:.3f} mm^3)"


def assert_valid_solid(part, label: str) -> None:
    assert part.solid.is_valid, f"{label}: OCCT solid is invalid"
    assert len(part.solid.solids()) == 1, f"{label}: expected 1 solid, got {len(part.solid.solids())}"
    assert part.solid.volume > 10.0, f"{label}: unexpected volume {part.solid.volume}"


def test_contracts() -> None:
    c = load_contracts()
    assert c.wall_thickness("K1C_Structural", "standard_shell") == 2.80
    assert c.wall_thickness("K1C_Structural", "heavy_structural") == 3.40
    assert c.wall_thickness("K1C_Cosmetic", "standard_shell") == 2.64
    assert c.fit_clearance("slip") == 0.18
    assert c.corner_radius_for_tier("M3") == 6.0
    assert c.corner_radius_for_tier("M4") == 8.0
    r = c.resolve_preset("M3_short")
    assert r["insert"]["length_mm"] == 3.0
    print("[PASS] Layer 0 contracts")


def test_footprints_all_tiers(tmp_dir: Path) -> None:
    c = load_contracts()

    # Create sample Tier 3 SVG & DXF files in tmp_dir
    svg_path = tmp_dir / "custom.svg"
    svg_path.write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" width="80" height="50" viewBox="0 0 80 50">'
        '<rect x="0" y="0" width="80" height="50" rx="10" ry="10" fill="black"/>'
        '</svg>',
        encoding="utf-8",
    )
    dxf_path = tmp_dir / "custom.dxf"
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    msp.add_lwpolyline([(0, 0), (70, 0), (70, 40), (50, 55), (0, 55)], close=True)
    doc.saveas(str(dxf_path))

    specs = [
        ("rect", {"kind": "rect", "w": 120, "h": 60}),
        ("rect_auto", {"kind": "rect", "size": "auto", "margin": 8.0}),
        ("pill", {"kind": "pill", "w": 120, "h": 50}),
        ("circle", {"kind": "circle", "d": 80}),
        ("polygon", {"kind": "polygon", "sides": 6, "d": 80}),
        ("hull", {
            "kind": "hull",
            "shapes": [
                {"kind": "rect", "w": 100, "h": 50, "at": [0, 20]},
                {"kind": "rect", "w": 70, "h": 34, "at": [0, -25]},
            ],
        }),
        ("union", {
            "kind": "union",
            "shapes": [
                {"kind": "rect", "w": 80, "h": 50, "at": [0, 0]},
                {"kind": "rect", "w": 40, "h": 40, "at": [35, 15]},
            ],
        }),
        ("svg", {"kind": "svg", "path": str(svg_path)}),
        ("dxf", {"kind": "dxf", "path": str(dxf_path)}),
    ]

    for label, spec in specs:
        req = (82.0, 41.0) if spec.get("size") == "auto" else None
        fp = Footprint.from_spec(spec, contracts=c, required_bbox=req)
        assert fp.outer_face().area > 100.0, f"{label}: invalid outer_face"
        assert fp.inner_cavity(2.8).area < fp.outer_face().area, f"{label}: inner_cavity invalid"
        assert fp.seam_midline(2.8).length > 20.0, f"{label}: seam_midline invalid"
        sites = fp.fastener_sites(2.8)
        assert len(sites) >= 3, f"{label}: expected >=3 fastener sites, got {len(sites)}"
        wl = fp.wall_location("N")
        assert wl is not None, f"{label}: wall_location('N') failed"
        ok_bed, sz = fp.validate_bed()
        assert ok_bed, f"{label}: exceeds safe bed {sz}"
        if label == "rect_auto":
            # 82 + 16 = 98 -> snapped to 100; 41 + 16 = 57 -> snapped to 60
            assert abs(sz[0] - 100.0) < 0.01 and abs(sz[1] - 60.0) < 0.01, f"auto size wrong: {sz}"

    # Verify Footprint x Topology validation: Channel & Frame MUST reject pure circle
    circle_fp = Footprint.from_spec({"kind": "circle", "d": 80}, contracts=c)
    for bad_name, fn in [("channel", make_channel), ("frame", make_frame)]:
        try:
            fn(circle_fp, contracts=c)
            raise AssertionError(f"{bad_name} should have rejected pure circle footprint")
        except ValueError:
            pass

    # Verify FlatLanding helper: flat rect -> None, curved circle -> solid pad
    rect_fp = Footprint.from_spec({"kind": "rect", "w": 100, "h": 60}, contracts=c)
    pad_rect, _ = make_flat_landing(rect_fp, "N", width=16, height=10)
    assert pad_rect is None, "Flat rect wall should not generate a FlatLanding pad"
    pad_circ, _ = make_flat_landing(circle_fp, "N", width=16, height=10)
    assert pad_circ is not None and pad_circ.volume > 10.0, "Curved wall should generate FlatLanding pad"

    print(f"[PASS] Footprints Tiers 1-3 ({len(specs)} shapes) + topology gate + FlatLanding")


def test_atoms_and_wedges_across_tiers(tmp_dir: Path) -> None:
    c = load_contracts()
    for label, spec in [
        ("rect", {"kind": "rect", "w": 120, "h": 60}),
        ("pill", {"kind": "pill", "w": 120, "h": 54}),
        ("circle", {"kind": "circle", "d": 80}),
        ("hull", {
            "kind": "hull",
            "shapes": [
                {"kind": "rect", "w": 110, "h": 52, "at": [0, 20]},
                {"kind": "circle", "d": 48, "at": [0, -24]},
            ],
        }),
    ]:
        fp = Footprint.from_spec(spec, contracts=c)
        p = make_plate(fp, thickness=3.0, name=f"plate_{label}")
        r = make_ring(fp, height=12.0, name=f"ring_{label}")
        w = make_wedge(fp, angle_deg=28.0, back_height=55.0, name=f"wedge_{label}")
        assert_valid_solid(p, f"plate_{label}")
        assert_valid_solid(r, f"ring_{label}")
        assert_valid_solid(w, f"wedge_{label}")
        # Verify Wedge reuses exact same unscaled plate on top port without collision
        p_posed = p.moved(w.ports["top"] * Location((-fp.center()[0], -fp.center()[1], 0.0)))
        assert_pair_clear(w.solid, p_posed.solid, tmp_dir, f"wedge_plate_{label}")
    print("[PASS] Plate / Ring / Wedge across rect, pill, circle, hull")


def test_topologies_and_seams(tmp_dir: Path) -> None:
    c = load_contracts()
    fp = Footprint.from_spec({"kind": "rect", "w": 120, "h": 60}, contracts=c)

    # ---- Topology 2: Ring-Stack (exact spec.yaml example!) ------------------
    base = make_plate(fp, thickness=2.8, name="base", profile="K1C_Structural", material="PLA")
    bat_ring = make_ring(fp, height=15.0, name="battery_ring", profile="K1C_Structural", material="PETG")
    io_ring = make_ring(fp, height=12.0, name="io_ring", profile="K1C_Structural", material="PETG")
    faceplate = make_plate(fp, thickness=3.0, name="faceplate", profile="K1C_Cosmetic", material="PLA")

    # Apply rabbet_lip + shadow_gap across all 3 seams
    for lo, up in [(base, bat_ring), (bat_ring, io_ring), (io_ring, faceplate)]:
        apply_shadow_gap(lo, up)
        apply_rabbet_lip(lo, up, depth=1.2)
    # Apply gasket groove on battery_ring top? Test on a separate clone below so
    # rabbet_lip and gasket_groove don't share the same midline groove.
    # First verify BOM solver honestly flags M3_short dead-zone (25.55..27.80 -> no M3x25/M3x30 fit)
    base_chk = make_plate(fp, thickness=2.8, name="base_chk", profile="K1C_Structural", material="PLA")
    bat_chk = make_ring(fp, height=15.0, name="bat_chk", profile="K1C_Structural", material="PETG")
    io_chk = make_ring(fp, height=12.0, name="io_chk", profile="K1C_Structural", material="PETG")
    fp_chk = make_plate(fp, thickness=3.0, name="fp_chk", profile="K1C_Cosmetic", material="PLA")
    bad_bom = apply_boss_column([base_chk, bat_chk, io_chk, fp_chk], preset="M3_short")
    assert not bad_bom.fits_range, "Expected M3_short on 2.8+15+12 stack to flag dead-zone screw length"

    # Using M3_std (M3X5) shifts clamp span cleanly so standard M3x25 fits inside engagement/sump bounds
    bom = apply_boss_column(
        [base, bat_ring, io_ring, faceplate],
        preset="M3_std",
        supportless_cbore=True,
    )
    assert bom.blind_floor_mm >= c.min_blind_floor_mm - 1e-6, f"blind floor too thin: {bom.blind_floor_mm}"
    assert bom.recommended_screw_mm is not None and bom.fits_range, f"BOM solver failed: {bom}"

    # Verify assembled stack poses have zero collisions
    z_cursor = 0.0
    posed_stack = []
    for part in [base, bat_ring, io_ring, faceplate]:
        assert_valid_solid(part, f"ring_stack.{part.name}")
        posed_stack.append(part.moved(Location((0.0, 0.0, z_cursor))))
        z_cursor += part.height
    for i in range(len(posed_stack) - 1):
        assert_pair_clear(
            posed_stack[i].solid, posed_stack[i + 1].solid,
            tmp_dir, f"ring_stack_{i}_{i+1}",
        )
    print(
        f"[PASS] Topology 2 (Ring-Stack): {bom.site_count}x {bom.insert}, "
        f"stack={bom.total_stack_mm:.1f} mm, rec screw=M3x{bom.recommended_screw_mm:.0f} mm "
        f"(floor={bom.blind_floor_mm:.2f} mm)"
    )

    # ---- Topology 3: U-Shell (base + Channel + slide_track) + Bulkheads -----
    ch_base = make_plate(fp, thickness=2.8, name="u_base", profile="K1C_Structural")
    ch = make_channel(fp, height=25.0, open_ends=2, name="u_channel")
    apply_slide_track(ch, plate_t=2.0, fit="slip")
    assert ch.solid.is_valid and len(ch.solid.solids()) == 2, "open_ends=2 channel should yield 2 rail walls"
    u_shell = ch_base.solid + ch.solid.moved(Location((0.0, 0.0, ch_base.height - 0.1)))
    assert u_shell.is_valid and len(u_shell.solids()) == 1, "fused U-shell should be 1 solid"
    bh = size_bulkhead_for_track(ch, name="bulkhead")
    assert_valid_solid(bh, "bulkhead")
    # Place bulkhead upright inside positive-X track of U-shell and verify ZERO collision
    st = ch.metadata["slide_track"]
    from build123d import Rot
    bh_posed = (Rot(0, 0, 90) * Rot(90, 0, 0)) * bh.solid
    bb_bh = bh_posed.bounding_box()
    bh_posed = bh_posed.moved(Location((
        st["u_slots"][0] - (bb_bh.min.X + bb_bh.max.X) / 2.0,
        -(bb_bh.min.Y + bb_bh.max.Y) / 2.0,
        ch_base.height + 0.5 * st["fit_per_side_mm"] - bb_bh.min.Z,
    )))
    assert_pair_clear(u_shell, bh_posed, tmp_dir, "channel_bulkhead")
    print("[PASS] Topology 3 (U-Shell Channel + slide_track + drop-in Bulkhead)")

    # ---- Topology 4: Open Debug Sled (Frame) inside hollow Ring Sleeve ------
    sleeve = make_ring(fp, height=60.0, name="outer_sleeve", material="PLA")
    sled = make_frame(fp, height=4.0, name="debug_sled", material="PETG")
    assert_valid_solid(sleeve, "outer_sleeve")
    assert_valid_solid(sled, "debug_sled")
    assert_pair_clear(sleeve.solid, sled.solid.moved(Location((0, 0, 10.0))), tmp_dir, "sleeve_sled")
    print("[PASS] Topology 4 (Open Debug Sled inside hollow Ring Sleeve)")

    # ---- Topology 5: Angled Desktop Console (Wedge 28 deg + SAME faceplate) -
    wedge = make_wedge(fp, angle_deg=28.0, back_height=55.0, name="console_wedge")
    w_base = make_plate(wedge.base_footprint, thickness=2.8, name="wedge_base", profile="K1C_Structural")
    w_fp = make_plate(fp, thickness=3.0, name="console_faceplate", profile="K1C_Cosmetic")
    apply_shadow_gap(wedge, w_fp)
    apply_rabbet_lip(wedge, w_fp, depth=1.2)
    apply_kinematic_pins(w_base, wedge, d=3.0, height=2.2)
    assert_valid_solid(wedge, "console_wedge")
    assert_valid_solid(w_base, "wedge_base")
    assert_valid_solid(w_fp, "console_faceplate")
    w_fp_posed = w_fp.moved(wedge.ports["top"] * Location((-fp.center()[0], -fp.center()[1], 0.0)))
    assert_pair_clear(wedge.solid, w_fp_posed.solid, tmp_dir, "wedge_faceplate")
    print("[PASS] Topology 5 (Angled 28 deg Console + rabbet_lip + shadow_gap + kinematic_pins)")

    # ---- Hybrid: Angled Ring-Stack (base -> wedge -> ring -> faceplate) -----
    h_wedge = make_wedge(fp, angle_deg=28.0, back_height=55.0, name="hybrid_wedge")
    h_ring = make_ring(fp, height=12.0, name="hybrid_io_ring")
    h_fp = make_plate(fp, thickness=3.0, name="hybrid_faceplate", profile="K1C_Cosmetic")
    apply_shadow_gap(h_wedge, h_ring)
    apply_rabbet_lip(h_wedge, h_ring, depth=1.2)
    apply_shadow_gap(h_ring, h_fp)
    apply_rabbet_lip(h_ring, h_fp, depth=1.2)
    h_ring_posed = h_ring.moved(h_wedge.ports["top"] * Location((-fp.center()[0], -fp.center()[1], 0.0)))
    h_fp_posed = h_fp.moved(h_ring_posed.ports["top"] * Location((-fp.center()[0], -fp.center()[1], 0.0)))
    assert_pair_clear(h_wedge.solid, h_ring_posed.solid, tmp_dir, "hybrid_wedge_ring")
    assert_pair_clear(h_ring_posed.solid, h_fp_posed.solid, tmp_dir, "hybrid_ring_fp")
    print("[PASS] Hybrid (Angled Ring-Stack: wedge -> ring -> faceplate)")

    # ---- Remaining Seam Modifiers: gasket_groove & dovetail_rail ------------
    g_ring = make_ring(fp, height=12.0, name="gasket_ring")
    apply_gasket_groove(g_ring, face="top")
    assert_valid_solid(g_ring, "gasket_ring")

    dt_male, dt_fem_cut = make_dovetail_rail_and_slot(length=30.0, width=10.0, depth=3.0, fit="slip")
    from build123d import Box, Pos
    # Build centered block around female slot
    dt_block = Pos(0.0, 0.0, 3.0) * Box(20.0, 30.0, 6.0)
    dt_block = dt_block - dt_fem_cut
    assert_pair_clear(dt_block, dt_male, tmp_dir, "dovetail_mate")
    print("[PASS] gasket_groove (TPU 1.75 mm) + dovetail_rail (45 deg flat-print, zero collision)")

    # ---- Export showcase .3mf & .step demos ---------------------------------
    out_dir = ROOT / "out"
    out_dir.mkdir(parents=True, exist_ok=True)
    for demo_name, parts in [
        ("v02_ring_stack_demo", posed_stack),
        ("v02_angled_console_demo", [
            w_base.moved(Location((0, 0, -w_base.height - 4.0))),
            wedge,
            w_fp_posed.moved(Location((0, 0, 8.0))),  # slightly exploded for inspection
        ]),
    ]:
        shapes = [p.solid for p in parts]
        for p in parts:
            p.solid.label = p.name
        export_step(Compound(children=shapes), str(out_dir / f"{demo_name}.step"))
        m = Mesher(unit=Unit.MM)
        for s in shapes:
            m.add_shape(s, linear_deflection=0.02, angular_deflection=0.15)
        m.write(str(out_dir / f"{demo_name}.3mf"))
    print("[PASS] Exported out/v02_ring_stack_demo.{3mf,step} & out/v02_angled_console_demo.{3mf,step}")


def main() -> int:
    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        test_contracts()
        test_footprints_all_tiers(td)
        test_atoms_and_wedges_across_tiers(td)
        test_topologies_and_seams(td)
    print("\n=== ALL v0.2 CHECKS PASSED ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
