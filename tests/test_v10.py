"""End-to-end verification suite for cadski v1.0 (DFM Linter, Render Sheet, Fit Coupons).

Usage (from cadski/):
    .venv/Scripts/python.exe tests/test_v10.py
"""
from __future__ import annotations

import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import trimesh
from build123d import Box, Pos, export_stl

ROOT = Path(__file__).resolve().parent.parent

from cadski.checks.dfm_lint import detect_slicer_cli, lint_mesh, lint_step_or_mesh, parse_gcode_report
from cadski.checks.render_sheet import _load_mesh_any, render_contact_sheet
from cadski.compiler import compile_spec
from cadski.coupon import generate_coupon


def main() -> int:
    print(f"slicer_cli detected: {detect_slicer_cli()}")

    # Build the parts this suite lints, so it never depends on another suite's output
    proj = ROOT / "projects" / "oled_controller"
    with ProcessPoolExecutor(max_workers=2) as pool:
        jobs = [
            pool.submit(compile_spec, proj / "spec.yaml", out_dir=ROOT / "out" / "v10_ring_stack"),
            pool.submit(compile_spec, proj / "spec_angled.yaml", out_dir=ROOT / "out" / "v10_angled_console"),
        ]
        for job in jobs:
            assert job.result().ok, job.result().errors

    # 1. DFM lint real compiled OLED Ring-Stack & Angled Console parts
    targets = [
        ("out/v10_ring_stack/faceplate_K1C_Cosmetic_PLA.step", "PLA", "K1C_Cosmetic"),
        ("out/v10_ring_stack/io_ring_K1C_Structural_PETG.step", "PETG", "K1C_Structural"),
        ("out/v10_ring_stack/base_K1C_Structural_PLA.step", "PLA", "K1C_Structural"),
        ("out/v10_angled_console/console_wedge_K1C_Structural_PLA.step", "PLA", "K1C_Structural"),
    ]
    sheet_out = ROOT / "out" / "qa_sheets"
    sheet_out.mkdir(parents=True, exist_ok=True)
    for rel, mat, prof in targets:
        p = ROOT / rel
        lr = lint_step_or_mesh(p, part_name=p.stem, material=mat, profile=prof)
        print(
            f"[{lr.status:4s}] {p.stem}: over_warn={lr.overhang_warn_mm2:.1f} "
            f"real_bridge={lr.real_bridge_mm2:.1f} slivers={lr.apex_sliver_mm2:.1f} "
            f"min_wall={lr.min_wall_sampled_mm}"
        )
        assert lr.status != "FAIL", f"Unexpected FAIL on {p.stem}: {lr.findings}"
        if "faceplate" in p.stem:
            assert lr.real_bridge_mm2 == 0.0, f"Expected 0 real bridges on V-groove hex faceplate, got {lr.real_bridge_mm2}"
        mesh = _load_mesh_any(p)
        png = render_contact_sheet(
            mesh, sheet_out / f"{p.stem}_sheet.png",
            part_name=p.stem, material=mat, profile=prof, lint=lr,
        )
        assert png.exists() and png.stat().st_size > 15_000

    # 2. Negative DFM test: cosmetic plate with a real 10 x 10 flat bridge on layer 3 (Z=0.6)
    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        bad_solid = Pos(0, 0, 1.5) * Box(30, 30, 3.0) - Pos(0, 0, 0.3) * Box(10, 10, 0.65)
        bad_stl = td / "bad.stl"
        export_stl(bad_solid, str(bad_stl))
        bad_m = trimesh.load(str(bad_stl))
        bad_lr = lint_mesh(bad_m, part_name="bad_bridge", material="PLA", profile="K1C_Cosmetic")
        assert bad_lr.status == "FAIL", f"Expected FAIL on cosmetic layer-3 bridge, got {bad_lr.status}"
        assert any(f.rule == "cosmetic_bridge_layers_2_5" for f in bad_lr.findings)
        print("[PASS] Negative test: cosmetic layer-3 flat bridge flagged FAIL")

        # Thin-wall probe: must flag a 0.6 mm wall and must actually measure a 3 mm one
        for t, expect in ((0.6, "WARN"), (3.0, "PASS")):
            stl = td / f"wall_{t}.stl"
            export_stl(Pos(0, 0, 10) * Box(30, t, 20), str(stl))
            wr = lint_mesh(trimesh.load(str(stl)), part_name=f"wall_{t}")
            assert wr.thin_wall_samples > 0, "thin-wall probe did not run"
            assert abs(wr.min_wall_sampled_mm - t) < 0.05, wr.min_wall_sampled_mm
            assert wr.status == expect, wr.findings
        print("[PASS] Thin-wall probe: 0.6 mm flagged, 3.0 mm measured")

        # 3. G-code parser negative test
        gc = td / "sample.gcode"
        gc.write_text(
            ";LAYER_CHANGE\n;LAYER_CHANGE\n;LAYER_CHANGE\n"
            ";TYPE:Bridge\nG1 X10 Y10 E1.2\n"
            "; estimated printing time (normal mode) = 14m 22s\n"
            "; total filament used [g] = 11.4\n",
            encoding="utf-8",
        )
        rep = parse_gcode_report(gc, is_cosmetic=True)
        assert rep["cosmetic_bridge_fail"] and rep["forbidden_bridge_layers_hit"] == [3]
        assert rep["estimated_grams"] == 11.4
        print(f"[PASS] G-code parser: {rep}")

    # 4. 5-minute fit coupon generation (encoder_ec11 + usbc_panel)
    spec_path = ROOT / "projects" / "oled_controller" / "spec.yaml"
    for feat, tag in [("encoder_ec11", "v1 EC11"), ("usbc_panel", "v1 USBC")]:
        p3, ps, meta = generate_coupon(spec_path, feat, crop_size=28.0, tag=tag)
        lr = lint_step_or_mesh(ps, part_name=p3.stem, material=meta["material"], profile=meta["profile"])
        assert lr.watertight and lr.status != "FAIL", f"Coupon {feat} failed lint: {lr}"
        mesh = _load_mesh_any(ps)
        png = render_contact_sheet(
            mesh, sheet_out / f"{p3.stem}_sheet.png",
            part_name=p3.stem, material=meta["material"], profile=meta["profile"], lint=lr,
        )
        print(f"[PASS] Coupon {feat}: bbox={meta['bbox_mm']} vol={meta['volume_mm3']} mm^3 status={lr.status} png={png.name}")

    print("\n=== ALL v1.0 CHECKS PASSED ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
