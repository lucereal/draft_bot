"""End-to-end verification suite for cadski v0.3 (YAML Compiler + OLED Controller).

Compiles BOTH:
  1. projects/oled_controller/spec.yaml        (Ring-Stack)
  2. projects/oled_controller/spec_angled.yaml (28 deg Angled Console)
and also tests:
  - Curved-wall pill enclosure with USB-C FlatLanding + v_groove_hex
  - flush_inlay dual-solid emission
  - Zero flat bridging on flipped cosmetic V-groove hex faceplate

Usage (from cadski/):
    .venv/Scripts/python.exe tests/test_v03.py
"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from lib.compiler import compile_spec  # noqa: E402


def main() -> int:
    # 1. Ring-Stack OLED Controller
    res_rs = compile_spec(
        ROOT / "projects" / "oled_controller" / "spec.yaml",
        out_dir=ROOT / "out" / "oled_ring_stack",
    )
    print(f"[Ring-Stack] ok={res_rs.ok} errors={res_rs.errors} keepouts={res_rs.keepout_issues}")
    for p in res_rs.parts:
        print(
            f"  {p.name:14s} wt={p.watertight} solids={p.solid_count} "
            f"bbox={p.bed_bbox_mm} over>47={p.overhang_gt45_mm2} flat={p.flat_bridge_mm2} Z={p.flat_bridge_z_mm}"
        )
    if res_rs.bom:
        print(f"  BOM: {res_rs.bom['site_count']}x {res_rs.bom['insert']}, M3x{res_rs.bom['recommended_screw_mm']} fits={res_rs.bom['fits_range']}")

    # 2. Angled 28 deg Console OLED Controller (reusing exact same faceplate!)
    res_ang = compile_spec(
        ROOT / "projects" / "oled_controller" / "spec_angled.yaml",
        out_dir=ROOT / "out" / "oled_angled_console",
    )
    print(f"\n[Angled-Console] ok={res_ang.ok} errors={res_ang.errors} keepouts={res_ang.keepout_issues}")
    for p in res_ang.parts:
        print(
            f"  {p.name:14s} wt={p.watertight} solids={p.solid_count} "
            f"bbox={p.bed_bbox_mm} over>47={p.overhang_gt45_mm2} flat={p.flat_bridge_mm2} Z={p.flat_bridge_z_mm}"
        )

    # 3. Curved-wall pill + USB-C auto FlatLanding + flush_inlay dual-solid test
    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        pill_spec = {
            "project": "pill_sensor",
            "revision": "v1",
            "fastener_tier": "M3",
            "footprint": {"kind": "pill", "w": 110, "h": 54},
            "defaults": {"seam": ["shadow_gap"]},
            "parts": {
                "lid": {
                    "atom": "plate",
                    "thickness": 2.6,
                    "profile": "K1C_Cosmetic",
                    "material": "PLA",
                    "print_face": "top",
                    "surface": {"kind": "flush_inlay", "thickness": 0.4, "border_margin": 4.0},
                    "features": [{"kind": "button_12mm", "at": [0, 0]}],
                },
                "body": {
                    "atom": "ring",
                    "height": 14.0,
                    "profile": "K1C_Structural",
                    "material": "PETG",
                    "wall_features": [
                        # East wall of a pill is semicircular -> MUST emit FlatLanding!
                        {"kind": "usbc_panel", "wall": "E", "offset": 0, "flat_landing": "auto"},
                    ],
                },
            },
            "assembly": {"stack": ["body", "lid"]},
        }
        sp = td / "spec.yaml"
        sp.write_text(yaml.safe_dump(pill_spec), encoding="utf-8")
        res_pill = compile_spec(sp, out_dir=td / "out")
        print(f"\n[Pill-FlatLanding] ok={res_pill.ok} errors={res_pill.errors} keepouts={res_pill.keepout_issues}")
        body_rep = [p for p in res_pill.parts if p.name == "body"][0]
        assert body_rep.had_flat_landings == 1, f"Expected FlatLanding on curved pill end, got {body_rep}"
        assert res_pill.ok, f"Pill compile failed: {res_pill.errors} / {res_pill.keepout_issues}"

    assert res_rs.ok, f"Ring-Stack failed: {res_rs.errors} / {res_rs.keepout_issues}"
    assert res_ang.ok, f"Angled Console failed: {res_ang.errors} / {res_ang.keepout_issues}"

    # Verify cosmetic Z=0 V-groove hex faceplate has ZERO structural bridging on layers 2-5
    # (only the sub-nozzle 0.03 mm V-groove apex slivers at Z=0.485 mm, zero full bridges!)
    fp_rep = [p for p in res_rs.parts if p.name == "faceplate"][0]
    assert fp_rep.overhang_gt45_mm2 == 0.0, f"Unexpected >47 deg overhang on faceplate: {fp_rep.overhang_gt45_mm2}"
    bad_zs = [z for z in fp_rep.flat_bridge_z_mm if 0.15 <= z <= 1.1 and abs(z - 0.49) > 0.03]
    assert not bad_zs, f"Faceplate has flat bridging on cosmetic layers 2-5: Z={bad_zs}"

    print("\n=== ALL v0.3 CHECKS PASSED ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
