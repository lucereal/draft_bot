"""cadski CLI entry point (v1.0).

Usage (from cadski/):
    .venv/Scripts/python.exe cad.py compile projects/oled_controller/spec.yaml
    .venv/Scripts/python.exe cad.py compile projects/oled_controller/spec.yaml --render
    .venv/Scripts/python.exe cad.py compile projects/oled_controller/spec.yaml --coupon encoder_ec11 --render
    .venv/Scripts/python.exe cad.py lint out/oled_ring_stack/faceplate_K1C_Cosmetic_PLA.step --profile K1C_Cosmetic --render
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from checks.dfm_lint import detect_slicer_cli, lint_step_or_mesh, parse_gcode_report  # noqa: E402
from checks.render_sheet import _load_mesh_any, render_contact_sheet  # noqa: E402
from lib.compiler import compile_spec  # noqa: E402
from lib.coupon import generate_coupon  # noqa: E402


def _print_lint(lr) -> None:
    print(
        f"  DFM [{lr.status:4s}] {lr.part_name:24s} "
        f"wt={str(lr.watertight):5s}  over_warn={lr.overhang_warn_mm2:5.1f}  "
        f"real_bridge={lr.real_bridge_mm2:5.1f}  slivers={lr.apex_sliver_mm2:4.1f}  "
        f"min_wall={lr.min_wall_sampled_mm}"
    )
    for f in lr.findings:
        if f.severity != "PASS":
            print(f"    [{f.severity}] {f.rule}: {f.message}")


def cmd_compile(args: argparse.Namespace) -> int:
    if args.coupon:
        p3, ps, meta = generate_coupon(
            args.spec, args.coupon, crop_size=args.size, tag=args.tag, out_dir=args.out
        )
        print(f"=== cadski 5-min fit coupon: {args.coupon} ===")
        print(f"  source part : {meta['source_part']} ({meta['profile']} / {meta['material']}, flip={meta['print_face']})")
        print(f"  tag         : {meta['tag']}")
        print(f"  bbox        : {meta['bbox_mm']} mm   vol={meta['volume_mm3']} mm^3")
        print(f"  3MF         : {p3}")
        print(f"  STEP        : {ps}")
        lr = lint_step_or_mesh(ps, part_name=p3.stem, material=meta["material"], profile=meta["profile"])
        _print_lint(lr)
        if args.render:
            mesh = _load_mesh_any(ps)
            png = render_contact_sheet(
                mesh, p3.with_name(f"{p3.stem}_sheet.png"),
                part_name=p3.stem, material=meta["material"], profile=meta["profile"], lint=lr,
            )
            print(f"  sheet PNG   : {png}")
        return 0 if lr.status != "FAIL" else 1

    res = compile_spec(args.spec, out_dir=args.out)
    print(f"=== cadski compile: {res.project} ({res.revision}) ===")
    print(f"  out_dir     : {res.out_dir}")
    print(f"  assembly    : {res.assembly_3mf}")
    print(f"  status      : {'PASS' if res.ok else 'ISSUES FOUND'}")
    print("\n--- Parts & DFM Lint (auto-flipped onto print_face at Z=0) ---")
    any_lint_fail = False
    for p in res.parts:
        lr = lint_step_or_mesh(
            p.exported_step, part_name=p.name, material=p.material, profile=p.profile
        )
        _print_lint(lr)
        if lr.status == "FAIL":
            any_lint_fail = True
        if args.render:
            mesh = _load_mesh_any(Path(p.exported_step))
            png = render_contact_sheet(
                mesh, Path(p.exported_step).with_name(f"{p.name}_sheet.png"),
                part_name=p.name, material=p.material, profile=p.profile, lint=lr,
            )
            print(f"    -> sheet: {png}")
    if res.bom:
        b = res.bom
        print(
            f"\n--- Bolt-Length BOM ---\n"
            f"  {b['site_count']}x {b['insert']} ({b['preset']})  "
            f"stack={b['total_stack_mm']:.1f} mm  "
            f"window=[{b['needed_screw_min_mm']:.2f}, {b['max_screw_before_bottom_mm']:.2f}] mm  "
            f"rec={b['thread']}x{b['recommended_screw_mm']} mm  "
            f"fits={b['fits_range']}  blind_floor={b['blind_floor_mm']:.2f} mm"
        )
    if res.collisions:
        print("\n--- Part Collisions ---")
        for col in res.collisions:
            print(f"  {col['part_a']} <-> {col['part_b']}: {col['volume_mm3']} mm^3")
    if res.keepout_issues:
        print("\n--- Keepout Overlaps ---")
        for ko in res.keepout_issues:
            print(
                f"  {ko['feature']} (on {ko['owner_part']}) hits "
                f"{ko['hit_part']}: {ko['volume_mm3']} mm^3"
            )
    if res.errors:
        print("\n--- Errors ---")
        for e in res.errors:
            print(f"  ! {e}")
    return 0 if (res.ok and not any_lint_fail) else 1


def cmd_lint(args: argparse.Namespace) -> int:
    inp = Path(args.input)
    lr = lint_step_or_mesh(inp, part_name=inp.stem, material=args.material, profile=args.profile)
    _print_lint(lr)
    if args.render:
        mesh = _load_mesh_any(inp)
        png = render_contact_sheet(
            mesh, inp.with_name(f"{inp.stem}_sheet.png"),
            part_name=inp.stem, material=args.material, profile=args.profile, lint=lr,
        )
        print(f"  sheet PNG   : {png}")
    return 0 if lr.status != "FAIL" else 1


def cmd_gcode(args: argparse.Namespace) -> int:
    rep = parse_gcode_report(args.gcode, is_cosmetic=args.cosmetic)
    print(rep)
    return 1 if rep["cosmetic_bridge_fail"] else 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="cad", description="cadski declarative CAD compiler & QA gate")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_comp = sub.add_parser("compile", help="Compile a declarative spec.yaml (or --coupon <feature>)")
    p_comp.add_argument("spec", help="Path to spec.yaml")
    p_comp.add_argument("--out", default=None, help="Output directory override")
    p_comp.add_argument("--render", action="store_true", help="Render 10-panel DFM inspection PNG per part")
    p_comp.add_argument("--coupon", default=None, help="Export a 5-min cropped fit coupon around feature")
    p_comp.add_argument("--size", type=float, default=28.0, help="Coupon crop size (mm)")
    p_comp.add_argument("--tag", default=None, help="Custom embossed/debossed coupon label")
    p_comp.set_defaults(func=cmd_compile)

    p_lint = sub.add_parser("lint", help="Run DFM lint on a .step/.stl/.3mf in print orientation")
    p_lint.add_argument("input")
    p_lint.add_argument("--material", default="PLA")
    p_lint.add_argument("--profile", default="K1C_Structural")
    p_lint.add_argument("--render", action="store_true")
    p_lint.set_defaults(func=cmd_lint)

    p_gc = sub.add_parser("check-gcode", help="Parse OrcaSlicer/PrusaSlicer G-code comments")
    p_gc.add_argument("gcode")
    p_gc.add_argument("--cosmetic", action="store_true")
    p_gc.set_defaults(func=cmd_gcode)

    p_sl = sub.add_parser("doctor", help="Check installed slicer CLI")
    p_sl.set_defaults(func=lambda _a: (print(f"slicer_cli: {detect_slicer_cli()}"), 0)[1])

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
