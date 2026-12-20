"""v1.0 Auto-Generated 5-Minute Fit Coupon Generator (`--coupon <feature>`).

Boolean-intersects the real compiled part with a small crop box centered on any
critical feature (e.g. oled_24_inch, encoder_ec11, button_12mm, usbc_panel,
bumpon_pocket, hex, boss), preserves exact print orientation (Z=0), and
debosses a version/tag label on the back (non-cosmetic) face!
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml
from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Locations,
    Mesher,
    Plane,
    Pos,
    Rot,
    Text,
    Unit,
    export_step,
    extrude,
)

from .compiler import _auto_flip_for_print, _instantiate_atom
from .contracts import Contracts, load_contracts
from .features import apply_surface_field, build_face_feature, build_wall_feature
from .footprint import Footprint


def generate_coupon(spec_path: str | Path, feature_name: str, *,
                    crop_size: float = 28.0,
                    tag: str | None = None,
                    out_dir: str | Path | None = None,
                    contracts: Contracts | None = None) -> tuple[Path, Path, dict[str, Any]]:
    """Compile a single part around feature_name and export a cropped fit coupon."""
    sp = Path(spec_path).resolve()
    c = contracts or load_contracts()
    with sp.open("r", encoding="utf-8") as f:
        spec = yaml.safe_load(f)

    project = str(spec["project"])
    revision = str(spec.get("revision", "v1"))
    fastener_tier = str(spec.get("fastener_tier", "M3"))
    dest = Path(out_dir).resolve() if out_dir else (sp.parent / "out" / "coupons")
    dest.mkdir(parents=True, exist_ok=True)

    fp = Footprint.from_spec(
        spec["footprint"], fastener_tier=fastener_tier,
        contracts=c, base_dir=sp.parent,
    )

    target_part_name: str | None = None
    target_pspec: dict[str, Any] | None = None
    target_center: tuple[float, float, float] | None = None
    target_box: tuple[float, float, float] | None = None
    mode = "face"

    for pname, ps in spec.get("parts", {}).items():
        # Match face features
        for fs in ps.get("features", []):
            if fs["kind"] == feature_name:
                target_part_name = pname
                target_pspec = dict(ps)
                if fs.get("at") == "corners_inset":
                    x0, y0, x1, y1 = fp.bbox()
                    inset = float(fs.get("d", 10.4)) / 2.0 + 4.0
                    cx, cy = x0 + inset, y0 + inset
                else:
                    cx, cy = float(fs["at"][0]), float(fs["at"][1])
                target_center = (cx, cy, 0.0)
                w = crop_size if feature_name != "oled_24_inch" else max(crop_size, 70.0)
                h = crop_size if feature_name != "oled_24_inch" else max(crop_size, 46.0)
                target_box = (w, h, 40.0)
                break
        if target_pspec is not None:
            break
        # Match wall features
        for wfs in ps.get("wall_features", []):
            if wfs["kind"] == feature_name:
                target_part_name = pname
                target_pspec = dict(ps)
                info = fp.wall_info(wfs["wall"], offset_along=float(wfs.get("offset", 0.0)))
                target_center = (info.point[0], info.point[1], float(ps.get("height", 12.0)) / 2.0)
                target_box = (crop_size, crop_size, float(ps.get("height", 12.0)) + 4.0)
                mode = "wall"
                break
        if target_pspec is not None:
            break
        # Match special keyword 'hex' on any surface-textured part
        if feature_name in ("hex", "v_groove_hex") and ps.get("surface", {}).get("kind") == "v_groove_hex":
            target_part_name = pname
            target_pspec = dict(ps)
            cx, cy = fp.center()
            target_center = (cx, cy, 0.0)
            target_box = (crop_size, crop_size, 20.0)
            mode = "surface"
            break

    if target_part_name is None or target_pspec is None or target_center is None or target_box is None:
        raise ValueError(
            f"Feature {feature_name!r} not found in {sp.name} "
            "(try: oled_24_inch, encoder_ec11, button_12mm, usbc_panel, chevron_vent, bumpon_pocket, hex)"
        )

    # Build the target part with its real features & surface field (exact geometry!)
    atom = _instantiate_atom(target_part_name, target_pspec, fp, c)
    masks = []
    fgs = []
    for fs in target_pspec.get("features", []):
        fg = build_face_feature(fs, atom, c)
        fgs.append(fg)
        if fg.surface_mask is not None:
            masks.append(fg.surface_mask)
    for wfs in target_pspec.get("wall_features", []):
        fgs.append(build_wall_feature(wfs, atom, c))
    for fg in fgs:
        if fg.additive is not None:
            atom.solid = atom.solid + fg.additive
    if "surface" in target_pspec and target_pspec["surface"]:
        ss = target_pspec["surface"]
        on_face = target_pspec.get("print_face", "top") if atom.atom == "plate" else "top"
        apply_surface_field(atom, ss, masks=masks, on_face=on_face, contracts=c)
    for fg in fgs:
        if fg.subtractive is not None:
            atom.solid = atom.solid - fg.subtractive

    # Crop around target feature center
    cx, cy, cz = target_center
    bw, bh, bz = target_box
    crop_z = cz if mode == "wall" else atom.height / 2.0
    crop = Pos(cx, cy, crop_z) * Box(bw, bh, bz)
    hit = atom.solid.intersect(crop)
    solids = hit.solids() if hasattr(hit, "solids") else (list(hit) if isinstance(hit, list) else [hit])
    if not solids:
        raise RuntimeError(f"Coupon crop for {feature_name!r} produced empty geometry")
    cropped = solids[0]
    for other in solids[1:]:
        cropped = cropped + other

    atom.solid = cropped
    # Flip onto real print_face at Z=0 (preserves exact bed contact & cosmetic V-grooves!)
    coupon = _auto_flip_for_print(atom)

    # Emboss/deboss compact version label on the BACK (top Z after flipping!) face
    label_text = tag or f"{revision[:4]} {feature_name[:4].upper()}"
    bb = coupon.bounding_box()
    if mode in ("face", "surface") and bb.size.X >= 18.0 and bb.size.Y >= 18.0:
        with BuildPart() as tb:
            with BuildSketch(Plane.XY.offset(bb.max.Z - 0.45)):
                with Locations((0.0, bb.max.Y - 4.0)):
                    Text(label_text, font_size=3.0, align=(Align.CENTER, Align.CENTER))
            extrude(amount=0.6)
        # Only cut label if it doesn't break the solid into fragments
        test_cut = coupon - tb.part
        if test_cut.is_valid and len(test_cut.solids()) == 1:
            coupon = test_cut

    stem = f"{project}_coupon_{feature_name}"
    p_3mf = dest / f"{stem}.3mf"
    p_step = dest / f"{stem}.step"
    coupon.label = stem
    m = Mesher(unit=Unit.MM)
    m.add_shape(coupon, linear_deflection=0.02, angular_deflection=0.15)
    m.write(str(p_3mf))
    export_step(coupon, str(p_step))

    meta = {
        "feature": feature_name,
        "source_part": target_part_name,
        "profile": atom.profile,
        "material": atom.material,
        "print_face": atom.print_face,
        "tag": label_text,
        "bbox_mm": [round(float(bb.size.X), 2), round(float(bb.size.Y), 2), round(float(bb.size.Z), 2)],
        "volume_mm3": round(float(coupon.volume), 1),
        "path_3mf": str(p_3mf),
        "path_step": str(p_step),
    }
    return p_3mf, p_step, meta
