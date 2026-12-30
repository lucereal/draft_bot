"""Declarative YAML compiler (Layer 5) for cadski.

Pipeline (modular_3d_printing_theory.md Block 5):
  1. Schema & Compatibility Gate (Footprint x Topology, K1C bed bounds, presets)
  2. Strict 5-Phase Boolean Build per Part:
     Base Atom -> +Additive -> -Masked Surface Field -> -Subtractive -> DFM Lint
  3. Assembled-State manifold3d Verification (parts + keepouts + driver_access)
  4. Bolt-Length BOM Solver
  5. Auto-Flip each part onto print_face at Z=0 + Export .3mf/.step + compile_report.json
"""
from __future__ import annotations

import json
import tempfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import trimesh
import yaml
from build123d import Compound, Location, Mesher, Part, Rot, Unit, export_step, export_stl

from .atoms import AtomPart, make_channel, make_frame, make_plate, make_ring, make_wedge
from .contracts import Contracts, load_contracts
from .features import FeatureGeometry, apply_surface_field, build_face_feature, build_wall_feature
from .footprint import Footprint
from .seams import (
    BoltStackResult,
    apply_boss_column,
    apply_gasket_groove,
    apply_kinematic_pins,
    apply_rabbet_lip,
    apply_shadow_gap,
    apply_slide_track,
)


@dataclass
class PartDFMReport:
    name: str
    atom: str
    profile: str
    material: str
    print_face: str
    valid_occt: bool
    solid_count: int
    watertight: bool
    volume_mm3: float
    est_mass_100pct_g: float
    bed_bbox_mm: list[float]
    fits_k1c_bed: bool
    overhang_gt45_mm2: float
    flat_bridge_mm2: float
    flat_bridge_z_mm: list[float]
    had_flat_landings: int = 0
    exported_3mf: str = ""
    exported_step: str = ""


@dataclass
class CompileResult:
    project: str
    revision: str
    out_dir: str
    ok: bool
    bom: dict[str, Any] | None
    parts: list[PartDFMReport]
    collisions: list[dict[str, Any]]
    keepout_issues: list[dict[str, Any]]
    assembly_3mf: str
    assembly_step: str
    errors: list[str] = field(default_factory=list)


def _auto_flip_for_print(part: AtomPart) -> Part:
    """Orient part flat onto its declared print_face sitting strictly on Z=0."""
    solid = part.solid
    pf = part.print_face
    if pf == "top":
        solid = Rot(180.0, 0.0, 0.0) * solid
    elif pf == "front":
        solid = Rot(90.0, 0.0, 0.0) * solid
    elif pf == "rear":
        solid = Rot(-90.0, 0.0, 0.0) * solid
    elif pf != "bottom":
        raise ValueError(f"Unsupported print_face={pf!r} on part {part.name!r}")

    bb = solid.bounding_box()
    cx = (bb.min.X + bb.max.X) / 2.0
    cy = (bb.min.Y + bb.max.Y) / 2.0
    return solid.moved(Location((-cx, -cy, -bb.min.Z)))


def _instantiate_atom(name: str, pspec: dict[str, Any], footprint: Footprint,
                      contracts: Contracts) -> AtomPart:
    atom_kind = pspec["atom"]
    profile = pspec.get("profile", "K1C_Cosmetic" if atom_kind == "plate" else "K1C_Structural")
    material = pspec.get("material", "PLA")
    print_face = pspec.get("print_face", "bottom")
    wall_t = pspec.get("wall_t")
    wall_role = pspec.get("wall_role", "standard_shell")

    # Validate profile & material against Layer 0 contracts
    contracts.wall_thickness(profile, wall_role)
    contracts.material_info(material)

    if atom_kind == "plate":
        return make_plate(
            footprint,
            thickness=float(pspec.get("thickness", 2.8)),
            name=name, profile=profile, material=material,
            print_face=print_face, contracts=contracts,
        )
    if atom_kind == "ring":
        return make_ring(
            footprint,
            height=float(pspec.get("height", 12.0)),
            wall_t=float(wall_t) if wall_t is not None else None,
            wall_role=wall_role, name=name, profile=profile,
            material=material, print_face=print_face, contracts=contracts,
        )
    if atom_kind == "channel":
        re_raw = pspec.get("rail_edges")
        re = (int(re_raw[0]), int(re_raw[1])) if re_raw else None
        ch = make_channel(
            footprint,
            height=float(pspec.get("height", 25.0)),
            wall_t=float(wall_t) if wall_t is not None else None,
            wall_role=wall_role, open_ends=int(pspec.get("open_ends", 2)),
            rail_edges=re, name=name, profile=profile,
            material=material, print_face=print_face, contracts=contracts,
        )
        if pspec.get("tracks"):
            apply_slide_track(
                ch, plate_t=float(pspec.get("track_plate_t", 2.0)),
                fit=pspec.get("track_fit", "slip"), contracts=contracts,
            )
        return ch
    if atom_kind == "wedge":
        return make_wedge(
            footprint,
            angle_deg=float(pspec.get("angle", 28.0)),
            back_height=float(pspec["back_height"]) if "back_height" in pspec else None,
            front_height=float(pspec["front_height"]) if "front_height" in pspec else None,
            wall_t=float(wall_t) if wall_t is not None else None,
            wall_role=wall_role, name=name, profile=profile,
            material=material, print_face=print_face, contracts=contracts,
        )
    if atom_kind == "frame":
        re_raw = pspec.get("rail_edges")
        re = (int(re_raw[0]), int(re_raw[1])) if re_raw else None
        return make_frame(
            footprint,
            height=float(pspec.get("height", 4.0)),
            fit=pspec.get("fit", "slip"), rail_edges=re,
            name=name, profile=profile, material=material,
            print_face=print_face, contracts=contracts,
        )
    raise ValueError(f"Unknown atom kind {atom_kind!r} on part {name!r}")


def _to_trimesh(shape, tmp_dir: Path, tag: str) -> trimesh.Trimesh:
    p = tmp_dir / f"{tag}.stl"
    export_stl(shape, str(p), tolerance=0.04, angular_tolerance=0.2)
    return trimesh.load(str(p))


def _export_single_3mf(shape: Part, label: str, path: Path) -> None:
    shape.label = label
    m = Mesher(unit=Unit.MM)
    m.add_shape(shape, linear_deflection=0.02, angular_deflection=0.15)
    m.write(str(path))


def _export_multi_3mf(shapes: list[Part], names: list[str], path: Path) -> None:
    m = Mesher(unit=Unit.MM)
    for s, n in zip(shapes, names):
        s.label = n
        m.add_shape(s, linear_deflection=0.02, angular_deflection=0.15)
    m.write(str(path))


def compile_spec(spec_path: str | Path, *,
                 out_dir: str | Path | None = None,
                 contracts: Contracts | None = None) -> CompileResult:
    """Compile a declarative spec.yaml into validated .3mf/.step & JSON report."""
    sp = Path(spec_path).resolve()
    c = contracts or load_contracts()
    with sp.open("r", encoding="utf-8") as f:
        spec = yaml.safe_load(f)

    project = str(spec["project"])
    revision = str(spec.get("revision", "v1"))
    fastener_tier = str(spec.get("fastener_tier", "M3"))
    dest = Path(out_dir).resolve() if out_dir else (sp.parent / "out" / revision)
    dest.mkdir(parents=True, exist_ok=True)

    # 1. Footprint & Compatibility Gate
    fp = Footprint.from_spec(
        spec["footprint"], fastener_tier=fastener_tier,
        contracts=c, base_dir=sp.parent,
    )
    ok_bed, fp_sz = fp.validate_bed()
    env = c.safe_envelope_mm
    errors: list[str] = []
    if not ok_bed:
        errors.append(
            f"Footprint {fp_sz[0]:.1f}x{fp_sz[1]:.1f} mm exceeds K1C safe bed {env[0]:.0f}x{env[1]:.0f} mm"
        )

    part_specs: dict[str, dict[str, Any]] = dict(spec.get("parts", {}))
    asm_spec: dict[str, Any] = dict(spec.get("assembly", {}))
    stack_raw: list[Any] = list(asm_spec.get("stack", list(part_specs.keys())))
    default_seams: list[str] = list(spec.get("defaults", {}).get("seam", []))

    # Instantiate Phase-1 Base Atoms along the assembly stack (supporting inline atom dicts!)
    parts_ordered: list[AtomPart] = []
    pspecs_ordered: list[dict[str, Any]] = []
    inline_idx = 0
    for item in stack_raw:
        if isinstance(item, str):
            if item not in part_specs:
                raise KeyError(f"assembly.stack references unknown part {item!r}")
            ps = dict(part_specs[item])
            atom = _instantiate_atom(item, ps, fp, c)
        elif isinstance(item, dict):
            inline_idx += 1
            iname = str(item.get("name", f"{item['atom']}_{inline_idx}"))
            ps = dict(item)
            atom = _instantiate_atom(iname, ps, fp, c)
        else:
            raise ValueError(f"Invalid assembly.stack entry: {item!r}")
        parts_ordered.append(atom)
        pspecs_ordered.append(ps)

    # If a Wedge sits immediately above a base Plate, size base to wedge.base_footprint
    # so base matches the vertical projection flush with zero overhang!
    for i in range(1, len(parts_ordered)):
        if parts_ordered[i].atom == "wedge" and parts_ordered[i - 1].atom == "plate":
            w_base_fp = parts_ordered[i].base_footprint
            if w_base_fp is not None:
                parts_ordered[i - 1] = _instantiate_atom(
                    parts_ordered[i - 1].name, pspecs_ordered[i - 1], w_base_fp, c
                )

    # 2. Build FeatureGeometries (Phase 2 additive, Phase 3 masked surface, Phase 4 subtractive)
    feats_per_part: list[list[FeatureGeometry]] = []
    inlay_solids: list[tuple[str, Part]] = []
    for atom, ps in zip(parts_ordered, pspecs_ordered):
        fg_list: list[FeatureGeometry] = []
        masks = []
        for fspec in ps.get("features", []):
            fg = build_face_feature(fspec, atom, c)
            fg_list.append(fg)
            if fg.surface_mask is not None:
                masks.append(fg.surface_mask)
        for wfspec in ps.get("wall_features", []):
            fg = build_wall_feature(wfspec, atom, c)
            fg_list.append(fg)
        feats_per_part.append(fg_list)

        # Phase 2: Additive feature solids (FlatLandings, collars)
        for fg in fg_list:
            if fg.additive is not None:
                atom.solid = atom.solid + fg.additive

        # Auto-protect blind heat-set boss zones from surface textures (preserves >= 1.20 mm floor)
        clamp_cfg = asm_spec.get("clamp")
        if clamp_cfg and clamp_cfg.get("kind") == "boss_column" and atom is parts_ordered[-1]:
            c_info = c.resolve_preset(str(clamp_cfg["preset"]))
            b_od = float(c_info["fastener"]["recommended_boss_od_mm"])
            from build123d import BuildSketch, Circle, Locations, Plane
            for bsx, bsy in atom.footprint.fastener_sites(
                wall_t=atom.wall_t, preset=str(clamp_cfg["preset"])
            ):
                with BuildSketch(Plane.XY) as bmsk:
                    with Locations((bsx, bsy)):
                        Circle(b_od / 2.0 + 1.0)
                masks.extend(bmsk.sketch.faces())

        # Phase 3: Masked Surface Field (outside union(surface_mask))
        if "surface" in ps and ps["surface"]:
            surf_list = ps["surface"] if isinstance(ps["surface"], list) else [ps["surface"]]
            on_face = ps.get("print_face", "top") if atom.atom == "plate" else "top"
            for ss in surf_list:
                inlay = apply_surface_field(
                    atom, ss, masks=masks, on_face=on_face, contracts=c
                )
                if inlay is not None:
                    inlay_solids.append((f"{atom.name}_inlay", inlay))

        # Phase 4: Subtractive feature cutouts
        for fg in fg_list:
            if fg.subtractive is not None:
                atom.solid = atom.solid - fg.subtractive

    # Apply Seams across every adjacent pair matching the same footprint
    for i in range(len(parts_ordered) - 1):
        lo, up = parts_ordered[i], parts_ordered[i + 1]
        # Skip cross-footprint seam if base plate matches a wedge's projected bottom
        if up.atom == "wedge" and lo.atom == "plate":
            if "kinematic_pins" in default_seams:
                apply_kinematic_pins(lo, up, contracts=c)
            continue
        seams = list(pspecs_ordered[i + 1].get("seam", default_seams))
        if "shadow_gap" in seams:
            apply_shadow_gap(lo, up, contracts=c)
        if "rabbet_lip" in seams:
            apply_rabbet_lip(lo, up, depth=1.2, contracts=c)
        if "gasket_groove" in seams:
            apply_gasket_groove(lo, face="top", contracts=c)
        if "kinematic_pins" in seams:
            apply_kinematic_pins(lo, up, contracts=c)

    # Apply Boss Column clamp ONLY when no Wedge breaks vertical bolt alignment
    # (for Wedge stacks, clamp applies to vertical sub-stack above the Wedge!).
    bom_result: BoltStackResult | None = None
    clamp_spec = asm_spec.get("clamp")
    if clamp_spec and clamp_spec.get("kind") == "boss_column":
        preset = str(clamp_spec["preset"])
        wedge_indices = [idx for idx, p in enumerate(parts_ordered) if p.atom == "wedge"]
        clamp_group = parts_ordered if not wedge_indices else parts_ordered[wedge_indices[-1] + 1:]
        if len(clamp_group) >= 2:
            bom_result = apply_boss_column(
                clamp_group,
                preset=preset,
                supportless_cbore=bool(clamp_spec.get("supportless_cbore", True)),
                contracts=c,
            )
            if not bom_result.fits_range:
                errors.append(
                    f"BOM clamp {preset}: screw window "
                    f"[{bom_result.needed_screw_min_mm:.2f}, {bom_result.max_screw_before_bottom_mm:.2f}] mm "
                    f"misses standard {bom_result.thread} lengths"
                )

    # 3. Compute True 3D Assembled Poses (propagating Wedge tilted top port!)
    posed_parts: list[AtomPart] = []
    pose_locs: list[Location] = []
    cur_loc = Location((0.0, 0.0, 0.0))
    for i, part in enumerate(parts_ordered):
        cx, cy = part.footprint.center() if part.base_footprint is None else part.base_footprint.center()
        posed = part.moved(cur_loc)
        posed_parts.append(posed)
        pose_locs.append(cur_loc)
        # Advance cur_loc to part's 'top' port (tilted for Wedge!)
        top_port = posed.ports.get("top")
        if top_port is not None:
            # Map next part's bottom centroid (cx, cy, 0) onto top_port
            if i + 1 < len(parts_ordered):
                nxt_fp = parts_ordered[i + 1].base_footprint or parts_ordered[i + 1].footprint
                ncx, ncy = nxt_fp.center()
                cur_loc = top_port * Location((-ncx, -ncy, 0.0))
            else:
                cur_loc = top_port

    # 4. Mesh / Overhang / Collision / Keepout Checks + Auto-Flip Export
    part_reports: list[PartDFMReport] = []
    collisions: list[dict[str, Any]] = []
    keepout_issues: list[dict[str, Any]] = []

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        posed_meshes: list[trimesh.Trimesh] = []

        for idx, (orig, posed, fg_list) in enumerate(zip(parts_ordered, posed_parts, feats_per_part)):
            # Auto-flip onto declared print_face at Z = 0
            flipped = _auto_flip_for_print(orig)
            fname = f"{orig.name}_{orig.profile}_{orig.material}"
            p_3mf = dest / f"{fname}.3mf"
            p_step = dest / f"{fname}.step"
            _export_single_3mf(flipped, orig.name, p_3mf)
            export_step(flipped, str(p_step))

            pm = _to_trimesh(flipped, td, f"print_{orig.name}")
            am = _to_trimesh(posed.solid, td, f"asm_{orig.name}")
            posed_meshes.append(am)

            n = pm.face_normals
            cen = pm.triangles_center
            area = pm.area_faces
            over45 = float(area[(n[:, 2] < -0.73) & (cen[:, 2] > 0.05) & (n[:, 2] > -0.95)].sum())
            flat_mask = (n[:, 2] < -0.95) & (cen[:, 2] > 0.05)
            flat_area = float(area[flat_mask].sum())
            flat_zs = sorted({round(float(z), 2) for z in cen[flat_mask, 2]}) if flat_area > 0 else []
            ext = [round(float(x), 2) for x in pm.extents]
            fits = (ext[0] <= env[0] and ext[1] <= env[1] and ext[2] <= env[2])
            vol = float(abs(pm.volume))
            landings = sum(1 for fg in fg_list if (fg.metadata or {}).get("had_flat_landing"))

            part_reports.append(PartDFMReport(
                name=orig.name,
                atom=orig.atom,
                profile=orig.profile,
                material=orig.material,
                print_face=orig.print_face,
                valid_occt=bool(orig.solid.is_valid),
                solid_count=len(orig.solid.solids()),
                watertight=bool(pm.is_watertight),
                volume_mm3=round(vol, 1),
                est_mass_100pct_g=round(vol / 1000.0 * 1.24, 1),
                bed_bbox_mm=ext,
                fits_k1c_bed=fits,
                overhang_gt45_mm2=round(over45, 2),
                flat_bridge_mm2=round(flat_area, 2),
                flat_bridge_z_mm=flat_zs,
                had_flat_landings=landings,
                exported_3mf=str(p_3mf),
                exported_step=str(p_step),
            ))
            if not pm.is_watertight or not orig.solid.is_valid or len(orig.solid.solids()) != 1:
                errors.append(
                    f"Part {orig.name}: invalid mesh (valid={orig.solid.is_valid}, "
                    f"solids={len(orig.solid.solids())}, watertight={pm.is_watertight})"
                )
            if not fits:
                errors.append(f"Part {orig.name}: bbox {ext} exceeds K1C safe bed")

        # Pairwise assembled part collision check
        for i in range(len(posed_meshes)):
            for j in range(i + 1, len(posed_meshes)):
                hit = posed_meshes[i].intersection(posed_meshes[j], engine="manifold")
                v = float(abs(hit.volume)) if hit is not None and not hit.is_empty else 0.0
                if v > 1e-2:
                    collisions.append({
                        "part_a": parts_ordered[i].name,
                        "part_b": parts_ordered[j].name,
                        "volume_mm3": round(v, 3),
                    })
                    errors.append(
                        f"Collision {parts_ordered[i].name} <-> {parts_ordered[j].name}: {v:.3f} mm^3"
                    )

        # Keepout collision check (COTS bodies vs ALL structural parts in assembly!)
        for owner_idx, (fg_list, ploc) in enumerate(zip(feats_per_part, pose_locs)):
            for fg in fg_list:
                if fg.keepout is None:
                    continue
                km = _to_trimesh(fg.keepout.moved(ploc), td, f"ko_{owner_idx}_{fg.name}")
                for target_idx, tm in enumerate(posed_meshes):
                    hit = km.intersection(tm, engine="manifold")
                    v = float(abs(hit.volume)) if hit is not None and not hit.is_empty else 0.0
                    if v > 0.5:
                        keepout_issues.append({
                            "feature": fg.name,
                            "owner_part": parts_ordered[owner_idx].name,
                            "hit_part": parts_ordered[target_idx].name,
                            "volume_mm3": round(v, 2),
                        })

    # Export combined assembly .3mf & .step
    asm_shapes = [p.solid for p in posed_parts]
    asm_names = [p.name for p in posed_parts]
    for iname, isolid in inlay_solids:
        asm_shapes.append(isolid)
        asm_names.append(iname)

    asm_3mf = dest / "assembly.3mf"
    asm_step = dest / "assembly.step"
    _export_multi_3mf(asm_shapes, asm_names, asm_3mf)
    export_step(Compound(children=asm_shapes), str(asm_step))

    res = CompileResult(
        project=project,
        revision=revision,
        out_dir=str(dest),
        ok=(len(errors) == 0 and len(keepout_issues) == 0),
        bom=asdict(bom_result) if bom_result is not None else None,
        parts=part_reports,
        collisions=collisions,
        keepout_issues=keepout_issues,
        assembly_3mf=str(asm_3mf),
        assembly_step=str(asm_step),
        errors=errors,
    )
    (dest / "compile_report.json").write_text(
        json.dumps(asdict(res), indent=2), encoding="utf-8"
    )
    return res
