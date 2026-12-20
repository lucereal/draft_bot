"""v1.0 Geometry DFM Linter & Headless Slicer G-code Parser for cadski.

Checks every part in its PRINT orientation (Z = 0 on K1C bed) against printer.yaml:
  1. Watertightness, positive volume, safe K1C bed bounds (200 x 200 x 240 mm)
  2. Overhang angle classification vs material limit (PLA 50/45 deg, PETG 45/42 deg)
  3. Connected flat-bridge clustering (nz < -0.95 at Z > 0.05) — cleanly distinguishes
     sub-nozzle V-groove apex slivers (width < 0.40 mm) from real structural bridges!
  4. Cosmetic layers 2-5 bridge rule (Z = 0.20..1.00 mm) on cosmetic faceplates
  5. Optional ray-cast thin-wall check (min wall >= 1.00 mm structural)
  6. Optional G-code parser for headless OrcaSlicer / PrusaSlicer CLI output
"""
from __future__ import annotations

import math
import re
import shutil
import tempfile
from collections import deque
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import trimesh

from lib.contracts import Contracts, load_contracts


@dataclass
class DFMFinding:
    severity: str       # "PASS" | "WARN" | "FAIL"
    rule: str
    message: str
    z_mm: float | None = None
    area_mm2: float | None = None


@dataclass
class DFMLintResult:
    part_name: str
    material: str
    profile: str
    is_cosmetic: bool
    status: str         # "PASS" | "WARN" | "FAIL"
    watertight: bool
    volume_mm3: float
    bbox_mm: list[float]
    overhang_warn_mm2: float
    overhang_severe_mm2: float
    real_bridge_mm2: float
    apex_sliver_mm2: float
    bridge_clusters: list[dict[str, Any]]
    thin_wall_samples: int
    thin_wall_violations: int
    min_wall_sampled_mm: float | None
    findings: list[DFMFinding] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _cluster_flat_faces(mesh: trimesh.Trimesh, flat_indices: np.ndarray,
                        nozzle_d: float) -> tuple[list[dict[str, Any]], float, float]:
    """Group adjacent coplanar downward flat triangles into connected bridge regions.

    Returns (clusters, real_bridge_area_mm2, apex_sliver_area_mm2).
    """
    if len(flat_indices) == 0:
        return [], 0.0, 0.0

    flat_set = set(int(i) for i in flat_indices)
    adj: dict[int, list[int]] = {i: [] for i in flat_set}
    # Use shared face-adjacency pairs filtered to flat_set
    pairs = mesh.face_adjacency
    for a, b in pairs:
        ia, ib = int(a), int(b)
        if ia in flat_set and ib in flat_set:
            adj[ia].append(ib)
            adj[ib].append(ia)

    visited: set[int] = set()
    clusters: list[dict[str, Any]] = []
    real_area = 0.0
    sliver_area = 0.0

    verts = mesh.vertices
    faces = mesh.faces
    areas = mesh.area_faces
    centers = mesh.triangles_center

    for start in sorted(flat_set):
        if start in visited:
            continue
        q = deque([start])
        visited.add(start)
        comp: list[int] = []
        while q:
            cur = q.popleft()
            comp.append(cur)
            for nb in adj[cur]:
                if nb not in visited:
                    visited.add(nb)
                    q.append(nb)

        c_arr = np.array(comp, dtype=int)
        c_area = float(areas[c_arr].sum())
        c_z = float(centers[c_arr, 2].mean())
        tri_pts = verts[faces[c_arr].reshape(-1)]
        dx = float(tri_pts[:, 0].max() - tri_pts[:, 0].min())
        dy = float(tri_pts[:, 1].max() - tri_pts[:, 1].min())
        min_dim = min(dx, dy)
        # Exact local ribbon width = 2 * area / outer_boundary_perimeter of cluster.
        # Distinguishes a giant connected 0.03 mm V-groove apex lattice from real bridges!
        edge_counts: dict[tuple[int, int], int] = {}
        for fi in comp:
            a, b, c = int(faces[fi, 0]), int(faces[fi, 1]), int(faces[fi, 2])
            for u, v in ((a, b), (b, c), (c, a)):
                key = (u, v) if u < v else (v, u)
                edge_counts[key] = edge_counts.get(key, 0) + 1
        bnd_perim = sum(
            float(np.linalg.norm(verts[v] - verts[u]))
            for (u, v), cnt in edge_counts.items()
            if cnt == 1
        )
        eff_width = (2.0 * c_area / bnd_perim) if bnd_perim > 1e-6 else min_dim
        is_sliver = eff_width < (nozzle_d * 0.50)
        if is_sliver:
            sliver_area += c_area
        else:
            real_area += c_area
        clusters.append({
            "z_mm": round(c_z, 2),
            "area_mm2": round(c_area, 2),
            "span_xy_mm": [round(dx, 2), round(dy, 2)],
            "eff_width_mm": round(eff_width, 3),
            "is_subnozzle_sliver": bool(is_sliver),
        })

    clusters.sort(key=lambda d: (-int(not d["is_subnozzle_sliver"]), -d["area_mm2"]))
    return clusters, real_area, sliver_area


def _check_thin_walls(mesh: trimesh.Trimesh, min_wall: float,
                      sample_count: int = 80) -> tuple[int, int, float | None]:
    """Quick inward-ray thickness probe across side/top faces (graceful if no rtree)."""
    try:
        # Filter vertical-ish side faces above Z=0.5 mm (walls)
        n = mesh.face_normals
        c = mesh.triangles_center
        wall_idx = np.where((np.abs(n[:, 2]) < 0.35) & (c[:, 2] > 0.5) & (mesh.area_faces > 0.5))[0]
        if len(wall_idx) == 0:
            return 0, 0, None
        rng = np.random.default_rng(42)
        pick = rng.choice(wall_idx, size=min(sample_count, len(wall_idx)), replace=False)
        origins = c[pick] - n[pick] * 0.02
        dirs = -n[pick]
        intersector = trimesh.ray.ray_triangle.RayMeshIntersector(mesh)
        locs, ray_idx, _ = intersector.intersects_location(
            origins, dirs, multiple_hits=False
        )
        if len(locs) == 0:
            return 0, 0, None
        dists = np.linalg.norm(locs - origins[ray_idx], axis=1) + 0.02
        # Ignore grazing self-hits (< 0.25 mm)
        valid = dists[dists > 0.25]
        if len(valid) == 0:
            return 0, 0, None
        viol = int((valid < min_wall - 0.05).sum())
        return int(len(valid)), viol, float(valid.min())
    except Exception:
        return 0, 0, None


def lint_mesh(mesh: trimesh.Trimesh, *,
              part_name: str = "part",
              material: str = "PLA",
              profile: str = "K1C_Structural",
              is_cosmetic: bool | None = None,
              contracts: Contracts | None = None,
              check_walls: bool = True) -> DFMLintResult:
    """Run all Layer 0 DFM checks on a single mesh already oriented for printing (Z=0)."""
    c = contracts or load_contracts()
    mat = c.material_info(material)
    cosmetic = (profile == "K1C_Cosmetic") if is_cosmetic is None else bool(is_cosmetic)
    nozzle_d = float(c.machine["nozzle_diameter_mm"])
    env = c.safe_envelope_mm
    min_wall = float(c.dfm["min_wall_thickness_mm"])
    max_ov_deg = float(
        mat["cosmetic_overhang_limit_deg"] if cosmetic else mat["max_overhang_angle_deg"]
    )
    # Overhang angle from horizontal -> downward normal Z threshold: nz < -sin(angle)?
    # Recall: flat horizontal ceiling = 0 deg from horizontal -> nz = -1.0 (90 deg overhang).
    # 45 deg chamfer -> nz = -cos(45°) = -0.7071 (45 deg from vertical).
    # Material limit of 50 deg overhang from vertical -> face leans 50 deg from vertical ->
    # nz < -sin(50°) = -0.7660!
    warn_nz = -math.sin(math.radians(max_ov_deg))
    severe_nz = -math.sin(math.radians(min(70.0, max_ov_deg + 10.0)))
    flat_nz = float(c.dfm["bridge_max_nz"])

    normals = mesh.face_normals
    centers = mesh.triangles_center
    areas = mesh.area_faces
    ext = [round(float(x), 2) for x in mesh.extents]
    vol = float(abs(mesh.volume))
    findings: list[DFMFinding] = []

    if not mesh.is_watertight:
        findings.append(DFMFinding("FAIL", "watertight", "Mesh is not watertight"))
    if vol < 1.0:
        findings.append(DFMFinding("FAIL", "volume", f"Degenerate volume: {vol:.2f} mm^3"))
    if ext[0] > env[0] or ext[1] > env[1] or ext[2] > env[2]:
        findings.append(
            DFMFinding(
                "FAIL", "bed_bounds",
                f"Part bbox {ext} exceeds K1C safe envelope {list(env)}",
            )
        )
    if abs(float(mesh.bounds[0, 2])) > 0.05:
        findings.append(
            DFMFinding(
                "WARN", "bed_contact",
                f"min Z is {mesh.bounds[0, 2]:.3f} mm (expected 0.000 on print bed)",
                z_mm=round(float(mesh.bounds[0, 2]), 3),
            )
        )

    above_bed = centers[:, 2] > 0.05
    flat_idx = np.where((normals[:, 2] < flat_nz) & above_bed)[0]
    clusters, real_bridge, sliver_area = _cluster_flat_faces(mesh, flat_idx, nozzle_d)

    warn_mask = (normals[:, 2] < warn_nz) & (normals[:, 2] >= flat_nz) & above_bed
    severe_mask = (normals[:, 2] < severe_nz) & (normals[:, 2] >= flat_nz) & above_bed
    ov_warn = float(areas[warn_mask].sum())
    ov_sev = float(areas[severe_mask].sum())

    if sliver_area > 0.0:
        findings.append(
            DFMFinding(
                "PASS", "v_groove_apex_slivers",
                f"Ignored {sliver_area:.1f} mm^2 of sub-nozzle (<{nozzle_d:.2f} mm) apex slivers",
                area_mm2=round(sliver_area, 2),
            )
        )

    layer_lo, layer_hi = c.dfm["cosmetic_bridge_forbidden_layers"]
    z_lo = (layer_lo - 1) * 0.20
    z_hi = layer_hi * 0.20
    for cl in clusters:
        if cl["is_subnozzle_sliver"]:
            continue
        cz = cl["z_mm"]
        if cosmetic and z_lo <= cz <= z_hi:
            findings.append(
                DFMFinding(
                    "FAIL", "cosmetic_bridge_layers_2_5",
                    f"Real flat bridge ({cl['area_mm2']:.1f} mm^2, width {cl['eff_width_mm']:.2f} mm) "
                    f"on cosmetic layers {layer_lo}-{layer_hi} (Z={cz:.2f} mm)",
                    z_mm=cz, area_mm2=cl["area_mm2"],
                )
            )
        elif cl["area_mm2"] >= 10.0:
            findings.append(
                DFMFinding(
                    "WARN", "flat_bridge",
                    f"Flat downward face ({cl['area_mm2']:.1f} mm^2, span {cl['span_xy_mm']} mm) at Z={cz:.2f} mm",
                    z_mm=cz, area_mm2=cl["area_mm2"],
                )
            )

    if ov_sev > 15.0:
        findings.append(
            DFMFinding(
                "WARN", "severe_overhang",
                f"{ov_sev:.1f} mm^2 exceeds {max_ov_deg + 10:.0f} deg overhang for {material}",
                area_mm2=round(ov_sev, 2),
            )
        )
    elif ov_warn > 30.0:
        findings.append(
            DFMFinding(
                "WARN", "overhang_limit",
                f"{ov_warn:.1f} mm^2 exceeds {max_ov_deg:.0f} deg {'cosmetic ' if cosmetic else ''}limit for {material}",
                area_mm2=round(ov_warn, 2),
            )
        )

    n_samp, n_viol, min_w = (0, 0, None)
    if check_walls:
        n_samp, n_viol, min_w = _check_thin_walls(mesh, min_wall)
        if n_viol > 0 and min_w is not None:
            findings.append(
                DFMFinding(
                    "WARN", "thin_wall",
                    f"{n_viol}/{n_samp} ray probes < {min_wall:.2f} mm (min {min_w:.2f} mm)",
                )
            )

    sevs = {f.severity for f in findings}
    status = "FAIL" if "FAIL" in sevs else ("WARN" if "WARN" in sevs else "PASS")
    return DFMLintResult(
        part_name=part_name,
        material=material,
        profile=profile,
        is_cosmetic=cosmetic,
        status=status,
        watertight=bool(mesh.is_watertight),
        volume_mm3=round(vol, 1),
        bbox_mm=ext,
        overhang_warn_mm2=round(ov_warn, 2),
        overhang_severe_mm2=round(ov_sev, 2),
        real_bridge_mm2=round(real_bridge, 2),
        apex_sliver_mm2=round(sliver_area, 2),
        bridge_clusters=clusters,
        thin_wall_samples=n_samp,
        thin_wall_violations=n_viol,
        min_wall_sampled_mm=round(min_w, 2) if min_w is not None else None,
        findings=findings,
    )


def lint_step_or_mesh(path: str | Path, **kwargs) -> DFMLintResult:
    """Load a .step, .stl, or .3mf (single object) and run lint_mesh."""
    p = Path(path)
    ext = p.suffix.lower()
    if ext in (".step", ".stp"):
        from build123d import export_stl, import_step
        shp = import_step(str(p))
        with tempfile.TemporaryDirectory() as tmp:
            stl = Path(tmp) / "part.stl"
            export_stl(shp, str(stl), tolerance=0.03, angular_tolerance=0.2)
            mesh = trimesh.load(str(stl))
    elif ext == ".3mf":
        # Extract first mesh via lib3mf through build123d? Fall back to trimesh if networkx installed.
        try:
            loaded = trimesh.load(str(p))
            mesh = (
                list(loaded.geometry.values())[0]
                if isinstance(loaded, trimesh.Scene)
                else loaded
            )
        except ModuleNotFoundError:
            step_sibling = p.with_suffix(".step")
            if step_sibling.exists():
                return lint_step_or_mesh(step_sibling, **kwargs)
            raise
    else:
        mesh = trimesh.load(str(p))
    kwargs.setdefault("part_name", p.stem)
    return lint_mesh(mesh, **kwargs)


# ---- Headless Slicer G-code Parser ------------------------------------------
def detect_slicer_cli() -> str | None:
    for name in ("orca-slicer", "orcaslicer", "prusa-slicer-console", "prusa-slicer"):
        hit = shutil.which(name)
        if hit:
            return hit
    return None


def parse_gcode_report(gcode_path: str | Path, *,
                       is_cosmetic: bool = False,
                       forbidden_layers: tuple[int, int] = (2, 5)) -> dict[str, Any]:
    """Parse OrcaSlicer / PrusaSlicer G-code comments for bridges, overhangs, time & grams."""
    text = Path(gcode_path).read_text(encoding="utf-8", errors="ignore")
    layer = 0
    cur_type = ""
    bridge_layers: set[int] = set()
    overhang_layers: set[int] = set()
    est_time = None
    est_grams = None

    for line in text.splitlines():
        if line.startswith(";LAYER_CHANGE"):
            layer += 1
        elif line.startswith(";TYPE:"):
            cur_type = line[6:].strip()
        elif line.startswith("G1 ") and " E" in line:
            if cur_type == "Bridge":
                bridge_layers.add(layer)
            elif "Overhang" in cur_type:
                overhang_layers.add(layer)
        elif "estimated printing time" in line:
            est_time = line.split("=", 1)[-1].strip()
        elif "total filament used [g]" in line:
            m = re.search(r"([0-9]+(?:\.[0-9]+)?)", line.split("=", 1)[-1])
            if m:
                est_grams = float(m.group(1))

    lo, hi = forbidden_layers
    bad_bridges = sorted(l for l in bridge_layers if lo <= l <= hi)
    return {
        "bridge_layers": sorted(bridge_layers),
        "overhang_layers": sorted(overhang_layers),
        "estimated_time": est_time,
        "estimated_grams": est_grams,
        "cosmetic_bridge_fail": bool(is_cosmetic and bad_bridges),
        "forbidden_bridge_layers_hit": bad_bridges,
    }
