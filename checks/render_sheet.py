"""v1.0 Auto-Rendered Inspection Sheet Generator (`render_sheet.py`).

Produces a single high-DPI PNG contact sheet with:
  - 6 orthographic views (Top +Z, Bottom -Z bed face, Front -Y, Back +Y, Left -X, Right +X)
  - Shaded Isometric view
  - 2 cross-sections (X = 0 and Y = 0 planes, zero shapely dependency)
  - Printability Heatmap view (viewed from underside: >limit overhang = orange,
    severe/flat bridge nz < -0.95 at Z > 0.05 = bright red)
  - Header bar with part name, profile/material, bbox, volume, overhang/bridge metrics & badge

Uses pure matplotlib (Agg) + fast 2D painter-sorted PolyCollection (10x faster and
crisper than Axes3D).

Usage (from cadski/):
    .venv/Scripts/python.exe checks/render_sheet.py out/oled_ring_stack/faceplate_K1C_Cosmetic_PLA.step
"""
from __future__ import annotations

import argparse
import math
import sys
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PolyCollection
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from checks.dfm_lint import DFMLintResult, lint_mesh  # noqa: E402
from lib.contracts import load_contracts  # noqa: E402

BG = "#0f1419"
PANEL_BG = "#161d24"
FG = "#e6edf3"
MUTED = "#8b949e"
GRID = "#26303a"


def _camera_basis(view_dir: np.ndarray, up_hint: np.ndarray) -> np.ndarray:
    """Return 3x3 rotation matrix whose rows are [right, up, forward_to_camera]."""
    fwd = view_dir / np.linalg.norm(view_dir)
    if abs(np.dot(fwd, up_hint)) > 0.99:
        up_hint = np.array([0.0, 1.0, 0.0]) if abs(fwd[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    right = np.cross(up_hint, fwd)
    right /= np.linalg.norm(right)
    up = np.cross(fwd, right)
    up /= np.linalg.norm(up)
    return np.vstack([right, up, fwd])


def _face_colors(mesh: trimesh.Trimesh, basis: np.ndarray, *,
                 heatmap: bool = False,
                 warn_nz: float = -0.707,
                 severe_nz: float = -0.819,
                 flat_nz: float = -0.95) -> np.ndarray:
    n = mesh.face_normals
    c = mesh.triangles_center
    # Simple headlight + soft top-right key light shading
    cam = basis[2]
    key = (basis[0] * 0.35 + basis[1] * 0.45 + cam * 0.82)
    key /= np.linalg.norm(key)
    shade = 0.28 + 0.72 * np.clip(np.abs(n @ key) * 0.5 + np.clip(n @ key, 0.0, 1.0) * 0.5, 0.0, 1.0)

    if not heatmap:
        base = np.array([0.45, 0.67, 0.86])  # cool steel blue
        rgb = np.clip(base[None, :] * shade[:, None], 0.0, 1.0)
        return rgb

    # Printability heatmap colors (strictly on downward faces at Z > 0.05 mm)
    rgb = np.clip(np.array([0.36, 0.46, 0.52])[None, :] * shade[:, None], 0.0, 1.0)
    above = c[:, 2] > 0.05
    warn_m = above & (n[:, 2] < warn_nz) & (n[:, 2] >= severe_nz)
    sev_m = above & (n[:, 2] < severe_nz) & (n[:, 2] >= flat_nz)
    flat_m = above & (n[:, 2] < flat_nz)
    rgb[warn_m] = np.array([0.96, 0.64, 0.14]) * (0.65 + 0.35 * shade[warn_m, None])
    rgb[sev_m] = np.array([0.97, 0.40, 0.12]) * (0.7 + 0.3 * shade[sev_m, None])
    rgb[flat_m] = np.array([0.96, 0.15, 0.20])  # bright red flat bridge
    return np.clip(rgb, 0.0, 1.0)


def _render_ortho(ax, mesh: trimesh.Trimesh, view_dir: tuple[float, float, float],
                  up_hint: tuple[float, float, float], title: str, *,
                  heatmap: bool = False,
                  warn_nz: float = -0.707,
                  severe_nz: float = -0.819,
                  flat_nz: float = -0.95) -> None:
    basis = _camera_basis(np.array(view_dir, dtype=float), np.array(up_hint, dtype=float))
    ctr = mesh.bounds.mean(axis=0)
    v_rot = (mesh.vertices - ctr) @ basis.T
    tris = v_rot[mesh.faces]

    # Back-face cull for speed & clean hidden-surface look on watertight solids
    n_rot = mesh.face_normals @ basis.T
    vis = n_rot[:, 2] > -0.15
    if heatmap:
        # In heatmap underside view, keep ALL downward-facing red/orange faces visible
        vis = vis | ((mesh.face_normals[:, 2] < warn_nz) & (mesh.triangles_center[:, 2] > 0.05))
    if not np.any(vis):
        vis = np.ones(len(mesh.faces), dtype=bool)

    tris_v = tris[vis]
    # Painter's algorithm sort by average depth (farthest first)
    order = np.argsort(tris_v[:, :, 2].mean(axis=1))
    polys = tris_v[order, :, :2]
    colors = _face_colors(
        mesh, basis, heatmap=heatmap, warn_nz=warn_nz, severe_nz=severe_nz, flat_nz=flat_nz
    )[vis][order]

    # Decimate edges slightly when huge meshes are rendered for crisp speed
    lw = 0.08 if len(polys) < 12000 else 0.0
    pc = PolyCollection(polys, facecolors=colors, edgecolors="#0b0f14", linewidths=lw, antialiased=True)
    ax.add_collection(pc)

    all_xy = v_rot[:, :2]
    xmin, ymin = all_xy.min(axis=0)
    xmax, ymax = all_xy.max(axis=0)
    span = max(xmax - xmin, ymax - ymin, 1.0) * 0.56
    mx, my = (xmin + xmax) / 2.0, (ymin + ymax) / 2.0
    ax.set_xlim(mx - span, mx + span)
    ax.set_ylim(my - span, my + span)
    ax.set_aspect("equal")
    ax.set_facecolor(PANEL_BG)
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_edgecolor(GRID)
    ax.set_title(title, color=FG, fontsize=9.5, pad=4, fontweight="bold")


def _render_section(ax, mesh: trimesh.Trimesh, plane_normal: tuple[float, float, float],
                    axis_u: int, axis_v: int, title: str, xlabel: str, ylabel: str) -> None:
    ctr = mesh.bounds.mean(axis=0)
    origin = np.array([ctr[0], ctr[1], (mesh.bounds[0, 2] + mesh.bounds[1, 2]) / 2.0])
    segs = trimesh.intersections.mesh_plane(
        mesh, plane_normal=np.array(plane_normal, dtype=float), plane_origin=origin
    )
    ax.set_facecolor(PANEL_BG)
    if segs is not None and len(segs) > 0:
        lines_2d = segs[:, :, [axis_u, axis_v]]
        lc = LineCollection(lines_2d, colors="#38bdf8", linewidths=1.5)
        ax.add_collection(lc)
        pts = lines_2d.reshape(-1, 2)
        xmin, ymin = pts.min(axis=0)
        xmax, ymax = pts.max(axis=0)
        pad_x = max(2.0, (xmax - xmin) * 0.12)
        pad_y = max(2.0, (ymax - ymin) * 0.18)
        ax.set_xlim(xmin - pad_x, xmax + pad_x)
        ax.set_ylim(ymin - pad_y, ymax + pad_y)
    ax.axhline(0.0, color="#ef4444", linewidth=0.7, linestyle="--", alpha=0.55)
    ax.grid(color=GRID, linewidth=0.5, alpha=0.6)
    ax.set_aspect("equal", adjustable="datalim")
    ax.tick_params(colors=MUTED, labelsize=7)
    ax.set_xlabel(xlabel, color=MUTED, fontsize=7.5, labelpad=1)
    ax.set_ylabel(ylabel, color=MUTED, fontsize=7.5, labelpad=1)
    for sp in ax.spines.values():
        sp.set_edgecolor(GRID)
    ax.set_title(title, color=FG, fontsize=9.5, pad=4, fontweight="bold")


def render_contact_sheet(mesh: trimesh.Trimesh, out_png: str | Path, *,
                         part_name: str = "part",
                         material: str = "PLA",
                         profile: str = "K1C_Structural",
                         lint: DFMLintResult | None = None) -> Path:
    """Render 10-panel inspection sheet + printability heatmap PNG."""
    c = load_contracts()
    mat = c.material_info(material)
    cosmetic = profile == "K1C_Cosmetic"
    max_ov = float(mat["cosmetic_overhang_limit_deg"] if cosmetic else mat["max_overhang_angle_deg"])
    warn_nz = -math.sin(math.radians(max_ov))
    sev_nz = -math.sin(math.radians(min(70.0, max_ov + 10.0)))
    flat_nz = float(c.dfm["bridge_max_nz"])

    if lint is None:
        lint = lint_mesh(mesh, part_name=part_name, material=material, profile=profile, contracts=c)

    out_path = Path(out_png)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    fig, axes = plt.subplots(2, 5, figsize=(20, 8.8), dpi=130, facecolor=BG)
    fig.subplots_adjust(left=0.025, right=0.985, top=0.86, bottom=0.06, wspace=0.14, hspace=0.22)

    # Row 0: 4 ortho + shaded iso
    _render_ortho(axes[0, 0], mesh, (0, 0, 1), (0, 1, 0), "Top (+Z)")
    _render_ortho(axes[0, 1], mesh, (0, 0, -1), (0, 1, 0), "Bottom (-Z / Bed Face)")
    _render_ortho(axes[0, 2], mesh, (0, -1, 0), (0, 0, 1), "Front (-Y)")
    _render_ortho(axes[0, 3], mesh, (0, 1, 0), (0, 0, 1), "Back (+Y)")
    _render_ortho(axes[0, 4], mesh, (0.7, -0.7, 0.55), (0, 0, 1), "Isometric (Top 3/4)")

    # Row 1: Left, Right, 2 Cross-sections, Underside Printability Heatmap
    _render_ortho(axes[1, 0], mesh, (-1, 0, 0), (0, 0, 1), "Left (-X)")
    _render_ortho(axes[1, 1], mesh, (1, 0, 0), (0, 0, 1), "Right (+X)")
    _render_section(axes[1, 2], mesh, (1, 0, 0), 1, 2, "Section X = 0", "Y (mm)", "Z (mm)")
    _render_section(axes[1, 3], mesh, (0, 1, 0), 0, 2, "Section Y = 0", "X (mm)", "Z (mm)")
    _render_ortho(
        axes[1, 4], mesh, (0.62, -0.68, -0.45), (0, 0, 1),
        "DFM Heatmap (Underside)",
        heatmap=True, warn_nz=warn_nz, severe_nz=sev_nz, flat_nz=flat_nz,
    )

    badge_col = {"PASS": "#22c55e", "WARN": "#f59e0b", "FAIL": "#ef4444"}.get(lint.status, MUTED)
    fig.text(
        0.025, 0.945,
        f"cadski inspection sheet  |  {part_name}  ({profile} / {material})",
        color=FG, fontsize=14, fontweight="bold",
    )
    fig.text(
        0.025, 0.903,
        f"bbox: {lint.bbox_mm[0]:.1f} x {lint.bbox_mm[1]:.1f} x {lint.bbox_mm[2]:.1f} mm   |   "
        f"vol: {lint.volume_mm3:,.0f} mm3 (~{lint.volume_mm3/1000*1.24:.1f} g @100%)   |   "
        f"overhang>{max_ov:.0f}deg: {lint.overhang_warn_mm2:.1f} mm2   |   "
        f"real bridge: {lint.real_bridge_mm2:.1f} mm2   |   "
        f"apex slivers: {lint.apex_sliver_mm2:.1f} mm2",
        color=MUTED, fontsize=9.8,
    )
    fig.text(
        0.985, 0.935, f" {lint.status} ",
        color="#0b0f14", fontsize=12, fontweight="bold", ha="right", va="center",
        bbox=dict(boxstyle="round,pad=0.35", facecolor=badge_col, edgecolor="none"),
    )
    fig.text(
        0.985, 0.015,
        "Heatmap legend: Slate=OK   Orange=>limit overhang   Red=flat bridge (nz<-0.95, Z>0.05)   Red dashed=Z=0 bed",
        color=MUTED, fontsize=8, ha="right",
    )

    fig.savefig(str(out_path), facecolor=BG, dpi=130)
    plt.close(fig)
    return out_path


def _load_mesh_any(path: Path) -> trimesh.Trimesh:
    ext = path.suffix.lower()
    if ext in (".step", ".stp"):
        from build123d import export_stl, import_step
        shp = import_step(str(path))
        with tempfile.TemporaryDirectory() as tmp:
            stl = Path(tmp) / "p.stl"
            export_stl(shp, str(stl), tolerance=0.04, angular_tolerance=0.2)
            return trimesh.load(str(stl))
    if ext == ".3mf":
        try:
            loaded = trimesh.load(str(path))
            return list(loaded.geometry.values())[0] if isinstance(loaded, trimesh.Scene) else loaded
        except ModuleNotFoundError:
            step_sib = path.with_suffix(".step")
            if step_sib.exists():
                return _load_mesh_any(step_sib)
            raise
    return trimesh.load(str(path))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Render 10-panel DFM inspection contact sheet PNG")
    parser.add_argument("input", help="Input .step, .stl, or .3mf (print orientation)")
    parser.add_argument("--out", default=None, help="Output PNG path")
    parser.add_argument("--material", default="PLA")
    parser.add_argument("--profile", default="K1C_Structural")
    args = parser.parse_args(argv)

    inp = Path(args.input)
    out = Path(args.out) if args.out else inp.with_name(f"{inp.stem}_sheet.png")
    mesh = _load_mesh_any(inp)
    res = render_contact_sheet(mesh, out, part_name=inp.stem, material=args.material, profile=args.profile)
    print(f"Rendered: {res}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
