"""Layer 0 machine & hardware contract loader for cadski.

Single source of truth reading data/printer.yaml and data/hardware.yaml.
Provides shared 4-zone heat-set bore and universal counterbore geometry builders.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any

import yaml
from build123d import Align, Axis, BuildPart, BuildSketch, Cylinder, Plane, Polygon, Pos, revolve

DATA_DIR = Path(__file__).resolve().parent / "data"


@dataclass(frozen=True)
class Contracts:
    printer: dict[str, Any]
    hardware: dict[str, Any]

    @property
    def machine(self) -> dict[str, Any]:
        return self.printer["machine"]

    @property
    def dfm(self) -> dict[str, Any]:
        return self.printer["dfm_rules"]

    @property
    def safe_envelope_mm(self) -> tuple[float, float, float]:
        env = self.machine["safe_envelope_mm"]
        return (float(env[0]), float(env[1]), float(env[2]))

    @property
    def z_quantum_mm(self) -> float:
        return float(self.machine["z_quantum_mm"])

    @property
    def elephants_foot_chamfer_mm(self) -> float:
        return float(self.dfm["elephants_foot_chamfer_mm"])

    @property
    def shadow_gap_bevel_mm(self) -> float:
        return float(self.dfm["shadow_gap_bevel_mm"])

    @property
    def min_blind_floor_mm(self) -> float:
        return float(self.dfm["min_blind_hole_floor_mm"])

    @property
    def gasket_groove(self) -> dict[str, float]:
        g = self.dfm["gasket_groove"]
        return {k: float(v) for k, v in g.items()}

    def wall_thickness(self, profile: str = "K1C_Structural",
                       role: str = "standard_shell") -> float:
        try:
            return float(self.printer["profiles"][profile]["walls_mm"][role])
        except KeyError as exc:
            raise ValueError(
                f"Unknown profile/role: profile={profile!r}, role={role!r}"
            ) from exc

    def fit_clearance(self, fit: str | float) -> float:
        if isinstance(fit, (int, float)):
            return float(fit)
        fits = self.printer["tolerances"]["fits_per_side_mm"]
        if fit not in fits:
            raise ValueError(f"Unknown fit {fit!r}; valid: {sorted(fits)}")
        return float(fits[fit]["value"])

    def material_info(self, material: str) -> dict[str, Any]:
        mats = self.printer["materials"]
        if material not in mats:
            raise ValueError(f"Unknown material {material!r}; valid: {sorted(mats)}")
        return mats[material]

    def resolve_preset(self, preset_name: str) -> dict[str, Any]:
        presets = self.hardware["presets"]
        if preset_name not in presets:
            raise ValueError(
                f"Unknown hardware preset {preset_name!r}; valid: {sorted(presets)}"
            )
        preset = dict(presets[preset_name])
        insert = dict(self.hardware["inserts"][preset["insert"]])
        fastener = dict(self.hardware["fasteners"][preset["thread"]])
        defaults = dict(self.hardware["heat_set_bore_defaults"])
        return {
            "name": preset_name,
            "preset": preset,
            "insert": insert,
            "fastener": fastener,
            "defaults": defaults,
        }

    def corner_radius_for_tier(self, fastener_tier: str) -> float:
        fast = self.hardware["fasteners"][fastener_tier]
        return float(fast["footprint_corner_radius_mm"])

    def make_4zone_bore_solid(self, preset_name: str, z_entry: float = 0.0,
                               *, enter_from: str = "top"):
        """Return a revolved 4-zone heat-set insert bore cutter centered on (0, 0).

        enter_from='top'    : cavity extends downward (-Z) from z_entry.
        enter_from='bottom' : cavity extends upward (+Z) from z_entry (blind faceplate).
        """
        r = self.resolve_preset(preset_name)
        ins = r["insert"]
        pre = r["preset"]
        defs = r["defaults"]
        fast = r["fastener"]

        od = float(ins["od_mm"])
        ins_l = float(ins["length_mm"])
        t_d = float(pre.get("melt_trap_depth_mm", defs["melt_trap_depth_mm"]))
        p_d = float(pre.get("pilot_depth_mm", defs["pilot_depth_mm"]))
        s_d = float(pre.get("sump_depth_mm", defs["sump_depth_default_mm"]))

        if ins_l <= t_d + p_d:
            raise ValueError(
                f"Preset {preset_name} leaves no melt-zone grip "
                f"(L={ins_l} <= trap+pilot={t_d + p_d})"
            )

        r_trap = (od + float(defs["melt_trap_d_offset_mm"])) / 2.0
        r_pilot = (od + float(defs["pilot_d_offset_mm"])) / 2.0
        r_mz_top = (od + float(defs["melt_zone_top_offset_mm"])) / 2.0
        r_mz_bot = (od + float(defs["melt_zone_d_offset_mm"])) / 2.0
        r_sump = float(fast["sump_d_mm"]) / 2.0

        sign = -1.0 if enter_from == "top" else 1.0
        z0 = z_entry - sign * 0.1  # slight overshoot past entry face
        z1 = z_entry + sign * t_d
        z2 = z_entry + sign * (t_d + p_d)
        z3 = z_entry + sign * ins_l
        z4 = z_entry + sign * (ins_l + s_d)

        pts = [
            (0.0, z0),
            (r_trap, z0),
            (r_trap, z1),
            (r_pilot, z1),
            (r_pilot, z2),
            (r_mz_top, z2),
            (r_mz_bot, z3),
            (r_sump, z3),
            (r_sump, z4),
            (0.0, z4),
        ]
        if sign > 0:
            pts.reverse()
        with BuildPart() as bp:
            with BuildSketch(Plane.XZ):
                Polygon(*pts, align=None)
            revolve(axis=Axis.Z)
        return bp.part

    def make_universal_cbore_solid(self, thread: str, total_h: float,
                                   *, supportless: bool = False):
        """Universal SHCS/BHCS counterbore opening at Z=0 through Z=total_h."""
        fast = self.hardware["fasteners"][thread]
        cb_d = float(fast["cbore_d_mm"])
        cb_h = float(fast["cbore_depth_mm"])
        clr_d = float(fast["clearance_d_mm"])
        bridge_t = float(fast["supportless_cbore_bridge_mm"]) if supportless else 0.0

        lower = Pos(0.0, 0.0, -0.1) * Cylinder(
            cb_d / 2.0, cb_h + 0.1,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        upper_z = cb_h + bridge_t
        upper = Pos(0.0, 0.0, upper_z) * Cylinder(
            clr_d / 2.0, max(0.5, total_h - upper_z) + 0.2,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        return lower + upper

    def pick_screw_length(self, thread: str, needed_mm: float,
                          max_mm: float | None = None) -> tuple[float | None, bool]:
        """Select shortest stocked screw >= needed_mm (and <= max_mm if set)."""
        lengths = sorted(float(x) for x in self.hardware["fasteners"][thread]["standard_screw_lengths_mm"])
        for L in lengths:
            if L >= needed_mm - 1e-6:
                ok = (max_mm is None) or (L <= max_mm + 1e-6)
                return L, ok
        return None, False


@lru_cache(maxsize=2)
def _load_cached(root_str: str) -> Contracts:
    root = Path(root_str)
    with (root / "printer.yaml").open("r", encoding="utf-8") as f:
        printer = yaml.safe_load(f)
    with (root / "hardware.yaml").open("r", encoding="utf-8") as f:
        hardware = yaml.safe_load(f)
    return Contracts(printer=printer, hardware=hardware)


def load_contracts(root: Path | None = None) -> Contracts:
    return _load_cached(str((root or DATA_DIR).resolve()))
