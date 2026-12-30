"""cadski — Declarative modular 3D-printing geometry kernel (v0.2).

Modules:
  contracts : Layer 0 YAML loaders (printer.yaml, hardware.yaml) & bore helpers
  footprint : 6-method shape-agnostic Footprint across Tiers 1-3
  atoms     : 5 irreducible structural atoms (Plate, Ring, Channel, Wedge, Frame)
  seams     : 7 edge/seam modifiers + curved-wall FlatLanding helper
  features  : 3-solid + surface-mask feature atoms & pluggable surface fields
  compiler  : declarative spec.yaml -> validated .3mf/.step + BOM + report.json
  checks    : DFM linter, G-code parser, inspection sheet renderer
  cli       : the `cadski` command
"""
from .atoms import AtomPart, make_channel, make_frame, make_plate, make_ring, make_wedge
from .compiler import CompileResult, compile_spec
from .contracts import Contracts, load_contracts
from .coupon import generate_coupon
from .features import FeatureGeometry, apply_surface_field, build_face_feature, build_wall_feature
from .footprint import Footprint, WallAnchor
from .seams import (
    BoltStackResult,
    apply_boss_column,
    apply_gasket_groove,
    apply_kinematic_pins,
    apply_rabbet_lip,
    apply_shadow_gap,
    apply_slide_track,
    make_dovetail_rail_and_slot,
    make_flat_landing,
    size_bulkhead_for_track,
)

__all__ = [
    "AtomPart",
    "BoltStackResult",
    "Contracts",
    "Footprint",
    "WallAnchor",
    "apply_boss_column",
    "apply_gasket_groove",
    "apply_kinematic_pins",
    "apply_rabbet_lip",
    "apply_shadow_gap",
    "apply_slide_track",
    "load_contracts",
    "make_channel",
    "make_dovetail_rail_and_slot",
    "make_flat_landing",
    "make_frame",
    "make_plate",
    "make_ring",
    "make_wedge",
    "size_bulkhead_for_track",
]
