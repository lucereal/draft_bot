# AI_CAD_RULES.md — Persistent Design & DFM Rules for `cadski`

Read this file before designing or editing any part in `cadski/`.
Single sources of truth live in [`printer.yaml`](src/cadski/data/printer.yaml) and [`hardware.yaml`](src/cadski/data/hardware.yaml). Do **not** hardcode clearances, wall widths, or insert bores inside part scripts.

---

## 1. Coordinate & File Conventions
- **Units:** Millimeters everywhere (`IN = 25.4` only for imperial stock).
- **Axes:** `Z` is up; origin sits on `Z = 0` at the center of the part's footprint.
- **Assembly vs Print Pose:** Author parts in assembled coordinates; flip each part onto its declared `print_face` at `Z = 0` only at export time.
- **Formats:** Prefer **`.3mf`** (preserves orientation, units, multi-body inlays/blockers) alongside **`.step`** (for Fusion inspection). Never ship uninspected `.stl`-only exports as final output.

## 2. Creality K1C (`0.4 mm`) Machine Rules
- **Safe single-piece bed envelope:** `200 × 200 × 240 mm` (physical bed `220 × 220`, rear `5 mm` strip `Y = 215..220` excluded).
- **Z Quantum:** Snap heights and vertical steps to `1.0 mm` (`5 × 0.20 mm` layers) unless a mated COTS stack forces otherwise.
- **Use exact profile wall multiples (avoid skinny zig-zag infill gaps):**
  - `K1C_Structural` (`0.50` outer / `0.60` inner): `1.00`, `1.60`, `2.20`, `2.80`, `3.40 mm` (3+3 solid).
  - `K1C_Cosmetic` (`0.42` outer / `0.45` inner): `0.84`, `1.29`, `1.74`, `2.64 mm` (6 walls solid).
- **Default atom profiles & polymers:**
  - Cosmetic `plate` / faceplates → `K1C_Cosmetic`, **PLA** (overhang limit `45°` cosmetic / `50°` general).
  - Structural `ring` / `channel` / `wedge` / `frame` → `K1C_Structural`, **PLA** or **PETG** (PETG overhang limit `42°` cosmetic / `45°` general).
  - **Snap-fits & warm internal sleds (`> 50 °C`):** **PETG only** — never PLA (PLA creeps under sustained load). Use **PETG-in-PLA** for low-friction slide tracks.

## 3. Tolerance & Feature Rules
- **Hole-Basis One-Sided Law:** Female feature = exact nominal. Male feature = `nominal - 2 × c_fit` (`press: 0.03`, `snug: 0.10`, `slip: 0.18`, `free: 0.32 mm`/side in `printer.yaml`). Never split clearance randomly across both halves.
- **Bed-contact (`Z = 0`) edges:** Add a `0.4 × 0.4 mm` (`45°`) elephant's-foot chamfer on every mating edge touching the bed.
- **Horizontal holes `> 4 mm`:** Add a `45°` teardrop crown on top (no flat circular roofs).
- **Blind holes & cosmetic faceplates:**
  - Minimum solid material behind any blind hole/sump: **`≥ 1.20 mm`** (`6 × 0.20 mm` layers).
  - All `Z = 0` cosmetic textures (`v_groove_hex`, `v_groove_ribs`) use **`45°` walls** and **`depth ≤ 0.60 mm`** — zero bridging on layers 2–5.
  - Always mask textures out with `surface_mask(margin=1.5 mm)` around openings, bevels, and blind bosses.
- **Seam tolerance hiding:** Pair mating outer rims with a `0.60 mm` `45°` **`shadow_gap`** and `rabbet_lip` (or `kinematic_pins` for `> 120 mm` shells so shrinkage never binds screws).
- **Flat landings on curved walls:** Any flat panel connector (`USB-C`, jack, switch) on a curved footprint segment gets an automatic tangent `FlatLanding` so it seats flush with zero crescent gap.

## 4. Heat-Set Inserts & Fasteners (`hardware.yaml`)
- **Use only the 320-piece kit sizes:** `M3X3`, `M3X5`, `M3X7`, `M4X6`, `M4X8` (no `M4X10` stocked).
- **4-Zone Heat-Set Bore:** (1) melt-trap counterbore `OD + 0.50 mm` × `0.6 mm`, (2) pilot `OD + 0.10 mm` × `1.2 mm`, (3) tapered interference melt zone `OD - 0.35 mm`, (4) overflow & screw-length sump `2.0–4.0 mm` (`3.4 mm` M3 / `4.5 mm` M4).
  - Exception: short `M3X3` (`L = 3.0 mm`) uses `0.4 mm` melt-trap + `0.6 mm` pilot so `≥ 2.0 mm` of knurl engages.
- **Universal SHCS/BHCS counterbores:** `Ø6.2 × 3.3 mm` (M3), `Ø8.2 × 4.3 mm` (M4).
- **Min boss OD:** `8.4–9.0 mm` (M3), `10.4–11.4 mm` (M4). Add `45°` triangular gussets whenever standoff `H > 1.5 × OD`.
- **Fastener clamping clearances:** `3.4–3.5 mm` (M3), `4.5–4.6 mm` (M4) — locate parts with lips/pins, never screw shanks.
- **Always check `driver_access_tunnel`** so hex keys and soldering-iron tips reach every bolt/insert unobstructed.

## 5. Strict 5-Phase Boolean Build Order
1. Base structural atom (`plate` / `ring` / `channel` / `wedge` / `frame`)
2. `+` Additive bosses, gussets, `FlatLanding` pads, collars
3. `-` Masked surface field (`v_groove_hex`, ribs, stamp)
4. `-` Subtractive cutouts, 4-zone bores, universal counterbores, `Z = 0` chamfers
5. Automated DFM lint + watertight check + assembled `manifold3d` interference check

## 6. Verification Gate (Before Handing Any Part to the User)
- Print checks in stdout: watertight, body count, volume, bbox vs `200 × 200 × 240`, zero `manifold3d` collisions.
- Check downward-facing faces at `Z > 0` for unsupported overhangs (`> 45°`/`50°`) and flat bridges (`nz < -0.95`).
- Visually inspect the rendered contact sheet / 3D preview (`gemcad_viewer_open` or `render_sheet.py` once built in `v1.0`) before claiming a part is print-ready.
- When changing tolerances or COTS fit geometry, print a 5-minute fit coupon first — never gamble a full enclosure print.
