# Generalized Modular 3D-Printing Theory (v5 — Declarative Building-Block Spec)

A complete **declarative CAD algebra + physical manufacturing standard** for compiling standalone 3D-printed enclosures on your **Creality K1C (`0.4 mm`, PLA + PETG)** with **M3/M4 heat-set hardware** and **`build123d`**.

> [!IMPORTANT]
> **Core Principle — Declare Building Blocks in YAML, Compile Finished Parts:** You and your AI author short, diffable **`spec.yaml`** files by composing **5 irreducible structural atoms**, **7 seam/edge modifiers**, **3-solid feature atoms**, and **pluggable surface fields** over a shape-agnostic **`Footprint`**. A shared Python/`build123d` compiler validates tolerances, checks 3D collisions, solves M3/M4 bolt lengths, flips each part flat onto the K1C bed, and outputs `.3mf`/`.step` + a DFM inspection sheet.

## Table of Contents

- [Part I — The 6-Layer Declarative CAD Algebra](#part-i--the-6-layer-declarative-cad-algebra)
  - [Block 1 — `Footprint` (6-Method Shape-Agnostic Contract + All 3 Tiers)](#block-1--footprint-6-method-shape-agnostic-contract--all-3-tiers)
    - [The 3 Supported Footprint Tiers in `spec.yaml`](#the-3-supported-footprint-tiers-in-specyaml)
    - [Curved-Wall & Topology Rules](#curved-wall--topology-rules)
  - [Block 2 — The 5 Irreducible Structural Atoms](#block-2--the-5-irreducible-structural-atoms)
  - [Block 3 — Edge & Seam Modifiers ("The Studs & Anti-Studs")](#block-3--edge--seam-modifiers-the-studs--anti-studs)
  - [Block 4 — Feature Atoms (3-Solid + Surface-Mask Contract) & Surface Fields](#block-4--feature-atoms-3-solid--surface-mask-contract--surface-fields)
  - [Block 5 — Declarative `spec.yaml` Authoring Example](#block-5--declarative-specyaml-authoring-example)
    - [What `cad compile spec.yaml` Does Automatically](#what-cad-compile-specyaml-does-automatically)
- [Part II — Locked Machine, Hardware & Physics Contracts (Layer 0)](#part-ii--locked-machine-hardware--physics-contracts-layer-0)
  - [1. Creality K1C Dual-Profile Wall Math (`printer.yaml`)](#1-creality-k1c-dual-profile-wall-math-printeryaml)
  - [2. M3 & M4 Assortment-Kit Registry (`hardware.yaml`)](#2-m3--m4-assortment-kit-registry-hardwareyaml)
  - [3. Dual-Polymer (PLA + PETG) & Anisotropic Tolerance Law](#3-dual-polymer-pla--petg--anisotropic-tolerance-law)
- [Part III — Build-Up Roadmap (Theory → Declarative Compiler)](#part-iii--build-up-roadmap-theory--declarative-compiler)

---

## Part I — The 6-Layer Declarative CAD Algebra

```mermaid
flowchart TD
    L0["Layer 0: Machine & Hardware Contracts (printer.yaml: K1C_Structural/Cosmetic, hardware.yaml: M3/M4 Assortment)"]
    L1["Layer 1: Shape-Agnostic Footprint DNA (Tier 1 Primitives, Tier 2 hull/union, Tier 3 svg/dxf)"]
    L2["Layer 2: 5 Structural Atoms (Plate, Ring, Channel, Wedge, Frame)"]
    L3["Layer 3: Edge & Seam Modifiers (ShadowGap, RabbetLip, SlideTrack, Dovetail, Gasket, Kinematic, BossColumn)"]
    L4["Layer 4: Feature Atoms & Surface Fields (3-Solid COTS Mounts, FlatLanding, Vents, VGrooveHex, FlushInlay)"]
    L5["Layer 5: Declarative YAML Compiler (spec.yaml -> Keepout Check -> Bolt BOM -> Auto-Flip .3mf + DFM Sheet)"]

    L0 --> L1 --> L2 --> L3 --> L4 --> L5
```

---

### Block 1 — `Footprint` (6-Method Shape-Agnostic Contract + All 3 Tiers)

Every enclosure begins with **one shared `Footprint`**. Downstream atoms (`Plate`, `Ring`, `Wedge`, `RabbetLip`, `ShadowGap`, `GasketGroove`, `VGrooveHex`, `BossColumn`) never assume a rectangle—they only call **six geometric queries** on the `Footprint`:

1. `outer_face()` — closed 2D region
2. `inner_cavity(wall_t)` — `offset(outer_face, -wall_t)`
3. `seam_midline(wall_t)` — `offset(outer_face, -wall_t / 2)`
4. `fastener_sites()` — list of `(x, y)` bolt coordinates (auto-derived or explicit)
5. `wall_location(anchor)` — outward-facing `Location` on any wall (`N/S/E/W`, `edge_index`, or `angle_deg`)
6. `bbox()` — validates fit inside the K1C `200 × 200 mm` safe bed

#### The 3 Supported Footprint Tiers in `spec.yaml`

| Tier | YAML Kinds | Fastener Auto-Placement | Best For |
| :--- | :--- | :--- | :--- |
| **Tier 1 — Primitives** | `rect`, `pill`, `circle`, `polygon` | **100% automatic:** concentric corners (`R6` M3 / `R8` M4) + mid-spans (`> 130 mm`), polar arrays (`3/4/6` bolts on circles/polygons), or tangent-point bolts on pills. | ~85% of enclosures: boxes, handheld remotes, desktop dials, sensor pucks. |
| **Tier 2 — 2D CSG** | `hull`, `union` | **Auto-convex vertices** or `distribute: N` evenly spaced along `seam_midline` (avoiding ports), plus optional manual `bosses` override. | Tapered Fluke-style handhelds (`hull` of wide screen + narrow grip), L-shapes, flanged housings. |
| **Tier 3 — External Vector** | `svg`, `dxf` | `distribute: N` along `seam_midline` or explicit `bosses: [[x, y], ...]`. | Organic industrial silhouettes drawn externally in Inkscape/Fusion while keeping all modular seams & K1C DFM rules. |

#### Curved-Wall & Topology Rules
- **Automatic Tangent `FlatLanding`:** Whenever a flat port (`USB-C`, toggle switch, barrel jack) attaches to a curved wall segment (`circle`, `pill` ends, `hull` curves, `svg` splines), the compiler automatically unions a small local tangent chord boss / flat cut so the connector seats dead-flush with zero crescent gaps.
- **Bottom-Up Sizing Option:** Any Tier 1 `rect`/`pill`/`circle` can set `size: auto` to compute the smallest `5.0 mm`-snapped envelope around its mounted `keepout()` components.
- **Footprint × Topology Validation:**
  - **`Plate`, `Ring`, `Wedge` (Topologies 1, 2, 5):** Valid on **all 3 tiers** (including circular Ring-Stacks, tilted pill desk dials, and tapered `hull` consoles!).
  - **`Channel` & `Frame/Sled` (Topologies 3 & 4):** Require **two parallel straight wall segments** (`rect`, `pill` straight sides, even-sided `polygon`, or `union`/`svg` with explicit `rail_edges`). The compiler flags an immediate validation error if a slide-track is requested on a pure `circle`.

---

### Block 2 — The 5 Irreducible Structural Atoms

All five standalone enclosure topologies—and arbitrary hybrids—compile from just **five structural atoms**:

| Structural Atom | What It Generates | Key Typed Ports | Default Profile & Polymer |
| :--- | :--- | :--- | :--- |
| **`plate`** | Flat solid sheet (`Faceplate`, `Base`, `Lid`, `Bulkhead`, `Backcap`). | `top`, `bottom`, `edge` | `K1C_Cosmetic` (PLA) or `K1C_Structural` |
| **`ring`** | Closed hollow perimeter wall (`Spacer Ring`, `Tub Wall`, `Bezel`, or `Outer Sleeve` rotated `90°`). | `top`, `bottom`, `cavity`, `walls` | `K1C_Structural` (PLA / PETG) |
| **`channel`** | A `ring` with 1 or 2 opposite flat walls omitted + optional internal `slide_track` slots (`U-Shell`). | `top`, `bottom`, `open`, `tracks` | `K1C_Structural` (PLA / PETG) |
| **`wedge`** | Hollow lofted body whose `top` port is pitched at `angle` (`25°–30°` console, sloped stand). | `bottom` (flat), `top` (**pre-tilted** `Location`!), `rear` | `K1C_Structural` (PLA / PETG) |
| **`frame`** | Open internal skeleton / rail truss sized to `inner_cavity` with `slip` clearance (`360° Debug Sled`). | `deck_top`, `deck_bottom`, `rails`, `front` | `K1C_Structural` (PETG) |

![The 5 Canonical Standalone Enclosure Topologies](enclosure_topologies_overview.png)

| Finished Topology | Composed Strictly from the 5 Atoms |
| :--- | :--- |
| **1. Tub + Blind Faceplate** | `fuse(plate[base], ring[h=25])` → `plate[faceplate]` |
| **2. Ring-Stack ("Vertical Lego")** | `plate[base]` → `ring[h=15]` → `ring[h=12, ports]` → `plate[faceplate]` |
| **3. U-Shell + Slide-In Bulkheads** | `fuse(plate[base], channel[tracks=true])` + `2 × plate[bulkhead]` → `plate[lid]` |
| **4. Open Debug Sled + Sleeve** | `fuse(frame[sled], plate[front_cap])` *slides into* `fuse(ring[rot90], plate[rear_cap])` |
| **5. Angled Desktop Console** | `fuse(plate[base], wedge[angle=28])` → *the exact same* `plate[faceplate]` |
| **Hybrid — Angled Ring-Stack** | `fuse(plate[base], wedge[angle=28])` → `ring[h=15, ports]` → `plate[faceplate]` |

---

### Block 3 — Edge & Seam Modifiers ("The Studs & Anti-Studs")

Attached declaratively between any two connected ports; the compiler generates **matched male/female geometry** on both parts automatically:

- **`shadow_gap` (`0.6 mm`):** `45°` bevel on both mating outer edges—hides `±0.25 mm` print variance and shields against first-layer squish.
- **`rabbet_lip` (`depth: 1.4`, `angle: 45`, `fit: snug`):** Self-centering perimeter registration lip (zero supports).
- **`kinematic_pins` (`d: 3.0`):** 1 round datum pin/hole + 1 directional slot pointing toward the pin so large `150–200 mm` shells never bind from shrinkage.
- **`slide_track` (`plate_t: 2.0`, `fit: slip`):** Internal tracks in `channel` or `sleeve` walls capturing drop-in bulkheads or sleds.
- **`dovetail_rail` (`w: 10`, `angle: 45`, `fit: slip`):** External or internal interlocking slide joint.
- **`gasket_groove` (`filament_d: 1.75`):** Perimeter `1.60 × 1.30 mm` channel along `seam_midline` accepting raw `1.75 mm` TPU filament as a press-in O-ring seal.
- **`boss_column` (`preset`, `from`, `to`):** Threads a fastener stack across arbitrary connected parts—placing **universal counterbores** at entry, **loose clearance bores** through middle rings, and **4-zone heat-set bosses** at the blind termination.

---

### Block 4 — Feature Atoms (3-Solid + Surface-Mask Contract) & Surface Fields

Every mountable feature implements **four geometric outputs** in local wall coordinates (`Z = 0` = outer surface):
1. **`additive(wall_t)`** — standoffs, gusset webs, stiffening collars, cable tie arches, tangent `FlatLanding` pads.
2. **`subtractive(wall_t)`** — openings, bezel steps, chamfers, `supportless_counterbore` bridge roofs, and **`driver_access_tunnel`** (ensures hex keys and soldering iron tips have unobstructed reach!).
3. **`keepout()`** — physical COTS body + PCB + plugged-in wire bend radius + knob/finger clearance.
4. **`surface_mask(margin: 1.5)`** — 2D `Z = 0` exclusion zone so textures never slice into chamfers or thin blind-hole floors.

**Pluggable Surface Fields** (Phase 3 pass, clipped outside `union(surface_mask())`):
- `v_groove_hex` (`pitch`, `gap`, `angle: 45` — zero bridging on `Z = 0`, `depth ≤ 0.6 mm`)
- `v_groove_ribs` (side-grip tactile grooves on handheld `ring`/`tub` walls)
- `flush_inlay` (emits a 2nd aligned `.3mf` solid at `Z = 0`, `0.4 mm` thick for dual-color or matte/satin inlays)
- `part_stamp` (shallow `0.4 mm` interior V-groove stamp: revision, profile, polymer)

---

### Block 5 — Declarative `spec.yaml` Authoring Example

Every project lives in a concise, human- and AI-readable `spec.yaml`. Below is your faceplate composed as a Ring-Stack—and switching it to a `28°` Angled Console or a tapered `hull` handheld is literally a **1–3 line YAML edit**:

```yaml
project: oled_controller
revision: v1
fastener_tier: M3

# Tier 1 rect (or swap to pill / circle / hull / svg without touching parts below!)
footprint:
  kind: rect
  w: 120
  h: 60
  # Alternative Tier 2 tapered handheld:
  # kind: hull
  # shapes:
  #   - { kind: rect, w: 120, h: 60, at: [0, 20] }
  #   - { kind: rect, w: 85,  h: 40, at: [0, -25] }

defaults:
  seam: [rabbet_lip, shadow_gap]

# Reusable named building blocks
parts:
  faceplate:
    atom: plate
    thickness: 3.0
    profile: K1C_Cosmetic
    material: PLA
    print_face: top              # auto-flips cosmetic face to Z=0 on build plate
    surface:
      kind: v_groove_hex
      pitch: 7.0
      gap: 1.0
      border_margin: 2.0
    features:
      - { kind: oled_24_inch, at: [-22, 0] }
      - { kind: encoder_ec11, at: [34, 12] }
      - { kind: button_12mm,  at: [20, -11] }
      - { kind: button_12mm,  at: [46, -11] }

  base:
    atom: plate
    thickness: 2.8
    profile: K1C_Structural
    material: PLA
    features:
      - { kind: bumpon_pocket, d: 10.4, at: corners_inset }

  battery_ring:
    atom: ring
    height: 15.0
    profile: K1C_Structural
    material: PETG

  io_ring:
    atom: ring
    height: 12.0
    profile: K1C_Structural
    material: PETG
    wall_features:
      - { kind: usbc_panel, wall: N, offset: 0, flat_landing: auto }
      - { kind: chevron_vent, wall: E, w: 28, h: 8 }

# Assembly Graph: compose ANY topology from the blocks above
assembly:
  stack:
    - base
    - battery_ring
    - io_ring
    - faceplate
  # To convert into an Angled Console, replace the 3 lower items with:
  # - { atom: wedge, angle: 28, back_height: 55, profile: K1C_Structural, material: PLA }
  # - faceplate
  clamp:
    kind: boss_column
    preset: M3_short             # blind inserts in faceplate; universal counterbores in base
    from: bottom
    to: top
```

#### What `cad compile spec.yaml` Does Automatically
1. **Schema & Compatibility Gate:** Checks Footprint × Topology rules, K1C `200 × 200 mm` bed limits, and valid `hardware.yaml` presets.
2. **Strict 5-Phase Boolean Build per Part:** `Base Atom → +Additive Bosses/Landings → -Masked Surface Field → -Subtractive Cutouts & Z=0 Chamfers → Part DFM Lint`.
3. **Assembled-State `manifold3d` Verification:** Mates all parts in their true 3D pose (e.g., tilted `28°`), verifies zero `keepout()` or `driver_access_tunnel` collisions.
4. **Bolt-Length BOM Solver:** Sums stack height along every `boss_column`, subtracts counterbore depth, checks insert engagement + sump margin, and prints the exact screw/insert pick list for your assortment box.
5. **Auto-Flip & Export:** Places each part flat on its own `print_face` (`Z = 0`), exports per-part `.3mf`/`.step` tagged with `K1C_Structural` vs `K1C_Cosmetic` and `PLA`/`PETG`, and renders a multi-view + overhang-heatmap PNG sheet.

---

## Part II — Locked Machine, Hardware & Physics Contracts (Layer 0)

### 1. Creality K1C Dual-Profile Wall Math (`printer.yaml`)
Derived directly from [Creality_K1C_0.4_nozzle.creality_printer](media_1797746115391_9c4413d4) (`process/fan_wacky.json`: `0.50` outer / `0.60` inner / `0.55 mm` zig-zag internal solid infill, `0.20 mm` layers, `Y = 215..220 mm` rear exclude strip):

| Structural Role | Perimeter Makeup | `K1C_Structural` (`0.50` / `0.60 mm`) | `K1C_Cosmetic` (`0.42` / `0.45 mm`) |
| :--- | :--- | :--- | :--- |
| **Light Rib / Louver Fin** | `2 × w_o` | **`1.00 mm`** | **`0.84 mm`** |
| **Gusset / Slide Bulkhead / Sled** | `2 × w_o + 1 × w_i` | **`1.60 mm`** | **`1.29 mm`** (`~1.3–1.7 mm`) |
| **Compact Handheld Wall** | `2 × w_o + 2 × w_i` | **`2.20 mm`** | **`1.74 mm`** (`~1.8 mm`) |
| **Standard Rigid Shell Wall** | `2 × w_o + 3 × w_i` | **`2.80 mm`** | **`2.64 mm`** (6 walls) |
| **Heavy M4 Structural Wall (3+3)** | `2 × (w_o + 2 × w_i)` | **`3.40 mm`** *(zero zig-zag infill)* | **`2.64 mm`** *(zero zig-zag infill)* |

- **Safe Single-Piece Envelope:** **`200 × 200 × 240 mm`** (`210 × 205 mm` max without brim); **Z Quantum:** `1.0 mm` (`5 × 0.20 mm` layers).

### 2. M3 & M4 Assortment-Kit Registry (`hardware.yaml`)
- **Semantic Presets:** `M3_short` (`3–4 mm` blind faceplates), `M3_std` (`5–6 mm` tubs/sleds), `M4_short` / `M4_std` (`4–6 mm` medium structural), `M4_deep` (`8–10 mm` Ring-Stack tie-rods & heavy mounts). Measure one short and one long insert per thread with calipers once to populate `{od, length}`.
- **4-Zone Heat-Set Bore:** (1) `0.6 mm` top melt-trap counterbore (`OD + 0.5 mm`); (2) `1.2 mm` self-centering pilot (`OD + 0.10 mm`); (3) tapered interference melt zone (`OD - 0.35 mm`); (4) generous `2.0–4.0 mm` overflow & screw-length sump (`3.4 mm` Ø M3 / `4.5 mm` Ø M4).
- **Universal SHCS/BHCS Counterbores:** Wider BHCS diameter (`6.2 mm` M3 / `8.2 mm` M4) × taller SHCS depth (`3.3 mm` M3 / `4.3 mm` M4) so either head drops in flush.
- **Boss & Cosmetic Rules:** Min boss OD `8.4–9.0 mm` (M3) / `10.4–11.4 mm` (M4); automatic `45°` triangular gussets on tall standoffs (`H > 1.5 × OD`); `≥ 1.20 mm` (`6 layers`) solid wall behind blind cosmetic-faceplate sumps.

### 3. Dual-Polymer (PLA + PETG) & Anisotropic Tolerance Law
- **Polymer by Function:** **PLA** for stiff faceplates, crisp `50°` overhangs, V-groove textures, and rigid desk shells; **PETG** for ductile internal sleds, warm bulkheads (`> 50 °C`), flat-printed snap U-clips (PLA creeps under continuous load), and low-friction **PETG-in-PLA** slide tracks. Tighten PETG cosmetic overhang limit to `42–45°`.
- **Printed-to-Printed (Hole-Basis):** Female = exact nominal; Male = `nominal - 2 × c_fit` (`press: 0.03`, `snug: 0.10`, `slip: 0.18`, `free: 0.32 mm`/side).
- **Printed-to-COTS (Hardware-Fixed):** `45°` teardrop crowns on horizontal holes `> 4 mm`; `0.4 × 0.4 mm` elephant's-foot chamfer on mating edges at `Z = 0`; loose clamping clearance (`3.4–3.5 mm` M3 / `4.5–4.6 mm` M4) paired with lips/kinematic pins so threads never bind.

---

## Part III — Build-Up Roadmap (Theory → Declarative Compiler)

| Milestone | Scope | Concrete Output |
| :--- | :--- | :--- |
| **`v0.1` — Contracts & Calibration** | Lock K1C tolerances before coding the compiler | `printer.yaml`, `hardware.yaml`, `AI_CAD_RULES.md`, + **15-min K1C calibration strip** (4 fits, M3/M4 4-zone bores, supportless counterbore, `45°` V-groove hex patch). |
| **`v0.2` — Footprint (Tiers 1–3) + 5 Atoms** | Core Python geometry library (`cad/lib/`) | Shape-agnostic `Footprint` (`rect`/`pill`/`circle`/`polygon`, `hull`/`union`, `svg`/`dxf`), `Plate`/`Ring`/`Channel`/`Wedge`/`Frame`, and the 7 seam modifiers. |
| **`v0.3` — YAML Compiler + First Real Project** | `cad compile spec.yaml` end-to-end | Feature atoms (3-solid + mask + `FlatLanding`), `VGrooveHex`, assembled `manifold3d` collision check, bolt-length BOM solver, auto-bed-flip `.3mf` export—proven by compiling your OLED faceplate as both a Ring-Stack and a `28°` Console! |
| **`v1.0` — Automated Visual & DFM QA Gate** | Close the AI feedback loop | Multi-view + overhang-heatmap `render_sheet.py`, bridge/thin-wall linter, and `--coupon <feature>` 5-minute test-slice generator. |
