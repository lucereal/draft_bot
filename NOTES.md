# cadski — Initial Architecture & Process Notes

Initial design notes for evolving the `cad_template` foundation (`build123d` + `trimesh` + `manifold3d` + `ocp-vscode`) into **cadski**, a CAD & 3D printing system.

> Core insight: the current pipeline validates *math* (watertightness, volume, collisions), not *printability* or *reusable interfaces*.

---

## 1. Process & Automation System

Current loop:
*Human spec → AI writes CAD → `trimesh` checks geometry → Human visually inspects → Export STL → Manual upload to Creality → Discover print issue on the bed.*

Target: catch ~90% of issues *before* touching the printer with four lightweight layers.

### A. Give the AI "Eyes" (Auto-Rendered Inspection Sheets)
- Post-build script (`render_sheet.py` using `pyvista`/`vtk` or `trimesh` + `matplotlib`) running automatically after every build.
- Single PNG contact sheet:
  - 6 orthographic views + isometric + 2 cross-sections
  - **Printability heatmap**: color every downward-facing triangle at `Z > 0` by angle (`>45°` = orange, `~0°` flat bridge = bright red).
- AI inspects that PNG *before* handing the model to the user.

### B. DFM Linter + Headless Slicer Gate (`pytest` for CAD)
Split config into three files:
- `printer.yaml` — calibrated tolerances, nozzle size, heat-set specs
- `spec.yaml` — part dimensions & layout
- `part.py` / `build.py` — geometry

Automated checks on every build:
1. **Geometry DFM checks** (Python):
   - Flag unsupported bridges (`nz < -0.95` at `Z > 0`) on cosmetic faces
   - Enforce minimum wall thickness (`≥ 3 × line_width`, e.g., `1.2 mm` behind blind holes)
   - Verify assembly clearance/interference using `manifold3d`
2. **Headless Slicer Check** (`OrcaSlicer` / `PrusaSlicer` CLI):
   - Slice the exported file headlessly and parse G-code comments (`;TYPE:Bridge`, `;TYPE:Overhang wall`, print time, grams).
   - Example rule: *"Fail the build if `;TYPE:Bridge` appears on layers 2–5 of a front faceplate."*

### C. Auto-Generated "5-Minute Fit Coupons"
- Add a `--coupon <feature>` flag to build scripts.
- Boolean-intersect the model with a small `25 × 25 mm` crop box around any critical feature (display bezel, heat-set boss, snap clip, hex texture patch).
- Emboss the version/tolerance (`v2 0.20mm`) on the back.
- Test fits in 5 minutes instead of printing a whole enclosure.

### D. Ditch `.stl` for Multi-Body `.3mf` + Direct Printer Push
- **Export `.3mf` instead of `.stl`**: preserves print orientation, units, multi-body assemblies (main body + flush contrasting inlay + custom support blockers), and metadata.
- **Direct upload**: if the Creality printer runs Klipper/Moonraker (K1/K2/V3 KE, etc.), push G-code straight via HTTP API or use OrcaSlicer as a unified slicer + one-click network print.

### Target Repo Layout
```text
cadski/
├── printer.yaml           # Calibrated clearances, nozzle, heat-set specs
├── AI_CAD_RULES.md        # Persistent DFM rules the AI reads every session
├── lib/                   # Reusable "Lego" standard library
│   ├── interfaces.py      # Bosses, dovetails, snaps, lips, V-grooves
│   ├── components.py      # COTS parts (OLED, EC11 encoder, USB-C, ESP32)
│   └── textures.py        # V-groove hex, knurl, rib patterns
├── checks/
│   ├── dfm_lint.py        # Overhang, bridge, thin-wall, collision checks
│   └── render_sheet.py    # Multi-view + overhang heatmap PNG generator
└── projects/
    └── my_enclosure/
        ├── spec.yaml      # Human-chosen dimensions & component layout
        └── build.py       # Assembles parts using lib/ + exports .3mf/.step
```

---

## 2. Generalized "Lego-Like" Building Theory (4 Layers)

AI is dramatically more reliable at snapping together tested primitives with strict contracts than inventing raw coordinates from scratch.

### Layer 1: One Sacred Grid & Tolerance Contract
- **Horizontal Grid (`U`)**:
  - `42 mm` macro grid (Gridfinity-compatible) with `7 mm` or `6 mm` sub-grid, **or**
  - `25 mm` macro / `5 mm` sub-grid (aligns with OpenGrid/Multiboard and metric M3 hardware).
- **Vertical Quantum (`H`)**: always a clean multiple of layer height (e.g., `1.0 mm` = 5× `0.2 mm` layers).
- **One-Sided Tolerance Rule**: nominal dimensions are exact grid numbers; **clearance is always subtracted from the inserted/male feature**. Tune `clearance_slip` once in `printer.yaml`.

### Layer 2: Standardize *Interfaces*, Not Just Shapes
Build 6–8 battle-tested mechanical connectors using `build123d` **`RigidJoint`s** (`faceplate.joints["mount"].connect_to(body.joints["front"])`):
1. **Stacking / Registration (Z)**: 45° self-centering tapered lip + groove (support-free) or `6 × 2 mm` magnet pockets.
2. **Sliding / Modular Rail (X/Y)**: 45° dovetail rail & slot (prints flat, zero supports).
3. **Fastening**: parametric `heat_set_boss(M3)`, `captive_nut_pocket(M3)` (support-free), and `counterbore(M3)`. Also leverage **`bd_warehouse`** for standard ISO screws, threads, bearings, and gears.
4. **Snap-Fit**: one tuned cantilever clip + catch pair per filament family (PLA vs PETG).
5. **Decoupled Cosmetic Skins**: separate structural chassis from a thin snap-in / bonded faceplate skin (`1.2–1.5 mm`).

### Layer 3: "Virtual COTS Components" (Dual-Solid Pattern)
For every real-world COTS part (OLED, rotary encoder, buttons, ESP32, USB-C port), create one reusable Python class with two geometries:
- `.model` — accurate physical envelope (renders + interference checks)
- `.cutout` — exact panel opening, bezel recess, chamfer, mounting standoffs, wire clearance, and keepout mask (e.g., masking out hex texture around holes).

Example usage:
```python
plate = Faceplate(w=120, h=56, t=3.0, texture=VGrooveHex(pitch=6.0, depth=0.5))
plate.mount(OLED_24_Inch(), at=(-22, 0))
plate.mount(Encoder_EC11(), at=(34, 12))
plate.mount(Button_12mm(), at=[(20, -11), (46, -11)])
```

### Layer 4: Plug Into Existing Open Standards
- **Gridfinity** (`42 mm` grid): desk bases, stackable cases, docks, organizers.
- **OpenGrid / Multiboard** (`25–28 mm` grid): wall/panel mounting and snap-in tiles.
- **DIN rail / 2020 extrusion clips**: modular electronics & structural frames.

---

## 3. Smallest High-Impact First Step
1. Write a 1-page `AI_CAD_RULES.md` + `printer.yaml` capturing real printer clearances and lessons learned (e.g., 45° V-grooves on `Z = 0`).
2. Add `render_sheet.py` with an overhang/bridge heatmap so the AI visually checks every build.
3. Extract 3 reusable primitives (`heat_set_boss`, `OLED_cutout`, `VGrooveHex`) into `lib/` and compose the next revision from them.

---

## Open Decisions / Next Steps
- Confirm macro/sub-grid choice (`42 mm` Gridfinity vs `25 mm` OpenGrid/metric).
- Decide whether to create a fresh `.venv` in `cadski/` now (following `README.md`) or wait until after refactoring dependencies (e.g., adding `matplotlib`/`pyvista`, `pyyaml`, `bd_warehouse`).
- Confirm Creality printer model & whether Klipper/Moonraker API push is available.
- Optional: explore the **CAD and Simulation** plugin (`antigravity-plugins-official/plugin/cad`).
