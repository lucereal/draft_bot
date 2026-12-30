# cadski

Declarative modular CAD & 3D-printing compiler built on `build123d` + `trimesh` + `manifold3d`, tuned for a **Creality K1C (`0.4 mm`, PLA + PETG)** with **M3/M4 heat-set insert hardware**.

You author short, diffable `spec.yaml` files composing reusable structural atoms, seam modifiers, 3-solid COTS feature atoms, and masked `45°` surface fields over a shape-agnostic `Footprint`. The `cadski` command validates tolerances, checks 3D `manifold3d` collisions and keepouts, solves bolt lengths, flips parts flat onto `Z = 0`, exports `.3mf`/`.step`, runs DFM linting, and renders a 10-panel inspection sheet with an underside overhang/bridge heatmap.

See [modular_3d_printing_theory.md](modular_3d_printing_theory.md) and [AI_CAD_RULES.md](AI_CAD_RULES.md) for the full architecture and machine rules.

## Setup

```sh
C:/Python313/python.exe -m venv .venv
.venv/Scripts/python.exe -m pip install -r requirements.txt   # exact tested versions
.venv/Scripts/python.exe -m pip install -e .                  # cadski itself + the `cadski` command
.venv/Scripts/Activate.ps1                                    # so `cadski` is on PATH
.venv/Scripts/python.exe smoke_test.py
```

## Using cadski from another project

Do not copy this folder. Install it into the project's own `.venv`:

```sh
.venv/Scripts/python.exe -m pip install -r ../cadski/requirements.txt -e ../cadski
```

Then `from cadski import Footprint, make_plate, load_contracts` works from any script, and edits here reach every project at once.

## CLI Usage

```sh
# Compile a declarative spec.yaml (add --render for 10-panel DFM PNG sheets)
cadski compile projects/oled_controller/spec.yaml --render

# Compile the exact same faceplate onto a 28 deg angled console wedge
cadski compile projects/oled_controller/spec_angled.yaml --render

# Generate a 5-minute cropped fit coupon around any feature
cadski compile projects/oled_controller/spec.yaml --coupon encoder_ec11 --tag "v1 EC11" --render

# Run standalone DFM lint or G-code bridge check
cadski lint path/to/part.step --profile K1C_Cosmetic --material PLA --render
cadski check-gcode path/to/file.gcode --cosmetic
cadski doctor

# Build the 15-minute K1C calibration strip
.venv/Scripts/python.exe parts/calibration_strip.py
```

## Layout

```text
cadski/
├── pyproject.toml                # Package metadata and the `cadski` command
├── requirements.txt              # Full pinned environment
├── AI_CAD_RULES.md               # Persistent DFM & design rules
├── modular_3d_printing_theory.md # v5 declarative CAD algebra spec
├── src/cadski/
│   ├── cli.py                    # `cadski` command
│   ├── data/printer.yaml         # Layer 0: K1C envelope, dual profiles, PLA/PETG, fits
│   ├── data/hardware.yaml        # Layer 0: M2–M5 heat-set kit catalog, 4-zone bore specs
│   ├── contracts.py              # YAML loaders & bore/screw helpers
│   ├── footprint.py              # 6-method Footprint (Tiers 1–3: primitives, hull/union, svg/dxf)
│   ├── atoms.py                  # 5 structural atoms: plate, ring, channel, wedge, frame
│   ├── seams.py                  # 7 seam modifiers + curved-wall FlatLanding
│   ├── features.py               # 3-solid + mask features & v_groove_hex / flush_inlay fields
│   ├── compiler.py               # 5-phase declarative spec.yaml compiler
│   ├── coupon.py                 # 5-minute fit-coupon cropper
│   └── checks/
│       ├── dfm_lint.py           # Overhang, bridge, thin-wall & G-code linter
│       └── render_sheet.py       # 10-panel ortho + cross-section + heatmap PNG renderer
├── parts/calibration_strip.py    # 15-minute K1C calibration strip
├── projects/oled_controller/     # Reference spec.yaml (Ring-Stack) & spec_angled.yaml (28° Wedge)
└── tests/                        # test_v02, test_v03, test_v10 (independent; run in any order)
```

## Verification

```sh
.venv/Scripts/python.exe tests/test_v02.py
.venv/Scripts/python.exe tests/test_v03.py
.venv/Scripts/python.exe tests/test_v10.py
```

## Conventions

- Millimeters everywhere (`IN = 25.4` for imperial stock).
- `Z` is up; origin sits at the footprint center; parts auto-flip onto `print_face` at `Z = 0` at export time.
- One-sided hole-basis tolerances: female = exact nominal, male = `nominal - 2 * c_fit`.
- Prefer `.3mf` alongside `.step` for inspection and slicing.
