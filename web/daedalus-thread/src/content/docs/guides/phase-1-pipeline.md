---
title: Phase 1 Pipeline
description: How to run the T1-S wing pipeline from requirements to printable meshes, print settings, and assembly BOM.
---

Phase 1 builds a stability-solved, zero-support 3D-printable wing kit for a HeeWing T1-S Ranger. The stock motors, ESCs, FX-5g servos, receiver, fuselage, and Ovonic 4S 1550 mAh pack stay the same. The pipeline regenerates the wing planform, cranked outboard sweep, printable sections, and pre-flight balance on the fly.

## 1. Requirements

Edit `model/requirements/mission_reqs.sysml` for the baseline envelope, or pass a profile from `configs/phase1_wings.json`. The baseline span lives in `model/architecture/airframe.sysml` as `baselineSpan = 800.0`.

## 2. Size and verify

From the repository root:

```powershell
python -m pip install -e ".[dev]"
python -m middleware.run_pipeline --offline --export-stl --export-step
```

The command reads the SysML files, sizes the 800 mm wing and solves the cranked outboard sweep (`middleware/sizing/stability.py`) against the fixed battery, runs headless FreeCAD, and writes `output/phase1_run/verification_report.json`, `flight_performance.json`, and printable STLs plus `print_guide.json` in `output/phase1_run/right/` and `output/phase1_run/left/`.

Optional sweep flags:

- `--sweep-kink-y <mm>`: Override the cranked sweep kink station (default `115.0` mm).
- `--outboard-sweep-deg <deg>`: Set outboard sweep manually.
- `--no-auto-sweep`: Disable the automatic stability sweep solver.

Generate all three Phase 1 wings:

```powershell
python -m middleware.run_pipeline --offline --all-profiles --export-stl
```

Outputs land in `output/phase1_wings/icarus-baseline`, `icarus-compact`, and `icarus-endurance`.

## 3. Printable Parts & Print Settings

Before printing a full wing, run `cad/build_fit_test.py` and `cad/build_wing_coupon.py` in FreeCAD to print compact tolerance coupons (spar bore, servo pocket, motor saddle, wire channel) and a continuous-path `wing_coupon.stl` section to verify your printer's clearances and foaming flow.

Each pipeline run exports a right-wing kit, a mirrored left-wing kit, and a machine-readable `print_guide.json` with exact slicer parameters. Print every STL in `right/` for the right wing and every STL in `left/` for the left wing.

![Phase 1 Printable Wing Kit - Parts and Materials Overview](./images/phase-1-printable-parts.png)

| Part / STL File | Material | Supports | Orientation & Notes |
| :--- | :--- | :--- | :--- |
| **Inboard Power Pod** (`wing_section_01.stl`) | **PLA / PETG** | Tree supports (build plate only) | Root face down (`Z = 0`), span along `+Z`; 2 wall loops, 5% gyroid infill. Houses the 150 mm spar bore, 3.1 mm M2 inserts, teardrop peg, and motor mount. |
| **Outboard Wing Panels** (`wing_section_02+.stl`) | **LW-PLA / Aero PLA** | None (Zero-support) | Auto-oriented (`+y` or `-y` per `print_guide.json`) so bays never overhang; 1 wall loop, 0% infill, 0 top/bottom layers, `0.45 mm` line width, continuous-path `0.02 mm` micro-slit ribs (set `Slice gap closing radius = 0 mm` in Bambu Studio / OrcaSlicer / PrusaSlicer so the micro-slits stay open during slicing while fusing cleanly during extrusion). |
| **Aileron** (`wing_aileron_01.stl`) | **LW-PLA / Aero PLA** | None (Zero-support) | Inboard end down (`Z = 0`), span along `+Z`; 1 wall loop, 0% infill, 45-deg conical hinge chamfers (`2.4 mm` pin bore), and flush control-horn pocket. |
| **Section Joiners** (`wing_joiner_*.stl`) | **PETG** | None | Print flat on their side so layer lines run spanwise across the wing joint for maximum bending strength. |
| **Glue-In Servo Tray** (`servo_tray.stl`) | **PLA / PETG** | None | Flat floor down (`Z = 0`), opening up; 2 wall loops, 20% infill. Bonds into the 45-deg self-supporting outboard wing cutout. |
| **T1-S Root Clip** (`mount_bracket.stl`) | **PLA / PETG** | None | 3 wall loops, 25% infill for root loads and M2 fastener torque. |
| **2-Piece Motor Clamshell** (`motor_mount_top.stl`, `motor_mount_bottom.stl`) | **PLA / PETG** | None | 3 wall loops, 25% infill; resists motor heat and vibration. |
| **Glue-In Control Horn** (`aileron_horn.stl`) | **PLA / PETG** | None | 3 wall loops, 25% infill; bond into the flush aileron pocket with CA or epoxy. |

## 4. Hardware & Assembly BOM

To assemble and fly a printed wing set on the T1-S airframe, you will need:

| Item | Quantity | Notes |
| :--- | :--- | :--- |
| **[HeeWing T1-S Ranger PNP](https://www.heewing.com/products/t1-s-ranger-s-pnp-with-foam-case)** | 1 airframe | Remove the stock motors, ESCs, FX-5g servos, and wing wiring harnesses from both stock T1-S wings and transfer them into the printed wings. |
| **Ovonic 4S 1550 mAh 100C LiPo** | 1 pack | Fixed Phase 1 flight battery (14.8 V, 22.94 Wh, 184 g). Use `flight_performance.json` or [Daedalus Studio](/daedalus-thread/performance/) for exact strap placement. |
| **M2 x 5 mm machine screws** | 2 per wing (4 total) | Fasten the derived T1-S root clip (`mount_bracket.stl`) to the wing root. |
| **M2 threaded heat-set inserts** | 2 per wing (4 total) | Press into the wing root pockets (3.1 mm OD x 4.0 mm depth). |
| **4 mm carbon fiber wing spar** | 1 (stock T1-S rod) | Passes through the root clip and 150 mm into each wing root bore. |
| **2 mm hinge pin wire / filament & CA/epoxy** | As needed | Joins the beveled aileron hinge tabs and bonds the wing sections, PETG joiners, servo tray, and glue-in control horn. |
