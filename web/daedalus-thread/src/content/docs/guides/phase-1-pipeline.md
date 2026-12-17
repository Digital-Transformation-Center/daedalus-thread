---
title: Phase 1 Pipeline
description: How to run the T1-S wing pipeline from requirements to printable meshes, print settings, and assembly BOM.
---

Phase 1 builds a 3D-printable wing for a HeeWing T1-S Ranger. The stock motors, ESCs, FX-5g servos, receiver, fuselage, and Ovonic 4S 1550 mAh pack stay the same. The pipeline regenerates the wing planform and printable kit on the fly.

## 1. Requirements

Edit `model/requirements/mission_reqs.sysml` for the baseline envelope, or pass a profile from `configs/phase1_wings.json`. The baseline span lives in `model/architecture/airframe.sysml` as `baselineSpan = 800.0`.

## 2. Size and verify

From the repository root:

```powershell
python -m pip install -e ".[dev]"
python -m middleware.run_pipeline --offline --export-stl --export-step
```

The command reads the SysML files, sizes the 800 mm wing against the fixed battery, runs headless FreeCAD, and writes `output/phase1_run/verification_report.json` plus printable STLs in `output/phase1_run/right/` and `output/phase1_run/left/`.

Generate all three Phase 1 wings:

```powershell
python -m middleware.run_pipeline --offline --all-profiles --export-stl
```

Outputs land in `output/phase1_wings/icarus-baseline`, `icarus-compact`, and `icarus-endurance`.

## 3. Printable Parts & Print Settings

Before printing a full wing, run `cad/build_fit_test.py` in FreeCAD and print the compact fit-test coupons (spar bore, servo pocket, motor saddle, and wire channel) to verify your printer's tolerances.

Each pipeline run exports a right-wing kit and a left-wing kit. Print every STL in `right/` for the right wing and every STL in `left/` for the left wing. The left files are already mirrored across the fuselage, including the handed root clip.

![Phase 1 Printable Wing Kit - Parts and Materials Overview](./images/phase-1-printable-parts.png)

| Part / STL File | Material | Supports | Orientation & Notes |
| :--- | :--- | :--- | :--- |
| **Wing Panels** (`wing_section_*.stl`) | **LW-PLA** | Tree supports (build plate only) | **Print on their end**, with whichever end has more flat surface area facing down on the build plate. Keep foaming flow tuned for clean internal wire channels and spar bore. |
| **Aileron** (`wing_aileron_*.stl`) | **LW-PLA** | Tree supports (build plate only) | **Print at a 30-degree angle** with supports underneath for maximum strength and uniformity, keeping the 2.2 mm hinge pin bore and flush control-horn pocket crisp. |
| **Section Joiners / Connectors** (`wing_joiner_*.stl`) | **PETG** | None | **Print flat on their side** so layer lines run spanwise across the wing joint for maximum bending strength. |
| **T1-S Root Clip** (`mount_bracket.stl`) | **PETG** | Tree supports (build plate only) | **Print at a 30-degree angle** with supports underneath for maximum strength and uniformity; use 3-4 perimeters and >= 40% infill for root loads and M2 fastener torque. |
| **2-Piece Motor Clamshell** (`motor_mount_top.stl`, `motor_mount_bottom.stl`) | **PETG** | Tree supports (build plate only) | **Print each half on its outside flat edge.** PETG resists motor heat and vibration; use 3-4 perimeters and >= 40% infill. |
| **Glue-In Control Horn** (`aileron_horn.stl`) | **PETG** | None | Print flat on its side so layer lines run along the blade and around the 4 linkage holes; bond into the flush aileron pocket with CA or epoxy. |

## 4. Hardware & Assembly BOM

To assemble and fly a printed wing set on the T1-S airframe, you will need:

| Item | Quantity | Notes |
| :--- | :--- | :--- |
| **[HeeWing T1-S Ranger PNP](https://www.heewing.com/products/t1-s-ranger-s-pnp-with-foam-case)** | 1 airframe | Remove the stock motors, ESCs, FX-5g servos, and wing wiring harnesses from both stock T1-S wings and transfer them into the printed wings. |
| **Ovonic 4S 1550 mAh 100C LiPo** | 1 pack | Fixed Phase 1 flight battery (14.8 V, 22.94 Wh, 184 g). |
| **M2 x 5 mm machine screws** | 2 per wing (4 total) | Fasten the derived T1-S root clip (`mount_bracket.stl`) to the wing root. |
| **M2 threaded heat-set inserts** | 2 per wing (4 total) | Press into the wing root pockets (3.1 mm OD x 4.0 mm depth). |
| **4 mm carbon fiber wing spar** | 1 (stock T1-S rod) | Passes through the root clip and 150 mm into each wing root bore. |
| **2 mm hinge pin wire / filament & CA/epoxy** | As needed | Joins the beveled aileron hinge tabs (2.2 mm bore) and bonds the wing sections, PETG joiners, and glue-in control horn. |
