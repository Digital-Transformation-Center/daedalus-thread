---
title: Phase 1 Pipeline
description: How to run the T1-S wing pipeline from requirements to printable meshes.
---

Phase 1 builds a wing for a HeeWing T1-S Ranger. The motors, ESCs, FX-5g servos, receiver, fuselage, and Ovonic 4S 1550 mAh pack stay the same. The pipeline changes the planform.

## 1. Requirements

Edit `model/requirements/mission_reqs.sysml` for the baseline envelope, or pass a profile from `configs/phase1_wings.json`. The baseline span lives in `model/architecture/airframe.sysml` as `baselineSpan = 800.0`.

## 2. Size and verify

From the repository root:

```powershell
python -m pip install -e ".[dev]"
python -m middleware.run_pipeline --offline --export-stl --export-step
```

The command reads the SysML files, sizes the 800 mm wing against the fixed battery, runs FreeCAD, and writes `output/phase1_run/verification_report.json`.

All three wings:

```powershell
python -m middleware.run_pipeline --offline --all-profiles --export-stl
```

Outputs land in `output/phase1_wings/icarus-baseline`, `icarus-compact`, and `icarus-endurance`.

## 3. Print

Slice the `wing_section_*.stl` files, the aileron, the joiners, and `mount_bracket.stl`. The mount is the derived Ranger clip and matches the root bore and heat-set inserts in the wing. Run `cad/build_fit_test.py` in FreeCAD and print those coupons before a full wing.

## 4. Record the flight

Copy the results into the flight-test log as each wing is printed and flown. The log is the physical half of the Phase 1 record.
