---
title: Open Source Assets
description: Models, middleware, CAD scripts, and Phase 1 wing profiles released with Daedalus Thread.
---

Phase 1 is released from the [daedalus-thread](https://github.com/Digital-Transformation-Center/daedalus-thread) repository under the Apache License 2.0.

## Models

- SysML v2 requirements, airframe, analysis, and verification under `model/`
- Baseline wing span is 800 mm on a HeeWing T1-S Ranger
- Flight battery for every wing: Ovonic 4S 1550 mAh 100C (184 g, 22.94 Wh)

## Middleware

- `middleware/run_pipeline.py` runs requirements, sizing, FreeCAD, and verification
- `configs/phase1_wings.json` lists the baseline (800 mm), compact (730 mm), and endurance (1000 mm) wings
- `middleware/sizing/platform.py` holds the fixed T1-S electronics and battery

## CAD

- `cad/build_wing.py` builds the wing, hinged aileron, glue-in control horn, motor mount, servo pocket, and wire channels headlessly
- `cad/components/control_horn.py` generates the standalone 4-hole control horn and flush-inset aileron pocket
- `cad/AssembleWingMount.FCMacro` rebuilds the wing, printable sections, and root clip in the GUI
- `cad/build_fit_test.py` writes spar, servo, motor, and wire-channel coupons

## Generated packages

A full run writes STEP, `mount_interface.json`, and `verification_report.json` under `output/phase1_wings/<profile-id>/`. Printable STLs, including sections (`wing_section_*.stl`), joiners (`wing_joiner_*.stl`), `aileron_horn.stl`, `motor_mount_top.stl`, `motor_mount_bottom.stl`, and `mount_bracket.stl`, are written twice, under `right/` and `left/` in that profile directory.
