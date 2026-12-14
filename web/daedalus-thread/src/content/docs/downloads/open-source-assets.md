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

- `cad/build_wing.py` builds the wing headlessly
- `cad/AssembleWingMount.FCMacro` rebuilds the wing, printable sections, and root clip in the GUI
- `cad/build_fit_test.py` writes spar, servo, motor, and wire-channel coupons

## Generated packages

A full run writes STEP, STL, printable sections, `mount_bracket.stl`, `mount_interface.json`, and `verification_report.json` under `output/phase1_wings/<profile-id>/`.
