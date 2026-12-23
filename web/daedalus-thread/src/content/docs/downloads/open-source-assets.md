---
title: Open Source Assets
description: Models, middleware, CAD scripts, interactive Studio tools, and Phase 1 wing profiles released with Daedalus Thread.
---

Phase 1 is released from the [daedalus-thread](https://github.com/Digital-Transformation-Center/daedalus-thread) repository under the Apache License 2.0.

## Models

- SysML v2 requirements, airframe, analysis, and verification under `model/`
- Baseline wing span is 800 mm on a HeeWing T1-S Ranger
- Flight battery for every wing: Ovonic 4S 1550 mAh 100C (184 g, 22.94 Wh)

## Middleware

- `middleware/run_pipeline.py` runs requirements, sizing, FreeCAD, verification, and calibrated flight performance
- `middleware/sizing/stability.py` solves cranked outboard sweep for natural <= 25% MAC balance with zero nose ballast
- `middleware/flight_performance.py` solves trimmed longitudinal equilibrium and writes `flight_performance.json`
- `configs/phase1_wings.json` lists the baseline (800 mm), compact (730 mm), and endurance (1000 mm) wings
- `middleware/sizing/platform.py` holds the fixed T1-S electronics and battery

## CAD

- `cad/build_wing.py` builds the cranked-sweep wing, 45-deg chamfered aileron, glue-in control horn, motor mount, servo tray/pocket, and wire channels headlessly
- `cad/components/wing_structure.py` generates the `0.02 mm` continuous-path micro-slit internal rib structure for 1-wall, 0%-infill LW-PLA printing
- `cad/components/wing_sections.py` plans the PLA/PETG inboard power pod split, auto-flips `+y`/`-y` print directions, and builds 45-deg self-supporting joiner sockets
- `cad/components/control_horn.py` generates the standalone 4-hole control horn and flush-inset aileron pocket
- `cad/AssembleWingMount.FCMacro` rebuilds the wing, printable sections, and root clip in the GUI
- `cad/build_fit_test.py` and `cad/build_wing_coupon.py` write fit-test and continuous-path slicer coupons

## Interactive Web Tools

- [Daedalus Thread Studio](/daedalus-thread/studio/) -- unified 3-step Wing Design, Pre-Flight Balance, and 120 Hz 6-DOF 3D Flight Simulator with RadioMaster Pocket ELRS USB-C HID support

## Generated packages

A full run writes STEP, `mount_interface.json`, `verification_report.json`, and `flight_performance.json` under `output/phase1_wings/<profile-id>/`. Printable STLs -- including `wing_section_*.stl`, `wing_joiner_*.stl`, `wing_aileron_01.stl`, `servo_tray.stl`, `aileron_horn.stl`, `motor_mount_top.stl`, `motor_mount_bottom.stl`, and `mount_bracket.stl` -- plus `print_guide.json` are written twice, under `right/` and `left/` in that profile directory.
