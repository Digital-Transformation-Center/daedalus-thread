---
title: Milestones
description: Phase 1 milestone status for the aerodynamic digital thread.
---

Phase 1 (DT-1 Icarus) is complete on the open-source stack, closing the path from SysML v2 requirements to a fully 3D-printable HeeWing T1-S wing. Proprietary toolchain trials and the formal digital-case-study reports are follow-on work.

| Milestone | Status |
| :--- | :--- |
| Wing geometry regenerates from mission inputs in one pipeline run | **Complete.** `python -m middleware.run_pipeline --offline --export-stl` generates the wing, printable sections, joiners, glue-in control horn, motor mount, and derived T1-S root clip |
| Three wing designs on one airframe | **Complete (5/5 PASS each).** Baseline 800 mm, compact 730 mm, endurance 1000 mm. Same motors, ESCs, servos, and Ovonic 4S 1550 mAh pack |
| Physical fabrication and flight validation | **In progress.** Fit-test coupons and printable sections are exported; fill `guides/flight-test-log` as each wing is printed and flown |
| Pipeline documented and middleware published | **Complete.** README, this documentation site, and the Apache-2.0 repository |
