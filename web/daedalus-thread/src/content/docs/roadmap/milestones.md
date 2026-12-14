---
title: Milestones
description: Phase 1 milestone status for the aerodynamic digital thread.
---

Phase 1 (DT-1 Icarus) closes the open-source path from SysML requirements to a printable T1-S wing. Proprietary toolchain trials and the formal digital-case-study reports are follow-on work.

| Milestone | Status |
| :--- | :--- |
| Wing geometry regenerates from mission inputs in one pipeline run | In the repository. `python -m middleware.run_pipeline --offline --export-stl` |
| Three wing designs on one airframe | Baseline 800 mm, compact 730 mm, endurance 1000 mm. Same motors, ESCs, servos, and Ovonic 4S 1550 mAh pack |
| Physical fabrication and flight validation | Test prints and the flight log are the record. Fill `guides/flight-test-log` as each wing is flown |
| Pipeline documented and middleware published | README, this site, and the Apache-2.0 repository |
