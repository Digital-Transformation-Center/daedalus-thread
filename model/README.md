# SysML v2 model

Phase 1 model for the Icarus wing on a HeeWing T1-S Ranger. `root.sysml` imports the four packages below.

| File | Contents |
| :--- | :--- |
| `requirements/mission_reqs.sysml` | Stall, cruise, payload, span limit, wing mass, and endurance |
| `architecture/airframe.sysml` | Wing assembly, NACA 2412 section, and the 800 mm baseline span |
| `analysis/aero_sizing.sysml` | Lift, stall, area, power, and endurance calculations |
| `verification/system_verification.sysml` | Pass/fail checks that the middleware evaluates |

The Python pipeline reads the numeric redefinitions in these files when the SysML v2 API is offline. The Ovonic 4S 1550 mAh pack is fixed in `middleware/sizing/platform.py` and noted on `root.sysml`. It is not resized per wing.
