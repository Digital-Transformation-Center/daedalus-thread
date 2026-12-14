Verification cases for the Phase 1 wing.

`system_verification.sysml` names the stall, span, wing-mass, endurance, and payload checks. `middleware/verify.py` evaluates those checks against the sizing result and the CAD mass properties, then the pipeline writes `verification_report.json`.
