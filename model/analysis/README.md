Aerodynamic calculations used as the reference form of the sizing relations.

`aero_sizing.sysml` states cruise lift coefficient, stall speed, required wing area, mean chord, cruise power, battery energy, and endurance. The executable copy of those relations is `middleware/sizing/aero.py` and `middleware/sizing/powertrain.py`. Phase 1 pins battery mass to the Ovonic 4S 1550 mAh pack, so endurance is an output of that pack rather than a reason to pick a different battery.
