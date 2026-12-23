"""HeeWing T1-S Ranger hardware that stays fixed across Phase 1 wings.

Phase 1 replaces only the wing. Motors, ESCs, servos, receiver, fuselage, and
the flight battery are the same on every mission profile.
"""

# Manufacturer net weight for the Ovonic 14.8 V 1550 mAh 100C 4S pack.
OVONIC_4S_1550_MASS_KG = 0.184
OVONIC_4S_1550_CAPACITY_MAH = 1550.0
OVONIC_4S_1550_VOLTAGE_V = 14.8
OVONIC_4S_1550_ENERGY_WH = 22.94  # 14.8 V * 1.55 Ah
OVONIC_4S_1550_SPECIFIC_ENERGY_WH_KG = OVONIC_4S_1550_ENERGY_WH / OVONIC_4S_1550_MASS_KG
OVONIC_4S_1550_NAME = "Ovonic 4S 1550mAh 100C"

# Fuselage, twin motors, ESCs, wing servos, receiver, and wiring.
# The FPV camera and video transmitter are the useful payload, tracked separately.
T1S_FUSELAGE_AVIONICS_KG = 0.220
T1S_PAYLOAD_KG = 0.080

# Two FX-5g servos plus a 4 mm carbon spar, carried in the wing mass estimate.
T1S_WING_HARDWARE_G = 30.0

T1S_BASELINE_SPAN_MM = 800.0
T1S_SPAN_LIMIT_MM = 1100.0
T1S_ASPECT_RATIO = 5.0
T1S_TAPER_RATIO = 0.65
T1S_SWEEP_KINK_Y_MM = 115.0
T1S_OUTBOARD_SWEEP_DEG = 15.0
T1S_AIRFOIL = "NACA 2412"
T1S_AIRFOIL_MAX_CL = 1.2

# Baseline mission envelope for the 800 mm Icarus wing on this airframe.
T1S_CRUISE_MPS = 16.0
T1S_STALL_LIMIT_MPS = 8.5
T1S_DURATION_MIN = 20.0
T1S_MAX_WING_MASS_KG = 0.28
