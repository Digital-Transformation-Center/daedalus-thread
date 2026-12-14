package Icarus {
    private import ScalarValues::*;

    // Core digital thread package imports
    public import MissionRequirements::*;
    public import AirframeArchitecture::*;
    public import AeroAnalysis::*;
    public import SystemVerification::*;

    part def ModularUAV {
        attribute totalMass : Real; // kg
        attribute payloadCapacity : Real; // kg

        // Subsystem allocations
        part wingAssembly : WingAssembly;
    }

    // Baseline UAV instance for Phase 1 (Icarus on a HeeWing T1-S Ranger).
    // Battery is the Ovonic 4S 1550 mAh pack (0.184 kg) and does not change with the wing.
    part icarusUAV : ModularUAV {
        attribute :>> totalMass = 0.66; // kg nominal all-up weight with the baseline wing
        attribute :>> payloadCapacity = 0.08; // kg FPV camera and video transmitter

        part :>> wingAssembly = icarusWing;
    }
}
