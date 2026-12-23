"""End-to-End Digital Thread Pipeline Runner for Phase 1.

Orchestrates the entire flow from five mission parameter requirements:
1. Cruise airspeed target (m/s)
2. Stall speed limit (m/s)
3. Payload mass (kg)
4. Wingspan upper bound (mm)
5. Target flight duration (minutes)

Ingests requirements, executes aeromechanical and powertrain mass convergence,
drives headless FreeCAD to generate CAD geometry and export 3D-printable STLs,
evaluates verification cases, and posts verdicts to SysML v2.
"""

import argparse
import json
import os
import sys
from typing import Optional

from middleware.sysml_client import SysMLClient
from middleware.sizing.aero import size_wing
from middleware.sizing.platform import (
    OVONIC_4S_1550_MASS_KG,
    OVONIC_4S_1550_SPECIFIC_ENERGY_WH_KG,
    T1S_BASELINE_SPAN_MM,
    T1S_FUSELAGE_AVIONICS_KG,
    T1S_OUTBOARD_SWEEP_DEG,
    T1S_SWEEP_KINK_Y_MM,
    T1S_WING_HARDWARE_G,
)
from middleware.bridge_cad import run_headless_cad
from middleware.verify import VerificationEngine


def run_pipeline(
    offline: bool = False,
    mock_cad: bool = False,
    export_step: bool = False,
    export_stl: bool = False,
    export_sections: Optional[bool] = None,
    export_mount: Optional[bool] = None,
    output_dir: str = "output/phase1_run",
    server_url: str = "http://localhost:9000",
    cruise_speed: Optional[float] = None,
    stall_speed: Optional[float] = None,
    payload_mass: Optional[float] = None,
    max_span: Optional[float] = None,
    target_span: Optional[float] = None,
    duration: Optional[float] = None,
    aspect_ratio: Optional[float] = None,
    total_mass: Optional[float] = None,
    sweep_kink_y_mm: Optional[float] = None,
    outboard_sweep_deg: Optional[float] = None,
    auto_sweep: bool = True,
) -> int:
    """Executes the Phase 1 Digital Thread orchestration."""
    os.makedirs(output_dir, exist_ok=True)
    print("=" * 78)
    print("Starting Daedalus Thread Phase 1 Pipeline Execution")
    print("=" * 78)

    # 1. SysML v2 Client Initialization & Requirement Retrieval
    print("\n[Step 1/5] Ingesting SysML v2 Requirements...")
    client = SysMLClient(base_url=server_url, offline=offline)
    if client.is_server_available():
        print(f"Connected to SysML v2 REST API at {server_url}")
    else:
        print("Using local SysML v2 model repository.")

    reqs = client.load_requirements()

    # Apply mission parameter overrides if provided by engineer
    if cruise_speed is not None:
        reqs["minCruiseSpeed"] = cruise_speed
    if stall_speed is not None:
        reqs["maxStallSpeed"] = stall_speed
    if payload_mass is not None:
        reqs["minPayloadMass"] = payload_mass
    if max_span is not None:
        reqs["maxWingspan"] = max_span
    if duration is not None:
        reqs["minFlightDuration"] = duration
    if target_span is not None:
        reqs["baselineSpan"] = target_span
    if aspect_ratio is not None:
        reqs["targetAspectRatio"] = aspect_ratio

    print(f"Active Mission Requirements:")
    print(f"  Cruise Airspeed Target: >= {reqs.get('minCruiseSpeed')} m/s")
    print(f"  Stall Speed Limit:     <= {reqs.get('maxStallSpeed')} m/s")
    print(f"  Payload Mass:          >= {reqs.get('minPayloadMass')} kg")
    print(f"  Wingspan Upper Bound:  <= {reqs.get('maxWingspan')} mm")
    print(f"  Flight Duration Target: >= {reqs.get('minFlightDuration')} min")

    # 2. Physics Aerodynamic & Powertrain Mass Convergence Sizing
    print("\n[Step 2/5] Executing Physics Mass Convergence & Aero Sizing...")
    aero_sizing = size_wing(
        total_mass_kg=total_mass,
        stall_speed_max_mps=float(reqs.get("maxStallSpeed", 11.0)),
        cruise_speed_min_mps=float(reqs.get("minCruiseSpeed", 18.0)),
        payload_mass_kg=float(reqs.get("minPayloadMass", 1.2)),
        span_limit_mm=float(reqs.get("maxWingspan", 1800.0)),
        flight_duration_min=float(reqs.get("minFlightDuration", 20.0)),
        airfoil_max_cl=float(reqs.get("airfoilMaxCL", 1.2)),
        airfoil_designation=str(reqs.get("airfoilDesignation", "NACA 2412")),
        target_aspect_ratio=float(reqs.get("targetAspectRatio", 5.0)),
        target_span_mm=float(reqs.get("baselineSpan", T1S_BASELINE_SPAN_MM)),
        fixed_battery_mass_kg=OVONIC_4S_1550_MASS_KG,
        specific_energy_wh_kg=OVONIC_4S_1550_SPECIFIC_ENERGY_WH_KG,
        cots_base_mass_kg=T1S_FUSELAGE_AVIONICS_KG,
        hardware_mass_g=T1S_WING_HARDWARE_G,
        sweep_kink_y_mm=T1S_SWEEP_KINK_Y_MM if sweep_kink_y_mm is None else sweep_kink_y_mm,
        outboard_sweep_deg=outboard_sweep_deg,
        auto_sweep=auto_sweep,
    )

    print(f"Sized Vehicle Mass Budget:")
    print(f"  Converged AUW:    {aero_sizing.total_mass_kg} kg")
    print(f"  Payload Mass:     {aero_sizing.payload_mass_kg} kg")
    print(f"  Battery:          Ovonic 4S 1550mAh ({aero_sizing.battery_mass_kg} kg, fixed)")
    print(f"  Est. Wing Mass:   {aero_sizing.estimated_wing_mass_kg} kg")
    print(f"  COTS Base Mass:   {aero_sizing.cots_base_mass_kg} kg")
    print(f"Sized Planform Geometry:")
    print(f"  Wingspan:         {aero_sizing.span_mm} mm (AR: {aero_sizing.aspect_ratio})")
    print(f"  Root Chord:       {aero_sizing.root_chord_mm} mm | Tip Chord: {aero_sizing.tip_chord_mm} mm")
    print(f"  Wing Area:        {aero_sizing.wing_area_m2} m^2")
    print(f"  Cruise Power:     {aero_sizing.cruise_power_watts} W")
    print(f"  Calculated Stall: {aero_sizing.calculated_stall_speed_mps} m/s")
    if aero_sizing.sweep_kink_y_mm is not None and aero_sizing.outboard_sweep_deg is not None:
        sweep_mode = "auto-solved" if aero_sizing.auto_sweep_applied else "manual"
        print(
            f"  Cranked Sweep:    +{aero_sizing.outboard_sweep_deg} deg outboard of "
            f"{aero_sizing.sweep_kink_y_mm} mm ({sweep_mode}, "
            f"CG {aero_sizing.predicted_cg_pct_mac}% MAC, "
            f"SM {aero_sizing.predicted_static_margin_pct:+.1f}%)"
        )

    # 3. Parametric CAD Generation & Mass Extraction
    print("\n[Step 3/5] Driving Parametric CAD via Headless FreeCAD...")
    cad_params = {
        "span_mm": aero_sizing.span_mm,
        "root_chord_mm": aero_sizing.root_chord_mm,
        "tip_chord_mm": aero_sizing.tip_chord_mm,
        "sweep_deg": aero_sizing.sweep_deg,
        "dihedral_deg": aero_sizing.dihedral_deg,
        "airfoil_path": "airfoils/NACA_2412.dat"
    }
    if aero_sizing.sweep_kink_y_mm is not None:
        cad_params["sweep_kink_y_mm"] = aero_sizing.sweep_kink_y_mm
    if aero_sizing.outboard_sweep_deg is not None:
        cad_params["outboard_sweep_deg"] = aero_sizing.outboard_sweep_deg

    if export_sections is None:
        export_sections = export_stl
    if export_mount is None:
        export_mount = export_stl

    cad_results = run_headless_cad(
        params=cad_params,
        output_dir=output_dir,
        export_step=export_step,
        export_stl=export_stl,
        export_sections=export_sections,
        export_mount=export_mount,
        mock=mock_cad
    )

    print(f"CAD Solid Generated:")
    print(f"  Total Wing Mass:   {cad_results.get('total_wing_mass_kg')} kg")
    print(f"  Half-Wing Volume:  {cad_results.get('half_volume_mm3')} mm^3")
    print(f"  Center of Gravity: {cad_results.get('center_of_gravity')} mm")
    if "build_envelope_mm" in cad_results:
        env = cad_results["build_envelope_mm"]
        print(f"  Build Envelope:    X: {env.get('chord_x')} mm, Y: {env.get('span_y')} mm, Z: {env.get('thickness_z')} mm")

    if cad_results.get("exported_files"):
        print(f"Exported CAD Files:")
        for ef in cad_results["exported_files"]:
            print(f"  - {ef}")

    # 4. Requirements Verification
    print("\n[Step 4/5] Evaluating Verification Cases Against Requirements...")
    engine = VerificationEngine(requirements=reqs)
    report = engine.evaluate(aero_results=aero_sizing.to_dict(), cad_results=cad_results)

    # 5. Publishing Verdicts Back to SysML v2
    print("\n[Step 5/5] Recording Verification Verdicts to SysML v2...")
    client.post_verification_result(report)

    # Print Formatted Verification Table
    print("\n" + engine.format_text_report(report))

    # Save Report Files
    report_path = os.path.join(output_dir, "verification_report.json")
    with open(report_path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    print(f"\nVerification report written to: {report_path}")

    # Calibrated real-world flight performance & battery-strap recommendation
    try:
        from middleware.flight_performance import analyze_wing

        perf = analyze_wing(output_dir)
        perf_path = os.path.join(output_dir, "flight_performance.json")
        with open(perf_path, "w", encoding="utf-8") as f:
            json.dump(perf, f, indent=2)
        m25 = perf["strap_recommendations"]["maiden_25_mac"]
        m_pt = m25["metrics"]
        if m25["required_nose_ballast_g"] > 0:
            strap_note = f"Nose stop (0 mm) + {m25['required_nose_ballast_g']:.0f} g nose ballast for 25% MAC"
        else:
            strap_note = f"Strap front edge +{m25['battery_slide_mm']:.1f} mm aft of nose stop"
        print(
            f"Calibrated T1-S Performance ({m_pt['auw_g']:.0f} g AUW): "
            f"{strap_note} | SM {m_pt['static_margin_pct']:+.1f}% | "
            f"Stall {m_pt['trimmed_stall_speed_mps']:.2f} m/s | "
            f"Best L/D {m_pt['trimmed_ld']:.2f} ({m_pt['endurance_min']:.1f} min)"
        )
    except Exception as err:
        print(f"Notice: Skipped calibrated performance summary ({err})")

    return 0 if report.get("overall_pass") else 1


def main():
    parser = argparse.ArgumentParser(description="Daedalus Thread Phase 1 Pipeline Runner")
    parser.add_argument("--offline", action="store_true", help="Run offline without remote SysML v2 server")
    parser.add_argument("--mock-cad", action="store_true", help="Use analytical mock instead of launching FreeCAD")
    parser.add_argument("--export-step", action="store_true", help="Export STEP CAD solid")
    parser.add_argument("--export-stl", action="store_true", help="Export STL meshes, sections, and the T1-S mount")
    parser.add_argument("--export-sections", action="store_true", help="Export printable wing sections")
    parser.add_argument("--export-mount", action="store_true", help="Export the T1-S root mount")
    parser.add_argument("--output-dir", type=str, default="output/phase1_run", help="Output directory")
    parser.add_argument("--server-url", type=str, default="http://localhost:9000", help="SysML v2 server URL")
    parser.add_argument("--config", type=str, default=None, help="Phase 1 wing profile JSON file")
    parser.add_argument("--profile", type=str, default=None, help="Single profile id from the config file")
    parser.add_argument("--all-profiles", action="store_true", help="Generate every profile in the config file")

    # The 5 primary mission parameter inputs
    parser.add_argument("--cruise-speed", type=float, help="Cruise airspeed target in m/s")
    parser.add_argument("--stall-speed", type=float, help="Stall speed limit in m/s")
    parser.add_argument("--payload-mass", type=float, help="Payload mass in kg")
    parser.add_argument("--max-span", type=float, help="Wingspan upper bound in mm")
    parser.add_argument("--target-span", type=float, help="Target wingspan in mm")
    parser.add_argument("--duration", type=float, help="Target flight duration in minutes")
    parser.add_argument("--total-mass", type=float, help="Optional manual AUW override in kg")
    parser.add_argument("--sweep-kink-y", type=float, help="Cranked sweep kink station Y in mm")
    parser.add_argument("--outboard-sweep-deg", type=float, help="Outboard sweep angle beyond kink in deg")
    parser.add_argument("--no-auto-sweep", action="store_true", help="Disable automatic stability sweep solver")

    args = parser.parse_args()
    if args.all_profiles or args.profile:
        from middleware.profiles import run_configured_profiles
        import time

        started = time.perf_counter()
        exit_code = run_configured_profiles(
            config_path=args.config,
            profile_id=args.profile,
            offline=args.offline,
            mock_cad=args.mock_cad,
            export_step=args.export_step,
            export_stl=args.export_stl,
            export_sections=True if args.export_sections else None,
            export_mount=True if args.export_mount else None,
            server_url=args.server_url,
        )
        elapsed_min = (time.perf_counter() - started) / 60.0
        print(f"\nProfile generation finished in {elapsed_min:.2f} minutes.")
        sys.exit(exit_code)

    sys.exit(run_pipeline(
        offline=args.offline,
        mock_cad=args.mock_cad,
        export_step=args.export_step,
        export_stl=args.export_stl,
        output_dir=args.output_dir,
        server_url=args.server_url,
        cruise_speed=args.cruise_speed,
        stall_speed=args.stall_speed,
        payload_mass=args.payload_mass,
        max_span=args.max_span,
        duration=args.duration,
        target_span=args.target_span,
        total_mass=args.total_mass,
        export_sections=True if args.export_sections else None,
        export_mount=True if args.export_mount else None,
        sweep_kink_y_mm=args.sweep_kink_y,
        outboard_sweep_deg=args.outboard_sweep_deg,
        auto_sweep=not args.no_auto_sweep,
    ))


if __name__ == "__main__":
    main()
