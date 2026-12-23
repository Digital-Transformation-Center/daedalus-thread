"""Parametric wing generator orchestrator for Daedalus Thread.

Supports both interactive execution inside FreeCAD GUI (via spreadsheet)
and headless CLI invocation driven by physics sizing middleware.
"""

import argparse
import importlib
import json
import math
import os
import sys

import FreeCAD as App
import Part

try:
    SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
except NameError:
    SCRIPT_DIR = os.path.abspath("cad")

if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import components.airfoil as c_airfoil
import components.wing_body as c_wing_body
import components.aileron as c_aileron
import components.servo_model as c_servo_model
import components.servo_pocket as c_servo_pocket
import components.motor_mount as c_motor_mount
import components.wire_channels as c_wire_channels
import components.root_interface as c_root_interface
import components.root_mount as c_root_mount
import components.control_horn as c_control_horn
import components.wing_structure as c_wing_structure

# Ensure modules are reloaded when macro is executed in an open FreeCAD session
importlib.reload(c_airfoil)
importlib.reload(c_wing_body)
importlib.reload(c_aileron)
importlib.reload(c_servo_model)
importlib.reload(c_servo_pocket)
importlib.reload(c_motor_mount)
importlib.reload(c_wire_channels)
importlib.reload(c_root_interface)
importlib.reload(c_root_mount)
importlib.reload(c_control_horn)
importlib.reload(c_wing_structure)

load_airfoil_points = c_airfoil.load_airfoil_points
WingGeometry = c_wing_body.WingGeometry
AileronGenerator = c_aileron.AileronGenerator
AILERON_MAX_LENGTH_MM = c_aileron.AILERON_MAX_LENGTH_MM
DEFAULT_HINGE_PIN_DIA_MM = c_aileron.DEFAULT_HINGE_PIN_DIA_MM
resolve_aileron_span = c_aileron.resolve_aileron_span
ServoPocket = c_servo_pocket.ServoPocket
MotorMount = c_motor_mount.MotorMount
clamp_sweep_for_spar = c_motor_mount.clamp_sweep_for_spar
WireChannelGenerator = c_wire_channels.WireChannelGenerator
clamp_servo_y_to_wire_reach = c_wire_channels.clamp_servo_y_to_wire_reach
RootInterface = c_root_interface.RootInterface
RootMount = c_root_mount.RootMount
AileronControlHorn = c_control_horn.AileronControlHorn
DEFAULT_BLUNT_TE_MM = c_wing_structure.DEFAULT_BLUNT_TE_MM


def resolve_path(path_str):
    """Converts relative paths to absolute paths anchored to CAD folder."""
    clean_path = str(path_str).strip("'\"").strip()
    if os.path.isabs(clean_path):
        return clean_path
    return os.path.normpath(os.path.join(SCRIPT_DIR, clean_path))


def get_param(sheet, alias, default_val):
    """Safely retrieves a parameter from spreadsheet alias or returns default."""
    try:
        val = sheet.get(alias)
        if val is not None and str(val).strip() != "":
            if isinstance(default_val, float):
                return float(val)
            if isinstance(default_val, int):
                return int(val)
            return str(val).strip()
    except Exception:
        pass
    return default_val


def _migrate_aileron_length_param(sheet):
    """Converts legacy AileronEndRatio on B8 into AileronLengthMM when needed."""
    try:
        length_val = sheet.get("AileronLengthMM")
    except Exception:
        length_val = None
    if length_val is not None and str(length_val).strip() != "":
        return

    try:
        end_ratio = sheet.get("AileronEndRatio")
    except Exception:
        end_ratio = None
    length_mm = AILERON_MAX_LENGTH_MM
    if end_ratio is not None and str(end_ratio).strip() != "":
        start_ratio = float(get_param(sheet, "AileronStartRatio", 0.20))
        try:
            span = float(sheet.get("Span"))
        except Exception:
            span = 1400.0
        half_span = 0.5 * span
        length_mm = max(0.0, (float(end_ratio) - start_ratio) * half_span)
        length_mm = min(length_mm, AILERON_MAX_LENGTH_MM)
    try:
        sheet.set("A8", "AileronLengthMM")
        sheet.set("B8", str(round(length_mm, 3)))
        sheet.setAlias("B8", "AileronLengthMM")
    except Exception:
        pass


def update_spreadsheet_definitions(sheet):
    """Populates MBSE_Params spreadsheet with parameter rows if missing."""
    _migrate_aileron_length_param(sheet)
    param_definitions = [
        ("A7", "AileronStartRatio", "B7", "AileronStartRatio", "0.20"),
        ("A8", "AileronLengthMM", "B8", "AileronLengthMM", str(AILERON_MAX_LENGTH_MM)),
        ("A9", "AileronChordRatio", "B9", "AileronChordRatio", "0.25"),
        ("A10", "HingeGap", "B10", "HingeGap", "0.6"),
        ("A11", "HingeBevelAngle", "B11", "HingeBevelAngle", "35.0"),
        ("A12", "HingePinDiameter", "B12", "HingePinDiameter", str(DEFAULT_HINGE_PIN_DIA_MM)),
        ("A13", "HingeTabCount", "B13", "HingeTabCount", "3"),
        ("A14", "ServoType", "B14", "ServoType", "HeeWing_FX5G"),
        ("A15", "ServoSpanOffsetRatio", "B15", "ServoSpanOffsetRatio", "0.05"),
        ("A16", "MotorSpanY", "B16", "MotorSpanY", "87.5"),
        ("A17", "MotorProtrusion", "B17", "MotorProtrusion", "12.0"),
        ("A18", "ServoTolerance", "B18", "ServoTolerance", "0.12"),
        ("A19", "SparXFromLE", "B19", "SparXFromLE", "45.0"),
        ("A20", "SparZAboveChord", "B20", "SparZAboveChord", "0.0"),
        ("A21", "SparInsertionDepth", "B21", "SparInsertionDepth", "150.0"),
        ("A22", "BufferThickness", "B22", "BufferThickness", "8.0"),
        # Positive values slide the wing forward (toward the LE) and down on the clip.
        ("A23", "WingRootForwardMM", "B23", "WingRootForwardMM", "0.0"),
        ("A24", "WingRootDownMM", "B24", "WingRootDownMM", "0.0"),
        # Connector plug body. Width is chordwise (X), height is spanwise (Y).
        # The vertical feed adds 0.2 mm per side; the spanwise slot stays ribbon-sized.
        ("A25", "ServoConnectorWidthMM", "B25", "ServoConnectorWidthMM", "6.0"),
        ("A26", "ServoConnectorHeightMM", "B26", "ServoConnectorHeightMM", "4.0"),
    ]
    for lbl_cell, lbl_val, val_cell, alias, val_str in param_definitions:
        try:
            try:
                existing_val = sheet.get(alias)
            except Exception:
                existing_val = None

            if existing_val is None:
                sheet.set(lbl_cell, lbl_val)
                sheet.set(val_cell, val_str)
                sheet.setAlias(val_cell, alias)
        except Exception:
            pass


def _normalize_param_keys(params):
    """Accepts both short names and the middleware's *_mm names."""
    aliases = (
        ("span", "span_mm"),
        ("root_chord", "root_chord_mm"),
        ("tip_chord", "tip_chord_mm"),
    )
    for short_name, long_name in aliases:
        if short_name not in params and long_name in params:
            params[short_name] = params[long_name]
    return params


def generate_wing(
    params=None,
    output_dir=None,
    export_step=False,
    export_stl=False,
    export_sections=False,
    export_mount=False,
):
    """Builds parametric wing with printed pin-hinge aileron and servo pocket.

    Args:
        params: Optional dictionary of parameters overriding spreadsheet.
        output_dir: Optional path to export generated CAD solids.
        export_step: Flag to export STEP geometry.
        export_stl: Flag to export STL meshes.
        export_sections: Flag to export printable spanwise sections and joiners.
        export_mount: Flag to export the derived T1-S root clip mount.

    Returns:
        dict: Mass properties and generation status.
    """
    doc = App.ActiveDocument
    headless = False

    if not doc:
        doc = App.newDocument("Daedalus_Wing")
        headless = True

    params = _normalize_param_keys(params or {})

    # Read from spreadsheet if no explicit params provided
    if not params:
        sheets = doc.getObjectsByLabel("MBSE_Params")
        sheet = sheets[0] if sheets else None
        if sheet:
            update_spreadsheet_definitions(sheet)
            doc.recompute()
            params = {
                "span": float(sheet.get("Span")),
                "root_chord": float(sheet.get("RootChord")),
                "tip_chord": float(sheet.get("TipChord")),
                "sweep_deg": float(sheet.get("SweepAngle")),
                "dihedral_deg": float(sheet.get("DihedralAngle")),
                "airfoil_path": sheet.get("AirfoilPath"),
                "aileron_start": get_param(sheet, "AileronStartRatio", 0.20),
                "aileron_length_mm": get_param(
                    sheet, "AileronLengthMM", AILERON_MAX_LENGTH_MM
                ),
                "aileron_chord": get_param(sheet, "AileronChordRatio", 0.25),
                "hinge_gap": get_param(sheet, "HingeGap", 0.6),
                "bevel_angle": get_param(sheet, "HingeBevelAngle", 35.0),
                "pin_dia": get_param(sheet, "HingePinDiameter", DEFAULT_HINGE_PIN_DIA_MM),
                "tab_count": get_param(sheet, "HingeTabCount", 3),
                "servo_type": str(get_param(sheet, "ServoType", "HeeWing_FX5G")).strip("'\""),
                "servo_span_offset_ratio": get_param(sheet, "ServoSpanOffsetRatio", 0.05),
                "servo_tolerance": get_param(sheet, "ServoTolerance", 0.12),
                "motor_span_y": get_param(sheet, "MotorSpanY", 87.5),
                "motor_protrusion": get_param(sheet, "MotorProtrusion", 12.0),
                "spar_x_from_le": get_param(sheet, "SparXFromLE", 45.0),
                "spar_z_above_chord": get_param(sheet, "SparZAboveChord", 0.0),
                "spar_insertion_depth": get_param(sheet, "SparInsertionDepth", 150.0),
                "buffer_thickness": get_param(sheet, "BufferThickness", 8.0),
                "wing_root_forward_mm": get_param(sheet, "WingRootForwardMM", 0.0),
                "wing_root_down_mm": get_param(sheet, "WingRootDownMM", 0.0),
                "connector_width_mm": get_param(sheet, "ServoConnectorWidthMM", 6.0),
                "connector_height_mm": get_param(sheet, "ServoConnectorHeightMM", 4.0),
            }
        else:
            # Fallback default parameters
            params = {
                "span": 1400.0,
                "root_chord": 212.0,
                "tip_chord": 138.0,
                "sweep_deg": 3.5,
                "dihedral_deg": 2.0,
                "airfoil_path": "airfoils/NACA_2412.dat",
                "aileron_start": 0.20,
                "aileron_length_mm": AILERON_MAX_LENGTH_MM,
                "aileron_chord": 0.25,
                "hinge_gap": 0.6,
                "bevel_angle": 35.0,
                "pin_dia": DEFAULT_HINGE_PIN_DIA_MM,
                "tab_count": 3,
                "servo_type": "HeeWing_FX5G",
                "servo_span_offset_ratio": 0.05,
                "servo_tolerance": 0.12,
                "motor_span_y": 87.5,
                "motor_protrusion": 12.0,
                "spar_x_from_le": 45.0,
                "spar_z_above_chord": 0.0,
                "spar_insertion_depth": 150.0,
                "buffer_thickness": 8.0,
                "wing_root_forward_mm": 0.0,
                "wing_root_down_mm": 0.0,
                "connector_width_mm": 6.0,
                "connector_height_mm": 4.0,
            }

    span = float(params.get("span", 1400.0))
    root_chord = float(params.get("root_chord", 212.0))
    tip_chord = float(params.get("tip_chord", 138.0))
    sweep_deg = float(params.get("sweep_deg", 3.5))
    dihedral_deg = float(params.get("dihedral_deg", 2.0))
    raw_airfoil_path = params.get("airfoil_path", "airfoils/NACA_2412.dat")

    airfoil_path = resolve_path(raw_airfoil_path)
    if not os.path.isfile(airfoil_path):
        # Fallback to default airfoil in cad folder
        airfoil_path = os.path.join(SCRIPT_DIR, "airfoils", "NACA_2412.dat")

    raw_points = load_airfoil_points(airfoil_path)

    explicit_aileron_start = "aileron_start" in params
    aileron_start = float(params.get("aileron_start", 0.20))
    # Prefer length_mm; fall back to legacy end-ratio for older callers.
    if "aileron_length_mm" in params:
        aileron_length_mm = float(params["aileron_length_mm"])
    elif "aileron_end" in params:
        aileron_length_mm = (
            float(params["aileron_end"]) - aileron_start
        ) * (0.5 * span)
    else:
        aileron_length_mm = AILERON_MAX_LENGTH_MM
    aileron_chord = float(params.get("aileron_chord", 0.25))
    hinge_gap = float(params.get("hinge_gap", 0.6))
    bevel_angle = float(params.get("bevel_angle", 35.0))
    pin_dia = float(params.get("pin_dia", DEFAULT_HINGE_PIN_DIA_MM))
    tab_count = int(params.get("tab_count", 3))

    servo_type = str(params.get("servo_type", "HeeWing_FX5G")).strip("'\"")
    servo_span_offset_ratio = float(params.get("servo_span_offset_ratio", 0.05))
    servo_tolerance = float(params.get("servo_tolerance", 0.12))
    motor_span_y = float(params.get("motor_span_y", 87.5))
    motor_protrusion = float(params.get("motor_protrusion", 12.0))
    spar_x_from_le = float(params.get("spar_x_from_le", 45.0))
    spar_z_above_chord = float(params.get("spar_z_above_chord", 0.0))
    spar_insertion_depth = float(params.get("spar_insertion_depth", 150.0))
    buffer_thickness = float(params.get("buffer_thickness", 8.0))
    wing_root_forward_mm = float(params.get("wing_root_forward_mm", 0.0))
    wing_root_down_mm = float(params.get("wing_root_down_mm", 0.0))
    connector_width_mm = float(params.get("connector_width_mm", 6.0))
    connector_height_mm = float(params.get("connector_height_mm", 4.0))

    root_iface = RootInterface(
        spar_x_from_le=spar_x_from_le,
        spar_z_above_chord=spar_z_above_chord,
        spar_insertion_depth=spar_insertion_depth,
        buffer_thickness=buffer_thickness,
        wing_root_forward_mm=wing_root_forward_mm,
        wing_root_down_mm=wing_root_down_mm,
    )
    from build_mount import measure_source_fastener_offsets

    root_iface.insert_offsets = measure_source_fastener_offsets()
    wire_exit_targets = root_iface.wire_exit_targets_wing()
    cavity_root_exit_x = float(wire_exit_targets["root_exit_x"])
    y_root_out = float(wire_exit_targets["y_root_out"])

    motor_mount_gen = MotorMount(span_y=motor_span_y, protrusion=motor_protrusion)
    seat_x, _ = root_iface.seat_origin_wing_xz()
    eff_sweep_deg, max_sweep_deg, sweep_clamped = clamp_sweep_for_spar(
        sweep_deg,
        seat_x=seat_x,
        spar_diameter=root_iface.spar_diameter,
        motor_span_y=motor_span_y,
        saddle_length=motor_mount_gen.saddle_length,
    )
    if sweep_clamped:
        warn_msg = (
            f"Warning: Clamping sweep from {sweep_deg:.2f} deg to {eff_sweep_deg:.2f} deg "
            f"(max {max_sweep_deg:.2f} deg) so motor saddle stays ahead of the 150 mm spar."
        )
        sys.stderr.write(warn_msg + "\n")
        App.Console.PrintWarning(warn_msg + "\n")

    sweep_kink_y_raw = params.get("sweep_kink_y_mm")
    outboard_sweep_raw = params.get("outboard_sweep_deg")
    sweep_kink_y_mm = (
        None if sweep_kink_y_raw is None else float(sweep_kink_y_raw)
    )
    outboard_sweep_deg = (
        None if outboard_sweep_raw is None else float(outboard_sweep_raw)
    )
    use_cranked_sweep = (
        sweep_kink_y_mm is not None
        and outboard_sweep_deg is not None
        and 0.0 < sweep_kink_y_mm < (0.5 * span)
    )
    if use_cranked_sweep:
        min_kink_y = motor_span_y + motor_mount_gen.saddle_half_width + 2.0
        if sweep_kink_y_mm < min_kink_y:
            raise ValueError(
                f"sweep_kink_y_mm ({sweep_kink_y_mm:.1f} mm) must be at least "
                f"{min_kink_y:.1f} mm to stay outboard of the motor saddle."
            )

    aero_structure = bool(params.get("aero_structure", True))
    min_te_thickness_mm = float(
        params.get("min_te_thickness_mm", DEFAULT_BLUNT_TE_MM if aero_structure else 0.0)
    )

    wing_geom = WingGeometry(
        span,
        root_chord,
        tip_chord,
        eff_sweep_deg,
        dihedral_deg,
        raw_points,
        sweep_kink_y_mm=sweep_kink_y_mm if use_cranked_sweep else None,
        outboard_sweep_deg=outboard_sweep_deg if use_cranked_sweep else None,
        min_te_thickness_mm=min_te_thickness_mm,
    )
    raw_wing_solid = wing_geom.build_solid(num_stations=2)

    if use_cranked_sweep and not explicit_aileron_start:
        aileron_start = max(
            aileron_start, (sweep_kink_y_mm + 5.0) / wing_geom.half_span
        )

    aileron_span = resolve_aileron_span(
        start_ratio=aileron_start,
        length_mm=aileron_length_mm,
        half_span_mm=wing_geom.half_span,
    )
    aileron_start = aileron_span["start_ratio"]
    aileron_end = aileron_span["end_ratio"]

    from components.wing_sections import WingSectionPlanner

    pre_servo_y = (
        aileron_start + servo_span_offset_ratio * (aileron_end - aileron_start)
    ) * wing_geom.half_span
    pre_planner = WingSectionPlanner(
        max_segment_mm=float(params.get("max_segment_mm", 200.0)),
        saddle_half_width=motor_mount_gen.saddle_half_width,
        power_pod_split=bool(params.get("power_pod_split", True)),
    )
    pre_plan = pre_planner.plan(
        half_span_mm=wing_geom.half_span,
        motor_y=motor_span_y,
        servo_y=pre_servo_y,
        servo_specs=c_servo_model.SERVO_SPECS.get(
            servo_type, c_servo_model.SERVO_SPECS["HeeWing_FX5G"]
        ),
        aileron_y_start=aileron_span["y_start"],
        aileron_y_end=aileron_span["y_end"],
        tab_count=tab_count,
    )
    needs_aileron_roof = bool(pre_plan["needs_aileron_outboard_roof"])

    aileron_gen = AileronGenerator(
        wing_geom,
        start_ratio=aileron_start,
        end_ratio=aileron_end,
        chord_ratio=aileron_chord,
        hinge_gap=hinge_gap,
        bevel_angle=bevel_angle,
        pin_dia=pin_dia,
        tab_count=tab_count,
        add_outboard_roof=needs_aileron_roof,
    )
    wing_solid, aileron_solid = aileron_gen.build_aileron_and_cutters(raw_wing_solid)

    # 1. Wing Saddle Recess + Central ESC Bay + Removable 2-Piece Clamshell Motor Mount
    raw_skin_solid = wing_solid
    wing_saddle_cutter = motor_mount_gen.build_wing_saddle_cutter(wing_geom)
    wing_solid = wing_solid.cut(wing_saddle_cutter)

    motor_top_solid, motor_bot_solid, esc_wire_exit_xy, motor_info = (
        motor_mount_gen.build_clamshell_brackets(wing_geom, raw_skin_solid, wing_solid)
    )

    # Root wire exit: target the connector cavity mouth on the mount. Still run
    # the aft-clearance resolver so ESC slots never bend forward into the motor
    # mount, then clamp the bus center back inside the cavity if needed.
    nominal_root_exit_x = cavity_root_exit_x
    root_exit_x = WireChannelGenerator.resolve_root_exit_x(
        nominal_root_exit_x, esc_wire_exit_xy[0]
    )
    cavity_mouth = root_iface.cavity_mouth_wing_rect()
    cavity_half = 0.5 * (cavity_mouth["xmax"] - cavity_mouth["xmin"]) - root_iface.channel_spacing
    if cavity_half > 0.0:
        cavity_center = 0.5 * (cavity_mouth["xmin"] + cavity_mouth["xmax"])
        root_exit_x = max(
            cavity_center - cavity_half,
            min(cavity_center + cavity_half, root_exit_x),
        )

    # Dynamic Servo Placement (top-surface side mount, clamped to cable reach)
    servo_pocket_gen = ServoPocket(
        servo_type=servo_type,
        tolerance=servo_tolerance,
        connector_width_mm=connector_width_mm,
        connector_height_mm=connector_height_mm,
    )
    max_servo_wire = servo_pocket_gen.specs["max_wire_length"]
    y_servo_desired = (
        aileron_start + servo_span_offset_ratio * (aileron_end - aileron_start)
    ) * wing_geom.half_span
    y_servo = clamp_servo_y_to_wire_reach(
        wing_geom=wing_geom,
        y_desired=y_servo_desired,
        root_exit_x=root_exit_x,
        esc_inboard_xy=esc_wire_exit_xy,
        servo_specs=servo_pocket_gen.specs,
        max_wire_length_mm=max_servo_wire,
        y_root_out=y_root_out,
        root_x_min=cavity_mouth["xmin"],
        root_x_max=cavity_mouth["xmax"],
    )
    if abs(y_servo - y_servo_desired) > 0.05:
        sys.stderr.write(
            f"Notice: Clamping servo Y from {y_servo_desired:.1f} mm to {y_servo:.1f} mm "
            f"to stay within {max_servo_wire:.0f} mm cable reach.\n"
        )
    le_servo = wing_geom.get_le_position(y_servo)
    chord_servo = wing_geom.get_chord_at(y_servo)
    x_servo = le_servo.x + (chord_servo * 0.50)

    # 2. Top Side-Mounted Servo Pocket (glue-in hard-PLA tray when outboard & aero_structure)
    y_pod_end = motor_span_y + motor_mount_gen.saddle_half_width
    tray_wing = None
    tray_printable = None
    snap_tabs = None
    if aero_structure and y_servo > y_pod_end:
        servo_cutter, tray_wing, tray_printable, servo_feed_xy, servo_info = (
            servo_pocket_gen.create_tray_and_cutout(x_servo, y_servo, wing_geom)
        )
    else:
        servo_cutter, snap_tabs, servo_feed_xy, servo_info = (
            servo_pocket_gen.create_geometry(x_servo, y_servo, wing_geom)
        )
    servo_ref_solid = servo_pocket_gen.build_nominal_servo(x_servo, y_servo, wing_geom)

    # 2b. Standalone Glue-In Aileron Control Horn + Flush Inset Pocket
    hinge_clearance_mm = max(2.5, pin_dia / 2.0 + 1.4) + hinge_gap
    horn_gen = AileronControlHorn()
    horn_solid, horn_pocket_cutter, horn_info = horn_gen.build(
        wing_geom=wing_geom,
        y_arm_outer=servo_info["arm_outer_y_mm"],
        aileron_y_start=aileron_span["y_start"],
        aileron_y_end=aileron_span["y_end"],
        aileron_chord_ratio=aileron_chord,
        hinge_clearance_mm=hinge_clearance_mm,
    )
    aileron_solid = aileron_solid.cut(horn_pocket_cutter)

    # Re-resolve root exit X with the actual servo feed position so metadata matches routing
    root_exit_x = WireChannelGenerator.resolve_root_exit_x(
        nominal_root_exit_x,
        esc_wire_exit_xy[0],
        servo_feed_xy=servo_feed_xy,
        esc_inboard_y=esc_wire_exit_xy[1],
    )
    if cavity_half > 0.0:
        root_exit_x = max(
            cavity_center - cavity_half,
            min(cavity_center + cavity_half, root_exit_x),
        )

    # 3. Bottom-Surface Press-Fit Keyhole Wire Channels (Section 1 only when servo is outboard)
    use_internal_servo_route = bool(
        params.get("internal_servo_wire", y_servo > y_pod_end)
    )
    wire_gen = WireChannelGenerator()
    wire_cutter, channel_lengths = wire_gen.create_all_channels(
        wing_geom=wing_geom,
        servo_feed_xy=servo_feed_xy,
        esc_inboard_xy=esc_wire_exit_xy,
        root_exit_x=root_exit_x,
        servo_wire_w=servo_pocket_gen.specs["wire_width"],
        servo_wire_t=servo_pocket_gen.specs["wire_thickness"],
        esc_taper_start_y=motor_info["esc_taper_start_y_mm"],
        esc_saddle_inboard_y=motor_info["esc_saddle_inboard_y_mm"],
        esc_recess_depth=motor_mount_gen.recess_depth,
        esc_z_c=motor_info["z_center_mm"],
        y_root_out=y_root_out,
        root_x_min=cavity_mouth["xmin"],
        root_x_max=cavity_mouth["xmax"],
        include_servo_channel=not use_internal_servo_route,
    )

    # Apply electronics pockets and bottom press-fit channels to wing
    wing_solid = wing_solid.cut(servo_cutter)
    if snap_tabs is not None:
        wing_solid = wing_solid.fuse(snap_tabs)
    wing_solid = wing_solid.cut(wire_cutter)

    # 4. Root spar bore + M2 heat-set insert pockets + optional servo passthrough
    root_mount_gen = RootMount(interface=root_iface)
    wing_solid, root_mount_info = root_mount_gen.apply(
        wing_solid,
        wing_geom,
        servo_passthrough_y_end=y_pod_end if use_internal_servo_route else None,
    )

    # Add/Update Document Objects
    wing_obj = doc.getObject("MBSE_Parametric_Wing")
    if not wing_obj:
        wing_obj = doc.addObject("Part::Feature", "MBSE_Parametric_Wing")
    wing_obj.Shape = wing_solid
    wing_obj.Label = "Wing_Main"

    aileron_obj = doc.getObject("MBSE_Parametric_Aileron")
    if not aileron_obj:
        aileron_obj = doc.addObject("Part::Feature", "MBSE_Parametric_Aileron")
    aileron_obj.Shape = aileron_solid
    aileron_obj.Label = "Wing_Aileron"

    motor_top_obj = doc.getObject("MBSE_MotorMount_Top")
    if not motor_top_obj:
        motor_top_obj = doc.addObject("Part::Feature", "MBSE_MotorMount_Top")
    motor_top_obj.Shape = motor_top_solid
    motor_top_obj.Label = "MotorMount_Top"

    motor_bot_obj = doc.getObject("MBSE_MotorMount_Bottom")
    if not motor_bot_obj:
        motor_bot_obj = doc.addObject("Part::Feature", "MBSE_MotorMount_Bottom")
    motor_bot_obj.Shape = motor_bot_solid
    motor_bot_obj.Label = "MotorMount_Bottom"

    servo_ref_obj = doc.getObject("MBSE_Servo_Reference")
    if not servo_ref_obj:
        servo_ref_obj = doc.addObject("Part::Feature", "MBSE_Servo_Reference")
    servo_ref_obj.Shape = servo_ref_solid
    servo_ref_obj.Label = "Servo_Reference"

    horn_obj = doc.getObject("MBSE_Aileron_Horn")
    if not horn_obj:
        horn_obj = doc.addObject("Part::Feature", "MBSE_Aileron_Horn")
    horn_obj.Shape = horn_solid
    horn_obj.Label = "Aileron_Control_Horn"

    tray_obj = None
    if tray_wing is not None:
        tray_obj = doc.getObject("MBSE_Servo_Tray")
        if not tray_obj:
            tray_obj = doc.addObject("Part::Feature", "MBSE_Servo_Tray")
        tray_obj.Shape = tray_wing
        tray_obj.Label = "Servo_Tray"

    doc.recompute()

    # Calculate Solid Mass & Physical Properties
    half_wing_volume_mm3 = float(wing_solid.Volume)
    aileron_volume_mm3 = float(aileron_solid.Volume)
    total_half_volume_mm3 = half_wing_volume_mm3 + aileron_volume_mm3

    # Structural mass estimate for LW-PLA printed wing with 2 perimeters, infill,
    # plus carbon fiber spar and servo hardware allocation:
    # LW-PLA printed density ~0.000085 g/mm3 effective bulk density
    # Dual wings + two FX-5g servos and a 4 mm carbon spar (T1-S hardware).
    both_wings_solid_volume = total_half_volume_mm3 * 2.0
    printed_mass_g = both_wings_solid_volume * 0.000085
    hardware_mass_g = 30.0
    total_wing_mass_kg = round((printed_mass_g + hardware_mass_g) / 1000.0, 3)

    if hasattr(wing_solid, "CenterOfGravity"):
        cg = wing_solid.CenterOfGravity
        cg_coords = [round(cg.x, 2), round(cg.y, 2), round(cg.z, 2)]
    elif hasattr(wing_solid, "CenterOfMass"):
        cg = wing_solid.CenterOfMass
        cg_coords = [round(cg.x, 2), round(cg.y, 2), round(cg.z, 2)]
    else:
        bb = wing_solid.BoundBox
        cg_coords = [round(bb.Center.x, 2), round(bb.Center.y, 2), round(bb.Center.z, 2)]

    wing_bb = wing_solid.BoundBox
    results = {
        "status": "success",
        "span_mm": span,
        "root_chord_mm": root_chord,
        "tip_chord_mm": tip_chord,
        "sweep_deg": round(eff_sweep_deg, 4),
        "sweep_kink_y_mm": round(sweep_kink_y_mm, 3) if use_cranked_sweep else None,
        "outboard_sweep_deg": round(outboard_sweep_deg, 4) if use_cranked_sweep else None,
        "requested_sweep_deg": round(sweep_deg, 4),
        "max_sweep_deg": round(max_sweep_deg, 4),
        "sweep_clamped": sweep_clamped,
        "half_volume_mm3": round(total_half_volume_mm3, 1),
        "total_wing_mass_kg": total_wing_mass_kg,
        "center_of_gravity": cg_coords,
        "build_envelope_mm": {
            "chord_x": round(wing_bb.XLength, 1),
            "span_y": round(wing_bb.YLength, 1),
            "thickness_z": round(wing_bb.ZLength, 1)
        },
        "electronics": {
            "motor": motor_info,
            "servo": servo_info,
            "control_horn": horn_info,
            "root_wire_exit_x_mm": round(root_exit_x, 2),
            "wire_channels_mm": channel_lengths,
        },
        "root_mount": root_mount_info,
        "exported_files": []
    }

    # Optional geometry exports
    if output_dir:
        output_dir = os.path.normpath(str(output_dir).strip("'\""))
        os.makedirs(output_dir, exist_ok=True)
        if export_step:
            step_path = os.path.join(output_dir, "wing_assembly.step")
            step_objs = [wing_obj, aileron_obj, horn_obj, motor_top_obj, motor_bot_obj]
            if tray_obj is not None:
                step_objs.append(tray_obj)
            Part.export(step_objs, step_path)
            results["exported_files"].append(step_path)
        if export_stl:
            try:
                from export_printables import STL_MESH_KWARGS, write_mirrored_stl_pair

                # +Y is the right wing. Each mesh is mirrored into left/.
                stl_parts = [
                    ("wing_main.stl", wing_solid),
                    ("wing_aileron.stl", aileron_solid),
                    ("motor_mount_top.stl", motor_top_solid),
                    ("motor_mount_bottom.stl", motor_bot_solid),
                    ("aileron_horn.stl", horn_solid),
                ]
                for filename, shape in stl_parts:
                    results["exported_files"].extend(
                        write_mirrored_stl_pair(
                            shape, output_dir, filename, **STL_MESH_KWARGS
                        )
                    )
                compound_shapes = [
                    wing_solid,
                    aileron_solid,
                    horn_solid,
                    motor_top_solid,
                    motor_bot_solid,
                ]
                if tray_wing is not None:
                    compound_shapes.append(tray_wing)
                compound = Part.makeCompound(compound_shapes)
                results["exported_files"].extend(
                    write_mirrored_stl_pair(
                        compound, output_dir, "wing_assembly.stl", **STL_MESH_KWARGS
                    )
                )
            except Exception as e:
                sys.stderr.write(f"Warning: Failed to export STL: {e}\n")

        if export_sections or export_mount:
            from export_printables import export_sections_and_mount

            extra = export_sections_and_mount(
                output_dir=output_dir,
                export_sections=export_sections,
                export_mount=export_mount,
                wing_solid=wing_solid,
                aileron_solid=aileron_solid,
                wing_geom=wing_geom,
                motor_y=motor_span_y,
                servo_y=y_servo,
                servo_specs=servo_pocket_gen.specs,
                aileron_y_start=aileron_span["y_start"],
                aileron_y_end=aileron_span["y_end"],
                tab_count=tab_count,
                aileron_chord_ratio=aileron_chord,
                saddle_half_width=motor_mount_gen.saddle_half_width,
                max_segment_mm=float(params.get("max_segment_mm", 200.0)),
                root_interface=root_iface,
                spar_x=seat_x,
                spar_diameter=root_iface.spar_diameter,
                spar_insertion_depth=root_iface.spar_insertion_depth,
                power_pod_split=bool(params.get("power_pod_split", True)),
                aero_structure=aero_structure,
                orient_sections_for_print=bool(
                    params.get("orient_sections_for_print", True)
                ),
                servo_tray_printable=tray_printable,
                slit_width_mm=params.get("slit_width_mm"),
            )
            results["exported_files"].extend(extra.get("exported_files", []))
            results["printable_sections"] = extra.get("sections")
            results["root_mount_export"] = extra.get("mount")

            # Refine wing mass from per-section physical shell/LW-PLA estimates.
            sec_meta = results.get("printable_sections") or {}
            sec_details = sec_meta.get("section_details") or []
            if sec_details and aero_structure:
                pod_g = sum(
                    s["estimated_mass_g"]
                    for s in sec_details
                    if s.get("material") == "PLA/PETG"
                )
                lw_wing_g = sum(
                    s["estimated_mass_g"]
                    for s in sec_details
                    if s.get("material") != "PLA/PETG"
                )
                ail_g = float(
                    (sec_meta.get("aileron_detail") or {}).get("estimated_mass_g", 0.0)
                )
                tray_g = (
                    round(float(tray_wing.Volume) * 0.00124, 2)
                    if tray_wing is not None
                    else 0.0
                )
                horn_g = round(float(horn_solid.Volume) * 0.00124, 2)
                clamshell_g = round(
                    (float(motor_top_solid.Volume) + float(motor_bot_solid.Volume))
                    * 0.0005,
                    2,
                )
                per_side_g = pod_g + lw_wing_g + ail_g + tray_g + horn_g + clamshell_g
                total_mass_g = 2.0 * per_side_g + hardware_mass_g
                results["total_wing_mass_kg"] = round(total_mass_g / 1000.0, 3)
                results["mass_breakdown_g"] = {
                    "per_side_power_pod_g": round(pod_g, 2),
                    "per_side_lw_pla_wing_g": round(lw_wing_g, 2),
                    "per_side_lw_pla_aileron_g": round(ail_g, 2),
                    "per_side_tray_horn_clamshell_g": round(
                        tray_g + horn_g + clamshell_g, 2
                    ),
                    "hardware_both_sides_g": hardware_mass_g,
                    "total_both_wings_g": round(total_mass_g, 1),
                }

    print("__CAD_RESULT_JSON__:" + json.dumps(results))
    return results


def parse_cli_args():
    """Parses command-line arguments when invoked headlessly via freecadcmd."""
    parser = argparse.ArgumentParser(description="Headless FreeCAD Wing Generator")
    parser.add_argument("--json-params", type=str, help="JSON string with input parameters")
    parser.add_argument("--output-dir", type=str, help="Directory to save exported CAD models")
    parser.add_argument("--export-step", action="store_true", help="Export STEP file")
    parser.add_argument("--export-stl", action="store_true", help="Export STL file")
    parser.add_argument("--export-sections", action="store_true", help="Export printable wing sections")
    parser.add_argument("--export-mount", action="store_true", help="Export the T1-S root mount")
    parser.add_argument("--span", type=float, help="Wingspan in mm")
    parser.add_argument("--root-chord", type=float, help="Root chord in mm")
    parser.add_argument("--tip-chord", type=float, help="Tip chord in mm")
    parser.add_argument("--spar-x-from-le", type=float, help="Spar station from root LE in mm")
    parser.add_argument("--spar-z-above-chord", type=float, help="Spar Z above chord line in mm")
    parser.add_argument("--buffer-thickness", type=float, help="Mount buffer thickness in mm")
    parser.add_argument("--sweep-kink-y", type=float, help="Cranked sweep kink station Y in mm")
    parser.add_argument("--outboard-sweep-deg", type=float, help="Outboard sweep angle beyond kink in deg")
    parser.add_argument("--slit-width", type=float, help="Micro-slit width for continuous-path LW-PLA structure in mm")

    # In FreeCAD freecadcmd, extra arguments might precede our script
    args, unknown = parser.parse_known_args()
    return args


if __name__ == "__main__":
    cli_args = parse_cli_args()
    input_params = {}
    if cli_args.json_params:
        try:
            input_params = json.loads(cli_args.json_params)
        except Exception as e:
            print(f"Warning: Failed to parse --json-params: {e}", file=sys.stderr)

    if cli_args.span:
        input_params["span"] = cli_args.span
    if cli_args.root_chord:
        input_params["root_chord"] = cli_args.root_chord
    if cli_args.tip_chord:
        input_params["tip_chord"] = cli_args.tip_chord
    if cli_args.spar_x_from_le is not None:
        input_params["spar_x_from_le"] = cli_args.spar_x_from_le
    if cli_args.spar_z_above_chord is not None:
        input_params["spar_z_above_chord"] = cli_args.spar_z_above_chord
    if cli_args.buffer_thickness is not None:
        input_params["buffer_thickness"] = cli_args.buffer_thickness
    if cli_args.sweep_kink_y is not None:
        input_params["sweep_kink_y_mm"] = cli_args.sweep_kink_y
    if cli_args.outboard_sweep_deg is not None:
        input_params["outboard_sweep_deg"] = cli_args.outboard_sweep_deg
    if cli_args.slit_width is not None:
        input_params["slit_width_mm"] = cli_args.slit_width

    generate_wing(
        params=input_params,
        output_dir=cli_args.output_dir,
        export_step=cli_args.export_step,
        export_stl=cli_args.export_stl,
        export_sections=cli_args.export_sections,
        export_mount=cli_args.export_mount,
    )
