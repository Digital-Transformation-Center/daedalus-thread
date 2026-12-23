"""FreeCAD macro: regenerate the wing and place the Ranger clip mount as an assembly.

Run this inside the wing document (MBSE_Params.FCStd). It reads the spreadsheet,
rebuilds the parametric wing, splits the wing into printable spanwise sections,
derives the mount from the frozen clip source, and places the mount so the mating
face sits on the wing root with collinear spars. WingRootForwardMM and
WingRootDownMM in MBSE_Params nudge that seat: positive forward slides the wing
toward the leading edge, positive down slides it down. The rod, inserts, and
cavity move with the clip.

Re-run after spreadsheet edits to iterate on fit before printing.
"""

import importlib
import json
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

import build_wing
import build_mount
import components.root_interface as c_root_interface
import components.wing_sections as c_wing_sections
import components.servo_model as c_servo_model
import components.airfoil as c_airfoil
import components.wing_body as c_wing_body

importlib.reload(c_root_interface)
importlib.reload(c_wing_sections)
importlib.reload(c_servo_model)
importlib.reload(c_airfoil)
importlib.reload(c_wing_body)
importlib.reload(build_mount)
importlib.reload(build_wing)

RootInterface = c_root_interface.RootInterface
generate_wing = build_wing.generate_wing
get_param = build_wing.get_param
resolve_path = build_wing.resolve_path
build_mount_solids = build_mount.build_mount_solids
orient_shape_for_wing = build_mount.orient_shape_for_wing
WingSectionPlanner = c_wing_sections.WingSectionPlanner
SERVO_SPECS = c_servo_model.SERVO_SPECS
load_airfoil_points = c_airfoil.load_airfoil_points
WingGeometry = c_wing_body.WingGeometry

ASSEMBLY_MOUNT = "Assembly_Mount_Bracket"
ASSEMBLY_PLATE = "Assembly_Fuselage_Plate"
ASSEMBLY_SPAR = "Assembly_Spar_Rod"
ASSEMBLY_DATUMS = "Assembly_Mount_Datums"

WING_SECTION_PREFIX = "Wing_Section_"
WING_AILERON_PREFIX = "Wing_Aileron_"
WING_JOINER_PREFIX = "Wing_Joiner_"
MONOLITH_WING = "MBSE_Parametric_Wing"
MONOLITH_AILERON = "MBSE_Parametric_Aileron"
HORN_OBJECT = "MBSE_Aileron_Horn"

SECTION_COLORS = (
    (0.25, 0.55, 0.85),
    (0.30, 0.70, 0.45),
    (0.55, 0.40, 0.75),
    (0.85, 0.55, 0.25),
)
AILERON_COLOR = (0.75, 0.30, 0.55)
JOINER_COLOR = (0.90, 0.75, 0.20)
HORN_COLOR = (0.95, 0.35, 0.20)


def _set_display(obj, color, transparency=0, visible=True):
    """Applies diffuse color and visibility when a GUI view provider is available."""
    view = getattr(obj, "ViewObject", None)
    if view is None:
        return
    try:
        view.ShapeColor = tuple(float(c) for c in color)
        view.Transparency = int(transparency)
        view.Visibility = bool(visible)
    except Exception:
        pass


def _upsert_shape(doc, name, label, shape):
    """Creates or updates a Part::Feature and returns it."""
    obj = doc.getObject(name)
    if obj is None:
        obj = doc.addObject("Part::Feature", name)
    obj.Label = label
    obj.Shape = shape
    return obj


def _remove_prefixed_objects(doc, prefixes, keep_names):
    """Deletes document objects whose names start with a prefix and are not kept."""
    keep = set(keep_names)
    stale = []
    for obj in doc.Objects:
        name = obj.Name
        if name in keep:
            continue
        if any(name.startswith(p) for p in prefixes):
            stale.append(name)
    for name in stale:
        doc.removeObject(name)


def _hide_object(doc, name):
    """Hides a document object when a view provider exists."""
    obj = doc.getObject(name)
    if obj is None:
        return
    view = getattr(obj, "ViewObject", None)
    if view is None:
        return
    try:
        view.Visibility = False
    except Exception:
        pass


def _read_root_params(doc):
    """Reads spar/buffer params from MBSE_Params, matching generate_wing defaults."""
    sheets = doc.getObjectsByLabel("MBSE_Params")
    sheet = sheets[0] if sheets else None
    if sheet is None:
        return {
            "spar_x_from_le": 45.0,
            "spar_z_above_chord": 0.0,
            "spar_insertion_depth": 150.0,
            "buffer_thickness": 8.0,
            "wing_root_forward_mm": 0.0,
            "wing_root_down_mm": 0.0,
        }
    build_wing.update_spreadsheet_definitions(sheet)
    doc.recompute()
    return {
        "spar_x_from_le": float(get_param(sheet, "SparXFromLE", 45.0)),
        "spar_z_above_chord": float(get_param(sheet, "SparZAboveChord", 0.0)),
        "spar_insertion_depth": float(get_param(sheet, "SparInsertionDepth", 150.0)),
        "buffer_thickness": float(get_param(sheet, "BufferThickness", 8.0)),
        "wing_root_forward_mm": float(get_param(sheet, "WingRootForwardMM", 0.0)),
        "wing_root_down_mm": float(get_param(sheet, "WingRootDownMM", 0.0)),
    }


def _read_wing_geom_params(doc):
    """Reads loft parameters used to rebuild WingGeometry for section sockets."""
    sheets = doc.getObjectsByLabel("MBSE_Params")
    sheet = sheets[0] if sheets else None
    defaults = {
        "span": 500.0,
        "root_chord": 150.0,
        "tip_chord": 90.0,
        "sweep_deg": 12.0,
        "dihedral_deg": 1.0,
        "airfoil_path": "airfoils/NACA_2412.dat",
        "aileron_start": 0.10,
        "aileron_length_mm": 75.0,
        "aileron_chord": 0.20,
        "tab_count": 3,
        "servo_type": "HeeWing_FX5G",
        "motor_span_y": 87.5,
        "saddle_half_width": 14.0,
        "max_segment_mm": 200.0,
    }
    if sheet is None:
        return defaults
    build_wing.update_spreadsheet_definitions(sheet)
    doc.recompute()
    return {
        "span": float(sheet.get("Span")),
        "root_chord": float(sheet.get("RootChord")),
        "tip_chord": float(sheet.get("TipChord")),
        "sweep_deg": float(sheet.get("SweepAngle")),
        "dihedral_deg": float(sheet.get("DihedralAngle")),
        "airfoil_path": sheet.get("AirfoilPath") or defaults["airfoil_path"],
        "aileron_start": float(get_param(sheet, "AileronStartRatio", 0.10)),
        "aileron_length_mm": float(
            get_param(sheet, "AileronLengthMM", defaults["aileron_length_mm"])
        ),
        "aileron_chord": float(get_param(sheet, "AileronChordRatio", 0.20)),
        "tab_count": int(get_param(sheet, "HingeTabCount", 3)),
        "servo_type": str(get_param(sheet, "ServoType", "HeeWing_FX5G")).strip("'\""),
        "motor_span_y": float(get_param(sheet, "MotorSpanY", 87.5)),
        "saddle_half_width": 14.0,
        "max_segment_mm": 200.0,
    }


def _build_spar_rod_visual(iface):
    """Builds a translucent 4 mm rod through the clip and into the wing bore."""
    rod_dia = 4.0
    y0 = -16.0
    length = 16.0 + iface.spar_insertion_depth
    seat_x, seat_z = iface.seat_origin_wing_xz()
    rod = Part.makeCylinder(
        0.5 * rod_dia,
        length,
        App.Vector(seat_x, y0, seat_z),
        App.Vector(0.0, 1.0, 0.0),
    )
    return rod


def _rebuild_wing_geometry(geom_params):
    """Rebuilds WingGeometry matching generate_wing loft inputs."""
    airfoil_path = resolve_path(geom_params["airfoil_path"])
    if not os.path.isfile(airfoil_path):
        airfoil_path = os.path.join(SCRIPT_DIR, "airfoils", "NACA_2412.dat")
    raw_points = load_airfoil_points(airfoil_path)
    return WingGeometry(
        geom_params["span"],
        geom_params["root_chord"],
        geom_params["tip_chord"],
        geom_params["sweep_deg"],
        geom_params["dihedral_deg"],
        raw_points,
        sweep_kink_y_mm=geom_params.get("sweep_kink_y_mm"),
        outboard_sweep_deg=geom_params.get("outboard_sweep_deg"),
    )


def _apply_printable_sections(doc, wing_result, geom_params):
    """Splits the monolithic wing/aileron into printable sections and joiners.

    Args:
        doc: Active FreeCAD document containing wing solids.
        wing_result: Dict returned by generate_wing.
        geom_params: Spreadsheet-derived loft and feature parameters.

    Returns:
        dict: Station lists and created object names.
    """
    wing_obj = doc.getObject(MONOLITH_WING)
    aileron_obj = doc.getObject(MONOLITH_AILERON)
    if wing_obj is None or aileron_obj is None:
        raise RuntimeError("Wing or aileron solid missing after generate_wing")

    section_params = dict(geom_params)
    section_params["sweep_deg"] = float(
        wing_result.get("sweep_deg", geom_params["sweep_deg"])
    )
    if wing_result.get("sweep_kink_y_mm") is not None:
        section_params["sweep_kink_y_mm"] = float(wing_result["sweep_kink_y_mm"])
    if wing_result.get("outboard_sweep_deg") is not None:
        section_params["outboard_sweep_deg"] = float(wing_result["outboard_sweep_deg"])
    wing_geom = _rebuild_wing_geometry(section_params)
    elec = wing_result.get("electronics", {})
    motor_y = float(elec.get("motor", {}).get("y_center_mm", geom_params["motor_span_y"]))
    servo_y = float(elec.get("servo", {}).get("y_center_mm", 0.0))
    servo_type = str(elec.get("servo", {}).get("servo_type", geom_params["servo_type"]))
    servo_specs = SERVO_SPECS.get(servo_type, SERVO_SPECS["HeeWing_FX5G"])

    aileron_span = build_wing.resolve_aileron_span(
        start_ratio=float(geom_params["aileron_start"]),
        length_mm=float(geom_params["aileron_length_mm"]),
        half_span_mm=wing_geom.half_span,
    )
    # Use the capped design span. Shape.BoundBox after the hinge booleans
    # reports the wing envelope, which made the planner cut the aileron apart.
    aileron_y_start = aileron_span["y_start"]
    aileron_y_end = aileron_span["y_end"]

    chord_ratio = float(geom_params["aileron_chord"])

    def hinge_x_at(y):
        le = wing_geom.get_le_position(y)
        return le.x + wing_geom.get_chord_at(y) * (1.0 - chord_ratio)

    planner = WingSectionPlanner(
        max_segment_mm=geom_params["max_segment_mm"],
        saddle_half_width=geom_params["saddle_half_width"],
    )
    built = planner.build(
        wing_solid=wing_obj.Shape,
        aileron_solid=aileron_obj.Shape,
        wing_geom=wing_geom,
        motor_y=motor_y,
        servo_y=servo_y,
        servo_specs=servo_specs,
        aileron_y_start=aileron_y_start,
        aileron_y_end=aileron_y_end,
        tab_count=int(geom_params["tab_count"]),
        aileron_hinge_x_fn=hinge_x_at,
    )

    section_names = []
    for i, shape in enumerate(built["section_shapes"], start=1):
        name = f"{WING_SECTION_PREFIX}{i:02d}"
        label = f"Wing_Section_{i:02d}"
        obj = _upsert_shape(doc, name, label, shape)
        _set_display(obj, SECTION_COLORS[(i - 1) % len(SECTION_COLORS)], transparency=0)
        section_names.append(name)

    aileron_names = []
    aileron_shapes = built["aileron_shapes"]
    if len(aileron_shapes) == 1:
        # Keep a stable single-piece name when the aileron does not split.
        name = f"{WING_AILERON_PREFIX}01"
        obj = _upsert_shape(doc, name, "Wing_Aileron_Print", aileron_shapes[0])
        _set_display(obj, AILERON_COLOR, transparency=0)
        aileron_names.append(name)
    else:
        for i, shape in enumerate(aileron_shapes, start=1):
            name = f"{WING_AILERON_PREFIX}{i:02d}"
            obj = _upsert_shape(doc, name, f"Wing_Aileron_{i:02d}", shape)
            _set_display(obj, AILERON_COLOR, transparency=10)
            aileron_names.append(name)

    joiner_names = []
    for i, shape in enumerate(built["joiner_shapes"], start=1):
        if shape is None:
            continue
        name = f"{WING_JOINER_PREFIX}{i:02d}"
        obj = _upsert_shape(doc, name, f"Wing_Joiner_{i:02d}", shape)
        _set_display(obj, JOINER_COLOR, transparency=20)
        joiner_names.append(name)

    keep = set(section_names + aileron_names + joiner_names)
    _remove_prefixed_objects(
        doc,
        (WING_SECTION_PREFIX, WING_AILERON_PREFIX, WING_JOINER_PREFIX),
        keep,
    )

    _hide_object(doc, MONOLITH_WING)
    _hide_object(doc, MONOLITH_AILERON)

    return {
        "stations": built["stations"],
        "aileron_stations": built["aileron_stations"],
        "y_keep": built["y_keep"],
        "warning": built.get("warning"),
        "section_objects": section_names,
        "aileron_objects": aileron_names,
        "joiner_objects": joiner_names,
    }


def assemble_wing_and_mount(fit_view=True):
    """Regenerates the wing, printable sections, and aligned mount assembly.

    Args:
        fit_view: If True and GUI is present, frames the 3D view on the assembly.

    Returns:
        dict: Wing result plus mount interface and section metadata.
    """
    doc = App.ActiveDocument
    if doc is None:
        raise RuntimeError("Open the wing FreeCAD document before running this macro")

    root_params = _read_root_params(doc)
    geom_params = _read_wing_geom_params(doc)
    wing_result = generate_wing(params=None, output_dir=None, export_step=False, export_stl=False)

    section_info = _apply_printable_sections(doc, wing_result, geom_params)

    iface = RootInterface(
        spar_x_from_le=root_params["spar_x_from_le"],
        spar_z_above_chord=root_params["spar_z_above_chord"],
        spar_insertion_depth=root_params["spar_insertion_depth"],
        buffer_thickness=root_params["buffer_thickness"],
        wing_root_forward_mm=root_params["wing_root_forward_mm"],
        wing_root_down_mm=root_params["wing_root_down_mm"],
    )
    solids = build_mount_solids(interface=iface)
    iface = solids["interface"]

    mount_in_wing = orient_shape_for_wing(solids["mount_shape"], iface)
    mount_obj = _upsert_shape(doc, ASSEMBLY_MOUNT, "Assembly_Mount_Bracket", mount_in_wing)
    _set_display(mount_obj, (0.85, 0.45, 0.15), transparency=30)

    if solids["plate_shape"] is not None:
        plate_in_wing = orient_shape_for_wing(solids["plate_shape"], iface)
        plate_obj = _upsert_shape(
            doc, ASSEMBLY_PLATE, "Assembly_Fuselage_Plate", plate_in_wing
        )
        _set_display(plate_obj, (0.55, 0.55, 0.60), transparency=60)

    # Earlier builds fused a pad and stored it as datums. Drop that object.
    stale = doc.getObject(ASSEMBLY_DATUMS)
    if stale is not None:
        doc.removeObject(stale.Name)

    spar_obj = _upsert_shape(
        doc, ASSEMBLY_SPAR, "Assembly_Spar_Rod", _build_spar_rod_visual(iface)
    )
    _set_display(spar_obj, (0.15, 0.15, 0.15), transparency=40)

    horn_obj = doc.getObject(HORN_OBJECT)
    if horn_obj is not None:
        _set_display(horn_obj, HORN_COLOR, transparency=0, visible=True)

    doc.recompute()

    if fit_view:
        try:
            import FreeCADGui as Gui

            Gui.SendMsgToActiveView("ViewFit")
        except Exception:
            pass

    object_names = (
        [ASSEMBLY_MOUNT, ASSEMBLY_PLATE, ASSEMBLY_SPAR]
        + ([HORN_OBJECT] if horn_obj is not None else [])
        + section_info["section_objects"]
        + section_info["aileron_objects"]
        + section_info["joiner_objects"]
    )
    result = {
        "status": "success",
        "document": doc.Name,
        "wing": wing_result,
        "interface": iface.to_dict(),
        "source_sha256": solids["source_sha256"],
        "print_sections": section_info,
        "objects": object_names,
    }
    print("__ASSEMBLY_MACRO_JSON__:" + json.dumps({
        "status": result["status"],
        "document": result["document"],
        "spar_x_from_le": iface.spar_x_from_le,
        "wing_root_forward_mm": iface.wing_root_forward_mm,
        "wing_root_down_mm": iface.wing_root_down_mm,
        "seat_origin_wing_xz": list(iface.seat_origin_wing_xz()),
        "y_mating_face": iface.y_mating_face,
        "root_wire_exit_x_mm": wing_result.get("electronics", {}).get("root_wire_exit_x_mm"),
        "source_sha256": solids["source_sha256"],
        "section_stations_mm": section_info["stations"],
        "aileron_stations_mm": section_info["aileron_stations"],
        "section_y_keep_mm": section_info["y_keep"],
        "section_objects": section_info["section_objects"],
        "joiner_objects": section_info["joiner_objects"],
        "sweep_deg": wing_result.get("sweep_deg"),
        "sweep_clamped": wing_result.get("sweep_clamped"),
    }))
    App.Console.PrintMessage(
        "Wing + mount assembly updated "
        f"(spar X={iface.spar_x_from_le:.1f} mm, "
        f"sweep={wing_result.get('sweep_deg', geom_params['sweep_deg']):.2f} deg, "
        f"clamped={wing_result.get('sweep_clamped', False)}, "
        f"root nudge forward={iface.wing_root_forward_mm:.1f} mm "
        f"down={iface.wing_root_down_mm:.1f} mm, clip face Y="
        f"{iface.y_clip_outboard:.1f} mm, span mirrored={iface.mirror_span}, "
        f"sections={section_info['stations']}).\n"
    )
    return result


def main():
    """Macro entry point with console-friendly error reporting."""
    try:
        return assemble_wing_and_mount()
    except Exception as exc:
        App.Console.PrintError(f"assemble_wing_mount failed: {exc}\n")
        raise


# FreeCAD Macro manager typically executes this file as __main__.
# AssembleWingMount.FCMacro calls main() explicitly after reload.
if __name__ == "__main__":
    main()
