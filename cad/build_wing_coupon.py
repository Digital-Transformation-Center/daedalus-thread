"""Headless FreeCAD entry point for a continuous-path Aero PLA wing test coupon."""
import argparse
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

from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.wing_sections import _slice_span_segment
from components.wing_structure import (
    ContinuousPathWingStructure,
    DEFAULT_BLUNT_TE_MM,
    DEFAULT_LINE_WIDTH_MM,
    DEFAULT_LW_PLA_DENSITY_G_CM3,
    DEFAULT_RIB_PITCH_MM,
    DEFAULT_SKIN_STOP_MM,
    DEFAULT_SLICE_GAP_CLOSING_RADIUS_MM,
    DEFAULT_SLIT_WIDTH_MM,
    DEFAULT_WEB_GAP_MM,
    _tight_bound_box,
    estimate_continuous_path_mass_g,
    orient_for_vertical_print,
    verify_single_loop_slices,
)

DEFAULT_COUPON_PARAMS = {
    "span": 800.0,
    "root_chord": 193.9,
    "tip_chord": 126.1,
    "sweep_deg": 0.0,
    "dihedral_deg": 2.0,
    "sweep_kink_y_mm": 115.0,
    "outboard_sweep_deg": 15.0,
    "y_start": 120.0,
    "y_end": 240.0,
    "min_te_thickness_mm": DEFAULT_BLUNT_TE_MM,
    "spar_diameter_mm": 4.4,
    "slit_width_mm": DEFAULT_SLIT_WIDTH_MM,
    "skin_stop_mm": DEFAULT_SKIN_STOP_MM,
    "web_gap_mm": DEFAULT_WEB_GAP_MM,
    "rib_pitch_mm": DEFAULT_RIB_PITCH_MM,
    "add_brim_tabs": False,
}


def build_wing_coupon(
    params=None,
    output_dir=None,
    export_stl=True,
    export_step=False,
):
    """Builds a vertical-print continuous-path wing section coupon for slicer testing.

    Args:
        params: Optional dictionary overriding default coupon parameters.
        output_dir: Directory for STL/STEP export. Defaults to output/wing_coupon.
        export_stl: Whether to write wing_coupon.stl.
        export_step: Whether to write wing_coupon.step.

    Returns:
        dict: Generation status, bounding box, single-loop slice check, and paths.
    """
    cfg = dict(DEFAULT_COUPON_PARAMS)
    if params:
        cfg.update(params)

    doc = App.ActiveDocument
    headless = False
    if not doc:
        doc = App.newDocument("Daedalus_Wing_Coupon")
        headless = True

    airfoil_path = str(cfg.get("airfoil_path", os.path.join(SCRIPT_DIR, "airfoils", "NACA_2412.dat")))
    if not os.path.isabs(airfoil_path):
        airfoil_path = os.path.normpath(os.path.join(SCRIPT_DIR, airfoil_path))
    raw_points = load_airfoil_points(airfoil_path)

    wing_geom = WingGeometry(
        span=float(cfg["span"]),
        root_chord=float(cfg["root_chord"]),
        tip_chord=float(cfg["tip_chord"]),
        sweep_deg=float(cfg["sweep_deg"]),
        dihedral_deg=float(cfg["dihedral_deg"]),
        raw_points=raw_points,
        sweep_kink_y_mm=cfg.get("sweep_kink_y_mm"),
        outboard_sweep_deg=cfg.get("outboard_sweep_deg"),
        min_te_thickness_mm=float(cfg["min_te_thickness_mm"]),
    )

    y_start = float(cfg["y_start"])
    y_end = float(cfg["y_end"])
    if y_end <= y_start:
        raise ValueError(f"y_end ({y_end}) must exceed y_start ({y_start})")

    raw_wing = wing_geom.build_solid(num_stations=2)
    raw_section = _slice_span_segment(raw_wing, y_start, y_end, ref_shape=raw_wing)

    structure = ContinuousPathWingStructure(
        slit_width_mm=float(cfg["slit_width_mm"]),
        skin_stop_mm=float(cfg["skin_stop_mm"]),
        web_gap_mm=float(cfg["web_gap_mm"]),
        rib_pitch_mm=float(cfg["rib_pitch_mm"]),
        spar_diameter_mm=float(cfg["spar_diameter_mm"]),
    )
    structured_section, struct_meta = structure.apply_to_section(
        raw_section, wing_geom, y_start, y_end
    )

    printable = orient_for_vertical_print(
        structured_section,
        add_brim_tabs=bool(cfg.get("add_brim_tabs", False)),
    )

    slice_check = verify_single_loop_slices(
        printable,
        axis="z",
        num_slices=12,
        offset_line_widths_mm=(0.42, 0.45, 0.50),
    )
    coupon_span_mm = y_end - y_start
    est_mass_g = estimate_continuous_path_mass_g(
        mean_perimeter_mm=slice_check["mean_perimeter_mm"],
        span_mm=coupon_span_mm,
        line_width_mm=DEFAULT_LINE_WIDTH_MM,
        density_g_cm3=DEFAULT_LW_PLA_DENSITY_G_CM3,
    )

    obj = doc.getObject("Wing_Coupon")
    if not obj:
        obj = doc.addObject("Part::Feature", "Wing_Coupon")
    obj.Shape = printable
    obj.Label = "Wing_Coupon"
    doc.recompute()

    bb = _tight_bound_box(printable)
    results = {
        "status": "success",
        "y_start_mm": y_start,
        "y_end_mm": y_end,
        "coupon_span_mm": round(coupon_span_mm, 2),
        "build_envelope_mm": {
            "x_min": round(bb.XMin, 3),
            "y_min": round(bb.YMin, 3),
            "z_min": round(bb.ZMin, 3),
            "x_length": round(bb.XLength, 2),
            "y_length": round(bb.YLength, 2),
            "z_length": round(bb.ZLength, 2),
        },
        "structure": struct_meta,
        "single_loop_check": slice_check,
        "estimated_lw_pla_mass_g": est_mass_g,
        "recommended_slicer_settings": {
            "wall_loops": 1,
            "infill_density_pct": 0,
            "top_shell_layers": 0,
            "bottom_shell_layers": 0,
            "line_width_mm": DEFAULT_LINE_WIDTH_MM,
            "slice_gap_closing_radius_mm": DEFAULT_SLICE_GAP_CLOSING_RADIUS_MM,
            "spiral_vase_mode": True,
            "seam_position": "back",
            "supports": "none",
        },
        "exported_files": [],
    }

    target_dir = output_dir or os.path.join(os.path.dirname(SCRIPT_DIR), "output", "wing_coupon")
    target_dir = os.path.normpath(str(target_dir).strip("'\""))
    if export_stl or export_step:
        os.makedirs(target_dir, exist_ok=True)

    if export_step:
        step_path = os.path.join(target_dir, "wing_coupon.step")
        Part.export([obj], step_path)
        results["exported_files"].append(step_path)

    if export_stl:
        import MeshPart
        from export_printables import STL_MESH_KWARGS

        stl_path = os.path.join(target_dir, "wing_coupon.stl")
        mesh = MeshPart.meshFromShape(Shape=printable, **STL_MESH_KWARGS)
        mesh.write(stl_path)
        results["exported_files"].append(stl_path)

    print("__CAD_RESULT_JSON__:" + json.dumps(results))

    if headless:
        App.closeDocument(doc.Name)
    return results


def parse_cli_args():
    """Parses command-line arguments for freecadcmd invocation."""
    parser = argparse.ArgumentParser(description="Headless FreeCAD Wing Coupon Generator")
    parser.add_argument("--json-params", type=str, help="JSON string with parameter overrides")
    parser.add_argument("--output-dir", type=str, help="Directory to save wing_coupon.stl")
    parser.add_argument("--export-stl", action="store_true", help="Export STL file")
    parser.add_argument("--export-step", action="store_true", help="Export STEP file")
    parser.add_argument("--y-start", type=float, help="Coupon inboard Y station (mm)")
    parser.add_argument("--y-end", type=float, help="Coupon outboard Y station (mm)")
    parser.add_argument("--slit-width", type=float, help="Micro-slit width (mm)")
    parser.add_argument("--rib-pitch", type=float, help="Main-box rib pitch (mm)")
    parser.add_argument("--brim-tabs", action="store_true", help="Add 1-layer brim tabs at Z=0")
    args, _unknown = parser.parse_known_args()
    return args


if __name__ == "__main__":
    cli_args = parse_cli_args()
    input_params = {}
    if cli_args.json_params:
        try:
            input_params = json.loads(cli_args.json_params)
        except Exception as exc:
            print(f"Warning: Failed to parse --json-params: {exc}", file=sys.stderr)

    if cli_args.y_start is not None:
        input_params["y_start"] = cli_args.y_start
    if cli_args.y_end is not None:
        input_params["y_end"] = cli_args.y_end
    if cli_args.slit_width is not None:
        input_params["slit_width_mm"] = cli_args.slit_width
    if cli_args.rib_pitch is not None:
        input_params["rib_pitch_mm"] = cli_args.rib_pitch
    if cli_args.brim_tabs:
        input_params["add_brim_tabs"] = True

    build_wing_coupon(
        params=input_params,
        output_dir=cli_args.output_dir,
        export_stl=bool(cli_args.export_stl or not cli_args.export_step),
        export_step=bool(cli_args.export_step),
    )
