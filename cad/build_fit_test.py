"""Headless FreeCAD entry point for standalone fit-test STLs."""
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

from components.fit_test import build_fit_test_parts


def build_fit_test(feature_ids=None, params=None, output_dir=None, export_stl=True):
    """Builds standalone fit-test parts and optionally exports one STL per feature.

    Args:
        feature_ids: Optional list of feature ids (servo, wire, motor, spar).
        params: Optional dict of overrides (servo_type, servo_tolerance, ...).
        output_dir: Directory for STL export. Required when export_stl is True.
        export_stl: Whether to write fit_test_<feature>.stl files.

    Returns:
        dict: Status, feature list, per-part stats, envelope, and exported paths.
    """
    params = params or {}
    doc = App.ActiveDocument
    headless = False
    if not doc:
        doc = App.newDocument("Daedalus_FitTest")
        headless = True

    parts, ids = build_fit_test_parts(feature_ids=feature_ids, params=params)

    part_stats = {}
    total_volume = 0.0
    max_x = 0.0
    max_y = 0.0
    max_z = 0.0
    for fid in ids:
        shape = parts[fid]
        obj_name = f"Fit_Test_{fid.capitalize()}"
        obj = doc.getObject(obj_name)
        if not obj:
            obj = doc.addObject("Part::Feature", obj_name)
        obj.Shape = shape
        obj.Label = obj_name

        bb = shape.BoundBox
        vol = round(float(shape.Volume), 1)
        total_volume += float(shape.Volume)
        max_x = max(max_x, bb.XMax)
        max_y = max(max_y, bb.YMax)
        max_z = max(max_z, bb.ZMax)
        part_stats[fid] = {
            "volume_mm3": vol,
            "size_mm": {
                "x": round(bb.XLength, 1),
                "y": round(bb.YLength, 1),
                "z": round(bb.ZLength, 1),
            },
        }
    doc.recompute()

    results = {
        "status": "success",
        "features": ids,
        "parts": part_stats,
        "volume_mm3": round(total_volume, 1),
        "build_envelope_mm": {
            "x": round(max_x, 1),
            "y": round(max_y, 1),
            "z": round(max_z, 1),
        },
        "exported_files": [],
    }

    if export_stl:
        if not output_dir:
            raise ValueError("output_dir is required when export_stl is True")
        output_dir = os.path.normpath(str(output_dir).strip("'\""))
        os.makedirs(output_dir, exist_ok=True)
        try:
            import MeshPart

            for fid in ids:
                stl_path = os.path.join(output_dir, f"fit_test_{fid}.stl")
                # Standard OCCT tessellation guarantees watertight flat faces
                # where MEFISTO_2D (MaxLength) can drop complex stepped pockets.
                mesh = MeshPart.meshFromShape(
                    Shape=parts[fid],
                    LinearDeflection=0.05,
                    AngularDeflection=0.25,
                    Relative=False,
                )
                mesh.write(stl_path)
                results["exported_files"].append(stl_path)
        except Exception as exc:
            sys.stderr.write(f"Warning: Failed to export STL: {exc}\n")
            results["status"] = "stl_export_failed"
            results["error"] = str(exc)

    print("__CAD_RESULT_JSON__:" + json.dumps(results))

    if headless:
        App.closeDocument(doc.Name)
    return results


def parse_cli_args():
    """Parses command-line arguments for freecadcmd invocation."""
    parser = argparse.ArgumentParser(description="Headless FreeCAD Fit-Test Plate Generator")
    parser.add_argument(
        "--features",
        type=str,
        default="",
        help="Comma-separated feature ids (servo,wire,motor,spar). Empty = all.",
    )
    parser.add_argument("--json-params", type=str, help="JSON string with input parameters")
    parser.add_argument("--output-dir", type=str, help="Directory to save fit_test_<feature>.stl files")
    parser.add_argument("--export-stl", action="store_true", help="Export STL file")
    parser.add_argument("--servo-type", type=str, help="Servo preset name")
    parser.add_argument("--servo-tolerance", type=float, help="Servo press-fit tolerance mm")
    args, _unknown = parser.parse_known_args()
    return args


def _parse_feature_ids(raw):
    """Splits a comma-separated feature list into ids, or None for default-all."""
    text = (raw or "").strip()
    if not text:
        return None
    return [part.strip() for part in text.split(",") if part.strip()]


if __name__ == "__main__":
    cli_args = parse_cli_args()
    input_params = {}
    if cli_args.json_params:
        try:
            input_params = json.loads(cli_args.json_params)
        except Exception as exc:
            print(f"Warning: Failed to parse --json-params: {exc}", file=sys.stderr)

    if cli_args.servo_type:
        input_params["servo_type"] = cli_args.servo_type
    if cli_args.servo_tolerance is not None:
        input_params["servo_tolerance"] = cli_args.servo_tolerance

    feature_ids = _parse_feature_ids(cli_args.features)
    # Allow selecting features via JSON as well.
    if feature_ids is None and "features" in input_params:
        feature_ids = input_params.pop("features")

    build_fit_test(
        feature_ids=feature_ids,
        params=input_params,
        output_dir=cli_args.output_dir,
        export_stl=bool(cli_args.export_stl or cli_args.output_dir),
    )
