"""Load the frozen Ranger clip and place it against the generated wing.

Opens cad/t1s-wing-bracket.FCStd read-only. The printable mount is the designed
clip with its flat wing-mounting face extended outboard, M2 clearance holes and
recessed heads, and enlarged electronics-interface screw holes, reflected so its
exterior face seats on the +Y wing. The source file is never saved.
"""

import argparse
import hashlib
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

from components.root_interface import RootInterface


SOURCE_NAME = "t1s-wing-bracket.FCStd"
OUTPUT_DOC_NAME = "t1s-wing-mount.FCStd"
CLIP_LABEL = "Clip_Bracket"
PLATE_LABEL = "Fuselage_Plate"


def file_sha256(path):
    """Returns the SHA-256 hex digest of a file."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def _find_by_label(doc, label):
    """Returns the first document object with the given Label."""
    for obj in doc.Objects:
        if getattr(obj, "Label", None) == label:
            return obj
    return None


def _shape_of(obj):
    """Returns a copied Part shape from a document object."""
    if obj is None:
        raise RuntimeError("Missing required document object")
    if not hasattr(obj, "Shape") or obj.Shape is None or obj.Shape.isNull():
        raise RuntimeError(f"Object {obj.Name} has no solid shape")
    return obj.Shape.copy()


def _wing_face_y(clip_shape, plate_shape):
    """Returns the bracket Y of the clip face that belongs against the wing.

    The fuselage-plate reference is the skin thickness on the interior side of
    the traced profile. The wing sits on the opposite side.

    Args:
        clip_shape: Designed Clip_Bracket solid.
        plate_shape: Fuselage plate reference, or None.

    Returns:
        float: Y of the wing-side face (mm).
    """
    clip_bb = clip_shape.BoundBox
    if plate_shape is None:
        return float(clip_bb.YMin)
    plate_center_y = plate_shape.BoundBox.Center.y
    if plate_center_y >= 0.0:
        return float(clip_bb.YMin)
    return float(clip_bb.YMax)


def _reflect_span(shape):
    """Returns the shape reflected through the fuselage plane (Y -> -Y).

    FreeCAD's Shape.mirror returns a new shape and leaves the receiver unchanged.

    Args:
        shape: Solid in bracket coordinates.

    Returns:
        Part.Shape: Reflected copy.
    """
    reflected = shape.mirror(App.Vector(0.0, 0.0, 0.0), App.Vector(0.0, 1.0, 0.0))
    if reflected is None:
        raise RuntimeError("Span mirror returned no shape")
    return reflected


def measure_clip_fastener_offsets(clip_shape, ahead_mm=4.0):
    """Reads the clip hooks and returns the two M2 hole centers.

    Hooks are the solids that stand off the fuselage side of the bracket (Y > 0).
    The shorter hooks are studs. The taller hooks are the wing clips.

    Args:
        clip_shape: Clip_Bracket solid in bracket coordinates.
        ahead_mm: How far ahead of the stud or clip the hole sits (mm).

    Returns:
        list: Two (x, z) centers in bracket coordinates (mm).
    """
    from components.root_interface import m2_offsets_from_clips

    features = _clip_hook_features(clip_shape)
    studs = [f for f in features if (f["z_max"] - f["z_min"]) < 6.0]
    clips = [f for f in features if (f["z_max"] - f["z_min"]) >= 6.0]
    if len(studs) < 2 or len(clips) < 2:
        raise RuntimeError(
            f"Expected two studs and two clips, found {len(studs)} studs "
            f"and {len(clips)} clips"
        )
    forward_stud = min(studs, key=lambda f: f["x_min"])
    rear_peg = max(studs, key=lambda f: f["x_min"])
    forward_clip = min(clips, key=lambda f: f["x_min"])
    rear_clip = max(clips, key=lambda f: f["x_min"])
    return m2_offsets_from_clips(
        forward_stud["x_min"],
        0.5 * (forward_clip["z_min"] + forward_clip["z_max"]),
        rear_clip["x_max"],
        rear_peg["x_min"],
        0.5 * (rear_clip["z_min"] + rear_clip["z_max"]),
        ahead_mm=ahead_mm,
    )


def _clip_hook_features(clip_shape):
    """Returns bounding boxes of the hooks that stand off the bracket wall.

    Args:
        clip_shape: Clip solid in bracket coordinates.

    Returns:
        list: Dicts with x_min, x_max, z_min, z_max for each hook.
    """
    x_start = -50.0
    x_end = 70.0
    step = 1.0
    hits = []
    x = x_start
    while x < x_end - 1e-6:
        probe = Part.makeBox(step, 10.0, 30.0, App.Vector(x, 0.8, -15.0))
        hits.append(clip_shape.common(probe).Volume > 1.0)
        x += step

    features = []
    i = 0
    n = len(hits)
    while i < n:
        if not hits[i]:
            i += 1
            continue
        j = i
        while j < n and hits[j]:
            j += 1
        x0 = x_start + (i - 1) * step
        x1 = x_start + (j + 1) * step
        hook = Part.makeBox(x1 - x0, 12.0, 40.0, App.Vector(x0, 0.4, -20.0))
        solid = clip_shape.common(hook)
        bb = solid.BoundBox
        features.append(
            {
                "x_min": float(bb.XMin),
                "x_max": float(bb.XMax),
                "z_min": float(bb.ZMin),
                "z_max": float(bb.ZMax),
            }
        )
        i = j
    return features


def _extend_wing_face(clip, y_wing, out_sign, extension_mm):
    """Extrudes the flat wing-mounting face outboard by extension_mm.

    Extruding the planar faces at y_wing preserves the spar bore, center
    electronics slot, and outer profile without modifying the source FCStd.

    Args:
        clip: Clip solid in bracket coordinates.
        y_wing: Current bracket Y coordinate of the flat wing face (mm).
        out_sign: Direction toward the wing (-1.0 or +1.0).
        extension_mm: Distance to extrude the flat face (mm).

    Returns:
        Part.Shape: Clip solid with extended wing-mounting face.
    """
    ext = float(extension_mm)
    if ext <= 1e-6:
        return clip.copy()

    wing_faces = [
        face
        for face in clip.Faces
        if abs(face.BoundBox.YMin - y_wing) < 0.05
        and abs(face.BoundBox.YMax - y_wing) < 0.05
    ]
    if not wing_faces:
        raise RuntimeError(f"No planar wing-mounting faces found at Y={y_wing:.3f}")

    vec = App.Vector(0.0, float(out_sign) * ext, 0.0)
    extended = clip.copy()
    for face in wing_faces:
        extended = extended.fuse(face.extrude(vec))
    return extended.removeSplitter()


def _drill_spar_bore(clip, iface):
    """Re-drills the through-spar bore to iface.spar_diameter.

    Args:
        clip: Clip solid in bracket coordinates (after wing-face extension).
        iface: RootInterface with spar_diameter and y_clip_outboard.

    Returns:
        Part.Shape: Clip with the through-spar bore re-drilled to
        iface.spar_diameter.
    """
    y_min = min(float(iface.y_clip_outboard), 0.0) - 1.0
    y_max = max(float(iface.y_clip_outboard), 0.0) + 1.0
    length = y_max - y_min
    radius = 0.5 * float(iface.spar_diameter)
    bore = Part.makeCylinder(
        radius,
        length,
        App.Vector(0.0, y_min, 0.0),
        App.Vector(0.0, 1.0, 0.0),
    )
    return clip.cut(bore)


def _drill_electronics_screws(clip, iface, y_wing_orig, out_sign, orig_depth_mm=5.0):
    """Expands the two electronics-interface screw holes to electronics_screw_dia.

    Starts past the extended wing face and stops at the original blind-hole
    floor so the fuselage-side wall stays intact.

    Args:
        clip: Clip solid in bracket coordinates (after any face extension).
        iface: RootInterface with electronics_screw_xy and electronics_screw_dia.
        y_wing_orig: Un-extended wing-face Y coordinate (mm).
        out_sign: Direction toward the wing (-1.0 or +1.0).
        orig_depth_mm: Original blind-hole depth from y_wing_orig (mm).

    Returns:
        Part.Shape: Clip with enlarged electronics-interface screw holes.
    """
    y_outer = float(iface.y_clip_outboard) + float(out_sign) * 1.0
    y_stop = float(y_wing_orig) - float(out_sign) * float(orig_depth_mm)
    y_min = min(y_outer, y_stop)
    length = abs(y_stop - y_outer)
    radius = 0.5 * float(iface.electronics_screw_dia)

    drilled = clip
    for x_b, z_b in iface.electronics_screw_xy:
        hole = Part.makeCylinder(
            radius,
            length,
            App.Vector(float(x_b), y_min, float(z_b)),
            App.Vector(0.0, 1.0, 0.0),
        )
        drilled = drilled.cut(hole)
    return drilled


def _drill_m2_fasteners(clip, iface):
    """Cuts M2 clearance holes and recessed heads through the clip.

    Screws enter from the fuselage side of the clip and continue into heat-set
    inserts in the wing. The counterbore opens on the face opposite the wing.

    Args:
        clip: Clip solid in bracket coordinates, before the span mirror.
        iface: RootInterface with the hole pattern and the wing-side Y.

    Returns:
        Part.Shape: Clip with two through-holes.
    """
    y_wing = float(iface.y_clip_outboard)
    # Local solid at the pattern ends near Y=0, on the fuselage side of the wing face.
    y_head = 0.0
    drilled = clip
    for x_b, z_b in iface.m2_pattern_bracket_xz():
        y0 = min(y_wing, y_head) - 1.0
        length = (y_head + 1.0) - y0
        clearance = Part.makeCylinder(
            0.5 * iface.m2_clearance_dia,
            length,
            App.Vector(x_b, y0, z_b),
            App.Vector(0.0, 1.0, 0.0),
        )
        counterbore = Part.makeCylinder(
            0.5 * iface.m2_counterbore_dia,
            iface.m2_counterbore_depth + 1.0,
            App.Vector(x_b, y_head - iface.m2_counterbore_depth, z_b),
            App.Vector(0.0, 1.0, 0.0),
        )
        drilled = drilled.cut(clearance).cut(counterbore)
    return drilled


def orient_shape_for_wing(shape, iface):
    """Copies a bracket solid into wing coordinates, seated on the root face.

    Args:
        shape: Solid in bracket coordinates.
        iface: RootInterface with the spar station and span mirror flag.

    Returns:
        Part.Shape: Solid in wing coordinates.
    """
    placed = shape.copy()
    if iface.mirror_span:
        placed = _reflect_span(placed)
    dx, dy, dz = iface.bracket_to_wing_translation()
    placed.translate(App.Vector(dx, dy, dz))
    # Hooks and fillets sit slightly proud of the main wing-side face.
    proud = float(placed.BoundBox.YMax)
    if proud > 1e-6:
        placed.translate(App.Vector(0.0, -proud, 0.0))
    return placed


def measure_source_fastener_offsets():
    """Opens the frozen clip and returns the two M2 hole centers.

    Returns:
        list: Two (x, z) centers in bracket coordinates (mm).
    """
    source_path = os.path.join(SCRIPT_DIR, SOURCE_NAME)
    active_name = App.ActiveDocument.Name if App.ActiveDocument else None
    src_doc = App.openDocument(source_path)
    try:
        clip_shape = _shape_of(_find_by_label(src_doc, CLIP_LABEL))
    finally:
        App.closeDocument(src_doc.Name)
        if active_name and active_name in App.listDocuments():
            App.setActiveDocument(active_name)
    return measure_clip_fastener_offsets(clip_shape)


def build_mount_solids(interface=None):
    """Builds mount and optional fuselage-plate solids without writing files.

    Opens the frozen Ranger clip read-only, derives the printable mount, and
    leaves the source document untouched.

    Args:
        interface: Optional RootInterface; y_clip_outboard is updated from geometry.

    Returns:
        dict: mount_shape, plate_shape, datum_shape, interface, outboard_sign,
        source_sha256.
    """
    iface = interface if interface is not None else RootInterface()
    source_path = os.path.join(SCRIPT_DIR, SOURCE_NAME)
    if not os.path.isfile(source_path):
        raise FileNotFoundError(source_path)

    source_hash_before = file_sha256(source_path)
    active_name = App.ActiveDocument.Name if App.ActiveDocument else None

    src_doc = App.openDocument(source_path)
    try:
        clip_obj = _find_by_label(src_doc, CLIP_LABEL)
        plate_obj = _find_by_label(src_doc, PLATE_LABEL)
        clip_shape = _shape_of(clip_obj)
        plate_shape = _shape_of(plate_obj) if plate_obj is not None else None
    finally:
        App.closeDocument(src_doc.Name)
        if active_name and active_name in App.listDocuments():
            App.setActiveDocument(active_name)

    if file_sha256(source_path) != source_hash_before:
        raise RuntimeError("Source bracket file changed while opening; aborting")

    y_wing_orig = _wing_face_y(clip_shape, plate_shape)
    out_sign = -1.0 if y_wing_orig <= 0.0 else 1.0
    iface.insert_offsets = measure_clip_fastener_offsets(clip_shape)
    mount = _extend_wing_face(
        clip_shape, y_wing_orig, out_sign, iface.wing_face_extension_mm
    )
    iface.y_clip_outboard = _wing_face_y(mount, plate_shape)
    mount = _drill_spar_bore(mount, iface)
    mount = _drill_m2_fasteners(mount, iface)
    mount = _drill_electronics_screws(mount, iface, y_wing_orig, out_sign)
    datum_shape = None

    if file_sha256(source_path) != source_hash_before:
        raise RuntimeError("Source bracket file was modified; expected read-only use")

    return {
        "mount_shape": mount,
        "plate_shape": plate_shape,
        "datum_shape": datum_shape,
        "interface": iface,
        "outboard_sign": out_sign,
        "source_sha256": source_hash_before,
        "source_file": source_path,
    }


def build_mount(interface=None, output_dir=None, export_stl=True, export_step=True):
    """Builds the derived mount document and optional mesh/STEP exports.

    Args:
        interface: Optional RootInterface overrides.
        output_dir: Directory for exports; defaults to SCRIPT_DIR.
        export_stl: Whether to write mount_bracket.stl under right/ and left/.
        export_step: Whether to write mount_bracket.step and mount_datums.step.

    Returns:
        dict: Build metadata including paths and interface parameters.
    """
    output_dir = os.path.normpath(output_dir or SCRIPT_DIR)
    os.makedirs(output_dir, exist_ok=True)

    solids = build_mount_solids(interface=interface)
    iface = solids["interface"]
    mount = solids["mount_shape"]
    plate_shape = solids["plate_shape"]
    out_sign = solids["outboard_sign"]

    # Printable solid is the designed clip, reflected to the generated wing.
    printable = mount.copy()
    if iface.mirror_span:
        printable = _reflect_span(printable)

    out_doc = App.newDocument("T1S_Wing_Mount")
    mount_obj = out_doc.addObject("Part::Feature", "Mount_Bracket")
    mount_obj.Shape = printable
    mount_obj.Label = "Mount_Bracket"

    if plate_shape is not None:
        plate_ref = out_doc.addObject("Part::Feature", "Fuselage_Plate_Ref")
        plate_ref.Shape = plate_shape
        plate_ref.Label = "Fuselage_Plate_Ref"
        if getattr(plate_ref, "ViewObject", None) is not None:
            plate_ref.ViewObject.Visibility = False

    out_doc.recompute()

    out_fcstd = os.path.join(output_dir, OUTPUT_DOC_NAME)
    out_doc.saveAs(out_fcstd)

    exported = [out_fcstd]
    if export_step:
        step_path = os.path.join(output_dir, "mount_bracket.step")
        Part.export([mount_obj], step_path)
        exported.append(step_path)

    if export_stl:
        try:
            from export_printables import write_mirrored_stl_pair

            # The frozen clip faces the left wing. Reflecting it through the
            # fuselage plane produces the right-wing clip. Mirroring that mesh
            # writes the native left-wing clip with the same facets.
            right_solid = _reflect_span(mount)
            exported.extend(
                write_mirrored_stl_pair(
                    right_solid,
                    output_dir,
                    "mount_bracket.stl",
                    LinearDeflection=0.05,
                    AngularDeflection=0.25,
                    Relative=False,
                )
            )
        except Exception as exc:
            sys.stderr.write(f"Warning: Failed to export mount STL: {exc}\n")

    iface_path = os.path.join(output_dir, "mount_interface.json")
    with open(iface_path, "w", encoding="utf-8") as f:
        json.dump(iface.to_dict(), f, indent=2)
    exported.append(iface_path)

    App.closeDocument(out_doc.Name)

    results = {
        "status": "success",
        "source_file": solids["source_file"],
        "source_sha256": solids["source_sha256"],
        "y_clip_outboard_mm": round(iface.y_clip_outboard, 3),
        "y_mating_face_mm": round(iface.y_mating_face, 3),
        "outboard_sign": out_sign,
        "interface": iface.to_dict(),
        "exported_files": exported,
    }
    print("__MOUNT_RESULT_JSON__:" + json.dumps(results))
    return results


def parse_cli_args():
    """Parses headless CLI flags for the mount builder."""
    parser = argparse.ArgumentParser(description="Derive printable T1S wing mount")
    parser.add_argument("--output-dir", type=str, default=None)
    parser.add_argument("--export-stl", action="store_true", default=True)
    parser.add_argument("--no-export-stl", action="store_true")
    parser.add_argument("--export-step", action="store_true", default=True)
    parser.add_argument("--no-export-step", action="store_true")
    parser.add_argument("--spar-x-from-le", type=float, default=None)
    parser.add_argument("--buffer-thickness", type=float, default=None)
    args, _unknown = parser.parse_known_args()
    return args


if __name__ == "__main__":
    cli = parse_cli_args()
    iface = RootInterface()
    if cli.spar_x_from_le is not None:
        iface.spar_x_from_le = float(cli.spar_x_from_le)
    if cli.buffer_thickness is not None:
        iface.buffer_thickness = float(cli.buffer_thickness)
    build_mount(
        interface=iface,
        output_dir=cli.output_dir,
        export_stl=not cli.no_export_stl,
        export_step=not cli.no_export_step,
    )
