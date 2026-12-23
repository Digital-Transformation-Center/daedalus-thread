"""Headless assembly checks for wing root vs derived Ranger mount.

Places the wing root on the mount mating face with collinear spar axes and
fails if fastener axes, wire exits, or solids disagree with the shared
RootInterface contract.
"""

import argparse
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

from components.root_interface import RootInterface
from build_wing import generate_wing
from build_mount import build_mount, build_mount_solids, file_sha256, orient_shape_for_wing, SOURCE_NAME


AXIS_TOL_MM = 0.05
VOLUME_TOL_MM3 = 1.0


def _load_shape_from_step(path):
    """Imports the first solid from a STEP file."""
    shape = Part.Shape()
    shape.read(path)
    if shape.isNull():
        raise RuntimeError(f"Failed to read STEP: {path}")
    solids = shape.Solids
    if solids:
        return solids[0]
    return shape


def run_checks(output_dir=None, alternate_spar_x=55.0):
    """Builds mount + wing and validates the shared interface.

    Args:
        output_dir: Working directory for generated artifacts.
        alternate_spar_x: Second spar station used to prove alignment is driven
            by spar_x_from_le.

    Returns:
        dict: Pass/fail report.
    """
    output_dir = os.path.normpath(output_dir or os.path.join(SCRIPT_DIR, "output", "mount_integration"))
    os.makedirs(output_dir, exist_ok=True)

    source_path = os.path.join(SCRIPT_DIR, SOURCE_NAME)
    source_hash = file_sha256(source_path)

    failures = []
    reports = []

    for spar_x in (45.0, float(alternate_spar_x)):
        iface = RootInterface(
            spar_x_from_le=spar_x,
            spar_insertion_depth=150.0,
            wing_root_down_mm=3.0,
        )
        case_dir = os.path.join(output_dir, f"spar_{spar_x:.0f}")
        os.makedirs(case_dir, exist_ok=True)

        mount_result = build_mount(
            interface=iface,
            output_dir=case_dir,
            export_stl=True,
            export_step=True,
        )
        if file_sha256(source_path) != source_hash:
            failures.append("Source t1s-wing-bracket.FCStd checksum changed during mount build")

        wing_params = {
            "span": 500.0,
            "root_chord": 150.0,
            "tip_chord": 90.0,
            "sweep_deg": 12.0,
            "dihedral_deg": 1.0,
            "airfoil_path": "airfoils/NACA_2412.dat",
            "aileron_start": 0.1,
            "aileron_length_mm": 75.0,
            "aileron_chord": 0.2,
            "hinge_gap": 0.6,
            "bevel_angle": 35.0,
            "pin_dia": 2.4,
            "tab_count": 3,
            "servo_type": "HeeWing_FX5G",
            "servo_span_offset_ratio": 0.25,
            "servo_tolerance": 0.12,
            "motor_span_y": 87.5,
            "motor_protrusion": 12.0,
            "spar_x_from_le": spar_x,
            "spar_z_above_chord": 0.0,
            "spar_insertion_depth": 150.0,
            "buffer_thickness": iface.buffer_thickness,
            "wing_root_forward_mm": iface.wing_root_forward_mm,
            "wing_root_down_mm": 3.0,
        }
        wing_result = generate_wing(
            params=wing_params,
            output_dir=case_dir,
            export_step=True,
            export_stl=True,
        )

        mount_step = os.path.join(case_dir, "mount_bracket.step")
        mount_solid = _load_shape_from_step(mount_step)
        # The exported bracket is the designed clip only. A fused pad is much larger.
        if mount_solid.Volume > 14000.0:
            failures.append(
                f"spar={spar_x}: mount solid is too large "
                f"({mount_solid.Volume:.0f} mm3); expected the clip alone"
            )

        wing_doc = App.ActiveDocument
        wing_obj = wing_doc.getObject("MBSE_Parametric_Wing") if wing_doc else None
        if wing_obj is None:
            failures.append(f"spar={spar_x}: missing MBSE_Parametric_Wing after generate_wing")
            continue
        wing_solid = wing_obj.Shape.copy()

        clip_solids = build_mount_solids(interface=iface)
        mount_in_wing = orient_shape_for_wing(clip_solids["mount_shape"], iface)

        # 1) Spar bore in the wing and mount bracket, on the shared axis (4.4 mm).
        seat_x, seat_z = iface.seat_origin_wing_xz()
        wing_spar_len = iface.spar_insertion_depth - 1.0
        wing_spar_open = Part.makeCylinder(
            0.5 * 4.3,
            wing_spar_len,
            App.Vector(seat_x, 0.5, seat_z),
            App.Vector(0.0, 1.0, 0.0),
        )
        spar_overlap = wing_solid.common(wing_spar_open).Volume
        if spar_overlap > VOLUME_TOL_MM3:
            failures.append(
                f"spar={spar_x}: wing spar bore not open at 4.3 mm to "
                f"{iface.spar_insertion_depth:.1f} mm depth "
                f"(overlap={spar_overlap:.3f} mm3)"
            )
        wing_spar_closed = Part.makeCylinder(
            0.5 * 4.5,
            wing_spar_len,
            App.Vector(seat_x, 0.5, seat_z),
            App.Vector(0.0, 1.0, 0.0),
        )
        if wing_solid.common(wing_spar_closed).Volume <= VOLUME_TOL_MM3:
            failures.append(
                f"spar={spar_x}: wing spar bore is oversized (4.5 mm probe did not hit wall)"
            )

        mount_spar_open = Part.makeCylinder(
            0.5 * 4.3,
            7.5,
            App.Vector(seat_x, -8.0, seat_z),
            App.Vector(0.0, 1.0, 0.0),
        )
        mount_spar_overlap = mount_in_wing.common(mount_spar_open).Volume
        if mount_spar_overlap > VOLUME_TOL_MM3:
            failures.append(
                f"spar={spar_x}: mount bracket spar bore not open at 4.3 mm "
                f"(overlap={mount_spar_overlap:.3f} mm3)"
            )
        mount_spar_closed = Part.makeCylinder(
            0.5 * 4.5,
            7.5,
            App.Vector(seat_x, -8.0, seat_z),
            App.Vector(0.0, 1.0, 0.0),
        )
        if mount_in_wing.common(mount_spar_closed).Volume <= VOLUME_TOL_MM3:
            failures.append(
                f"spar={spar_x}: mount bracket spar bore is oversized (4.5 mm probe did not hit wall)"
            )

        # 2) Heat-set pockets in the wing (3.1 mm default diameter).
        insert_open_dia = iface.insert_od - 0.1
        insert_closed_dia = iface.insert_od + 0.1
        for i, (x_w, z_w) in enumerate(iface.m2_pattern_wing_xz()):
            insert_open = Part.makeCylinder(
                0.5 * insert_open_dia,
                iface.insert_depth - 0.4,
                App.Vector(x_w, 0.2, z_w),
                App.Vector(0.0, 1.0, 0.0),
            )
            overlap = wing_solid.common(insert_open).Volume
            if overlap > VOLUME_TOL_MM3:
                failures.append(
                    f"spar={spar_x}: insert pocket {i} not open at {insert_open_dia:.1f} mm "
                    f"(overlap={overlap:.3f} mm3)"
                )
            insert_closed = Part.makeCylinder(
                0.5 * insert_closed_dia,
                iface.insert_depth - 0.4,
                App.Vector(x_w, 0.2, z_w),
                App.Vector(0.0, 1.0, 0.0),
            )
            if wing_solid.common(insert_closed).Volume <= VOLUME_TOL_MM3:
                failures.append(
                    f"spar={spar_x}: insert pocket {i} is oversized ({insert_closed_dia:.1f} mm probe did not hit wall)"
                )
            wing_xz = iface.bracket_xz_to_wing_xz(iface.m2_pattern_bracket_xz()[i])
            err = math.hypot(wing_xz[0] - x_w, wing_xz[1] - z_w)
            if err > AXIS_TOL_MM:
                failures.append(f"spar={spar_x}: M2 pattern transform error {err:.4f} mm")

        # 3) Wire cavity is centered on the electronics slot between the 1.5 mm screws.
        slot_x, slot_z = iface.electronics_slot_center_xz()
        cav_x, cav_z = iface.cavity_center_xz()
        if abs(cav_x - slot_x) > 0.2 or abs(cav_z - slot_z) > 0.2:
            failures.append(
                f"spar={spar_x}: cavity center ({cav_x:.2f}, {cav_z:.2f}) "
                f"is not on the electronics slot ({slot_x:.2f}, {slot_z:.2f})"
            )

        mouth = iface.cavity_mouth_wing_rect()
        hole_r = 0.5 * iface.electronics_screw_dia
        past = iface.cavity_past_holes_mm
        screw_xs = [p[0] for p in iface.electronics_screw_xy]
        if iface.cavity_x_min > min(screw_xs) - hole_r - past + 0.05:
            failures.append(
                f"spar={spar_x}: cavity does not clear the forward electronics hole by {past:.0f} mm"
            )
        if iface.cavity_x_max < max(screw_xs) + hole_r + past - 0.05:
            failures.append(
                f"spar={spar_x}: cavity does not clear the aft electronics hole by {past:.0f} mm"
            )
        channels = wing_result["electronics"]["wire_channels_mm"]
        for name in ("esc_power", "esc_data", "servo"):
            x_exit = float(channels[f"{name}_root_x_mm"])
            if not (mouth["xmin"] <= x_exit <= mouth["xmax"]):
                failures.append(
                    f"spar={spar_x}: {name} root exit x={x_exit:.2f} outside cavity "
                    f"[{mouth['xmin']:.2f}, {mouth['xmax']:.2f}]"
                )
        exit_x = float(channels["esc_data_root_x_mm"])

        # Probe the bottom-opening void under the retained top skin.
        root_mount = wing_result["root_mount"]
        z_floor = float(root_mount["cavity_z_floor_mm"])
        z_ceiling = float(root_mount["cavity_z_ceiling_mm"])
        probe_z0 = z_floor + 0.5
        probe_z1 = z_ceiling - 0.5
        if probe_z1 <= probe_z0:
            failures.append(
                f"spar={spar_x}: cavity Z bounds too thin for probe "
                f"[{z_floor:.2f}, {z_ceiling:.2f}]"
            )
        else:
            cav_probe = Part.makeBox(
                max(1.0, (mouth["xmax"] - mouth["xmin"]) - 4.0),
                max(1.0, iface.cavity_depth * 0.5),
                probe_z1 - probe_z0,
                App.Vector(mouth["xmin"] + 2.0, 0.4, probe_z0),
            )
            cav_overlap = wing_solid.common(cav_probe).Volume
            if cav_overlap > VOLUME_TOL_MM3:
                failures.append(
                    f"spar={spar_x}: wing electronics cavity is not open "
                    f"(overlap={cav_overlap:.3f} mm3)"
                )

        # 4) Flipped clip sits against the root, not inside the wing.
        clash = mount_in_wing.common(wing_solid).Volume
        if clash > 20.0:
            failures.append(
                f"spar={spar_x}: clip intersects the wing (volume={clash:.3f} mm3)"
            )
        face_bb = mount_in_wing.BoundBox
        if face_bb.YMax > 0.2:
            failures.append(
                f"spar={spar_x}: clip crosses the root into the wing "
                f"(YMax={face_bb.YMax:.2f})"
            )

        # 5) M2 clearance and recessed heads pass through the clip, coaxial with the inserts.
        for i, (x_w, z_w) in enumerate(iface.m2_pattern_wing_xz()):
            clearance = Part.makeCylinder(
                0.5 * iface.m2_clearance_dia * 0.75,
                6.0,
                App.Vector(x_w, -6.5, z_w),
                App.Vector(0.0, 1.0, 0.0),
            )
            hole_fill = mount_in_wing.common(clearance).Volume
            if hole_fill > VOLUME_TOL_MM3:
                failures.append(
                    f"spar={spar_x}: M2 clearance {i} is blocked in the clip "
                    f"(overlap={hole_fill:.3f} mm3)"
                )
            # Slide a probe wider than the clearance bore until it sits in the head recess.
            recess_open = False
            for y_head in (-2.0, -4.0, -6.0, -8.0, -10.0):
                probe_cb = Part.makeCylinder(
                    0.25 * (iface.m2_clearance_dia + iface.m2_counterbore_dia),
                    1.0,
                    App.Vector(x_w, y_head, z_w),
                    App.Vector(0.0, 1.0, 0.0),
                )
                if mount_in_wing.common(probe_cb).Volume <= VOLUME_TOL_MM3:
                    recess_open = True
                    break
            if not recess_open:
                failures.append(f"spar={spar_x}: M2 head recess {i} missing in the clip")

        # 6) Electronics-interface screw holes in the mount bracket (2.0 mm diameter).
        for i, (x_b, z_b) in enumerate(iface.electronics_screw_xy):
            x_e, z_e = iface.bracket_xz_to_wing_xz((x_b, z_b))
            elec_open = Part.makeCylinder(
                0.5 * 1.9,
                6.0,
                App.Vector(x_e, -6.5, z_e),
                App.Vector(0.0, 1.0, 0.0),
            )
            elec_overlap = mount_in_wing.common(elec_open).Volume
            if elec_overlap > VOLUME_TOL_MM3:
                failures.append(
                    f"spar={spar_x}: electronics screw hole {i} not open at 1.9 mm "
                    f"(overlap={elec_overlap:.3f} mm3)"
                )
            elec_closed = Part.makeCylinder(
                0.5 * 2.1,
                6.0,
                App.Vector(x_e, -6.5, z_e),
                App.Vector(0.0, 1.0, 0.0),
            )
            if mount_in_wing.common(elec_closed).Volume <= VOLUME_TOL_MM3:
                failures.append(
                    f"spar={spar_x}: electronics screw hole {i} is oversized "
                    f"(2.1 mm probe did not hit wall)"
                )

        if clip_solids["plate_shape"] is not None:
            plate_in_wing = orient_shape_for_wing(clip_solids["plate_shape"], iface)
            plate_clash = plate_in_wing.common(wing_solid).Volume
            if plate_clash > 20.0:
                failures.append(
                    f"spar={spar_x}: fuselage plate intersects the wing "
                    f"(volume={plate_clash:.3f} mm3)"
                )
            if plate_in_wing.BoundBox.YMax > -4.0:
                failures.append(
                    f"spar={spar_x}: fuselage plate is still between the clip and the wing "
                    f"(plate YMax={plate_in_wing.BoundBox.YMax:.2f})"
                )

        reports.append(
            {
                "spar_x_from_le": spar_x,
                "mount": mount_result,
                "wing_root_exit_x_mm": exit_x,
                "cavity_mouth_wing": mouth,
                "root_mount": wing_result.get("root_mount"),
            }
        )

    # Final source integrity check
    if file_sha256(source_path) != source_hash:
        failures.append("Source t1s-wing-bracket.FCStd checksum changed after checks")

    result = {
        "status": "failed" if failures else "passed",
        "failures": failures,
        "source_sha256": source_hash,
        "cases": reports,
    }
    print("__ASSEMBLY_CHECK_JSON__:" + json.dumps(result))
    if failures:
        for msg in failures:
            sys.stderr.write("FAIL: " + msg + "\n")
        raise SystemExit(1)
    return result


def parse_cli_args():
    """Parses CLI flags for the assembly checker."""
    parser = argparse.ArgumentParser(description="Check wing/mount assembly interface")
    parser.add_argument("--output-dir", type=str, default=None)
    parser.add_argument("--alternate-spar-x", type=float, default=55.0)
    args, _unknown = parser.parse_known_args()
    return args


if __name__ == "__main__":
    cli = parse_cli_args()
    run_checks(output_dir=cli.output_dir, alternate_spar_x=cli.alternate_spar_x)
