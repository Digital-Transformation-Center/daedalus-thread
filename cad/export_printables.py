"""STL and STEP exports for printable wing sections and the T1-S mount."""
import os
import sys

# Standard OCCT tessellation settings for all printable STL exports.
# LinearDeflection (mm) bounds chordal error on airfoil surfaces while
# AngularDeflection (rad, ~5.7 deg) keeps fillets, shafts, and pin bores
# smooth without MEFISTO_2D (MaxLength) faceting or dropped faces.
STL_MESH_KWARGS = {
    "LinearDeflection": 0.05,
    "AngularDeflection": 0.10,
    "Relative": False,
}

# Alias kept for callers that import SECTION_MESH_KWARGS directly.
SECTION_MESH_KWARGS = STL_MESH_KWARGS


def _span_mirror_matrix():
    """Returns the XZ-plane reflection that turns +Y into -Y."""
    import FreeCAD as App

    return App.Matrix(
        1, 0, 0, 0,
        0, -1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1,
    )


def write_mirrored_stl_pair(shape, output_dir, filename, **mesh_kwargs):
    """Writes a right-wing STL and its left-wing mirror.

    The source solid is the +Y (right) wing. The mesh is tessellated once,
    written under right/, then reflected through the fuselage plane. A
    reflection reverses triangle winding, so normals are flipped before the
    left/ file is written.

    Args:
        shape: Solid or compound to mesh.
        output_dir: Parent directory. Files land in right/ and left/.
        filename: STL file name, identical in both side directories.
        **mesh_kwargs: Optional overrides forwarded to MeshPart.meshFromShape.
            Defaults to STL_MESH_KWARGS when omitted.

    Returns:
        list: Absolute paths of the right and left STL files.
    """
    import MeshPart

    right_dir = os.path.join(output_dir, "right")
    left_dir = os.path.join(output_dir, "left")
    os.makedirs(right_dir, exist_ok=True)
    os.makedirs(left_dir, exist_ok=True)

    options = mesh_kwargs if mesh_kwargs else STL_MESH_KWARGS
    mesh = MeshPart.meshFromShape(Shape=shape, **options)
    right_path = os.path.join(right_dir, filename)
    mesh.write(right_path)

    left_mesh = mesh.copy()
    left_mesh.transform(_span_mirror_matrix())
    left_mesh.flipNormals()
    left_path = os.path.join(left_dir, filename)
    left_mesh.write(left_path)
    return [right_path, left_path]


def write_vertical_print_stl_pair(
    shape, output_dir, filename, print_direction="+y", **mesh_kwargs
):
    """Orients a +Y wing section onto Z = 0 and writes right/ and left/ STLs.

    Args:
        shape: +Y wing section Part.Shape in aircraft coordinates.
        output_dir: Parent directory. Files land in right/ and left/.
        filename: STL file name, identical in both side directories.
        print_direction: "+y" (inboard face down) or "-y" (outboard/tip face down).
        **mesh_kwargs: Optional overrides forwarded to MeshPart.meshFromShape.

    Returns:
        list: Absolute paths of the right and left STL files.
    """
    import MeshPart
    from components.wing_structure import (
        mirror_vertical_print_mesh,
        orient_for_vertical_print,
    )

    right_dir = os.path.join(output_dir, "right")
    left_dir = os.path.join(output_dir, "left")
    os.makedirs(right_dir, exist_ok=True)
    os.makedirs(left_dir, exist_ok=True)

    options = mesh_kwargs if mesh_kwargs else STL_MESH_KWARGS
    right_solid = orient_for_vertical_print(shape, print_direction=print_direction)
    mesh = MeshPart.meshFromShape(Shape=right_solid, **options)
    right_path = os.path.join(right_dir, filename)
    mesh.write(right_path)

    left_mesh = mirror_vertical_print_mesh(mesh)
    left_path = os.path.join(left_dir, filename)
    left_mesh.write(left_path)
    return [right_path, left_path]


def write_flat_print_stl_pair(shape, output_dir, filename, **mesh_kwargs):
    """Writes a flat-oriented (Z = 0) part and its YZ-mirrored left twin.

    Args:
        shape: Part.Shape already oriented with its print base on Z = 0.
        output_dir: Parent directory. Files land in right/ and left/.
        filename: STL file name, identical in both side directories.
        **mesh_kwargs: Optional overrides forwarded to MeshPart.meshFromShape.

    Returns:
        list: Absolute paths of the right and left STL files.
    """
    import FreeCAD as App
    import MeshPart
    from components.wing_structure import mirror_vertical_print_mesh

    right_dir = os.path.join(output_dir, "right")
    left_dir = os.path.join(output_dir, "left")
    os.makedirs(right_dir, exist_ok=True)
    os.makedirs(left_dir, exist_ok=True)

    bb = shape.BoundBox
    seated = shape.translate(App.Vector(-bb.XMin, -bb.YMin, -bb.ZMin))
    options = mesh_kwargs if mesh_kwargs else STL_MESH_KWARGS
    mesh = MeshPart.meshFromShape(Shape=seated, **options)
    right_path = os.path.join(right_dir, filename)
    mesh.write(right_path)

    left_mesh = mirror_vertical_print_mesh(mesh)
    left_path = os.path.join(left_dir, filename)
    left_mesh.write(left_path)
    return [right_path, left_path]


def _write_print_guide(output_dir, section_details, aileron_meta, has_servo_tray):
    """Writes a slicer print_guide.json alongside the exported STL kit."""
    import json
    from components.wing_structure import DEFAULT_SLICE_GAP_CLOSING_RADIUS_MM

    parts = []
    for sec in section_details:
        if sec["material"] == "PLA/PETG":
            parts.append(
                {
                    "file": sec["file"],
                    "material": "PLA or PETG",
                    "orientation": "Root face down (Z = 0), span along +Z",
                    "wall_loops": 2,
                    "infill_density_pct": 5,
                    "infill_pattern": "gyroid",
                    "supports": "tree (build plate only)",
                    "estimated_mass_g": sec["estimated_mass_g"],
                }
            )
        else:
            sec_dir = sec.get("print_direction", "+y")
            orientation = (
                "Outboard/tip face down (Z = 0), inverted span along +Z (auto-flipped for square aileron bay)"
                if sec_dir == "-y"
                else "Inboard cut face down (Z = 0), span along +Z"
            )
            parts.append(
                {
                    "file": sec["file"],
                    "material": "LW-PLA / Aero PLA",
                    "print_direction": sec_dir,
                    "orientation": orientation,
                    "wall_loops": 1,
                    "infill_density_pct": 0,
                    "top_shell_layers": 0,
                    "bottom_shell_layers": 0,
                    "line_width_mm": 0.45,
                    "slice_gap_closing_radius_mm": DEFAULT_SLICE_GAP_CLOSING_RADIUS_MM,
                    "spiral_vase_mode": bool(sec.get("single_loop_ok", False)),
                    "seam_position": "back",
                    "supports": "none",
                    "estimated_mass_g": sec["estimated_mass_g"],
                }
            )

    parts.append(
        {
            "file": "wing_aileron_01.stl",
            "material": "LW-PLA / Aero PLA",
            "orientation": "Inboard end down (Z = 0), span along +Z",
            "wall_loops": 1,
            "infill_density_pct": 0,
            "top_shell_layers": 0,
            "bottom_shell_layers": 0,
            "line_width_mm": 0.45,
            "slice_gap_closing_radius_mm": DEFAULT_SLICE_GAP_CLOSING_RADIUS_MM,
            "supports": "none",
            "estimated_mass_g": aileron_meta.get("estimated_mass_g", 0.0),
        }
    )
    if has_servo_tray:
        parts.append(
            {
                "file": "servo_tray.stl",
                "material": "PLA or PETG",
                "orientation": "Flat floor down (Z = 0), opening up",
                "wall_loops": 2,
                "infill_density_pct": 20,
                "supports": "none",
            }
        )
    for hard_file in ("motor_mount_top.stl", "motor_mount_bottom.stl", "aileron_horn.stl", "mount_bracket.stl"):
        parts.append(
            {
                "file": hard_file,
                "material": "PLA or PETG",
                "wall_loops": 3,
                "infill_density_pct": 25,
                "supports": "none",
            }
        )

    guide_path = os.path.join(output_dir, "print_guide.json")
    with open(guide_path, "w", encoding="utf-8") as handle:
        json.dump({"parts": parts}, handle, indent=2)
    return guide_path


def export_sections_and_mount(
    output_dir,
    export_sections,
    export_mount,
    wing_solid,
    aileron_solid,
    wing_geom,
    motor_y,
    servo_y,
    servo_specs,
    aileron_y_start,
    aileron_y_end,
    tab_count,
    aileron_chord_ratio,
    saddle_half_width,
    max_segment_mm,
    root_interface,
    spar_x=None,
    spar_diameter=0.0,
    spar_insertion_depth=0.0,
    power_pod_split=True,
    aero_structure=True,
    orient_sections_for_print=True,
    servo_tray_printable=None,
    slit_width_mm=None,
):
    """Writes printable section meshes and the derived Ranger clip mount.

    Section, aileron, and joiner STLs are written under output_dir/right and
    output_dir/left. The left files are the span mirror of the right wing.

    Args:
        output_dir: Directory for exported files.
        export_sections: When True, slice the wing and write section STLs.
        export_mount: When True, write the T1-S mount STL, STEP, and interface JSON.
        wing_solid: Half-wing solid after pockets and the root bore.
        aileron_solid: Aileron solid.
        wing_geom: WingGeometry used to place joiners.
        motor_y: Motor saddle center along span (mm).
        servo_y: Servo pocket center along span (mm).
        servo_specs: Servo dimension dict.
        aileron_y_start: Aileron inboard Y (mm).
        aileron_y_end: Aileron outboard Y (mm).
        tab_count: Hinge tab count.
        aileron_chord_ratio: Aileron chord as a fraction of local chord.
        saddle_half_width: Motor saddle half-width (mm). Kept for callers; the
            planner reads its own saddle width.
        max_segment_mm: Maximum printable segment length (mm).
        root_interface: RootInterface shared with the wing bore.

    Returns:
        dict: exported_files, sections metadata, and mount metadata.
    """
    exported = []
    section_meta = None
    mount_meta = None

    if export_sections:
        from components.wing_sections import WingSectionPlanner

        def hinge_x_at(y_station):
            leading_edge = wing_geom.get_le_position(y_station)
            chord = wing_geom.get_chord_at(y_station)
            return leading_edge.x + chord * (1.0 - float(aileron_chord_ratio))

        planner = WingSectionPlanner(
            max_segment_mm=max_segment_mm,
            saddle_half_width=saddle_half_width,
            power_pod_split=power_pod_split,
        )
        built = planner.build(
            wing_solid=wing_solid,
            aileron_solid=aileron_solid,
            wing_geom=wing_geom,
            motor_y=motor_y,
            servo_y=servo_y,
            servo_specs=servo_specs,
            aileron_y_start=aileron_y_start,
            aileron_y_end=aileron_y_end,
            tab_count=int(tab_count),
            aileron_hinge_x_fn=hinge_x_at,
            spar_x=spar_x,
            spar_diameter=spar_diameter,
            spar_insertion_depth=spar_insertion_depth,
        )
        section_details = []
        stations = built.get("stations") or []
        section_directions = built.get("section_directions") or ["+y"] * len(
            built["section_shapes"]
        )
        section_shapes = list(built["section_shapes"])

        if aero_structure:
            from components.wing_structure import (
                ContinuousPathWingStructure,
                DEFAULT_SLIT_WIDTH_MM,
                apply_aileron_continuous_path,
                estimate_continuous_path_mass_g,
                orient_for_vertical_print,
                verify_single_loop_slices,
            )

            resolved_slit_width = (
                DEFAULT_SLIT_WIDTH_MM if slit_width_mm is None else float(slit_width_mm)
            )

        for index, shape in enumerate(section_shapes, start=1):
            y0 = stations[index - 1] if index - 1 < len(stations) else 0.0
            y1 = stations[index] if index < len(stations) else wing_geom.half_span
            sec_dir = (
                section_directions[index - 1]
                if index - 1 < len(section_directions)
                else "+y"
            )
            sec_span = max(0.0, y1 - y0)
            is_power_pod = (index == 1) and (y1 <= motor_y + saddle_half_width + 1.0)
            sec_shape = shape
            sec_detail = {
                "file": f"wing_section_{index:02d}.stl",
                "y_start_mm": round(y0, 2),
                "y_end_mm": round(y1, 2),
                "span_mm": round(sec_span, 2),
                "print_direction": sec_dir,
                "material": "PLA/PETG" if is_power_pod else "LW-PLA",
            }

            if aero_structure and is_power_pod:
                # 0.62 mm effective PLA/PETG outer wall + 5% gyroid infill (1.24 g/cm^3).
                mean_c_pod = 0.5 * (
                    wing_geom.get_chord_at(y0) + wing_geom.get_chord_at(y1)
                )
                outer_skin_area = 2.05 * mean_c_pod * sec_span
                pod_mass = (
                    outer_skin_area * 0.62 * 1.24 / 1000.0
                    + float(sec_shape.Volume) * 0.05 * 1.24 / 1000.0
                )
                sec_detail["estimated_mass_g"] = round(pod_mass, 2)
            elif aero_structure:
                overlaps_aileron = (y1 > aileron_y_start + 1e-3) and (
                    y0 < aileron_y_end - 1e-3
                )
                has_root_spar = y0 < float(spar_insertion_depth) - 1e-3
                has_servo = y0 - 1e-3 <= float(servo_y) <= y1 + 1e-3
                struct_gen = ContinuousPathWingStructure(
                    slit_width_mm=resolved_slit_width,
                    spar_diameter_mm=0.0 if has_root_spar else float(spar_diameter),
                    wire_chase_mm=10.0 if has_servo else 0.0,
                    include_aft_web=not overlaps_aileron,
                    include_dbox_ribs=not has_root_spar,
                )
                try:
                    cand_shape, struct_meta = struct_gen.apply_to_section(
                        sec_shape, wing_geom, y0, y1
                    )
                    if cand_shape.isValid() and len(cand_shape.Solids) == 1:
                        sec_shape = cand_shape
                        sec_detail["structure"] = struct_meta
                    else:
                        sys.stderr.write(
                            f"Warning: Section {index} structure returned invalid/multi-solid; keeping raw section.\n"
                        )
                except Exception as exc:
                    sys.stderr.write(
                        f"Warning: Section {index} structure failed ({exc}); keeping raw section.\n"
                    )

                is_pure_bay = not has_servo and not overlaps_aileron and not has_root_spar
                if is_pure_bay and sec_span > 6.0:
                    oriented = orient_for_vertical_print(
                        sec_shape, print_direction=sec_dir
                    )
                    slc = verify_single_loop_slices(
                        oriented,
                        axis="z",
                        num_slices=6,
                        offset_line_widths_mm=(0.45,),
                    )
                    sec_detail["single_loop_ok"] = slc["all_single_loop"]
                    sec_detail["mean_perimeter_mm"] = slc["mean_perimeter_mm"]
                    sec_detail["estimated_mass_g"] = estimate_continuous_path_mass_g(
                        slc["mean_perimeter_mm"], sec_span
                    )
                else:
                    mean_c = 0.5 * (
                        wing_geom.get_chord_at(y0) + wing_geom.get_chord_at(y1)
                    )
                    approx_perim = 3.6 * mean_c
                    sec_detail["single_loop_ok"] = False
                    sec_detail["estimated_mass_g"] = estimate_continuous_path_mass_g(
                        approx_perim, sec_span
                    )
            else:
                sec_detail["estimated_mass_g"] = round(
                    float(sec_shape.Volume) * 0.000085, 2
                )

            section_details.append(sec_detail)
            if orient_sections_for_print:
                exported.extend(
                    write_vertical_print_stl_pair(
                        sec_shape,
                        output_dir,
                        f"wing_section_{index:02d}.stl",
                        print_direction=sec_dir,
                        **SECTION_MESH_KWARGS,
                    )
                )
            else:
                exported.extend(
                    write_mirrored_stl_pair(
                        sec_shape,
                        output_dir,
                        f"wing_section_{index:02d}.stl",
                        **SECTION_MESH_KWARGS,
                    )
                )

        aileron_meta = {"estimated_mass_g": 0.0}
        for index, shape in enumerate(built["aileron_shapes"], start=1):
            ail_shape = shape
            if aero_structure and index == 1:
                ail_shape, ail_struct_meta = apply_aileron_continuous_path(
                    ail_shape,
                    wing_geom,
                    aileron_y_start,
                    aileron_y_end,
                    aileron_chord_ratio,
                    slit_width_mm=resolved_slit_width,
                )
                aileron_meta["structure"] = ail_struct_meta
                ail_len = max(0.0, aileron_y_end - aileron_y_start)
                mean_ail_c = (
                    0.5
                    * (
                        wing_geom.get_chord_at(aileron_y_start)
                        + wing_geom.get_chord_at(aileron_y_end)
                    )
                    * float(aileron_chord_ratio)
                )
                aileron_meta["estimated_mass_g"] = estimate_continuous_path_mass_g(
                    3.0 * mean_ail_c, ail_len
                )
            writer = (
                write_vertical_print_stl_pair
                if orient_sections_for_print
                else write_mirrored_stl_pair
            )
            exported.extend(
                writer(
                    ail_shape,
                    output_dir,
                    f"wing_aileron_{index:02d}.stl",
                    **SECTION_MESH_KWARGS,
                )
            )

        for index, shape in enumerate(built["joiner_shapes"], start=1):
            if shape is None:
                continue
            exported.extend(
                write_mirrored_stl_pair(
                    shape,
                    output_dir,
                    f"wing_joiner_{index:02d}.stl",
                    **SECTION_MESH_KWARGS,
                )
            )

        if servo_tray_printable is not None:
            exported.extend(
                write_flat_print_stl_pair(
                    servo_tray_printable,
                    output_dir,
                    "servo_tray.stl",
                    **SECTION_MESH_KWARGS,
                )
            )

        if aero_structure:
            exported.append(
                _write_print_guide(
                    output_dir,
                    section_details,
                    aileron_meta,
                    has_servo_tray=servo_tray_printable is not None,
                )
            )

        section_meta = {
            "stations": built.get("stations"),
            "section_directions": section_directions,
            "needs_aileron_outboard_roof": built.get("needs_aileron_outboard_roof"),
            "aileron_stations": built.get("aileron_stations"),
            "warning": built.get("warning"),
            "section_details": section_details,
            "aileron_detail": aileron_meta,
        }

    if export_mount:
        from build_mount import build_mount

        try:
            mount_meta = build_mount(
                interface=root_interface,
                output_dir=output_dir,
                export_stl=True,
                export_step=True,
            )
            exported.extend(mount_meta.get("exported_files", []))
        except Exception as exc:
            sys.stderr.write(f"Warning: Failed to export T1-S mount: {exc}\n")
            mount_meta = {"status": "failed", "error": str(exc)}

    return {
        "exported_files": exported,
        "sections": section_meta,
        "mount": mount_meta,
    }
