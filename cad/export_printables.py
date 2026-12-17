"""STL and STEP exports for printable wing sections and the T1-S mount."""
import os
import sys

# Section booleans stall the MaxLength mesher, so sections use deflection.
SECTION_MESH_KWARGS = {
    "LinearDeflection": 0.2,
    "AngularDeflection": 0.4,
    "Relative": False,
}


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
        **mesh_kwargs: Keyword arguments forwarded to MeshPart.meshFromShape.

    Returns:
        list: Absolute paths of the right and left STL files.
    """
    import MeshPart

    right_dir = os.path.join(output_dir, "right")
    left_dir = os.path.join(output_dir, "left")
    os.makedirs(right_dir, exist_ok=True)
    os.makedirs(left_dir, exist_ok=True)

    mesh = MeshPart.meshFromShape(Shape=shape, **mesh_kwargs)
    right_path = os.path.join(right_dir, filename)
    mesh.write(right_path)

    left_mesh = mesh.copy()
    left_mesh.transform(_span_mirror_matrix())
    left_mesh.flipNormals()
    left_path = os.path.join(left_dir, filename)
    left_mesh.write(left_path)
    return [right_path, left_path]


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
    del saddle_half_width  # Planner owns the saddle width used for cut clearance.
    exported = []
    section_meta = None
    mount_meta = None

    if export_sections:
        from components.wing_sections import WingSectionPlanner

        def hinge_x_at(y_station):
            leading_edge = wing_geom.get_le_position(y_station)
            chord = wing_geom.get_chord_at(y_station)
            return leading_edge.x + chord * (1.0 - float(aileron_chord_ratio))

        planner = WingSectionPlanner(max_segment_mm=max_segment_mm)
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
        )
        for index, shape in enumerate(built["section_shapes"], start=1):
            exported.extend(
                write_mirrored_stl_pair(
                    shape,
                    output_dir,
                    f"wing_section_{index:02d}.stl",
                    **SECTION_MESH_KWARGS,
                )
            )
        for index, shape in enumerate(built["aileron_shapes"], start=1):
            exported.extend(
                write_mirrored_stl_pair(
                    shape,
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
        section_meta = {
            "stations": built.get("stations"),
            "aileron_stations": built.get("aileron_stations"),
            "warning": built.get("warning"),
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
