"""Parametric 3D FreeCAD model for HeeWing T1-S Ranger micro-servos."""
import math

try:
    import FreeCAD as App
    import Part
except ImportError:  # Allow pure-Python geometry helpers without FreeCAD
    App = None
    Part = None

# Extra downward (-Y) clearance on the mounting ear slots to ease support removal
# while keeping the upper (+Y) locating face at the nominal servo height.
DEFAULT_EAR_BOTTOM_CLEARANCE_MM = 1.0

# Nominal physical dimensions (mm) for supported side-mounted micro-servos.
# HeeWing_FX5G represents the HeeWing FX-5G / FX-7G (7g metal-gear) sub-micro
# servo used in the HeeWing T1 / T1-S Ranger (ES9051 / ES9052MD footprint).
SERVO_SPECS = {
    "HeeWing_FX5G": {
        "body_length_x": 20.0,       # Main case length along chord (X)
        "body_height_y": 20.2,       # Main case height along span (Y), base to shoulder
        "body_thickness_z": 8.4,     # Case thickness into wing depth (Z)
        "corner_radius": 0.4,        # Outer case corner fillet radius
        "ear_span_x": 27.6,          # Total mounting ear span (3.8 mm per side)
        "ear_thickness_y": 1.6,      # Mounting ear flange thickness along Y
        "ear_y_from_base": 15.0,     # Ear center distance from servo base (-Y)
        "ear_hole_span_x": 23.6,     # Center-to-center mounting hole distance
        "ear_hole_dia": 2.0,         # Mounting screw hole diameter
        "gear_cap_length_x": 10.4,   # Stepped upper gear housing length (X)
        "gear_cap_height_y": 3.4,    # Stepped upper gear housing height (+Y)
        "spline_x_offset": 5.0,      # Output shaft offset aft (+X) from body center
        "boss_dia": 8.4,             # Primary output gear boss diameter
        "boss_protrusion_y": 3.6,    # Primary boss protrusion (+Y) beyond body_height_y
        "aux_boss_dia": 4.8,         # Secondary gear-train boss diameter
        "aux_boss_x_offset": 0.8,    # Secondary boss X offset from body center
        "aux_boss_protrusion_y": 3.0,# Secondary boss protrusion (+Y)
        "spline_dia": 6.0,           # Output spline shaft clearance diameter
        "spline_protrusion_y": 3.7,  # Spline protrusion (+Y) beyond boss face
        "wire_boot_side": "+x",      # Wire exit face ("+x" aft/right side, "-y" base)
        "wire_boot_w_x": 3.0,        # Wire strain-relief boot width along exit face
        "wire_boot_h_z": 2.2,        # Wire strain-relief boot thickness (Z)
        "wire_boot_len_y": 2.2,      # Wire boot protrusion outward from case wall
        "wire_boot_x_offset": 11.1,  # Legacy X offset (kept in sync for callers)
        "wire_boot_y_from_base": 7.0,# Wire boot center height from body base (-Y)
        "wire_width": 2.4,           # 3-pin ribbon wire width (mm)
        "wire_thickness": 0.8,       # 3-pin ribbon wire slot width (mm)
        "max_wire_length": 200.0,    # Aileron lead length budget (mm, FX-7G-180)
    },
    "SG90": {
        "body_length_x": 22.5,
        "body_height_y": 22.5,
        "body_thickness_z": 12.0,
        "corner_radius": 0.5,
        "ear_span_x": 32.0,
        "ear_thickness_y": 2.5,
        "ear_y_from_base": 16.0,
        "ear_hole_span_x": 27.5,
        "ear_hole_dia": 2.2,
        "gear_cap_length_x": 12.0,
        "gear_cap_height_y": 2.5,
        "spline_x_offset": 5.5,
        "boss_dia": 11.6,
        "boss_protrusion_y": 3.0,
        "aux_boss_dia": 5.5,
        "aux_boss_x_offset": 0.5,
        "aux_boss_protrusion_y": 2.2,
        "spline_dia": 4.8,
        "spline_protrusion_y": 3.5,
        "wire_boot_side": "-y",
        "wire_boot_w_x": 3.4,
        "wire_boot_h_z": 2.4,
        "wire_boot_len_y": 2.5,
        "wire_boot_x_offset": -9.0,
        "wire_width": 2.6,
        "wire_thickness": 0.8,
        "max_wire_length": 200.0,
    },
}


def compute_wire_boot_xy(center_x, center_y, specs):
    """Computes global (x, y) center of the wire exit boot from servo specs.

    Args:
        center_x: Chordwise servo center X (mm).
        center_y: Spanwise servo center Y (mm).
        specs: SERVO_SPECS entry dict.

    Returns:
        tuple[float, float]: Global (x, y) center of the wire exit boot.
    """
    side = specs.get("wire_boot_side", "-y")
    boot_len = float(specs["wire_boot_len_y"])
    if side == "+x":
        wx = float(center_x) + 0.5 * float(specs["body_length_x"]) + 0.5 * boot_len
        wy = (
            float(center_y)
            - 0.5 * float(specs["body_height_y"])
            + float(specs["wire_boot_y_from_base"])
        )
        return wx, wy
    wx = float(center_x) + float(specs["wire_boot_x_offset"])
    wy = float(center_y) - 0.5 * float(specs["body_height_y"]) - 0.5 * boot_len
    return wx, wy


def _make_rounded_xy_prism(x_min, x_max, y_min, y_max, z_min, z_max, radius):
    """Creates a vertical prism with rounded XY corners between z_min and z_max."""
    w = x_max - x_min
    h = y_max - y_min
    dz = z_max - z_min
    r = min(float(radius), w * 0.45, h * 0.45)
    if r <= 1e-4:
        return Part.makeBox(w, h, dz, App.Vector(x_min, y_min, z_min))

    s2 = math.sqrt(0.5)
    c = r * (1.0 - s2)
    pts = [
        App.Vector(x_min + r, y_min, z_min),
        App.Vector(x_max - r, y_min, z_min),
        App.Vector(x_max - c, y_min + c, z_min),
        App.Vector(x_max, y_min + r, z_min),
        App.Vector(x_max, y_max - r, z_min),
        App.Vector(x_max - c, y_max - c, z_min),
        App.Vector(x_max - r, y_max, z_min),
        App.Vector(x_min + r, y_max, z_min),
        App.Vector(x_min + c, y_max - c, z_min),
        App.Vector(x_min, y_max - r, z_min),
        App.Vector(x_min, y_min + r, z_min),
        App.Vector(x_min + c, y_min + c, z_min),
    ]
    edges = [
        Part.LineSegment(pts[0], pts[1]).toShape(),
        Part.Arc(pts[1], pts[2], pts[3]).toShape(),
        Part.LineSegment(pts[3], pts[4]).toShape(),
        Part.Arc(pts[4], pts[5], pts[6]).toShape(),
        Part.LineSegment(pts[6], pts[7]).toShape(),
        Part.Arc(pts[7], pts[8], pts[9]).toShape(),
        Part.LineSegment(pts[9], pts[10]).toShape(),
        Part.Arc(pts[10], pts[11], pts[0]).toShape(),
    ]
    face = Part.Face(Part.Wire(edges))
    return face.extrude(App.Vector(0, 0, dz))


def _make_y_cylinder_press_sweep(cx, y_start, length_y, cz, radius, z_top):
    """Creates a Y-axis cylinder fused with a vertical (+Z) clearance sweep.

    Below cz, the solid matches the lower semicircle of the cylinder so the
    feature seats into a curved cradle. Above cz, it sweeps straight up (+Z)
    to z_top so pressing the servo vertically (-Z) encounters zero undercuts.
    """
    cyl = Part.makeCylinder(
        radius,
        length_y,
        App.Vector(cx, y_start, cz),
        App.Vector(0, 1, 0),
    )
    sweep_h = max(0.5, z_top - cz)
    sweep_box = Part.makeBox(
        2.0 * radius,
        length_y,
        sweep_h,
        App.Vector(cx - radius, y_start, cz),
    )
    return cyl.fuse(sweep_box)


class ServoModel:
    """Builds a clean 3D FreeCAD servo solid and its press-in wing cutter."""

    def __init__(self, servo_type="HeeWing_FX5G"):
        if servo_type not in SERVO_SPECS:
            servo_type = "HeeWing_FX5G"
        self.servo_type = servo_type
        self.specs = SERVO_SPECS[servo_type]

    def get_spline_center_xy(self, center_x, center_y):
        """Returns global (x, y) of the output spline tip."""
        s = self.specs
        sx = center_x + s["spline_x_offset"]
        sy = (
            center_y
            + s["body_height_y"] / 2.0
            + s["boss_protrusion_y"]
            + s["spline_protrusion_y"]
        )
        return sx, sy

    def get_wire_boot_xy(self, center_x, center_y):
        """Returns global (x, y) center of the wire exit boot."""
        return compute_wire_boot_xy(center_x, center_y, self.specs)

    def get_gear_housing_bounds(self, center_x, center_y, tolerance=0.12):
        """Returns (x_min, x_max, y_start, y_end) for a unified gear-housing pocket.

        Encloses the stepped gear cap, primary output boss, and secondary gear
        boss in a single rectangular pocket so no thin fins, grooves, or corner-fillet
        slivers remain around the shaft.

        Args:
            center_x: Chordwise center X (mm).
            center_y: Spanwise center Y (mm).
            tolerance: Per-side friction-fit clearance (mm).

        Returns:
            tuple[float, float, float, float]: (x_min, x_max, y_start, y_end).
        """
        s = self.specs
        tol = float(tolerance)
        bx = s["body_length_x"]
        y_top_body = center_y + 0.5 * s["body_height_y"]
        y_start = y_top_body - max(1.0, s["corner_radius"] + tol + 0.5)
        y_end = y_top_body + max(
            s["gear_cap_height_y"],
            s["boss_protrusion_y"],
            s["aux_boss_protrusion_y"],
        ) + tol
        spline_x = center_x + s["spline_x_offset"]
        x_min = min(
            max(center_x - 0.5 * bx, spline_x - 0.5 * s["gear_cap_length_x"]),
            spline_x - 0.5 * s["boss_dia"],
            center_x + s["aux_boss_x_offset"] - 0.5 * s["aux_boss_dia"],
        ) - tol
        x_max = max(
            min(center_x + 0.5 * bx, spline_x + 0.5 * s["gear_cap_length_x"]),
            spline_x + 0.5 * s["boss_dia"],
            center_x + s["aux_boss_x_offset"] + 0.5 * s["aux_boss_dia"],
        ) + tol
        return x_min, x_max, y_start, y_end

    def build_nominal_solid(self, center_x, center_y, floor_z):
        """Builds the clean nominal 3D FreeCAD solid of the side-mounted servo.

        Args:
            center_x: Chordwise center X (mm).
            center_y: Spanwise center Y (mm).
            floor_z: Bottom seating Z coordinate (mm).

        Returns:
            Part.Shape: Watertight solid representing the physical servo.
        """
        s = self.specs
        bx = s["body_length_x"]
        by = s["body_height_y"]
        bz = s["body_thickness_z"]
        cz = floor_z + bz / 2.0

        # 1. Main case body with filleted corners
        body = _make_rounded_xy_prism(
            center_x - bx / 2.0,
            center_x + bx / 2.0,
            center_y - by / 2.0,
            center_y + by / 2.0,
            floor_z,
            floor_z + bz,
            s["corner_radius"],
        )

        # 2. Mounting ears (fore/aft flanges) with screw holes
        ear_y_c = center_y - by / 2.0 + s["ear_y_from_base"]
        ear_y_min = ear_y_c - s["ear_thickness_y"] / 2.0
        ear_y_max = ear_y_c + s["ear_thickness_y"] / 2.0
        ears = Part.makeBox(
            s["ear_span_x"],
            s["ear_thickness_y"],
            bz,
            App.Vector(center_x - s["ear_span_x"] / 2.0, ear_y_min, floor_z),
        )
        hole_r = s["ear_hole_dia"] / 2.0
        for sign in (-1.0, 1.0):
            hx = center_x + sign * (s["ear_hole_span_x"] / 2.0)
            hole = Part.makeCylinder(
                hole_r,
                s["ear_thickness_y"] + 1.0,
                App.Vector(hx, ear_y_min - 0.5, cz),
                App.Vector(0, 1, 0),
            )
            ears = ears.cut(hole)

        solid = body.fuse(ears)

        # 3. Stepped upper gear housing on the +Y output face
        y_top_body = center_y + by / 2.0
        spline_x = center_x + s["spline_x_offset"]
        cap_x_min = max(center_x - bx / 2.0, spline_x - s["gear_cap_length_x"] / 2.0)
        cap_x_max = min(center_x + bx / 2.0, spline_x + s["gear_cap_length_x"] / 2.0)
        gear_cap = _make_rounded_xy_prism(
            cap_x_min,
            cap_x_max,
            y_top_body - 0.5,
            y_top_body + s["gear_cap_height_y"],
            floor_z,
            floor_z + bz,
            0.3,
        )
        solid = solid.fuse(gear_cap)

        # 4. Primary output gear boss, secondary gear boss, and output spline
        boss = Part.makeCylinder(
            s["boss_dia"] / 2.0,
            s["boss_protrusion_y"] + 0.5,
            App.Vector(spline_x, y_top_body - 0.5, cz),
            App.Vector(0, 1, 0),
        )
        aux_boss = Part.makeCylinder(
            s["aux_boss_dia"] / 2.0,
            s["aux_boss_protrusion_y"] + 0.5,
            App.Vector(center_x + s["aux_boss_x_offset"], y_top_body - 0.5, cz),
            App.Vector(0, 1, 0),
        )
        spline = Part.makeCylinder(
            s["spline_dia"] / 2.0,
            s["spline_protrusion_y"] + 0.5,
            App.Vector(spline_x, y_top_body + s["boss_protrusion_y"] - 0.5, cz),
            App.Vector(0, 1, 0),
        )
        solid = solid.fuse(boss).fuse(aux_boss).fuse(spline)

        # 5. Wire exit strain-relief boot (side or base depending on servo preset)
        y_bot_body = center_y - by / 2.0
        if s.get("wire_boot_side", "-y") == "+x":
            x_right_body = center_x + bx / 2.0
            boot_y_c = y_bot_body + s["wire_boot_y_from_base"]
            boot = Part.makeBox(
                s["wire_boot_len_y"] + 0.5,
                s["wire_boot_w_x"],
                s["wire_boot_h_z"],
                App.Vector(
                    x_right_body - 0.5,
                    boot_y_c - s["wire_boot_w_x"] / 2.0,
                    cz - s["wire_boot_h_z"] / 2.0,
                ),
            )
        else:
            boot = Part.makeBox(
                s["wire_boot_w_x"],
                s["wire_boot_len_y"] + 0.5,
                s["wire_boot_h_z"],
                App.Vector(
                    center_x + s["wire_boot_x_offset"] - s["wire_boot_w_x"] / 2.0,
                    y_bot_body - s["wire_boot_len_y"],
                    cz - s["wire_boot_h_z"] / 2.0,
                ),
            )
        solid = solid.fuse(boot)
        return solid

    def build_press_cutter_solid(
        self,
        center_x,
        center_y,
        floor_z,
        top_z,
        tolerance=0.12,
        spline_y_end=None,
        include_spline=True,
        ear_bottom_clearance_mm=DEFAULT_EAR_BOTTOM_CLEARANCE_MM,
    ):
        """Builds a zero-undercut press-in (-Z) cutter derived from the servo model.

        Every feature is expanded by `tolerance` per side for a fine friction fit
        and swept vertically upward (+Z) to `top_z` so the servo can be pressed
        straight down into the wing surface without overhanging skin interference.

        Args:
            center_x: Chordwise center X (mm).
            center_y: Spanwise center Y (mm).
            floor_z: Bottom seating Z coordinate (mm).
            top_z: Upper Z bound above the local wing skin (mm).
            tolerance: Per-side friction-fit clearance (mm).
            spline_y_end: Optional outboard Y limit for a flat-bottomed spline
                clearance channel (e.g., flush with the outer arm-slot edge).
            include_spline: Whether to include the output spline sweep.
            ear_bottom_clearance_mm: Extra clearance added only to the bottom (-Y)
                face of the mounting ear slots for support removal (mm).

        Returns:
            Part.Shape: Solid boolean cutter for the wing surface.

        Raises:
            ValueError: If ear_bottom_clearance_mm is negative.
        """
        ear_bot_clr = float(ear_bottom_clearance_mm)
        if ear_bot_clr < 0.0:
            raise ValueError(
                f"ear_bottom_clearance_mm must be non-negative, got {ear_bottom_clearance_mm}"
            )
        s = self.specs
        tol = float(tolerance)
        bx = s["body_length_x"]
        by = s["body_height_y"]
        bz = s["body_thickness_z"]
        cz = floor_z + bz / 2.0
        seat_z = floor_z - tol

        # 1. Main body press-in sweep
        body_cut = _make_rounded_xy_prism(
            center_x - bx / 2.0 - tol,
            center_x + bx / 2.0 + tol,
            center_y - by / 2.0 - tol,
            center_y + by / 2.0 + tol,
            seat_z,
            top_z,
            s["corner_radius"] + tol,
        )

        # 2. Mounting ear slots swept to top_z (solid ears without screw-hole islands
        #    so the ears press cleanly into recessed shoulder pockets). Extend only
        #    the bottom (-Y) face downward for easier support removal while keeping
        #    the top (+Y) locating face at the nominal height.
        ear_y_c = center_y - by / 2.0 + s["ear_y_from_base"]
        ear_y_max = ear_y_c + s["ear_thickness_y"] / 2.0 + tol
        ear_y_min = ear_y_c - s["ear_thickness_y"] / 2.0 - tol - ear_bot_clr
        ears_cut = Part.makeBox(
            s["ear_span_x"] + 2.0 * tol,
            ear_y_max - ear_y_min,
            top_z - seat_z,
            App.Vector(
                center_x - s["ear_span_x"] / 2.0 - tol,
                ear_y_min,
                seat_z,
            ),
        )
        cutter = body_cut.fuse(ears_cut)

        # 3. Unified rectangular gear housing + boss pocket (eliminates corner-fillet
        #    slivers, boss grooves, and thin aux-boss fins around the shaft)
        y_top_body = center_y + by / 2.0
        spline_x = center_x + s["spline_x_offset"]
        gh_x_min, gh_x_max, gh_y_start, gh_y_end = self.get_gear_housing_bounds(
            center_x, center_y, tolerance=tol
        )
        gear_housing_cut = Part.makeBox(
            gh_x_max - gh_x_min,
            gh_y_end - gh_y_start,
            top_z - seat_z,
            App.Vector(gh_x_min, gh_y_start, seat_z),
        )
        cutter = cutter.fuse(gear_housing_cut)

        # 4. Output spline press-sweep (omitted when angled arm cutout owns this zone)
        if include_spline:
            spline_y_start = y_top_body + s["boss_protrusion_y"] - 0.5
            if spline_y_end is not None:
                shaft_w = s["spline_dia"] + 2.0 * tol
                spline_cut = Part.makeBox(
                    shaft_w,
                    float(spline_y_end) - spline_y_start,
                    top_z - seat_z,
                    App.Vector(spline_x - shaft_w / 2.0, spline_y_start, seat_z),
                )
            else:
                spline_cut = _make_y_cylinder_press_sweep(
                    spline_x,
                    spline_y_start,
                    s["spline_protrusion_y"] + 0.5 + tol,
                    cz,
                    s["spline_dia"] / 2.0 + tol,
                    top_z,
                )
            cutter = cutter.fuse(spline_cut)

        # 5. Wire exit boot press-sweep (floor at boot bottom, swept up to top_z)
        y_bot_body = center_y - by / 2.0
        boot_z_min = cz - s["wire_boot_h_z"] / 2.0 - tol
        if s.get("wire_boot_side", "-y") == "+x":
            x_right_body = center_x + bx / 2.0
            boot_y_c = y_bot_body + s["wire_boot_y_from_base"]
            boot_cut = Part.makeBox(
                s["wire_boot_len_y"] + 0.5 + tol,
                s["wire_boot_w_x"] + 2.0 * tol,
                top_z - boot_z_min,
                App.Vector(
                    x_right_body - 0.5,
                    boot_y_c - s["wire_boot_w_x"] / 2.0 - tol,
                    boot_z_min,
                ),
            )
        else:
            boot_cut = Part.makeBox(
                s["wire_boot_w_x"] + 2.0 * tol,
                s["wire_boot_len_y"] + 0.5 + tol,
                top_z - boot_z_min,
                App.Vector(
                    center_x + s["wire_boot_x_offset"] - s["wire_boot_w_x"] / 2.0 - tol,
                    y_bot_body - s["wire_boot_len_y"] - tol,
                    boot_z_min,
                ),
            )
        return cutter.fuse(boot_cut).removeSplitter()

    def export_reference_step(self, step_path):
        """Exports the nominal servo solid centered at the origin to a STEP file."""
        solid = self.build_nominal_solid(0.0, 0.0, 0.0)
        solid.exportStep(step_path)
        return step_path
