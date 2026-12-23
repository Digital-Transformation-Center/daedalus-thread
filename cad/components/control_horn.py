"""Standalone glue-in aileron control horn blade with flush inset base."""
import FreeCAD as App
import Part

from components.servo_pocket import _build_skin_basis, _fit_plane_lsq

# Control horn geometry defaults (mm).
HORN_HEIGHT_MM = 15.0
HORN_BLADE_THICKNESS_MM = 2.0
HORN_HOLE_DIA_MM = 2.0
HORN_HOLE_FROM_FRONT_MM = 3.0
HORN_HOLE_HEIGHTS_MM = (3.0, 6.0, 9.0, 12.0)
HORN_BASE_LENGTH_MM = 12.0
HORN_BASE_WIDTH_MM = 8.0
HORN_BASE_THICKNESS_MM = 1.2
HORN_POCKET_CLEARANCE_MM = 0.15
HORN_ARM_GAP_MM = 3.0
HORN_MIN_BOTTOM_SKIN_MM = 0.6


class AileronControlHorn:
    """Generates a glue-in aileron control horn and its flush inset pocket."""

    def __init__(
        self,
        blade_height=HORN_HEIGHT_MM,
        blade_thickness=HORN_BLADE_THICKNESS_MM,
        hole_dia=HORN_HOLE_DIA_MM,
        hole_from_front=HORN_HOLE_FROM_FRONT_MM,
        hole_heights=HORN_HOLE_HEIGHTS_MM,
        base_length=HORN_BASE_LENGTH_MM,
        base_width=HORN_BASE_WIDTH_MM,
        base_thickness=HORN_BASE_THICKNESS_MM,
        pocket_clearance=HORN_POCKET_CLEARANCE_MM,
        arm_gap=HORN_ARM_GAP_MM,
    ):
        """Stores control horn dimensions and glue clearances.

        Args:
            blade_height: Blade protrusion above the flush base top (mm).
            blade_thickness: Blade thickness along spanwise Y (mm).
            hole_dia: Linkage hole diameter (mm).
            hole_from_front: Hole center inset from the servo-facing edge (mm).
            hole_heights: Sequence of hole Z heights above the base top (mm).
            base_length: Flush inset base chordwise length (mm).
            base_width: Flush inset base spanwise width (mm).
            base_thickness: Nominal flush inset base thickness (mm).
            pocket_clearance: Per-side lateral glue clearance in the pocket (mm).
            arm_gap: Face-to-face spanwise gap from the servo arm (mm).
        """
        self.blade_height = float(blade_height)
        self.blade_thickness = float(blade_thickness)
        self.hole_dia = float(hole_dia)
        self.hole_from_front = float(hole_from_front)
        self.hole_heights = tuple(float(h) for h in hole_heights)
        self.base_length = float(base_length)
        self.base_width = float(base_width)
        self.base_thickness = float(base_thickness)
        self.pocket_clearance = float(pocket_clearance)
        self.arm_gap = float(arm_gap)

    def _compute_aileron_skin_frame(self, x_center, y_center, base_len, wing_geom):
        """Computes a rigid upper-skin frame and safe base thickness for the aileron.

        Args:
            x_center: Chordwise center of the base (mm).
            y_center: Spanwise center of the horn and base (mm).
            base_len: Effective chordwise base length (mm).
            wing_geom: WingGeometry instance.

        Returns:
            dict: Transformation matrix, local Z surface, max upper Z, and base thickness.
        """
        half_len = 0.5 * base_len
        half_w = 0.5 * self.base_width
        samples = []
        for dx in (-half_len, 0.0, half_len):
            for dy in (-half_w, 0.0, half_w):
                zb, zt = wing_geom.get_surface_z(x_center + dx, y_center + dy)
                samples.append((dx, dy, zb, zt))

        a_top, b_top, c_top = _fit_plane_lsq(
            [(dx, dy, zt) for dx, dy, _, zt in samples]
        )
        u_x, u_y, u_z = _build_skin_basis(a_top, b_top)
        projs = [
            dx * u_z.x + dy * u_z.y + (zt - c_top) * u_z.z
            for dx, dy, _, zt in samples
        ]
        local_z_surface = min(projs)
        local_z_top_max = max(projs)

        mat = App.Matrix(
            u_x.x, u_y.x, u_z.x, x_center,
            u_x.y, u_y.y, u_z.y, y_center,
            u_x.z, u_y.z, u_z.z, c_top,
            0.0,   0.0,   0.0,   1.0,
        )

        # Keep at least HORN_MIN_BOTTOM_SKIN_MM under all 4 base corners.
        eff_base_t = self.base_thickness
        clr = self.pocket_clearance
        min_bot_z = float("inf")
        for lx in (-half_len - clr, half_len + clr):
            for ly in (-half_w - clr, half_w + clr):
                gpt = mat.multiply(App.Vector(lx, ly, local_z_surface))
                zb, _ = wing_geom.get_surface_z(gpt.x, gpt.y)
                min_bot_z = min(min_bot_z, gpt.z - zb)
        if min_bot_z - eff_base_t < HORN_MIN_BOTTOM_SKIN_MM:
            eff_base_t = max(
                HORN_MIN_BOTTOM_SKIN_MM, min_bot_z - HORN_MIN_BOTTOM_SKIN_MM
            )

        return {
            "matrix": mat,
            "local_z_surface": local_z_surface,
            "local_z_top_max": local_z_top_max,
            "eff_base_thickness": eff_base_t,
        }

    def _build_local_horn(self, base_len, base_t, local_z_surface):
        """Builds the control horn solid in the local skin-aligned frame."""
        half_len = 0.5 * base_len
        half_w = 0.5 * self.base_width
        base = Part.makeBox(
            base_len,
            self.base_width,
            base_t,
            App.Vector(-half_len, -half_w, local_z_surface - base_t),
        )

        lx_front = -half_len
        lx_back = half_len
        lx_hole = lx_front + self.hole_from_front
        top_r = self.hole_from_front
        y0 = -0.5 * self.blade_thickness
        # Overlap halfway into the base so the blade fuses without coplanar seams.
        z_base_ovl = local_z_surface - 0.5 * base_t
        z_arc_c = local_z_surface + self.blade_height - top_r

        p_bl = App.Vector(lx_front, y0, z_base_ovl)
        p_br = App.Vector(lx_back, y0, z_base_ovl)
        p_aft_base = App.Vector(lx_back, y0, local_z_surface)
        p_aft_top = App.Vector(lx_hole + top_r, y0, z_arc_c)
        p_top_mid = App.Vector(lx_hole, y0, local_z_surface + self.blade_height)
        p_fwd_top = App.Vector(lx_front, y0, z_arc_c)

        edges = [
            Part.LineSegment(p_bl, p_br).toShape(),
            Part.LineSegment(p_br, p_aft_base).toShape(),
            Part.LineSegment(p_aft_base, p_aft_top).toShape(),
            Part.Arc(p_aft_top, p_top_mid, p_fwd_top).toShape(),
            Part.LineSegment(p_fwd_top, p_bl).toShape(),
        ]
        blade_face = Part.Face(Part.Wire(edges))
        blade = blade_face.extrude(App.Vector(0.0, self.blade_thickness, 0.0))

        horn = base.fuse(blade)
        hole_r = 0.5 * self.hole_dia
        for h in self.hole_heights:
            hole = Part.makeCylinder(
                hole_r,
                2.0 * self.blade_thickness,
                App.Vector(lx_hole, -self.blade_thickness, local_z_surface + h),
                App.Vector(0.0, 1.0, 0.0),
            )
            horn = horn.cut(hole)
        return horn.removeSplitter()

    def _build_local_pocket_cutter(self, base_len, base_t, local_z_surface, local_z_top_max):
        """Builds the flush inset pocket cutter in the local skin-aligned frame."""
        half_len = 0.5 * base_len
        half_w = 0.5 * self.base_width
        clr = self.pocket_clearance
        z_bot = local_z_surface - base_t
        z_top = local_z_top_max + 2.0
        return Part.makeBox(
            base_len + 2.0 * clr,
            self.base_width + 2.0 * clr,
            z_top - z_bot,
            App.Vector(-half_len - clr, -half_w - clr, z_bot),
        )

    def build(
        self,
        wing_geom,
        y_arm_outer,
        aileron_y_start,
        aileron_y_end,
        aileron_chord_ratio,
        hinge_clearance_mm=3.1,
    ):
        """Builds the standalone control horn solid and aileron inset pocket cutter.

        Args:
            wing_geom: WingGeometry instance.
            y_arm_outer: Outboard (+Y) face of the servo arm (mm).
            aileron_y_start: Inboard aileron span coordinate (mm).
            aileron_y_end: Outboard aileron span coordinate (mm).
            aileron_chord_ratio: Aileron chord as a fraction of local chord.
            hinge_clearance_mm: Hinge barrel radius + gap clearance (mm).

        Returns:
            tuple: (horn_solid, pocket_cutter, info_dict)
        """
        y_desired = float(y_arm_outer) + self.arm_gap + 0.5 * self.blade_thickness
        span_margin = 0.5 * self.base_width + 1.0
        y_min = float(aileron_y_start) + span_margin
        y_max = float(aileron_y_end) - span_margin
        if y_max < y_min:
            y_center = 0.5 * (float(aileron_y_start) + float(aileron_y_end))
        else:
            y_center = max(y_min, min(y_max, y_desired))

        le = wing_geom.get_le_position(y_center)
        chord = wing_geom.get_chord_at(y_center)
        hinge_x = le.x + chord * (1.0 - float(aileron_chord_ratio))
        te_x = le.x + chord
        x_front = hinge_x + float(hinge_clearance_mm) + 0.9
        eff_base_len = min(self.base_length, max(6.0, (te_x - 4.0) - x_front))
        x_center = x_front + 0.5 * eff_base_len

        frame = self._compute_aileron_skin_frame(
            x_center, y_center, eff_base_len, wing_geom
        )
        local_z_surface = frame["local_z_surface"]
        local_z_top_max = frame["local_z_top_max"]
        eff_base_t = frame["eff_base_thickness"]

        horn_solid = self._build_local_horn(eff_base_len, eff_base_t, local_z_surface)
        pocket_cutter = self._build_local_pocket_cutter(
            eff_base_len, eff_base_t, local_z_surface, local_z_top_max
        )
        horn_solid.transformShape(frame["matrix"])
        pocket_cutter.transformShape(frame["matrix"])

        face_gap = (y_center - 0.5 * self.blade_thickness) - float(y_arm_outer)
        info = {
            "x_center_mm": round(x_center, 2),
            "y_center_mm": round(y_center, 2),
            "arm_outer_y_mm": round(float(y_arm_outer), 2),
            "face_to_face_gap_mm": round(face_gap, 2),
            "blade_height_mm": round(self.blade_height, 2),
            "blade_thickness_mm": round(self.blade_thickness, 2),
            "base_length_mm": round(eff_base_len, 2),
            "base_width_mm": round(self.base_width, 2),
            "base_thickness_mm": round(eff_base_t, 2),
            "hole_dia_mm": round(self.hole_dia, 2),
            "hole_count": len(self.hole_heights),
            "hole_from_front_mm": round(self.hole_from_front, 2),
            "hole_heights_mm": [round(h, 2) for h in self.hole_heights],
        }
        return horn_solid, pocket_cutter, info
