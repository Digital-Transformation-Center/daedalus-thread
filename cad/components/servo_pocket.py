"""Top-surface side-mounted friction-fit servo pocket generator."""
import math

import FreeCAD as App
import Part

from components.servo_model import (
    DEFAULT_EAR_BOTTOM_CLEARANCE_MM,
    SERVO_SPECS,
    ServoModel,
)

# Backward-compatible alias for callers inspecting SERVO_PRESETS
SERVO_PRESETS = SERVO_SPECS

# Extra opening around the measured connector body, applied on each side.
CONNECTOR_CLEARANCE_PER_SIDE_MM = 0.2
# Plug body before clearance. Width is chordwise (X); height is spanwise (Y).
DEFAULT_CONNECTOR_WIDTH_MM = 6.0
DEFAULT_CONNECTOR_HEIGHT_MM = 4.0
# Cutter overshoot so the boolean exits both skins.
_SKIN_OVERSHOOT_MM = 2.0
# Minimum preserved lower-skin thickness beneath the tilted pocket floor.
_MIN_BOTTOM_SKIN_MM = 0.8
# Symmetric servo arm cutout dimensions around the output shaft pivot.
DEFAULT_ARM_WIDTH_MM = 6.0
DEFAULT_ARM_SWEEP_ANGLE_DEG = 60.0
ARM_SLOT_OUTBOARD_MARGIN_MM = 2.0


def _solve_linear_3x3(mat, rhs):
    """Solves a 3x3 linear system mat * x = rhs via Gaussian elimination.

    Args:
        mat: 3x3 list of floats.
        rhs: 3-element list of floats.

    Returns:
        tuple[float, float, float]: Solution (x0, x1, x2).
    """
    a = [list(map(float, row)) + [float(rhs[i])] for i, row in enumerate(mat)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(a[r][col]))
        a[col], a[pivot] = a[pivot], a[col]
        if abs(a[col][col]) < 1e-12:
            raise ValueError("Singular 3x3 system during skin-plane fit.")
        inv = 1.0 / a[col][col]
        for j in range(col, 4):
            a[col][j] *= inv
        for r in range(3):
            if r == col:
                continue
            factor = a[r][col]
            for j in range(col, 4):
                a[r][j] -= factor * a[col][j]
    return a[0][3], a[1][3], a[2][3]


def _fit_plane_lsq(points):
    """Fits a least-squares plane z = a * dx + b * dy + c to (dx, dy, z) samples.

    Args:
        points: Iterable of (dx, dy, z) tuples.

    Returns:
        tuple[float, float, float]: Plane coefficients (a, b, c).
    """
    sxx = sxy = sx = syy = sy = sxz = syz = sz = 0.0
    n = 0.0
    for dx, dy, z in points:
        sxx += dx * dx
        sxy += dx * dy
        sx += dx
        syy += dy * dy
        sy += dy
        sxz += dx * z
        syz += dy * z
        sz += z
        n += 1.0
    mat = [
        [sxx, sxy, sx],
        [sxy, syy, sy],
        [sx, sy, n],
    ]
    return _solve_linear_3x3(mat, [sxz, syz, sz])


def _build_skin_basis(a, b):
    """Builds a right-handed orthonormal basis (u_x, u_y, u_z) for plane slopes (a, b).

    Args:
        a: Chordwise slope dz/dx.
        b: Spanwise slope dz/dy.

    Returns:
        tuple[App.Vector, App.Vector, App.Vector]: Orthonormal basis vectors.
    """
    u_z = App.Vector(-a, -b, 1.0)
    u_z.normalize()
    u_x = App.Vector(1.0, 0.0, a)
    u_x.normalize()
    u_y = u_z.cross(u_x)
    u_y.normalize()
    return u_x, u_y, u_z


class ServoPocket:
    """Generates a press-in friction-fit cutter derived from a 3D servo model."""

    def __init__(
        self,
        servo_type="HeeWing_FX5G",
        tolerance=0.12,
        connector_width_mm=DEFAULT_CONNECTOR_WIDTH_MM,
        connector_height_mm=DEFAULT_CONNECTOR_HEIGHT_MM,
        arm_width_mm=DEFAULT_ARM_WIDTH_MM,
        arm_sweep_angle_deg=DEFAULT_ARM_SWEEP_ANGLE_DEG,
        ear_bottom_clearance_mm=DEFAULT_EAR_BOTTOM_CLEARANCE_MM,
    ):
        self.model = ServoModel(servo_type=servo_type)
        self.specs = self.model.specs
        self.tolerance = float(tolerance)
        self.connector_width_mm = float(connector_width_mm)
        self.connector_height_mm = float(connector_height_mm)
        self.arm_width_mm = float(arm_width_mm)
        sweep = float(arm_sweep_angle_deg)
        if not (0.0 < sweep < 85.0):
            raise ValueError(
                f"arm_sweep_angle_deg must be in (0, 85), got {sweep}"
            )
        self.arm_sweep_angle_deg = sweep
        ear_bot_clr = float(ear_bottom_clearance_mm)
        if ear_bot_clr < 0.0:
            raise ValueError(
                f"ear_bottom_clearance_mm must be non-negative, got {ear_bottom_clearance_mm}"
            )
        self.ear_bottom_clearance_mm = ear_bot_clr

    def _get_footprint_bounds(self):
        """Returns (half_x, half_y_in, half_y_out) of the servo footprint in mm."""
        side = self.specs.get("wire_boot_side", "-y")
        half_x = max(
            self.specs["ear_span_x"] / 2.0,
            self.specs["body_length_x"] / 2.0 + (
                self.specs["wire_boot_len_y"] if side == "+x" else 0.0
            ),
        )
        half_y_in = self.specs["body_height_y"] / 2.0 + (
            0.0 if side == "+x" else self.specs["wire_boot_len_y"]
        )
        half_y_out = (
            self.specs["body_height_y"] / 2.0
            + self.specs["boss_protrusion_y"]
            + self.specs["spline_protrusion_y"]
        )
        return half_x, half_y_in, half_y_out

    def _sample_wing_z(self, center_x, center_y, wing_geom):
        """Samples min/max top and bottom wing surface Z across the servo footprint."""
        half_x, half_y_in, half_y_out = self._get_footprint_bounds()
        z_tops = []
        z_bots = []
        for dx in (-half_x, 0.0, half_x):
            for dy in (-half_y_in, 0.0, half_y_out):
                zb, zt = wing_geom.get_surface_z(center_x + dx, center_y + dy)
                z_bots.append(zb)
                z_tops.append(zt)
        return min(z_bots), min(z_tops), max(z_tops)

    def _compute_skin_frame(self, center_x, center_y, wing_geom):
        """Computes a rigid skin-aligned frame and safe local Z bounds for the pocket.

        Samples a 3x3 grid over the servo footprint, fits a least-squares plane
        to the upper skin, constructs a right-handed orthonormal frame, and
        verifies minimum lower-skin clearance (>= 0.8 mm). If clearance is
        insufficient, the frame slopes are blended toward the camber-line plane
        and/or local_floor_z is lifted minimally.

        Args:
            center_x: Chordwise center X (mm).
            center_y: Spanwise center Y (mm).
            wing_geom: WingGeometry or PlateHost instance.

        Returns:
            dict: Frame data including matrix, to_global, slopes, and Z bounds.
        """
        half_x, half_y_in, half_y_out = self._get_footprint_bounds()
        samples = []
        for dx in (-half_x, 0.0, half_x):
            for dy in (-half_y_in, 0.0, half_y_out):
                zb, zt = wing_geom.get_surface_z(center_x + dx, center_y + dy)
                samples.append((dx, dy, zb, zt))

        a_top, b_top, c_top = _fit_plane_lsq([(dx, dy, zt) for dx, dy, _, zt in samples])
        a_cam, b_cam, _ = _fit_plane_lsq(
            [(dx, dy, 0.5 * (zb + zt)) for dx, dy, zb, zt in samples]
        )

        body_dz = self.specs["body_thickness_z"]
        tol = self.tolerance

        def _evaluate_frame(a_val, b_val):
            u_x, u_y, u_z = _build_skin_basis(a_val, b_val)
            projs = [
                dx * u_z.x + dy * u_z.y + (zt - c_top) * u_z.z
                for dx, dy, _, zt in samples
            ]
            local_z_top_min = min(projs)
            local_z_top_max = max(projs)
            local_floor_z = local_z_top_min - body_dz
            mat = App.Matrix(
                u_x.x, u_y.x, u_z.x, center_x,
                u_x.y, u_y.y, u_z.y, center_y,
                u_x.z, u_y.z, u_z.z, c_top,
                0.0,   0.0,   0.0,   1.0,
            )
            return u_z, local_z_top_max, local_floor_z, mat

        def _min_bottom_clearance(mat, floor_z):
            min_clr = float("inf")
            for lx in (-half_x - tol, 0.0, half_x + tol):
                for ly in (-half_y_in - tol, 0.0, half_y_out + tol):
                    gpt = mat.multiply(App.Vector(lx, ly, floor_z - tol))
                    zb, _ = wing_geom.get_surface_z(gpt.x, gpt.y)
                    min_clr = min(min_clr, gpt.z - zb)
            return min_clr

        # Blend slopes toward camber-line plane if needed to preserve lower skin.
        chosen = None
        for step in range(11):
            t = step / 10.0
            a_cur = (1.0 - t) * a_top + t * a_cam
            b_cur = (1.0 - t) * b_top + t * b_cam
            u_z, local_z_top_max, local_floor_z, mat = _evaluate_frame(a_cur, b_cur)
            min_clr = _min_bottom_clearance(mat, local_floor_z)
            chosen = (a_cur, b_cur, u_z, local_z_top_max, local_floor_z, mat, min_clr)
            if min_clr >= _MIN_BOTTOM_SKIN_MM:
                break

        a_cur, b_cur, u_z, local_z_top_max, local_floor_z, mat, min_clr = chosen
        # Lift local_floor_z minimally if even camber alignment is too thin.
        for _ in range(5):
            if min_clr >= _MIN_BOTTOM_SKIN_MM:
                break
            local_floor_z += (_MIN_BOTTOM_SKIN_MM - min_clr) / max(u_z.z, 0.1)
            min_clr = _min_bottom_clearance(mat, local_floor_z)

        def _to_global(lx, ly, lz):
            return mat.multiply(App.Vector(lx, ly, lz))

        return {
            "matrix": mat,
            "to_global": _to_global,
            "skin_pitch_deg": math.degrees(math.atan(a_cur)),
            "skin_roll_deg": math.degrees(math.atan(b_cur)),
            "local_floor_z": local_floor_z,
            "local_top_z": local_z_top_max + _SKIN_OVERSHOOT_MM,
        }

    def build_nominal_servo(self, center_x, center_y, wing_geom):
        """Returns the clean nominal 3D servo solid seated inside the tilted pocket."""
        frame = self._compute_skin_frame(center_x, center_y, wing_geom)
        solid = self.model.build_nominal_solid(0.0, 0.0, frame["local_floor_z"])
        solid.transformShape(frame["matrix"])
        return solid

    def build_zero_tol_press_sweep(self, center_x, center_y, wing_geom, extra_top_mm=20.0):
        """Builds a zero-tolerance press-in cutter in the tilted skin frame.

        Args:
            center_x: Chordwise center X (mm).
            center_y: Spanwise center Y (mm).
            wing_geom: WingGeometry or PlateHost instance.
            extra_top_mm: Extra upward sweep above local_top_z (mm).

        Returns:
            Part.Shape: Transformed zero-tolerance press-in sweep solid.
        """
        frame = self._compute_skin_frame(center_x, center_y, wing_geom)
        sweep = self.model.build_press_cutter_solid(
            0.0,
            0.0,
            frame["local_floor_z"],
            frame["local_top_z"] + float(extra_top_mm),
            tolerance=0.0,
            ear_bottom_clearance_mm=0.0,
        )
        sweep.transformShape(frame["matrix"])
        return sweep

    def _build_angled_arm_cutout(self, spline_lx, shaft_cz, arm_y_min, arm_y_max, top_z):
        """Builds a symmetric +-arm_sweep_angle_deg cutout pivoted on the shaft.

        Models a curved lower cradle tangent to two symmetric angled walls that
        open upward at +-arm_sweep_angle_deg from local vertical (+u_z), allowing
        an arm of width arm_width_mm to swing both forward and aft without
        cutting a full 90-degree horizontal slot.

        Args:
            spline_lx: Local X center of the output spline shaft (mm).
            shaft_cz: Local Z center of the output spline shaft (mm).
            arm_y_min: Inboard local Y bound flush with the gear cap (mm).
            arm_y_max: Outboard local Y bound past the spline tip (mm).
            top_z: Upper local Z exit plane above the wing skin (mm).

        Returns:
            Part.Shape: Extruded solid cutter in the local servo frame.
        """
        r = 0.5 * max(self.arm_width_mm, self.specs["spline_dia"]) + self.tolerance
        alpha = math.radians(self.arm_sweep_angle_deg)
        sin_a = math.sin(alpha)
        cos_a = math.cos(alpha)

        p_fwd_tan = App.Vector(
            spline_lx - r * cos_a, arm_y_min, shaft_cz - r * sin_a
        )
        p_bot_mid = App.Vector(spline_lx, arm_y_min, shaft_cz - r)
        p_aft_tan = App.Vector(
            spline_lx + r * cos_a, arm_y_min, shaft_cz - r * sin_a
        )

        dx_top = (r + (top_z - shaft_cz) * sin_a) / cos_a
        p_aft_top = App.Vector(spline_lx + dx_top, arm_y_min, top_z)
        p_fwd_top = App.Vector(spline_lx - dx_top, arm_y_min, top_z)

        edges = [
            Part.Arc(p_fwd_tan, p_bot_mid, p_aft_tan).toShape(),
            Part.LineSegment(p_aft_tan, p_aft_top).toShape(),
            Part.LineSegment(p_aft_top, p_fwd_top).toShape(),
            Part.LineSegment(p_fwd_top, p_fwd_tan).toShape(),
        ]
        face = Part.Face(Part.Wire(edges))
        return face.extrude(App.Vector(0.0, arm_y_max - arm_y_min, 0.0))

    def create_geometry(self, center_x, center_y, wing_geom):
        """Creates press-in servo cutter, feed-through coordinates, and metadata.

        Args:
            center_x: Chordwise center X (mm).
            center_y: Spanwise center Y (mm).
            wing_geom: WingGeometry instance.

        Returns:
            tuple: (cutter_solid, snap_tabs_solid_or_none, feed_xy, info_dict)
        """
        dz = self.specs["body_thickness_z"]
        frame = self._compute_skin_frame(center_x, center_y, wing_geom)
        local_floor_z = frame["local_floor_z"]
        local_top_z = frame["local_top_z"]

        spline_lx, spline_ly = self.model.get_spline_center_xy(0.0, 0.0)
        local_arm_y_max = spline_ly + ARM_SLOT_OUTBOARD_MARGIN_MM

        # 1. Press-in (-u_z) swept cutter derived from the 3D servo model.
        # Omit the redundant spline sweep so the angled arm cutout owns the
        # entire shaft/arm zone without an extra seam.
        cutter = self.model.build_press_cutter_solid(
            0.0,
            0.0,
            local_floor_z,
            local_top_z,
            tolerance=self.tolerance,
            spline_y_end=None,
            include_spline=False,
            ear_bottom_clearance_mm=self.ear_bottom_clearance_mm,
        )

        # 2. Symmetric +-60 deg angled linkage horn cutout around shaft center.
        # Starts flush with the unified gear-housing +Y face so no thin wall
        # sliver or groove remains around the shaft.
        _, _, _, arm_y_min = self.model.get_gear_housing_bounds(
            0.0, 0.0, tolerance=self.tolerance
        )
        arm_cutout = self._build_angled_arm_cutout(
            spline_lx,
            local_floor_z + 0.5 * dz,
            arm_y_min,
            local_arm_y_max,
            local_top_z,
        )
        cutter = cutter.fuse(arm_cutout).removeSplitter()
        cutter.transformShape(frame["matrix"])

        # 3. One connector-sized bore through the full local thickness.
        # The wire-boot recess only reaches the servo, so stopping this prism
        # at the pocket floor leaves a web between a small top hole and a
        # larger bottom hole. The spanwise channel stays ribbon-sized.
        boot_lx, boot_ly = self.model.get_wire_boot_xy(0.0, 0.0)
        boot_global = frame["to_global"](boot_lx, boot_ly, local_floor_z + 0.5 * dz)
        feed_x, feed_y = boot_global.x, boot_global.y
        feed_w = self.connector_width_mm + 2.0 * CONNECTOR_CLEARANCE_PER_SIDE_MM
        feed_t = self.connector_height_mm + 2.0 * CONNECTOR_CLEARANCE_PER_SIDE_MM
        hole_x = feed_x - feed_w / 2.0
        hole_y = feed_y - feed_t / 2.0
        corner_bots = []
        corner_tops = []
        for dx in (0.0, feed_w):
            for dy in (0.0, feed_t):
                zb, zt = wing_geom.get_surface_z(hole_x + dx, hole_y + dy)
                corner_bots.append(zb)
                corner_tops.append(zt)
        z_hole_bot = min(corner_bots) - _SKIN_OVERSHOOT_MM
        z_hole_top = max(corner_tops) + _SKIN_OVERSHOOT_MM
        feed_hole = Part.makeBox(
            feed_w,
            feed_t,
            z_hole_top - z_hole_bot,
            App.Vector(hole_x, hole_y, z_hole_bot),
        )
        cutter = cutter.fuse(feed_hole).removeSplitter()

        floor_global = frame["to_global"](0.0, 0.0, local_floor_z)
        arm_outer_g = frame["to_global"](
            spline_lx, local_arm_y_max, local_floor_z + 0.5 * dz
        )
        info = {
            "servo_type": self.model.servo_type,
            "x_center_mm": round(center_x, 2),
            "y_center_mm": round(center_y, 2),
            "floor_z_mm": round(floor_global.z, 2),
            "arm_outer_y_mm": round(arm_outer_g.y, 3),
            "skin_pitch_deg": round(frame["skin_pitch_deg"], 2) + 0.0,
            "skin_roll_deg": round(frame["skin_roll_deg"], 2) + 0.0,
            "tolerance_mm": round(self.tolerance, 3),
            "feed_x_mm": round(feed_x, 2),
            "feed_y_mm": round(feed_y, 2),
            "connector_width_mm": round(self.connector_width_mm, 3),
            "connector_height_mm": round(self.connector_height_mm, 3),
            "feed_width_mm": round(feed_w, 3),
            "feed_height_mm": round(feed_t, 3),
            "depth_mm": round(dz, 2),
            "arm_width_mm": round(self.arm_width_mm, 3),
            "arm_sweep_angle_deg": round(self.arm_sweep_angle_deg, 2),
            "ear_bottom_clearance_mm": round(self.ear_bottom_clearance_mm, 3),
        }
        return cutter, None, (feed_x, feed_y), info
