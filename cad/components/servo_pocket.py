"""Top-surface side-mounted friction-fit servo pocket generator."""
import FreeCAD as App
import Part

from components.servo_model import SERVO_SPECS, ServoModel

# Backward-compatible alias for callers inspecting SERVO_PRESETS
SERVO_PRESETS = SERVO_SPECS

# Extra opening around the measured connector body, applied on each side.
CONNECTOR_CLEARANCE_PER_SIDE_MM = 0.2
# Plug body before clearance. Width is chordwise (X); height is spanwise (Y).
DEFAULT_CONNECTOR_WIDTH_MM = 6.0
DEFAULT_CONNECTOR_HEIGHT_MM = 4.0
# Cutter overshoot so the boolean exits both skins.
_SKIN_OVERSHOOT_MM = 2.0


class ServoPocket:
    """Generates a press-in friction-fit cutter derived from a 3D servo model."""

    def __init__(
        self,
        servo_type="HeeWing_FX5G",
        tolerance=0.12,
        connector_width_mm=DEFAULT_CONNECTOR_WIDTH_MM,
        connector_height_mm=DEFAULT_CONNECTOR_HEIGHT_MM,
    ):
        self.model = ServoModel(servo_type=servo_type)
        self.specs = self.model.specs
        self.tolerance = float(tolerance)
        self.connector_width_mm = float(connector_width_mm)
        self.connector_height_mm = float(connector_height_mm)

    def _sample_wing_z(self, center_x, center_y, wing_geom):
        """Samples min/max top and bottom wing surface Z across the servo footprint."""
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
        z_tops = []
        z_bots = []
        for dx in (-half_x, 0.0, half_x):
            for dy in (-half_y_in, 0.0, half_y_out):
                zb, zt = wing_geom.get_surface_z(center_x + dx, center_y + dy)
                z_bots.append(zb)
                z_tops.append(zt)
        return min(z_bots), min(z_tops), max(z_tops)

    def build_nominal_servo(self, center_x, center_y, wing_geom):
        """Returns the clean nominal 3D servo solid seated inside the pocket."""
        _, z_top_min, _ = self._sample_wing_z(center_x, center_y, wing_geom)
        floor_z = z_top_min - self.specs["body_thickness_z"]
        return self.model.build_nominal_solid(center_x, center_y, floor_z)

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
        _, z_top_min, z_top_max = self._sample_wing_z(center_x, center_y, wing_geom)

        pocket_floor_z = z_top_min - dz
        pocket_top_z = z_top_max + 2.0

        spline_x, spline_y = self.model.get_spline_center_xy(center_x, center_y)
        arm_slot_len = 18.0
        arm_slot_w = 4.0
        arm_y_max = spline_y + arm_slot_w / 2.0

        # 1. Press-in (-Z) swept cutter derived from the 3D servo model, with the
        # shaft channel extended flat to the outer (+Y) edge of the arm slot.
        cutter = self.model.build_press_cutter_solid(
            center_x,
            center_y,
            pocket_floor_z,
            pocket_top_z,
            tolerance=self.tolerance,
            spline_y_end=arm_y_max,
        )

        # 2. Aft linkage horn clearance slot aligned to the output spline axis.
        # Starts flush with the gear-cap +Y face so no inward lip remains beside
        # the shaft between the gear cap and the arm slot.
        arm_z_bot = pocket_floor_z - self.tolerance
        arm_y_min = (
            center_y
            + self.specs["body_height_y"] / 2.0
            + self.specs["gear_cap_height_y"]
            + self.tolerance
        )
        arm_slot = Part.makeBox(
            arm_slot_len,
            arm_y_max - arm_y_min,
            pocket_top_z - arm_z_bot,
            App.Vector(
                spline_x - 2.0,
                arm_y_min,
                arm_z_bot,
            ),
        )
        cutter = cutter.fuse(arm_slot)

        # 3. One connector-sized bore through the full local thickness.
        # The wire-boot recess only reaches the servo, so stopping this prism
        # at the pocket floor leaves a web between a small top hole and a
        # larger bottom hole. The spanwise channel stays ribbon-sized.
        feed_x, feed_y = self.model.get_wire_boot_xy(center_x, center_y)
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
        cutter = cutter.fuse(feed_hole)

        info = {
            "servo_type": self.model.servo_type,
            "x_center_mm": round(center_x, 2),
            "y_center_mm": round(center_y, 2),
            "floor_z_mm": round(pocket_floor_z, 2),
            "tolerance_mm": round(self.tolerance, 3),
            "feed_x_mm": round(feed_x, 2),
            "feed_y_mm": round(feed_y, 2),
            "connector_width_mm": round(self.connector_width_mm, 3),
            "connector_height_mm": round(self.connector_height_mm, 3),
            "feed_width_mm": round(feed_w, 3),
            "feed_height_mm": round(feed_t, 3),
            "depth_mm": round(dz, 2),
        }
        return cutter, None, (feed_x, feed_y), info
