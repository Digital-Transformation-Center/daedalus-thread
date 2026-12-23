"""Wing-root spar bore, heat-set insert pockets, and local bosses."""
import math

import FreeCAD as App
import Part

from components.root_interface import RootInterface

# Solid retained under the upper skin over the electronics cavity (mm).
CAVITY_TOP_SKIN_MM = 2.5
# Extra cut below the lower surface so the boolean opens the underside (mm).
CAVITY_BOTTOM_OVERSHOOT_MM = 1.0
# Slight past-Y=0 start so the cutter exits the root face (mm).
CAVITY_ROOT_OVERSHOOT_MM = 0.5
# 45-deg conical cap at the blind end of the vertical spar bore so it prints
# without internal support while keeping full spar_insertion_depth.
SPAR_END_CHAMFER_ANGLE_DEG = 45.0
# Vertical servo wire tunnel dimensions through Section 1 (mm).
DEFAULT_SERVO_PASSTHROUGH_W_MM = 8.0
DEFAULT_SERVO_PASSTHROUGH_H_MM = 6.0


class RootMount:
    """Cuts the spar bore and M2 heat-set pockets into the wing root face."""

    def __init__(self, interface=None):
        """Stores the shared root interface contract.

        Args:
            interface: Optional RootInterface; defaults to stock Ranger values.
        """
        self.interface = interface if interface is not None else RootInterface()

    def validate_spar_station(self, wing_geom, skin_clearance=2.0):
        """Raises ValueError if the spar or inserts would break the root skin.

        Args:
            wing_geom: WingGeometry providing surface samples at the root.
            skin_clearance: Minimum solid remaining outside each bore (mm).
        """
        iface = self.interface
        x, z = iface.seat_origin_wing_xz()
        r = iface.spar_radius + float(skin_clearance)
        z_bot, z_top = wing_geom.get_surface_z(x, 0.0)
        if z - r < z_bot or z + r > z_top:
            raise ValueError(
                f"Spar station ({x:.1f}, {z:.1f}) with r={r:.2f} breaks root skin "
                f"[{z_bot:.2f}, {z_top:.2f}]"
            )
        chord = wing_geom.get_chord_at(0.0)
        if x - r < 0.0 or x + r > chord:
            raise ValueError(
                f"Spar station x={x:.1f} with r={r:.2f} is outside root chord {chord:.1f}"
            )

        # Hole centers follow the clip centerline, which sits low in the airfoil.
        # Keep each center inside the skin; the pocket may run close to it.
        for x_w, z_w in iface.m2_pattern_wing_xz():
            zb, zt = wing_geom.get_surface_z(x_w, 0.0)
            if z_w < zb - 0.5 or z_w > zt + 0.5:
                raise ValueError(
                    f"Insert at ({x_w:.1f}, {z_w:.1f}) is outside root skin "
                    f"[{zb:.2f}, {zt:.2f}]"
                )

    def _make_cylinder(self, radius, length, origin, direction=(0.0, 1.0, 0.0)):
        """Builds a cylinder solid from origin along direction."""
        dx, dy, dz = direction
        mag = math.sqrt(dx * dx + dy * dy + dz * dz)
        if mag < 1e-12:
            raise ValueError("Cylinder direction has zero length")
        axis = App.Vector(dx / mag, dy / mag, dz / mag)
        cyl = Part.makeCylinder(float(radius), float(length), App.Vector(*origin), axis)
        return cyl

    def build_spar_cutter(self):
        """Returns the spar bore cutter with a 45-deg conical blind end."""
        iface = self.interface
        # Start 1 mm inboard of Y=0 so the bore fully pierces the root face.
        # Use the seated origin so the rod stays in the clip hole after a nudge.
        seat_x, seat_z = iface.seat_origin_wing_xz()
        origin = (seat_x, -1.0, seat_z)
        cyl = self._make_cylinder(
            iface.spar_radius,
            iface.spar_insertion_depth + 1.0,
            origin,
        )
        # Taper the blind end to a point at 45 deg so vertical printing avoids support.
        chamfer_len = iface.spar_radius / math.tan(
            math.radians(SPAR_END_CHAMFER_ANGLE_DEG)
        )
        end_cone = Part.makeCone(
            iface.spar_radius,
            0.0,
            chamfer_len,
            App.Vector(seat_x, iface.spar_insertion_depth, seat_z),
            App.Vector(0.0, 1.0, 0.0),
        )
        return cyl.fuse(end_cone).removeSplitter()

    def cavity_z_bounds(self, wing_geom):
        """Returns cutter Z bounds that open the bottom and keep top skin.

        Samples the airfoil over the chordwise mouth and the spanwise cavity
        depth. The ceiling sits CAVITY_TOP_SKIN_MM below the lowest upper
        surface so the lid never thins below that value. The floor overshoots
        the lowest lower surface so the void opens through the underside.

        Args:
            wing_geom: WingGeometry providing surface samples.

        Returns:
            tuple: (z_floor, z_ceiling) in wing coordinates (mm).

        Raises:
            ValueError: If local thickness cannot hold the required top skin.
        """
        iface = self.interface
        mouth = iface.cavity_mouth_wing_rect()
        xs = (
            mouth["xmin"],
            0.5 * (mouth["xmin"] + mouth["xmax"]),
            mouth["xmax"],
        )
        ys = (0.0, 0.5 * iface.cavity_depth, iface.cavity_depth)
        z_bots = []
        z_tops = []
        for x in xs:
            for y in ys:
                zb, zt = wing_geom.get_surface_z(x, y)
                z_bots.append(zb)
                z_tops.append(zt)
        z_floor = min(z_bots) - CAVITY_BOTTOM_OVERSHOOT_MM
        z_ceiling = min(z_tops) - CAVITY_TOP_SKIN_MM
        if z_ceiling <= z_floor:
            raise ValueError(
                f"Root cavity cannot keep {CAVITY_TOP_SKIN_MM:.1f} mm top skin: "
                f"ceiling={z_ceiling:.2f} <= floor={z_floor:.2f}"
            )
        return z_floor, z_ceiling

    def build_cavity_cutter(self, wing_geom, z_bounds=None):
        """Returns a bottom-opening rectangular electronics cavity cutter.

        Args:
            wing_geom: WingGeometry used to place the floor and ceiling.
            z_bounds: Optional (z_floor, z_ceiling); computed when omitted.

        Returns:
            Part.Shape: Rectangular cavity cutter.
        """
        iface = self.interface
        mouth = iface.cavity_mouth_wing_rect()
        if z_bounds is None:
            z_bounds = self.cavity_z_bounds(wing_geom)
        z_floor, z_ceiling = z_bounds
        xmin = mouth["xmin"]
        width_x = mouth["xmax"] - xmin
        return Part.makeBox(
            width_x,
            iface.cavity_depth + CAVITY_ROOT_OVERSHOOT_MM,
            z_ceiling - z_floor,
            App.Vector(xmin, -CAVITY_ROOT_OVERSHOOT_MM, z_floor),
        )

    def build_servo_passthrough_cutter(
        self,
        wing_geom,
        y_end,
        width_x=DEFAULT_SERVO_PASSTHROUGH_W_MM,
        height_z=DEFAULT_SERVO_PASSTHROUGH_H_MM,
    ):
        """Builds a vertical +Y tunnel from the root cavity to the power pod exit.

        Args:
            wing_geom: WingGeometry used to sample upper and lower skins.
            y_end: Outboard span station of the power pod (mm).
            width_x: Chordwise tunnel width (mm).
            height_z: Requested tunnel height (mm).

        Returns:
            Part.Shape or None: Tunnel cutter, or None if local skin is too thin.
        """
        iface = self.interface
        y_start = max(0.0, iface.cavity_depth - 1.0)
        y_stop = float(y_end)
        if y_stop <= y_start + 2.0:
            return None

        mouth = iface.cavity_mouth_wing_rect()
        x_c = 0.5 * (mouth["xmin"] + mouth["xmax"])
        half_w = 0.5 * float(width_x)
        max_z_bot = float("-inf")
        min_z_top = float("inf")
        for i in range(9):
            yi = y_start + (y_stop - y_start) * (i / 8.0)
            for xi in (x_c - half_w, x_c, x_c + half_w):
                zb, zt = wing_geom.get_surface_z(xi, yi)
                max_z_bot = max(max_z_bot, zb)
                min_z_top = min(min_z_top, zt)

        skin_margin = 1.5
        z_lo_lim = max_z_bot + skin_margin
        z_hi_lim = min_z_top - skin_margin
        avail_h = z_hi_lim - z_lo_lim
        if avail_h < 3.0:
            return None

        clamped_h = min(float(height_z), avail_h)
        z_c = 0.5 * (z_lo_lim + z_hi_lim)
        return Part.makeBox(
            float(width_x),
            (y_stop + 1.0) - y_start,
            clamped_h,
            App.Vector(x_c - half_w, y_start, z_c - 0.5 * clamped_h),
        )

    def build_insert_cutters(self):
        """Returns a compound of the heat-set insert pockets."""
        iface = self.interface
        solids = []
        for x_w, z_w in iface.m2_pattern_wing_xz():
            origin = (x_w, -0.5, z_w)
            solids.append(
                self._make_cylinder(
                    0.5 * iface.insert_od,
                    iface.insert_depth + 0.5,
                    origin,
                )
            )
        return Part.makeCompound(solids) if len(solids) > 1 else solids[0]

    def build_local_bosses(self, wing_geom):
        """Fuses short cylindrical bosses where the skin is thinner than the insert.

        Args:
            wing_geom: WingGeometry used to sample local thickness.

        Returns:
            Part.Shape or None: Boss solid to fuse, or None when not needed.
        """
        iface = self.interface
        bosses = []
        for x_w, z_w in iface.m2_pattern_wing_xz():
            z_bot, z_top = wing_geom.get_surface_z(x_w, 0.0)
            local_thickness = z_top - z_bot
            needed = iface.insert_depth + 1.0
            if local_thickness >= needed:
                continue
            # Boss centered on the insert, extruded inboard from the root face.
            boss_r = 0.5 * iface.insert_od + 1.5
            boss = self._make_cylinder(boss_r, needed, (x_w, 0.0, z_w))
            # Clip the boss to stay roughly inside the airfoil envelope at Y=0.
            box = Part.makeBox(
                2.0 * boss_r + 2.0,
                needed + 1.0,
                max(local_thickness, needed) + 2.0,
                App.Vector(x_w - boss_r - 1.0, -0.5, z_bot - 1.0),
            )
            bosses.append(boss.common(box))
        if not bosses:
            return None
        solid = bosses[0]
        for b in bosses[1:]:
            solid = solid.fuse(b)
        return solid.removeSplitter()

    def apply(self, wing_solid, wing_geom, servo_passthrough_y_end=None):
        """Applies spar bore, optional bosses, cavity, and passthrough to the wing.

        Args:
            wing_solid: Current wing Part.Solid.
            wing_geom: WingGeometry for validation and thickness checks.
            servo_passthrough_y_end: Optional span station Y to extend a vertical
                internal servo wire tunnel from the root cavity (mm).

        Returns:
            tuple: (modified_wing_solid, info_dict)
        """
        self.validate_spar_station(wing_geom)
        iface = self.interface

        bosses = self.build_local_bosses(wing_geom)
        if bosses is not None:
            wing_solid = wing_solid.fuse(bosses)

        wing_solid = wing_solid.cut(self.build_spar_cutter())
        wing_solid = wing_solid.cut(self.build_insert_cutters())
        z_floor, z_ceiling = self.cavity_z_bounds(wing_geom)
        wing_solid = wing_solid.cut(
            self.build_cavity_cutter(wing_geom, z_bounds=(z_floor, z_ceiling))
        )

        passthrough_end = None
        if servo_passthrough_y_end is not None:
            tunnel = self.build_servo_passthrough_cutter(
                wing_geom, servo_passthrough_y_end
            )
            if tunnel is not None:
                wing_solid = wing_solid.cut(tunnel)
                passthrough_end = round(float(servo_passthrough_y_end), 3)

        info = {
            "spar_x_from_le_mm": round(iface.spar_x_from_le, 3),
            "spar_z_above_chord_mm": round(iface.spar_z_above_chord, 3),
            "wing_root_forward_mm": round(iface.wing_root_forward_mm, 3),
            "wing_root_down_mm": round(iface.wing_root_down_mm, 3),
            "seat_origin_wing_xz_mm": [
                round(v, 3) for v in iface.seat_origin_wing_xz()
            ],
            "spar_diameter_mm": round(iface.spar_diameter, 3),
            "spar_insertion_depth_mm": round(iface.spar_insertion_depth, 3),
            "spar_end_chamfer_angle_deg": SPAR_END_CHAMFER_ANGLE_DEG,
            "insert_od_mm": round(iface.insert_od, 3),
            "insert_depth_mm": round(iface.insert_depth, 3),
            "insert_centers_wing_xz_mm": [
                [round(x, 3), round(z, 3)] for x, z in iface.m2_pattern_wing_xz()
            ],
            "cavity_mouth_wing": {
                k: round(v, 3) for k, v in iface.cavity_mouth_wing_rect().items()
            },
            "cavity_depth_mm": round(iface.cavity_depth, 3),
            "cavity_top_skin_mm": round(CAVITY_TOP_SKIN_MM, 3),
            "cavity_z_floor_mm": round(z_floor, 3),
            "cavity_z_ceiling_mm": round(z_ceiling, 3),
            "servo_passthrough_y_end_mm": passthrough_end,
        }
        return wing_solid, info
