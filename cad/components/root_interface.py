"""Shared wing-root / Ranger clip mounting interface contract.

Bracket coordinates: spar axis is +Y through the origin; sketch X is global X
and sketch Y is global Z. Wing coordinates: root face at Y = 0, leading edge
at X = 0, span along +Y, +Z up. Assembly seats the wing root on the bracket
mating face and keeps the carbon rod collinear with the bracket spar hole.

WingRootForwardMM and WingRootDownMM slide the airfoil on that shared axis.
Positive forward moves the wing toward the leading edge (the bracket origin
lands further aft). Positive down moves the wing down (the bracket origin
lands higher on the airfoil). Inserts, the electronics cavity, and the spar
bore follow the same shift so the printed wing still matches the clip.
"""

# Chordwise offset from a clip or stud face toward the leading edge.
M2_AHEAD_OF_CLIP_MM = 4.0


def m2_offsets_from_clips(
    forward_stud_front_x,
    forward_clip_z_center,
    rear_clip_back_x,
    rear_peg_front_x,
    rear_clip_z_center,
    ahead_mm=M2_AHEAD_OF_CLIP_MM,
):
    """Places two M2 holes on the clip centerline.

    One hole is 4 mm ahead of the forward stud. The rear hole is centered in
    the gap between the rear clip and the peg behind it. Both sit on the shared
    vertical center of the two clips, so they are in line.

    Args:
        forward_stud_front_x: Leading-edge face of the forward stud (mm).
        forward_clip_z_center: Vertical center of the forward clip (mm).
        rear_clip_back_x: Trailing face of the rear clip (mm).
        rear_peg_front_x: Leading face of the peg behind the rear clip (mm).
        rear_clip_z_center: Vertical center of the rear clip (mm).
        ahead_mm: Distance from the forward stud face toward the leading edge (mm).

    Returns:
        list: Two (x, z) centers in bracket coordinates (mm).
    """
    ahead = float(ahead_mm)
    z_line = 0.5 * (float(forward_clip_z_center) + float(rear_clip_z_center))
    x_fwd = float(forward_stud_front_x) - ahead
    x_rear = 0.5 * (float(rear_clip_back_x) + float(rear_peg_front_x))
    return [
        (x_fwd, z_line),
        (x_rear, z_line),
    ]


class RootInterface:
    """Immutable fastener, spar, and cavity dimensions shared by wing and mount."""

    def __init__(
        self,
        spar_diameter=4.4,
        spar_x_from_le=45.0,
        spar_z_above_chord=0.0,
        spar_insertion_depth=150.0,
        buffer_thickness=8.0,
        m2_clearance_dia=2.4,
        m2_counterbore_dia=4.2,
        m2_counterbore_depth=1.6,
        insert_od=3.1,
        insert_depth=4.0,
        insert_offsets=None,
        cavity_x_min=None,
        cavity_x_max=None,
        cavity_z_min=None,
        cavity_z_max=None,
        cavity_height=16.0,
        cavity_past_holes_mm=3.0,
        electronics_screw_dia=2.0,
        wing_face_extension_mm=2.0,
        cavity_depth=10.0,
        mirror_span=True,
        channel_spacing=6.0,
        electronics_screw_xy=None,
        electronics_screw_keepout=3.5,
        y_clip_outboard=7.4,
        wing_root_forward_mm=0.0,
        wing_root_down_mm=0.0,
    ):
        """Stores shared root-mount parameters.

        Args:
            spar_diameter: Clearance bore for the 4 mm carbon rod (mm).
            spar_x_from_le: Wing spar station measured from root LE along X (mm).
            spar_z_above_chord: Wing spar Z above the chord line (mm).
            spar_insertion_depth: Bore depth into the wing from the root face (mm).
            buffer_thickness: Plinth thickness added outboard of the clip (mm).
            m2_clearance_dia: Bracket through-hole diameter for M2 screws (mm).
            m2_counterbore_dia: Counterbore diameter for the screw head (mm).
            m2_counterbore_depth: Counterbore depth from the inboard plinth face (mm).
            insert_od: Heat-set insert pocket outer diameter in the wing (mm).
            insert_depth: Heat-set insert pocket depth from the wing root (mm).
            insert_offsets: Two (x, z) M2 centers in bracket coordinates (mm).
                One hole is 4 mm ahead of the forward stud. The rear hole is
                centered between the rear clip and the peg behind it. Both lie
                on the clip centerline.
            cavity_x_min: Electronics cavity min X in bracket coordinates (mm).
                Defaults to 3 mm past the forward electronics mounting hole
                (originally 1.5 mm, enlarged to electronics_screw_dia = 2.0 mm).
            cavity_x_max: Electronics cavity max X in bracket coordinates (mm).
                Defaults to 3 mm past the aft electronics mounting hole
                (originally 1.5 mm, enlarged to electronics_screw_dia = 2.0 mm).
            cavity_z_min: Electronics cavity min Z in bracket coordinates (mm).
            cavity_z_max: Electronics cavity max Z in bracket coordinates (mm).
            cavity_height: Default mouth height when Z bounds are omitted (mm).
            cavity_past_holes_mm: Extra chordwise reach past each electronics hole (mm).
            electronics_screw_dia: Diameter of the electronics mounting holes (mm).
            wing_face_extension_mm: Extra extrusion added to the flat wing-mounting face (mm).
            cavity_depth: Cavity depth into the wing from the root face (mm).
            mirror_span: Reflect the clip through the fuselage side so its exterior
                face seats on the generated +Y wing.
            channel_spacing: Chordwise center-to-center spacing of root wire exits (mm).
            electronics_screw_xy: Two (x, z) centers of the electronics interface
                screws (originally 1.5 mm clip holes, enlarged to
                electronics_screw_dia = 2.0 mm).
            electronics_screw_keepout: Solid boss radius around each electronics screw (mm).
            y_clip_outboard: Bracket Y of the clip face that seats on the wing root (mm).
            wing_root_forward_mm: Extra shift of the wing toward the leading edge
                on the bracket (mm). Positive places the bracket further aft.
            wing_root_down_mm: Extra shift of the wing downward on the bracket
                (mm). Positive places the bracket higher on the airfoil.
        """
        self.spar_diameter = float(spar_diameter)
        self.spar_x_from_le = float(spar_x_from_le)
        self.spar_z_above_chord = float(spar_z_above_chord)
        self.spar_insertion_depth = float(spar_insertion_depth)
        self.buffer_thickness = float(buffer_thickness)
        self.m2_clearance_dia = float(m2_clearance_dia)
        self.m2_counterbore_dia = float(m2_counterbore_dia)
        self.m2_counterbore_depth = float(m2_counterbore_depth)
        self.insert_od = float(insert_od)
        self.insert_depth = float(insert_depth)
        # Measured from the frozen clip. Live builds replace these by measuring
        # the clip solid: forward stud front X=-24.9, rear clip back X=48.9,
        # rear peg front X=54.6, clip centers Z=-1.0 and Z=-0.6.
        self.insert_offsets = list(
            insert_offsets
            if insert_offsets is not None
            else m2_offsets_from_clips(-24.9, -1.0, 48.9, 54.6, -0.6)
        )
        self.mirror_span = bool(mirror_span)
        self.channel_spacing = float(channel_spacing)
        self.electronics_screw_xy = list(
            electronics_screw_xy
            if electronics_screw_xy is not None
            else ((10.40, 0.99), (36.60, 1.00))
        )
        self.electronics_screw_keepout = float(electronics_screw_keepout)
        self.electronics_screw_dia = float(electronics_screw_dia)
        self.wing_face_extension_mm = float(wing_face_extension_mm)
        self.cavity_past_holes_mm = float(cavity_past_holes_mm)
        self.y_clip_outboard = float(y_clip_outboard)
        self.wing_root_forward_mm = float(wing_root_forward_mm)
        self.wing_root_down_mm = float(wing_root_down_mm)
        _slot_x, slot_z = self.electronics_slot_center_xz()
        x_lo, x_hi = self.electronics_cavity_x_bounds()
        half_h = 0.5 * float(cavity_height)
        self.cavity_x_min = float(x_lo if cavity_x_min is None else cavity_x_min)
        self.cavity_x_max = float(x_hi if cavity_x_max is None else cavity_x_max)
        self.cavity_z_min = float(slot_z - half_h if cavity_z_min is None else cavity_z_min)
        self.cavity_z_max = float(slot_z + half_h if cavity_z_max is None else cavity_z_max)
        self.cavity_depth = float(cavity_depth)

    @property
    def y_mating_face(self):
        """Bracket Y of the clip face that seats on the wing root (mm)."""
        return self.y_clip_outboard

    @property
    def spar_radius(self):
        """Clearance radius of the spar bore (mm)."""
        return 0.5 * self.spar_diameter

    def electronics_cavity_x_bounds(self):
        """Returns cavity X edges 3 mm past each electronics mounting hole.

        Returns:
            tuple: (x_min, x_max) in bracket coordinates (mm).
        """
        radius = 0.5 * self.electronics_screw_dia
        margin = self.cavity_past_holes_mm
        xs = [float(p[0]) for p in self.electronics_screw_xy]
        return (min(xs) - radius - margin, max(xs) + radius + margin)

    def electronics_slot_center_xz(self):
        """Returns the electronics-slot center, midway between the electronics screws.

        The original 1.5 mm clip holes are enlarged to electronics_screw_dia
        (2.0 mm).

        Returns:
            tuple: (x, z) in bracket coordinates (mm).
        """
        pts = self.electronics_screw_xy
        n = float(len(pts))
        return (
            sum(float(p[0]) for p in pts) / n,
            sum(float(p[1]) for p in pts) / n,
        )

    def cavity_center_xz(self):
        """Returns the cavity mouth center in bracket XZ coordinates (mm)."""
        return (
            0.5 * (self.cavity_x_min + self.cavity_x_max),
            0.5 * (self.cavity_z_min + self.cavity_z_max),
        )

    def cavity_size_xz(self):
        """Returns (width_x, height_z) of the cavity mouth (mm)."""
        return (
            self.cavity_x_max - self.cavity_x_min,
            self.cavity_z_max - self.cavity_z_min,
        )

    def m2_pattern_bracket_xz(self):
        """Returns the two M2 hole centers in bracket XZ coordinates (mm)."""
        return [(float(dx), float(dz)) for dx, dz in self.insert_offsets]

    def m2_pattern_wing_xz(self):
        """Returns the two M2 insert centers in wing XZ coordinates (mm)."""
        return [self.bracket_xz_to_wing_xz(xz) for xz in self.m2_pattern_bracket_xz()]

    def seat_origin_wing_xz(self):
        """Returns where the bracket spar origin sits on the wing root.

        The carbon rod stays in the clip hole. WingRootForwardMM and
        WingRootDownMM slide the airfoil around that shared axis.

        Returns:
            tuple: (x, z) in wing coordinates (mm).
        """
        return (
            self.spar_x_from_le + self.wing_root_forward_mm,
            self.spar_z_above_chord + self.wing_root_down_mm,
        )

    def bracket_xz_to_wing_xz(self, xz):
        """Maps a bracket XZ point onto the wing root plane.

        Args:
            xz: (x, z) in bracket coordinates (mm).

        Returns:
            tuple: (x, z) in wing coordinates (mm).
        """
        x_b, z_b = float(xz[0]), float(xz[1])
        origin_x, origin_z = self.seat_origin_wing_xz()
        return (x_b + origin_x, z_b + origin_z)

    def wing_xz_to_bracket_xz(self, xz):
        """Maps a wing XZ point onto the bracket datum plane.

        Args:
            xz: (x, z) in wing coordinates (mm).

        Returns:
            tuple: (x, z) in bracket coordinates (mm).
        """
        x_w, z_w = float(xz[0]), float(xz[1])
        origin_x, origin_z = self.seat_origin_wing_xz()
        return (x_w - origin_x, z_w - origin_z)

    def wing_point_to_bracket(self, xyz):
        """Maps a wing 3D point into bracket coordinates for assembly checks.

        Args:
            xyz: (x, y, z) in wing coordinates (mm).

        Returns:
            tuple: (x, y, z) in bracket coordinates (mm).
        """
        x_w, y_w, z_w = float(xyz[0]), float(xyz[1]), float(xyz[2])
        x_b, z_b = self.wing_xz_to_bracket_xz((x_w, z_w))
        if self.mirror_span:
            y_b = self.y_clip_outboard - y_w
        else:
            y_b = y_w + self.y_clip_outboard
        return (x_b, y_b, z_b)

    def bracket_point_to_wing(self, xyz):
        """Maps a bracket 3D point into wing coordinates for assembly checks.

        Args:
            xyz: (x, y, z) in bracket coordinates (mm).

        Returns:
            tuple: (x, y, z) in wing coordinates (mm).
        """
        x_b, y_b, z_b = float(xyz[0]), float(xyz[1]), float(xyz[2])
        x_w, z_w = self.bracket_xz_to_wing_xz((x_b, z_b))
        if self.mirror_span:
            y_w = -(y_b - self.y_clip_outboard)
        else:
            y_w = y_b - self.y_clip_outboard
        return (x_w, y_w, z_w)

    def bracket_to_wing_translation(self):
        """Returns the translation applied after the optional span mirror.

        The clip face at y_clip_outboard lands on the wing root (Y = 0).
        With mirror_span, reflect the solid through XZ before translating.
        X and Z include the wing-root seat nudge so the clip stays on the rod.

        Returns:
            tuple: (dx, dy, dz) translation in mm.
        """
        y_face = -self.y_clip_outboard if self.mirror_span else self.y_clip_outboard
        origin_x, origin_z = self.seat_origin_wing_xz()
        return (
            origin_x,
            -y_face,
            origin_z,
        )

    def wire_exit_targets_wing(self, exit_order=("esc_power", "esc_data", "servo")):
        """Computes three root wire-exit X values centered on the cavity mouth.

        The group keeps the existing 6 mm spacing and is translated so its
        center sits at the cavity mouth X in wing coordinates. Z is unused by
        the slot planner; callers still verify the mouths fall inside the cavity.

        Args:
            exit_order: Fore-to-aft channel names matching WireChannelGenerator.

        Returns:
            dict: Mapping of channel name to wing-root exit X (mm), plus
            ``root_exit_x`` (bus center) and ``y_root_out`` (slightly past Y=0).
        """
        cavity_x_w, _ = self.bracket_xz_to_wing_xz(self.cavity_center_xz())
        spacing = self.channel_spacing
        # Fore-to-aft indices relative to the bus center.
        if tuple(exit_order) == ("servo", "esc_power", "esc_data"):
            offsets = {
                "servo": -spacing,
                "esc_power": 0.0,
                "esc_data": spacing,
            }
            root_exit_x = cavity_x_w
        else:
            offsets = {
                "esc_power": -spacing,
                "esc_data": 0.0,
                "servo": spacing,
            }
            root_exit_x = cavity_x_w

        targets = {name: root_exit_x + offsets[name] for name in offsets}
        targets["root_exit_x"] = root_exit_x
        # Overshoot the root face slightly so the slot cutter fully exits the solid.
        targets["y_root_out"] = -1.0
        return targets

    def cavity_mouth_wing_rect(self):
        """Returns the cavity mouth as a wing-root rectangle.

        Returns:
            dict: xmin, xmax, zmin, zmax in wing coordinates (mm).
        """
        x0, z0 = self.bracket_xz_to_wing_xz((self.cavity_x_min, self.cavity_z_min))
        x1, z1 = self.bracket_xz_to_wing_xz((self.cavity_x_max, self.cavity_z_max))
        return {
            "xmin": min(x0, x1),
            "xmax": max(x0, x1),
            "zmin": min(z0, z1),
            "zmax": max(z0, z1),
        }

    def to_dict(self):
        """Serializes the interface for JSON export and assembly checkers."""
        return {
            "spar_diameter": self.spar_diameter,
            "spar_x_from_le": self.spar_x_from_le,
            "spar_z_above_chord": self.spar_z_above_chord,
            "wing_root_forward_mm": self.wing_root_forward_mm,
            "wing_root_down_mm": self.wing_root_down_mm,
            "seat_origin_wing_xz": list(self.seat_origin_wing_xz()),
            "spar_insertion_depth": self.spar_insertion_depth,
            "buffer_thickness": self.buffer_thickness,
            "y_clip_outboard": self.y_clip_outboard,
            "y_mating_face": self.y_mating_face,
            "m2_clearance_dia": self.m2_clearance_dia,
            "m2_counterbore_dia": self.m2_counterbore_dia,
            "m2_counterbore_depth": self.m2_counterbore_depth,
            "insert_od": self.insert_od,
            "insert_depth": self.insert_depth,
            "insert_offsets": [list(p) for p in self.insert_offsets],
            "cavity_x_min": self.cavity_x_min,
            "cavity_x_max": self.cavity_x_max,
            "cavity_z_min": self.cavity_z_min,
            "cavity_z_max": self.cavity_z_max,
            "cavity_depth": self.cavity_depth,
            "mirror_span": self.mirror_span,
            "channel_spacing": self.channel_spacing,
            "electronics_screw_dia": self.electronics_screw_dia,
            "wing_face_extension_mm": self.wing_face_extension_mm,
            "electronics_screw_xy": [list(p) for p in self.electronics_screw_xy],
            "electronics_screw_keepout": self.electronics_screw_keepout,
            "m2_pattern_bracket_xz": [list(p) for p in self.m2_pattern_bracket_xz()],
            "m2_pattern_wing_xz": [list(p) for p in self.m2_pattern_wing_xz()],
            "cavity_mouth_wing": self.cavity_mouth_wing_rect(),
            "wire_exit_targets_wing": self.wire_exit_targets_wing(),
        }
