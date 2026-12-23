"""Bottom-surface friction-fit wire slot generator."""
import math

try:
    import FreeCAD as App
    import Part
except ImportError:  # Allow pure-Python path-planning tests without FreeCAD
    App = None
    Part = None

try:
    from components.servo_model import compute_wire_boot_xy
except ImportError:
    from cad.components.servo_model import compute_wire_boot_xy

# Vertical feed-through drop and connector slack reserved from the servo lead budget.
SERVO_VERTICAL_WIRE_MARGIN_MM = 15.0
# Extra depth above wire_width so wires sit cleanly below the bottom skin surface.
EXTRA_SLOT_DEPTH_MM = 1.5
# Extra lateral width on the horizontal ESC housing entry for easier support removal.
ESC_ENTRY_EXTRA_WIDTH_MM = 1.0


def polyline_length_xy(points):
    """Returns the planar length of an XY waypoint polyline.

    Args:
        points: Sequence of (x, y) waypoints.

    Returns:
        float: Polyline length (mm).
    """
    total = 0.0
    for i in range(1, len(points)):
        x0, y0 = points[i - 1][0], points[i - 1][1]
        x1, y1 = points[i][0], points[i][1]
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def estimate_servo_wire_length_mm(
    wing_geom,
    y_servo,
    root_exit_x,
    esc_inboard_xy,
    servo_specs,
    chord_ratio=0.50,
    vertical_margin_mm=SERVO_VERTICAL_WIRE_MARGIN_MM,
    y_root_out=-3.0,
    root_x_min=None,
    root_x_max=None,
):
    """Estimates servo lead length for a candidate pocket center Y.

    Plans the bottom-surface channel from the wire boot through the root exit,
    then adds vertical_margin_mm for the feed-through drop and connector slack.

    Args:
        wing_geom: Object with get_le_position(y) and get_chord_at(y).
        y_servo: Candidate servo center Y (mm).
        root_exit_x: Nominal root bus center X (mm).
        esc_inboard_xy: ESC wire exit (x, y) at the motor mount (mm).
        servo_specs: SERVO_SPECS entry with wire_boot offsets.
        chord_ratio: Chordwise pocket center as a fraction of local chord.
        vertical_margin_mm: Extra length reserved for vertical routing (mm).
        y_root_out: Root channel mouth Y (mm).
        root_x_min: Optional cavity mouth forward X (mm).
        root_x_max: Optional cavity mouth aft X (mm).

    Returns:
        float: Estimated wire length (mm).
    """
    y_servo = float(y_servo)
    le = wing_geom.get_le_position(y_servo)
    chord = wing_geom.get_chord_at(y_servo)
    x_servo = le.x + chord * float(chord_ratio)
    feed_x, feed_y = compute_wire_boot_xy(x_servo, y_servo, servo_specs)
    plan = WireChannelGenerator.plan_all_channel_routes(
        servo_feed_xy=(feed_x, feed_y),
        esc_inboard_xy=esc_inboard_xy,
        root_exit_x=root_exit_x,
        y_root_out=y_root_out,
        root_x_min=root_x_min,
        root_x_max=root_x_max,
    )
    return polyline_length_xy(plan["servo_waypoints"]) + float(vertical_margin_mm)


def clamp_servo_y_to_wire_reach(
    wing_geom,
    y_desired,
    root_exit_x,
    esc_inboard_xy,
    servo_specs,
    max_wire_length_mm,
    chord_ratio=0.50,
    vertical_margin_mm=SERVO_VERTICAL_WIRE_MARGIN_MM,
    y_root_out=-3.0,
    root_x_min=None,
    root_x_max=None,
):
    """Finds the farthest inboard-or-equal Y whose planned lead fits the budget.

    Args:
        wing_geom: Object with get_le_position(y) and get_chord_at(y).
        y_desired: Preferred servo center Y from aileron offset (mm).
        root_exit_x: Nominal root bus center X (mm).
        esc_inboard_xy: ESC wire exit (x, y) at the motor mount (mm).
        servo_specs: SERVO_SPECS entry used for boot offsets and body size.
        max_wire_length_mm: Lead-length budget (mm).
        chord_ratio: Chordwise pocket center as a fraction of local chord.
        vertical_margin_mm: Extra length reserved for vertical routing (mm).
        y_root_out: Root channel mouth Y (mm).
        root_x_min: Optional cavity mouth forward X (mm).
        root_x_max: Optional cavity mouth aft X (mm).

    Returns:
        float: Clamped servo center Y (mm).
    """
    y_hi = max(0.0, float(y_desired))
    budget = float(max_wire_length_mm)

    def wire_len(y):
        return estimate_servo_wire_length_mm(
            wing_geom=wing_geom,
            y_servo=y,
            root_exit_x=root_exit_x,
            esc_inboard_xy=esc_inboard_xy,
            servo_specs=servo_specs,
            chord_ratio=chord_ratio,
            vertical_margin_mm=vertical_margin_mm,
            y_root_out=y_root_out,
            root_x_min=root_x_min,
            root_x_max=root_x_max,
        )

    if wire_len(y_hi) <= budget:
        return y_hi

    y_lo = 0.0
    # Prefer the largest Y that still fits; binary search in [0, y_desired].
    for _ in range(24):
        y_mid = 0.5 * (y_lo + y_hi)
        if wire_len(y_mid) <= budget:
            y_lo = y_mid
        else:
            y_hi = y_mid
    return y_lo


class WireChannelGenerator:
    """Generates lofted bottom-surface flat friction-fit slots for edge-on wire retention."""

    def __init__(
        self,
        num_stations=16,
        extra_depth=EXTRA_SLOT_DEPTH_MM,
        esc_entry_extra_width=ESC_ENTRY_EXTRA_WIDTH_MM,
    ):
        self.num_stations = max(4, int(num_stations))
        self.extra_depth = float(extra_depth)
        self.esc_entry_extra_width = float(esc_entry_extra_width)

    def _make_slot_wire(
        self,
        x,
        y,
        z_bot,
        wire_width,
        wire_thickness,
        tangent_xy=(0.0, -1.0),
        z_floor=None,
        z_ceil=None,
    ):
        """Creates a flat friction-fit rectangular slot wire perpendicular to tangent_xy.

        Wires/ribbons are inserted edge-on: the narrower dimension (wire_thickness)
        is the lateral track width and the larger dimension (wire_width) is the
        slot depth into the wing above z_bot.
        """
        half_w = float(wire_thickness) / 2.0

        tx, ty = float(tangent_xy[0]), float(tangent_xy[1])
        t_len = math.hypot(tx, ty)
        if t_len < 1e-9:
            nx, ny = 1.0, 0.0
        else:
            tx, ty = tx / t_len, ty / t_len
            nx, ny = -ty, tx

        z_below = (z_bot - 2.0) if z_floor is None else float(z_floor)
        z_top = (z_bot + float(wire_width) + self.extra_depth) if z_ceil is None else float(z_ceil)

        def pt(lat, z):
            return App.Vector(x + lat * nx, y + lat * ny, z)

        pts = [
            pt(-half_w, z_below),
            pt(half_w, z_below),
            pt(half_w, z_top),
            pt(-half_w, z_top),
            pt(-half_w, z_below),
        ]
        return Part.Wire(Part.makePolygon(pts))

    def _make_keyhole_wire(
        self, x, y, z_bot, wire_width, wire_thickness, tangent_xy=(0.0, -1.0)
    ):
        """Backward-compatible alias for _make_slot_wire."""
        return self._make_slot_wire(
            x, y, z_bot, wire_width, wire_thickness, tangent_xy=tangent_xy
        )

    @staticmethod
    def _plan_pcb_waypoints_xy(
        start_xy,
        exit_x,
        y_root_out=-3.0,
        lead_out_y=6.0,
        min_parallel_run=18.0,
        lead_direction="-y",
    ):
        """Plans a 0/45/90-degree PCB-style polyline from start_xy to (exit_x, y_root_out)."""
        x0, y0 = float(start_xy[0]), float(start_xy[1])
        x1 = float(exit_x)
        y_out = float(y_root_out)

        if y0 <= 0.0:
            return [(x0, y0), (x1, y_out)]

        waypoints = [(x0, y0)]
        if lead_direction == "+x":
            lead = float(lead_out_y)
            if x1 > x0:
                lead = min(lead, max(0.0, 0.5 * (x1 - x0)))
            x_lead = x0 + lead
            y_lead = y0
            if lead > 1e-6:
                waypoints.append((x_lead, y_lead))
        else:
            lead = min(float(lead_out_y), max(0.0, 0.2 * y0))
            x_lead = x0
            y_lead = y0 - lead
            if lead > 1e-6:
                waypoints.append((x_lead, y_lead))

        dx = x1 - x_lead
        if abs(dx) < 1e-6:
            waypoints.append((x1, y_out))
            return waypoints

        bus_run = min(float(min_parallel_run), max(0.0, 0.4 * y_lead))
        avail_y = max(0.0, y_lead - bus_run)

        # Avoid < 2 mm chordwise stubs by allowing the 45-deg diagonal whenever
        # at least 15 mm of parallel bus remains before Y = 0.
        if abs(dx) <= avail_y or (y_lead - abs(dx) >= 15.0 and abs(dx) - avail_y < 2.0):
            y_bus = y_lead - abs(dx)
            waypoints.append((x1, y_bus))
        else:
            sign_x = 1.0 if dx > 0.0 else -1.0
            x_corner = x1 - sign_x * avail_y
            if abs(x_corner - x_lead) >= 1.5:
                waypoints.append((x_corner, y_lead))
            if avail_y > 1e-6:
                waypoints.append((x1, bus_run))
            else:
                waypoints.append((x1, y_lead))

        waypoints.append((x1, y_out))
        return waypoints

    @staticmethod
    def _sample_filleted_path(
        waypoints_xy, fillet_radius=8.0, pts_per_arc=6, step_mm=12.0
    ):
        """Samples a 2D polyline with circular-arc fillets, returning (x, y, tx, ty)."""
        cleaned = []
        for pt in waypoints_xy:
            px, py = float(pt[0]), float(pt[1])
            if not cleaned or math.hypot(px - cleaned[-1][0], py - cleaned[-1][1]) > 1e-6:
                cleaned.append((px, py))

        if len(cleaned) < 2:
            raise ValueError("Need at least two distinct waypoints to sample a path.")

        n = len(cleaned)
        if n == 2 or fillet_radius <= 0.0:
            samples = []
            for i in range(n - 1):
                p0, p1 = cleaned[i], cleaned[i + 1]
                seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
                tx = (p1[0] - p0[0]) / seg_len
                ty = (p1[1] - p0[1]) / seg_len
                k_steps = max(2, int(math.ceil(seg_len / step_mm)))
                start_k = 0 if i == 0 else 1
                for k in range(start_k, k_steps + 1):
                    t = k / k_steps
                    samples.append((
                        p0[0] + t * (p1[0] - p0[0]),
                        p0[1] + t * (p1[1] - p0[1]),
                        tx,
                        ty,
                    ))
            return samples

        # Precompute fillet trims at interior vertices
        fillets = []
        for i in range(1, n - 1):
            p_prev, p_curr, p_next = cleaned[i - 1], cleaned[i], cleaned[i + 1]
            v_in = (p_curr[0] - p_prev[0], p_curr[1] - p_prev[1])
            v_out = (p_next[0] - p_curr[0], p_next[1] - p_curr[1])
            len_in = math.hypot(*v_in)
            len_out = math.hypot(*v_out)
            u_in = (v_in[0] / len_in, v_in[1] / len_in)
            u_out = (v_out[0] / len_out, v_out[1] / len_out)

            dot = max(-1.0, min(1.0, u_in[0] * u_out[0] + u_in[1] * u_out[1]))
            cross = u_in[0] * u_out[1] - u_in[1] * u_out[0]
            if abs(cross) < 1e-6:
                fillets.append(None)
                continue

            alpha = math.acos(dot)
            trim_ideal = fillet_radius * math.tan(alpha / 2.0)
            trim = min(trim_ideal, 0.45 * len_in, 0.45 * len_out)
            r_eff = trim / math.tan(alpha / 2.0)

            t_in = (p_curr[0] - trim * u_in[0], p_curr[1] - trim * u_in[1])
            t_out = (p_curr[0] + trim * u_out[0], p_curr[1] + trim * u_out[1])
            turn_sign = 1.0 if cross > 0.0 else -1.0
            n_in = (-turn_sign * u_in[1], turn_sign * u_in[0])
            center = (t_in[0] + r_eff * n_in[0], t_in[1] + r_eff * n_in[1])
            theta0 = math.atan2(t_in[1] - center[1], t_in[0] - center[0])
            dtheta = turn_sign * alpha
            fillets.append((t_in, t_out, center, r_eff, theta0, dtheta, turn_sign))

        samples = []

        def append_sample(x, y, tx, ty):
            if not samples or math.hypot(x - samples[-1][0], y - samples[-1][1]) > 1e-4:
                samples.append((x, y, tx, ty))

        def append_straight(p0, p1):
            seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            if seg_len < 1e-4:
                return
            tx = (p1[0] - p0[0]) / seg_len
            ty = (p1[1] - p0[1]) / seg_len
            k_steps = max(1, int(math.ceil(seg_len / step_mm)))
            for k in range(k_steps + 1):
                t = k / k_steps
                append_sample(
                    p0[0] + t * (p1[0] - p0[0]),
                    p0[1] + t * (p1[1] - p0[1]),
                    tx,
                    ty,
                )

        cursor = cleaned[0]
        for idx, fillet in enumerate(fillets):
            if fillet is None:
                p_curr = cleaned[idx + 1]
                append_straight(cursor, p_curr)
                cursor = p_curr
                continue

            t_in, t_out, center, r_eff, theta0, dtheta, turn_sign = fillet
            append_straight(cursor, t_in)
            for k in range(pts_per_arc + 1):
                theta = theta0 + (k / pts_per_arc) * dtheta
                ax = center[0] + r_eff * math.cos(theta)
                ay = center[1] + r_eff * math.sin(theta)
                tx = -turn_sign * math.sin(theta)
                ty = turn_sign * math.cos(theta)
                append_sample(ax, ay, tx, ty)
            cursor = t_out

        append_straight(cursor, cleaned[-1])
        if len(samples) <= 2:
            return samples

        # Enforce minimum spacing between intermediate loft stations to prevent
        # near-coincident cross-sections from causing BOPAlgo SelfIntersect.
        min_step_dist = 1.5
        filtered = [samples[0]]
        for s in samples[1:-1]:
            if math.hypot(s[0] - filtered[-1][0], s[1] - filtered[-1][1]) >= min_step_dist:
                filtered.append(s)
        if math.hypot(samples[-1][0] - filtered[-1][0], samples[-1][1] - filtered[-1][1]) < min_step_dist and len(filtered) > 1:
            filtered[-1] = samples[-1]
        else:
            filtered.append(samples[-1])
        return filtered

    @staticmethod
    def _compute_inboard_path_length(path_pts):
        """Computes 3D path length for the portion of path_pts with y >= 0."""
        path_len = 0.0
        for i in range(len(path_pts) - 1):
            p0, p1 = path_pts[i], path_pts[i + 1]
            if p0.y >= 0.0 and p1.y >= 0.0:
                path_len += (p1 - p0).Length
            elif p0.y > 0.0 and p1.y < 0.0:
                frac = p0.y / (p0.y - p1.y)
                path_len += frac * (p1 - p0).Length
            elif p0.y < 0.0 and p1.y > 0.0:
                frac = p1.y / (p1.y - p0.y)
                path_len += frac * (p1 - p0).Length
        return path_len

    def _clamped_slot_z_ceil(self, z_bot, z_top, wire_width):
        """Returns clamped z_ceil if full slot depth would breach the top skin, else None."""
        target_z_top = z_bot + float(wire_width) + self.extra_depth
        if target_z_top > z_top - 0.8:
            return max(z_bot + 0.5, z_top - 0.8)
        return None

    def create_routed_channel(
        self,
        wing_geom,
        waypoints_xy,
        wire_width,
        wire_thickness,
        fillet_radius=8.0,
    ):
        """Lofts a bottom-surface flat friction-fit slot along a filleted 2D path."""
        samples = self._sample_filleted_path(waypoints_xy, fillet_radius=fillet_radius)
        wires = []
        path_pts = []
        for xi, yi, tx, ty in samples:
            y_query = max(0.0, min(wing_geom.half_span, yi))
            z_bot, z_top = wing_geom.get_surface_z(xi, y_query)
            z_ceil = self._clamped_slot_z_ceil(z_bot, z_top, wire_width)
            wires.append(
                self._make_slot_wire(
                    xi,
                    yi,
                    z_bot,
                    wire_width,
                    wire_thickness,
                    tangent_xy=(tx, ty),
                    z_ceil=z_ceil,
                )
            )
            path_pts.append(App.Vector(xi, yi, z_bot))

        channel_solid = Part.makeLoft(wires, True, True)
        return channel_solid, self._compute_inboard_path_length(path_pts)

    def create_channel(self, wing_geom, start_xy, end_xy, wire_width, wire_thickness):
        """Lofts a straight bottom-surface flat friction-fit slot from start_xy to end_xy."""
        x0, y0 = float(start_xy[0]), float(start_xy[1])
        x1, y1 = float(end_xy[0]), float(end_xy[1])
        tx, ty = x1 - x0, y1 - y0

        wires = []
        path_pts = []
        for i in range(self.num_stations):
            t = i / (self.num_stations - 1)
            xi = x0 + t * (x1 - x0)
            yi = y0 + t * (y1 - y0)
            y_query = max(0.0, min(wing_geom.half_span, yi))
            z_bot, z_top = wing_geom.get_surface_z(xi, y_query)
            z_ceil = self._clamped_slot_z_ceil(z_bot, z_top, wire_width)
            wires.append(
                self._make_slot_wire(
                    xi,
                    yi,
                    z_bot,
                    wire_width,
                    wire_thickness,
                    tangent_xy=(tx, ty),
                    z_ceil=z_ceil,
                )
            )
            path_pts.append(App.Vector(xi, yi, z_bot))

        channel_solid = Part.makeLoft(wires, True, True)
        return channel_solid, self._compute_inboard_path_length(path_pts)

    @staticmethod
    def _first_straight_end_x(waypoints_xy, fillet_radius=8.0):
        """Returns the X coordinate where the initial +X straight segment ends before its fillet."""
        if len(waypoints_xy) < 2:
            return float(waypoints_xy[0][0])
        p0, p1 = waypoints_xy[0], waypoints_xy[1]
        x1 = float(p1[0])
        if len(waypoints_xy) < 3 or fillet_radius <= 0.0:
            return x1

        p2 = waypoints_xy[2]
        v_in = (p1[0] - p0[0], p1[1] - p0[1])
        v_out = (p2[0] - p1[0], p2[1] - p1[1])
        len_in = math.hypot(*v_in)
        len_out = math.hypot(*v_out)
        if len_in < 1e-6 or len_out < 1e-6:
            return x1

        u_in = (v_in[0] / len_in, v_in[1] / len_in)
        u_out = (v_out[0] / len_out, v_out[1] / len_out)
        dot = max(-1.0, min(1.0, u_in[0] * u_out[0] + u_in[1] * u_out[1]))
        cross = u_in[0] * u_out[1] - u_in[1] * u_out[0]
        if abs(cross) < 1e-6:
            return x1

        alpha = math.acos(dot)
        trim_ideal = float(fillet_radius) * math.tan(alpha / 2.0)
        trim = min(trim_ideal, 0.45 * len_in, 0.45 * len_out)
        return x1 - trim * u_in[0]

    @staticmethod
    def _first_straight_end_y(waypoints_xy, fillet_radius=8.0):
        """Returns the Y coordinate where an initial -Y straight segment ends before its fillet."""
        if len(waypoints_xy) < 2:
            return float(waypoints_xy[0][1])
        p0, p1 = waypoints_xy[0], waypoints_xy[1]
        y1 = float(p1[1])
        if len(waypoints_xy) < 3 or fillet_radius <= 0.0:
            return y1

        p2 = waypoints_xy[2]
        v_in = (p1[0] - p0[0], p1[1] - p0[1])
        v_out = (p2[0] - p1[0], p2[1] - p1[1])
        len_in = math.hypot(*v_in)
        len_out = math.hypot(*v_out)
        if len_in < 1e-6 or len_out < 1e-6:
            return y1

        u_in = (v_in[0] / len_in, v_in[1] / len_in)
        u_out = (v_out[0] / len_out, v_out[1] / len_out)
        dot = max(-1.0, min(1.0, u_in[0] * u_out[0] + u_in[1] * u_out[1]))
        cross = u_in[0] * u_out[1] - u_in[1] * u_out[0]
        if abs(cross) < 1e-6:
            return y1

        alpha = math.acos(dot)
        trim_ideal = float(fillet_radius) * math.tan(alpha / 2.0)
        trim = min(trim_ideal, 0.45 * len_in, 0.45 * len_out)
        return y1 - trim * u_in[1]

    def _create_tapered_esc_side_entry(
        self,
        wing_geom,
        x_pos,
        y_esc_start,
        y_saddle_inboard,
        wire_width,
        wire_thickness,
        recess_depth=1.8,
        z_c=None,
        min_overlap_y=None,
    ):
        """Creates a bottom-open side-entry transition along -Y from the ESC bay.

        Keeps z_floor at zb + recess_depth - 0.8 above the bottom_bracket lower
        flange, then opens through the bottom wing skin inboard of y_saddle_inboard
        before the routed channel's first fillet arc begins.
        """
        y_start = float(y_esc_start)
        y_end = float(y_saddle_inboard)
        y_overlap = y_end - 3.5
        if min_overlap_y is not None:
            y_overlap = max(y_overlap, float(min_overlap_y))
        y_overlap = min(y_end - 1.5, y_overlap)
        y_taper_end = y_end - 0.72 * (y_end - y_overlap)

        slot_depth = float(wire_width) + self.extra_depth
        zb0, _ = wing_geom.get_surface_z(x_pos, y_start)
        z_ceil_esc = (
            max(float(z_c), zb0 + recess_depth + slot_depth + 1.0)
            if z_c is not None
            else zb0 + recess_depth + slot_depth + 2.5
        )

        stations = [
            (y_start, True, 0.0, 0.0),
            (0.5 * (y_start + y_end), True, 0.5, 0.0),
            (y_end + 0.2, True, 1.0, 0.0),
            (y_end - 0.2, False, 1.0, 0.05),
            (y_taper_end, False, 1.0, 1.0),
            (y_overlap, False, 1.0, 1.0),
        ]
        wires = []
        for yi, above_shell, esc_frac, post_frac in stations:
            zb, zt = wing_geom.get_surface_z(x_pos, yi)
            z_floor = (zb + recess_depth - 0.8) if above_shell else (zb - 2.0)
            z_ceil_at_saddle = zb + recess_depth + slot_depth + 0.5
            z_ceil_slot = zb + slot_depth
            if post_frac == 0.0:
                z_ceil = z_ceil_esc + esc_frac * (z_ceil_at_saddle - z_ceil_esc)
            else:
                z_ceil = z_ceil_at_saddle + post_frac * (z_ceil_slot - z_ceil_at_saddle)
            z_ceil = min(z_ceil, zt - 0.8)
            wires.append(
                self._make_slot_wire(
                    x_pos,
                    yi,
                    zb,
                    wire_width,
                    float(wire_thickness),
                    tangent_xy=(0.0, -1.0),
                    z_floor=z_floor,
                    z_ceil=z_ceil,
                )
            )
        return Part.makeLoft(wires, True, True), abs(y_start - y_end)

    def _create_tapered_esc_entry(
        self,
        wing_geom,
        x_esc_start,
        x_saddle_end,
        y_pos,
        wire_width,
        wire_thickness,
        recess_depth=1.8,
        z_c=None,
        max_overlap_x=None,
        extra_width=None,
    ):
        """Creates an individual tapered slot from the ESC bay down behind the clamshell shell.

        For x <= x_saddle_end, z_floor stays at z_bot + recess_depth so the motor mount
        bottom shell is never cut. That horizontal entry is widened by extra_width
        (defaulting to self.esc_entry_extra_width) so print support is easier to clear,
        then tapers back to wire_thickness behind x_saddle_end before the routed
        channel's first fillet arc begins.
        """
        x_start = float(x_esc_start)
        x_end = float(x_saddle_end)
        x_overlap = x_end + 3.5
        if max_overlap_x is not None:
            x_overlap = min(x_overlap, float(max_overlap_x))
        x_overlap = max(x_end + 1.5, x_overlap)
        x_taper_end = x_end + 0.72 * (x_overlap - x_end)

        width_add = (
            self.esc_entry_extra_width if extra_width is None else float(extra_width)
        )
        slot_depth = float(wire_width) + self.extra_depth
        zb_start, _ = wing_geom.get_surface_z(x_start, y_pos)
        z_ceil_esc = (
            max(float(z_c), zb_start + recess_depth + slot_depth + 1.0)
            if z_c is not None
            else zb_start + recess_depth + slot_depth + 2.5
        )

        # Stations:
        # - For x <= x_end - 0.2: z_floor sits 0.8 mm below recess ceiling (into empty space,
        #   avoiding coplanar thin-wall slivers while never touching bottom_bracket), and
        #   lateral width stays at wire_thickness + width_add for easier support removal.
        # - z_ceil maintains full slot_depth + 0.5 mm clearance above recess_depth up to x_end,
        #   then both ceiling and width taper smoothly back to the nominal bottom slot.
        stations = [
            (x_start, True, 0.0, 0.0),
            (0.5 * (x_start + x_end), True, 0.5, 0.0),
            (x_end - 0.2, True, 1.0, 0.0),
            (x_end + 0.2, False, 1.0, 0.05),
            (x_taper_end, False, 1.0, 1.0),
            (x_overlap, False, 1.0, 1.0),
        ]
        wires = []
        for xi, above_shell, esc_frac, post_frac in stations:
            zb, zt = wing_geom.get_surface_z(xi, y_pos)
            z_floor = (zb + recess_depth - 0.8) if above_shell else (zb - 2.0)
            z_ceil_at_saddle = zb + recess_depth + slot_depth + 0.5
            z_ceil_slot = zb + slot_depth
            if post_frac == 0.0:
                z_ceil = z_ceil_esc + esc_frac * (z_ceil_at_saddle - z_ceil_esc)
            else:
                z_ceil = z_ceil_at_saddle + post_frac * (z_ceil_slot - z_ceil_at_saddle)
            z_ceil = min(z_ceil, zt - 0.8)
            station_thickness = float(wire_thickness) + (1.0 - post_frac) * width_add
            wires.append(
                self._make_slot_wire(
                    xi,
                    y_pos,
                    zb,
                    wire_width,
                    station_thickness,
                    tangent_xy=(1.0, 0.0),
                    z_floor=z_floor,
                    z_ceil=z_ceil,
                )
            )
        return Part.makeLoft(wires, True, True), (x_end - x_start)

    @staticmethod
    def resolve_root_exit_x(
        root_exit_x,
        esc_inboard_x,
        channel_spacing=6.0,
        lead_out_y=6.0,
        servo_feed_xy=None,
        esc_inboard_y=None,
        esc_peg_offset=5.0,
    ):
        """Computes the effective root bus center X so ESC slots always route aft.

        Ensures the forwardmost ESC exit sits at least 2 * lead_out_y aft of
        esc_inboard_x so the +X lead-out clears the tapered ESC entry and turns
        45 degrees aft-inboard without bending forward. When servo_feed_xy sits
        inboard of the ESC exits and forward of the ESC descent, the servo moves
        to the forward slot so the bus center aligns with esc_power instead.

        Args:
            root_exit_x: Nominal root bus center X coordinate (mm).
            esc_inboard_x: Chordwise X where ESC slots exit the motor mount (mm).
            channel_spacing: Chordwise center-to-center spacing at the root (mm).
            lead_out_y: Straight +X lead-out length behind the motor mount (mm).
            servo_feed_xy: Optional (x, y) of the servo wire feed-through hole (mm).
            esc_inboard_y: Optional spanwise Y center of the motor mount (mm).
            esc_peg_offset: Spanwise half-offset of ESC slots around clamping peg (mm).

        Returns:
            float: Effective root bus center X coordinate (mm).
        """
        spacing = float(channel_spacing)
        min_esc_pwr_x = float(esc_inboard_x) + 2.0 * float(lead_out_y)
        aft_mode_root_x = max(float(root_exit_x), min_esc_pwr_x + spacing)

        if servo_feed_xy is not None and esc_inboard_y is not None:
            sx, sy = float(servo_feed_xy[0]), float(servo_feed_xy[1])
            esc_dat_y = float(esc_inboard_y) + float(esc_peg_offset)
            if sy < esc_dat_y + spacing and sx < aft_mode_root_x + spacing:
                # Fore-to-aft order is (servo, esc_power, esc_data); bus center is esc_power.
                return max(float(root_exit_x), min_esc_pwr_x, sx + spacing)

        return aft_mode_root_x

    @staticmethod
    def _fit_root_exits(x_srv, x_pwr, x_dat, x_min, x_max, esc_floor):
        """Slides the three root exits into [x_min, x_max].

        ESC exits stay at or aft of esc_floor so their traces do not bend
        forward into the motor mount. Returns the shifted (servo, power, data)
        chordwise stations.
        """
        if x_min is None or x_max is None:
            return (float(x_srv), float(x_pwr), float(x_dat))
        x_srv, x_pwr, x_dat = float(x_srv), float(x_pwr), float(x_dat)
        lo = min(x_srv, x_pwr, x_dat)
        hi = max(x_srv, x_pwr, x_dat)
        shift = 0.0
        if hi > float(x_max):
            shift -= hi - float(x_max)
        if lo + shift < float(x_min):
            shift += float(x_min) - (lo + shift)
        esc_lo = min(x_pwr, x_dat)
        if esc_lo + shift < float(esc_floor):
            shift += float(esc_floor) - (esc_lo + shift)
        return (x_srv + shift, x_pwr + shift, x_dat + shift)

    @staticmethod
    def _plan_side_esc_waypoints_xy(
        start_xy, exit_x, y_root_out=-3.0, bus_y=2.0, min_lead_y=4.0
    ):
        """Plans a -Y -> 45-deg -> -Y PCB polyline for a side-exiting ESC channel."""
        xs, ys = float(start_xy[0]), float(start_xy[1])
        xe = float(exit_x)
        y_out = float(y_root_out)
        dx = xe - xs
        if abs(dx) < 1e-6:
            return [(xs, ys), (xe, y_out)]

        y_b = min(float(bus_y), max(2.0, ys - float(min_lead_y) - abs(dx)))
        y_t = y_b + abs(dx)
        if y_t <= ys - float(min_lead_y):
            return [(xs, ys), (xs, y_t), (xe, y_b), (xe, y_out)]

        y_lead = max(y_b, ys - float(min_lead_y))
        avail = max(0.0, y_lead - y_b)
        sign_x = 1.0 if dx > 0.0 else -1.0
        x_corner = xe - sign_x * avail
        if abs(x_corner - xs) < 1.5:
            return [(xs, ys), (xs, y_lead), (xe, y_b), (xe, y_out)]
        return [(xs, ys), (xs, y_lead), (x_corner, y_lead), (xe, y_b), (xe, y_out)]

    @classmethod
    def plan_all_channel_routes(
        cls,
        servo_feed_xy,
        esc_inboard_xy,
        root_exit_x,
        channel_spacing=6.0,
        lead_out_y=6.0,
        min_parallel_run=18.0,
        esc_peg_offset=5.0,
        y_root_out=-3.0,
        root_x_min=None,
        root_x_max=None,
    ):
        """Plans non-crossing 2D waypoints for side-exiting ESC and servo slots.

        Both ESC slots exit the inboard (-Y) side of the motor saddle ahead of
        the clamping peg and fixed carbon spar, run straight inboard (-Y) ahead
        of the spar, and turn 45 degrees aft-inboard near the root where the
        airfoil provides clearance beneath the spar.
        """
        del esc_peg_offset  # Side-entry exits are spaced along X, not around the aft peg.
        spacing = float(channel_spacing)
        lead = float(lead_out_y)
        esc_x, esc_y = float(esc_inboard_xy[0]), float(esc_inboard_xy[1])
        sx, sy = float(servo_feed_xy[0]), float(servo_feed_xy[1])

        esc_pwr_start = (esc_x - 0.5 * spacing, esc_y)
        esc_dat_start = (esc_x + 0.5 * spacing, esc_y)

        servo_inboard_and_fore = (
            sy < esc_y + spacing and sx < esc_pwr_start[0] + spacing
        )

        if servo_inboard_and_fore:
            exit_order = ("servo", "esc_power", "esc_data")
            if root_x_min is not None:
                x_srv = float(root_x_min) + 1.6
                esc_bus_y = 2.0
            else:
                x_srv = min(float(root_exit_x) - spacing, sx)
                esc_bus_y = float(min_parallel_run)
            x_pwr = max(esc_pwr_start[0], x_srv + spacing)
            x_dat = x_pwr + spacing
        else:
            exit_order = ("esc_power", "esc_data", "servo")
            if root_x_min is not None:
                x_pwr = max(esc_pwr_start[0], float(root_x_min) + 1.6)
                esc_bus_y = 2.0
            else:
                x_pwr = max(esc_pwr_start[0], float(root_exit_x) - spacing)
                esc_bus_y = float(min_parallel_run)
            x_dat = x_pwr + spacing
            x_srv = x_dat + spacing

        if root_x_max is not None:
            hi = max(x_srv, x_pwr, x_dat)
            limit_hi = float(root_x_max) - 1.0
            if hi > limit_hi:
                shift = hi - limit_hi
                if root_x_min is not None:
                    shift = min(shift, min(x_srv, x_pwr, x_dat) - (float(root_x_min) + 1.0))
                shift = min(shift, x_pwr - esc_pwr_start[0])
                if shift > 0.0:
                    x_srv -= shift
                    x_pwr -= shift
                    x_dat -= shift

        effective_root_exit_x = x_pwr if servo_inboard_and_fore else x_dat

        esc_pwr_waypoints = cls._plan_side_esc_waypoints_xy(
            esc_pwr_start,
            x_pwr,
            y_root_out=y_root_out,
            bus_y=esc_bus_y,
        )
        esc_dat_waypoints = cls._plan_side_esc_waypoints_xy(
            esc_dat_start,
            x_dat,
            y_root_out=y_root_out,
            bus_y=esc_bus_y,
        )

        # Keep servo 45-deg descent at least min_diag_sep aft of esc_dat's diagonal.
        esc_dat_diag_c = x_dat + esc_dat_waypoints[-2][1]
        min_diag_sep = spacing * math.sqrt(2.0)
        req_diag = esc_dat_diag_c + min_diag_sep
        servo_lead_y = min(lead, max(0.0, 0.2 * sy))

        if not servo_inboard_and_fore and x_srv > sx and (sx + sy) < req_diag:
            x_clear = min(x_srv, req_diag - sy)
            tail = cls._plan_pcb_waypoints_xy(
                (x_clear, sy),
                x_srv,
                y_root_out=y_root_out,
                lead_out_y=0.0,
                min_parallel_run=min_parallel_run,
                lead_direction="-y",
            )
            servo_waypoints = [(sx, sy)] + tail
        else:
            effective_servo_lead = lead
            if (
                not servo_inboard_and_fore
                and x_srv > sx
                and (sx + (sy - servo_lead_y)) < req_diag
            ):
                effective_servo_lead = max(0.0, (sx + sy) - req_diag)
            servo_waypoints = cls._plan_pcb_waypoints_xy(
                (sx, sy),
                x_srv,
                y_root_out=y_root_out,
                lead_out_y=effective_servo_lead,
                min_parallel_run=min_parallel_run,
                lead_direction="-y",
            )

        return {
            "effective_root_exit_x": effective_root_exit_x,
            "exit_order": exit_order,
            "esc_pwr_start": esc_pwr_start,
            "esc_dat_start": esc_dat_start,
            "esc_pwr_waypoints": esc_pwr_waypoints,
            "esc_dat_waypoints": esc_dat_waypoints,
            "servo_waypoints": servo_waypoints,
        }

    def create_all_channels(
        self,
        wing_geom,
        servo_feed_xy,
        esc_inboard_xy,
        root_exit_x,
        servo_wire_w=2.4,
        servo_wire_t=0.8,
        esc_power_w=3.2,
        esc_power_t=2.0,
        esc_data_w=1.7,
        esc_data_t=1.0,
        channel_spacing=6.0,
        fillet_radius=8.0,
        lead_out_y=6.0,
        min_parallel_run=18.0,
        esc_taper_start_x=None,
        esc_recess_depth=1.8,
        esc_z_c=None,
        esc_peg_offset=5.0,
        y_root_out=-3.0,
        root_x_min=None,
        root_x_max=None,
        esc_taper_start_y=None,
        esc_saddle_inboard_y=None,
        include_servo_channel=True,
    ):
        """Generates PCB-routed bottom-surface flat friction-fit slots exiting evenly at the root.

        Exits are ordered to prevent crossings for both outboard and inboard servo
        placements, and ESC channels exit the inboard (-Y) side of the motor saddle
        ahead of the fixed carbon spar. Callers may pass y_root_out so the mouths
        open into a connector cavity just inboard of the root face.

        Returns:
            tuple: (combined_cutter, lengths_dict)
        """
        y_root_out = float(y_root_out)
        plan = self.plan_all_channel_routes(
            servo_feed_xy=servo_feed_xy,
            esc_inboard_xy=esc_inboard_xy,
            root_exit_x=root_exit_x,
            channel_spacing=channel_spacing,
            lead_out_y=lead_out_y,
            min_parallel_run=min_parallel_run,
            esc_peg_offset=esc_peg_offset,
            y_root_out=y_root_out,
            root_x_min=root_x_min,
            root_x_max=root_x_max,
        )
        esc_pwr_start = plan["esc_pwr_start"]
        esc_dat_start = plan["esc_dat_start"]
        esc_pwr_waypoints = plan["esc_pwr_waypoints"]
        esc_dat_waypoints = plan["esc_dat_waypoints"]
        servo_waypoints = plan["servo_waypoints"]

        esc_pwr_ch, esc_pwr_len = self.create_routed_channel(
            wing_geom, esc_pwr_waypoints, esc_power_w, esc_power_t, fillet_radius=fillet_radius
        )
        esc_dat_ch, esc_dat_len = self.create_routed_channel(
            wing_geom, esc_dat_waypoints, esc_data_w, esc_data_t, fillet_radius=fillet_radius
        )

        if esc_taper_start_y is not None:
            y_saddle_in = (
                float(esc_saddle_inboard_y)
                if esc_saddle_inboard_y is not None
                else float(esc_inboard_xy[1]) + 0.5
            )
            pwr_min_overlap_y = (
                self._first_straight_end_y(esc_pwr_waypoints, fillet_radius=fillet_radius)
                + 0.1
            )
            dat_min_overlap_y = (
                self._first_straight_end_y(esc_dat_waypoints, fillet_radius=fillet_radius)
                + 0.1
            )
            pwr_taper, pwr_taper_len = self._create_tapered_esc_side_entry(
                wing_geom,
                esc_pwr_start[0],
                esc_taper_start_y,
                y_saddle_in,
                esc_power_w,
                esc_power_t,
                recess_depth=esc_recess_depth,
                z_c=esc_z_c,
                min_overlap_y=pwr_min_overlap_y,
            )
            dat_taper, dat_taper_len = self._create_tapered_esc_side_entry(
                wing_geom,
                esc_dat_start[0],
                esc_taper_start_y,
                y_saddle_in,
                esc_data_w,
                esc_data_t,
                recess_depth=esc_recess_depth,
                z_c=esc_z_c,
                min_overlap_y=dat_min_overlap_y,
            )
            esc_pwr_ch = esc_pwr_ch.fuse(pwr_taper)
            esc_dat_ch = esc_dat_ch.fuse(dat_taper)
            esc_pwr_len += pwr_taper_len
            esc_dat_len += dat_taper_len
        elif esc_taper_start_x is not None:
            x_saddle_end = esc_inboard_xy[0] - 0.5
            pwr_max_overlap = self._first_straight_end_x(
                esc_pwr_waypoints, fillet_radius=fillet_radius
            ) - 0.1
            dat_max_overlap = self._first_straight_end_x(
                esc_dat_waypoints, fillet_radius=fillet_radius
            ) - 0.1
            pwr_taper, pwr_taper_len = self._create_tapered_esc_entry(
                wing_geom,
                esc_taper_start_x,
                x_saddle_end,
                esc_pwr_start[1],
                esc_power_w,
                esc_power_t,
                recess_depth=esc_recess_depth,
                z_c=esc_z_c,
                max_overlap_x=pwr_max_overlap,
            )
            dat_taper, dat_taper_len = self._create_tapered_esc_entry(
                wing_geom,
                esc_taper_start_x,
                x_saddle_end,
                esc_dat_start[1],
                esc_data_w,
                esc_data_t,
                recess_depth=esc_recess_depth,
                z_c=esc_z_c,
                max_overlap_x=dat_max_overlap,
            )
            esc_pwr_ch = esc_pwr_ch.fuse(pwr_taper)
            esc_dat_ch = esc_dat_ch.fuse(dat_taper)
            esc_pwr_len += pwr_taper_len
            esc_dat_len += dat_taper_len

        if include_servo_channel:
            servo_ch, servo_len = self.create_routed_channel(
                wing_geom,
                servo_waypoints,
                servo_wire_w,
                servo_wire_t,
                fillet_radius=fillet_radius,
            )
            combined = esc_pwr_ch.fuse(esc_dat_ch).fuse(servo_ch)
            servo_mode = "bottom_slot"
        else:
            servo_len = polyline_length_xy(servo_waypoints)
            combined = esc_pwr_ch.fuse(esc_dat_ch)
            servo_mode = "internal"

        lengths = {
            "servo_channel_mm": round(servo_len, 2),
            "servo_channel_mode": servo_mode,
            "esc_power_channel_mm": round(esc_pwr_len, 2),
            "esc_data_channel_mm": round(esc_dat_len, 2),
            "servo_root_x_mm": round(servo_waypoints[-1][0], 2),
            "esc_power_root_x_mm": round(esc_pwr_waypoints[-1][0], 2),
            "esc_data_root_x_mm": round(esc_dat_waypoints[-1][0], 2),
        }
        return combined, lengths
