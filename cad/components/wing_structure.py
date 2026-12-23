"""Continuous-path micro-slit internal wing structure for LW-PLA printing."""
import math

try:
    import FreeCAD as App
    import Part
except ImportError:  # Allow pure-Python planning helpers without FreeCAD
    App = None
    Part = None

# Micro-slit width narrow enough for adjacent single-wall beads (0.45 mm line width)
# to thermally fuse across the gap without splitting the trailing edge or webs,
# while remaining open when slicer gap-closing radius is set to 0.0 mm.
DEFAULT_SLIT_WIDTH_MM = 0.02
DEFAULT_SLICE_GAP_CLOSING_RADIUS_MM = 0.0
# Normal clearance preserved to both upper and lower outer skins (mm).
DEFAULT_SKIN_STOP_MM = 0.85
# Minimum gap between rib slits and shear webs so adjacent slits never pinch.
DEFAULT_WEB_GAP_MM = 1.0
# Maximum overhang angle from vertical print axis (+Y in wing frame, +Z in print frame).
DEFAULT_RIB_ANGLE_DEG = 45.0
# Spanwise spacing for parallel diagonal ribs in the main wing box.
DEFAULT_RIB_PITCH_MM = 38.0
DEFAULT_SPAR_CHORD_RATIO = 0.28
DEFAULT_AFT_WEB_CHORD_RATIO = 0.72
DEFAULT_LE_MARGIN_RATIO = 0.06
DEFAULT_BLUNT_TE_MM = 1.6
DEFAULT_TRUNK_LE_STOP_MM = 1.5
# Typical active-foaming Aero PLA / LW-PLA effective printed density (g/cm^3).
DEFAULT_LW_PLA_DENSITY_G_CM3 = 0.65
DEFAULT_LINE_WIDTH_MM = 0.45

_MIN_RIB_LENGTH_MM = 4.0
_MIN_CORE_THICKNESS_MM = 0.5
_CUTTER_Y_OVERSHOOT_MM = 2.0
_TRUNK_TE_OVERSHOOT_MM = 5.0


def _require_freecad():
    """Raises RuntimeError when FreeCAD geometry builders are called without FreeCAD."""
    if App is None or Part is None:
        raise RuntimeError("FreeCAD is required for wing structure geometry")


def _tight_bound_box(shape):
    """Returns exact tight bounding box, avoiding trimmed B-spline hull bloat."""
    if hasattr(shape, "optimalBoundingBox"):
        try:
            return shape.optimalBoundingBox()
        except Exception:
            pass
    return shape.BoundBox


def _panel_breakpoints(wing_geom, y_lo, y_hi):
    """Returns sorted Y breakpoints splitting [y_lo, y_hi] at any sweep kink."""
    pts = [float(y_lo), float(y_hi)]
    kink = getattr(wing_geom, "sweep_kink_y", None)
    if getattr(wing_geom, "has_sweep_kink", False) and kink is not None:
        if y_lo < kink < y_hi:
            pts.append(float(kink))
    return sorted(pts)


def _dbox_bounds_x(wing_geom, y, spar_chord_ratio, spar_radius_mm, le_margin_ratio, web_gap_mm):
    """Returns (x_fwd, x_aft) chordwise bounds for D-box ribs at span station y."""
    le_x = wing_geom.get_le_position(y).x
    chord = wing_geom.get_chord_at(y)
    x_fwd = le_x + max(8.0, float(le_margin_ratio) * chord)
    spar_clearance = max(float(spar_radius_mm) + float(web_gap_mm), float(web_gap_mm) + 0.5)
    x_aft = le_x + float(spar_chord_ratio) * chord - spar_clearance
    return x_fwd, x_aft


def _main_box_bounds_x(
    wing_geom,
    y,
    spar_chord_ratio,
    aft_web_chord_ratio,
    spar_radius_mm,
    web_gap_mm,
    wire_chase_mm,
):
    """Returns (x_fwd, x_aft) chordwise bounds for main-box ribs at span station y."""
    le_x = wing_geom.get_le_position(y).x
    chord = wing_geom.get_chord_at(y)
    fwd_clearance = max(float(spar_radius_mm) + float(web_gap_mm), float(wire_chase_mm))
    x_fwd = le_x + float(spar_chord_ratio) * chord + fwd_clearance
    x_aft = le_x + float(aft_web_chord_ratio) * chord - float(web_gap_mm)
    return x_fwd, x_aft


def plan_dbox_zigzag_ribs(
    wing_geom,
    y_start,
    y_end,
    spar_chord_ratio=DEFAULT_SPAR_CHORD_RATIO,
    spar_radius_mm=2.2,
    le_margin_ratio=DEFAULT_LE_MARGIN_RATIO,
    web_gap_mm=DEFAULT_WEB_GAP_MM,
    rib_angle_deg=DEFAULT_RIB_ANGLE_DEG,
):
    """Plans a continuous 45-deg zig-zag rib polyline inside the leading-edge D-box.

    Args:
        wing_geom: WingGeometry instance providing planform queries.
        y_start: Inboard span station (mm).
        y_end: Outboard span station (mm).
        spar_chord_ratio: Main shear web location as fraction of chord.
        spar_radius_mm: Carbon spar bore radius (mm).
        le_margin_ratio: Minimum forward chord fraction for ribs.
        web_gap_mm: Clearance gap from the main shear web / spar wall (mm).
        rib_angle_deg: Rib angle from the spanwise (+Y) print vertical axis (deg).

    Returns:
        list[tuple[float, float]]: Ordered (x, y) waypoints, or [] if too narrow.
    """
    y0 = float(y_start)
    y1 = float(y_end)
    if y1 <= y0 + 1e-6:
        return []

    def bounds(y_val):
        return _dbox_bounds_x(
            wing_geom, y_val, spar_chord_ratio, spar_radius_mm, le_margin_ratio, web_gap_mm
        )

    fwd0, aft0 = bounds(y0)
    fwd1, aft1 = bounds(y1)
    if min(aft0 - fwd0, aft1 - fwd1) < _MIN_RIB_LENGTH_MM:
        return []

    tan_a = math.tan(math.radians(float(rib_angle_deg)))
    if tan_a <= 1e-6:
        return []

    y_cur = y0
    x_cur = fwd0
    dir_sign = 1.0
    waypoints = [(x_cur, y_cur)]

    breaks = _panel_breakpoints(wing_geom, y0, y1)
    max_iters = 200
    for _ in range(max_iters):
        if y_cur >= y1 - 1e-6:
            break
        # Restrict each linear step to the current sweep panel so bounds are exact.
        y_panel_end = next((b for b in breaks if b > y_cur + 1e-6), y1)
        b0_fwd, b0_aft = bounds(y_cur)
        b1_fwd, b1_aft = bounds(y_panel_end)
        dy_panel = y_panel_end - y_cur
        target_b0 = b0_aft if dir_sign > 0.0 else b0_fwd
        target_b1 = b1_aft if dir_sign > 0.0 else b1_fwd
        b_slope = (target_b1 - target_b0) / dy_panel
        denom = dir_sign * tan_a - b_slope

        dy_hit = None
        if abs(denom) > 1e-9:
            cand = (target_b0 - x_cur) / denom
            if 1e-6 < cand <= dy_panel + 1e-6:
                dy_hit = min(cand, dy_panel)

        if dy_hit is not None:
            y_next = y_cur + dy_hit
            x_next = target_b0 + b_slope * dy_hit
            dir_sign *= -1.0
        else:
            y_next = y_panel_end
            x_next = x_cur + dir_sign * tan_a * dy_panel
            p_fwd, p_aft = bounds(y_next)
            x_next = max(p_fwd, min(p_aft, x_next))

        if math.hypot(x_next - waypoints[-1][0], y_next - waypoints[-1][1]) > 1e-4:
            waypoints.append((x_next, y_next))
        y_cur = y_next
        x_cur = x_next

    return waypoints if len(waypoints) >= 2 else []


def _clip_line_to_linear_panel(x_seed, y_seed, slope_dx_dy, y_a, y_b, bounds_fn):
    """Clips x(y) = x_seed + slope_dx_dy * (y - y_seed) to [y_a, y_b] and x_fwd <= x <= x_aft."""
    dy_p = y_b - y_a
    if dy_p <= 1e-9:
        return None
    f_a, a_a = bounds_fn(y_a)
    f_b, a_b = bounds_fn(y_b)
    f_slope = (f_b - f_a) / dy_p
    a_slope = (a_b - a_a) / dy_p

    def x_at(y):
        return x_seed + slope_dx_dy * (y - y_seed)

    y_lo, y_hi = y_a, y_b

    # Enforce x(y) >= x_fwd(y)
    diff_f_a = x_at(y_a) - f_a
    diff_f_b = x_at(y_b) - f_b
    if diff_f_a < 0.0 and diff_f_b < 0.0:
        return None
    if diff_f_a * diff_f_b < 0.0:
        denom = slope_dx_dy - f_slope
        if abs(denom) > 1e-9:
            y_cross = y_a - diff_f_a / denom
            if diff_f_a < 0.0:
                y_lo = max(y_lo, y_cross)
            else:
                y_hi = min(y_hi, y_cross)

    # Enforce x(y) <= x_aft(y)
    diff_a_a = a_a - x_at(y_a)
    diff_a_b = a_b - x_at(y_b)
    if diff_a_a < 0.0 and diff_a_b < 0.0:
        return None
    if diff_a_a * diff_a_b < 0.0:
        denom = a_slope - slope_dx_dy
        if abs(denom) > 1e-9:
            y_cross = y_a - diff_a_a / denom
            if diff_a_a < 0.0:
                y_lo = max(y_lo, y_cross)
            else:
                y_hi = min(y_hi, y_cross)

    if y_hi <= y_lo + 1e-6:
        return None
    return (x_at(y_lo), y_lo), (x_at(y_hi), y_hi)


def plan_parallel_box_ribs(
    wing_geom,
    y_start,
    y_end,
    spar_chord_ratio=DEFAULT_SPAR_CHORD_RATIO,
    aft_web_chord_ratio=DEFAULT_AFT_WEB_CHORD_RATIO,
    spar_radius_mm=2.2,
    web_gap_mm=DEFAULT_WEB_GAP_MM,
    wire_chase_mm=0.0,
    rib_angle_deg=DEFAULT_RIB_ANGLE_DEG,
    rib_pitch_mm=DEFAULT_RIB_PITCH_MM,
    y_pad_mm=0.0,
):
    """Plans non-intersecting parallel diagonal ribs inside the main wing box.

    Each rib runs forward at -rib_angle_deg as Y increases, starting against the
    aft shear web and stopping short of the main spar / wire chase.

    Args:
        wing_geom: WingGeometry instance providing planform queries.
        y_start: Inboard span station (mm).
        y_end: Outboard span station (mm).
        spar_chord_ratio: Main shear web chord fraction.
        aft_web_chord_ratio: Aft shear web chord fraction.
        spar_radius_mm: Carbon spar bore radius (mm).
        web_gap_mm: Clearance gap from adjacent shear webs (mm).
        wire_chase_mm: Optional aft clearance behind main web for servo wire (mm).
        rib_angle_deg: Rib angle from the spanwise (+Y) print vertical axis (deg).
        rib_pitch_mm: Spanwise spacing between adjacent parallel ribs (mm).
        y_pad_mm: Optional spanwise overshoot past [y_start, y_end] for CAD cuts (mm).

    Returns:
        list[tuple[tuple[float, float], tuple[float, float]]]: Segment list ((x0, y0), (x1, y1)).
    """
    y_lo = float(y_start) - float(y_pad_mm)
    y_hi = float(y_end) + float(y_pad_mm)
    if y_hi <= y_lo + 1e-6:
        return []

    def bounds(y_val):
        return _main_box_bounds_x(
            wing_geom,
            y_val,
            spar_chord_ratio,
            aft_web_chord_ratio,
            spar_radius_mm,
            web_gap_mm,
            wire_chase_mm,
        )

    tan_a = math.tan(math.radians(float(rib_angle_deg)))
    pitch = float(rib_pitch_mm)
    if tan_a <= 1e-6 or pitch <= 1e-6:
        return []

    slope = -tan_a
    f_start, a_start = bounds(max(0.0, y_lo))
    f_end, a_end = bounds(min(wing_geom.half_span, y_hi))
    max_width = max(a_start - f_start, a_end - f_end, 0.0)
    if max_width < _MIN_RIB_LENGTH_MM:
        return []

    y_seed_min = y_lo - max_width / tan_a
    breaks = _panel_breakpoints(wing_geom, y_lo, y_hi)

    segments = []
    y_seed = y_seed_min
    while y_seed <= y_hi + 1e-6:
        _, x_seed = bounds(max(0.0, min(wing_geom.half_span, y_seed)))
        pieces = []
        for idx in range(len(breaks) - 1):
            clipped = _clip_line_to_linear_panel(
                x_seed, y_seed, slope, breaks[idx], breaks[idx + 1], bounds
            )
            if clipped is not None:
                pieces.append(clipped)

        if pieces:
            p0 = pieces[0][0]
            p1 = pieces[-1][1]
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) >= _MIN_RIB_LENGTH_MM:
                segments.append((p0, p1))
        y_seed += pitch

    return segments


def estimate_continuous_path_mass_g(
    mean_perimeter_mm,
    span_mm,
    line_width_mm=DEFAULT_LINE_WIDTH_MM,
    density_g_cm3=DEFAULT_LW_PLA_DENSITY_G_CM3,
):
    """Estimates printed mass (g) for a single-wall continuous-path section.

    Args:
        mean_perimeter_mm: Mean cross-section loop perimeter (mm).
        span_mm: Printed section height along span (mm).
        line_width_mm: Single-wall extrusion width (mm).
        density_g_cm3: Effective printed material density (g/cm^3).

    Returns:
        float: Estimated printed mass in grams.
    """
    volume_mm3 = float(mean_perimeter_mm) * float(span_mm) * float(line_width_mm)
    return round(volume_mm3 * float(density_g_cm3) / 1000.0, 2)


class ContinuousPathWingStructure:
    """Applies micro-slit shear webs, carbon spar keyhole, and 45-deg ribs to wing solids."""

    def __init__(
        self,
        slit_width_mm=DEFAULT_SLIT_WIDTH_MM,
        skin_stop_mm=DEFAULT_SKIN_STOP_MM,
        web_gap_mm=DEFAULT_WEB_GAP_MM,
        rib_angle_deg=DEFAULT_RIB_ANGLE_DEG,
        rib_pitch_mm=DEFAULT_RIB_PITCH_MM,
        spar_chord_ratio=DEFAULT_SPAR_CHORD_RATIO,
        aft_web_chord_ratio=DEFAULT_AFT_WEB_CHORD_RATIO,
        spar_diameter_mm=4.4,
        wire_chase_mm=0.0,
        le_margin_ratio=DEFAULT_LE_MARGIN_RATIO,
        trunk_le_stop_mm=DEFAULT_TRUNK_LE_STOP_MM,
        include_aft_web=True,
        include_dbox_ribs=True,
        include_main_ribs=True,
    ):
        """Stores continuous-path internal structure parameters.

        Args:
            slit_width_mm: Width of open cutter slits (mm).
            skin_stop_mm: Normal thickness preserved inside both outer skins (mm).
            web_gap_mm: Minimum clearance between ribs and shear webs (mm).
            rib_angle_deg: Diagonal rib angle from vertical (+Y/+Z) axis (deg).
            rib_pitch_mm: Spanwise spacing for parallel main-box ribs (mm).
            spar_chord_ratio: Main shear web location as chord fraction.
            aft_web_chord_ratio: Aft shear web location as chord fraction.
            spar_diameter_mm: Optional swept carbon spar bore diameter (mm).
            wire_chase_mm: Aft clearance behind main web for servo lead routing (mm).
            le_margin_ratio: Minimum forward chord fraction for D-box ribs.
            trunk_le_stop_mm: Distance behind LE nose where the camber trunk stops (mm).
            include_aft_web: Whether to cut the aft shear web slit.
            include_dbox_ribs: Whether to cut the D-box zig-zag rib ribbon.
            include_main_ribs: Whether to cut parallel main-box diagonal ribs.
        """
        self.slit_width_mm = float(slit_width_mm)
        if self.slit_width_mm <= 0.0:
            raise ValueError("slit_width_mm must be positive")
        self.skin_stop_mm = float(skin_stop_mm)
        self.web_gap_mm = float(web_gap_mm)
        self.rib_angle_deg = float(rib_angle_deg)
        self.rib_pitch_mm = float(rib_pitch_mm)
        self.spar_chord_ratio = float(spar_chord_ratio)
        self.aft_web_chord_ratio = float(aft_web_chord_ratio)
        self.spar_diameter_mm = 0.0 if spar_diameter_mm is None else float(spar_diameter_mm)
        self.wire_chase_mm = float(wire_chase_mm)
        self.le_margin_ratio = float(le_margin_ratio)
        self.trunk_le_stop_mm = float(trunk_le_stop_mm)
        self.include_aft_web = bool(include_aft_web)
        self.include_dbox_ribs = bool(include_dbox_ribs)
        self.include_main_ribs = bool(include_main_ribs)

    def _query_surface_z(self, wing_geom, x, y):
        """Queries airfoil (z_bot, z_top) with Y clamped to [0, half_span]."""
        y_clamped = max(0.0, min(wing_geom.half_span, float(y)))
        return wing_geom.get_surface_z(x, y_clamped)

    def _normal_skin_bounds_z(self, wing_geom, x, y):
        """Returns (z_lo, z_hi) preserving skin_stop_mm normal to both skins."""
        zb, zt = self._query_surface_z(wing_geom, x, y)
        dx = 0.5
        zb1, zt1 = self._query_surface_z(wing_geom, x + dx, y)
        zb0, zt0 = self._query_surface_z(wing_geom, x - dx, y)
        s_top = math.hypot(1.0, (zt1 - zt0) / (2.0 * dx))
        s_bot = math.hypot(1.0, (zb1 - zb0) / (2.0 * dx))
        return zb + self.skin_stop_mm * s_bot, zt - self.skin_stop_mm * s_top

    def _make_slit_wire(self, x, y, z_floor, z_ceil, tangent_xy):
        """Builds a rectangular cutter cross-section perpendicular to tangent_xy."""
        half_w = 0.5 * self.slit_width_mm
        tx, ty = float(tangent_xy[0]), float(tangent_xy[1])
        mag = math.hypot(tx, ty)
        if mag < 1e-9:
            nx, ny = 1.0, 0.0
        else:
            nx, ny = -ty / mag, tx / mag

        pts = [
            App.Vector(x - half_w * nx, y - half_w * ny, z_floor),
            App.Vector(x + half_w * nx, y + half_w * ny, z_floor),
            App.Vector(x + half_w * nx, y + half_w * ny, z_ceil),
            App.Vector(x - half_w * nx, y - half_w * ny, z_ceil),
            App.Vector(x - half_w * nx, y - half_w * ny, z_floor),
        ]
        return Part.Wire(Part.makePolygon(pts))

    def _build_blade_along_segment(self, wing_geom, p0_xy, p1_xy):
        """Lofts an internal vertical slit blade along a 2D chord-span segment."""
        _require_freecad()
        x0, y0 = float(p0_xy[0]), float(p0_xy[1])
        x1, y1 = float(p1_xy[0]), float(p1_xy[1])
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len < 1e-4:
            return None

        tx, ty = (x1 - x0) / seg_len, (y1 - y0) / seg_len
        n_samples = max(3, int(math.ceil(seg_len / 8.0)) + 1)
        wires = []
        for i in range(n_samples):
            t = i / float(n_samples - 1)
            xi = x0 + t * (x1 - x0)
            yi = y0 + t * (y1 - y0)
            z_lo, z_hi = self._normal_skin_bounds_z(wing_geom, xi, yi)
            if z_hi <= z_lo + _MIN_CORE_THICKNESS_MM:
                continue
            wires.append(self._make_slit_wire(xi, yi, z_lo, z_hi, (tx, ty)))

        if len(wires) < 2:
            return None
        return Part.makeLoft(wires, True, True)

    def _build_polyline_ribbon(self, wing_geom, waypoints_xy):
        """Builds a fused internal ribbon along a 2D waypoint polyline."""
        _require_freecad()
        if len(waypoints_xy) < 2:
            return None

        parts = []
        for i in range(len(waypoints_xy) - 1):
            blade = self._build_blade_along_segment(
                wing_geom, waypoints_xy[i], waypoints_xy[i + 1]
            )
            if blade is not None:
                parts.append(blade)

        # Bridge interior vertices with vertical cylinders so adjacent blades fuse cleanly.
        corner_r = 0.5 * self.slit_width_mm
        z_dir = App.Vector(0.0, 0.0, 1.0)
        for xi, yi in waypoints_xy[1:-1]:
            z_lo, z_hi = self._normal_skin_bounds_z(wing_geom, xi, yi)
            if z_hi <= z_lo + _MIN_CORE_THICKNESS_MM:
                continue
            parts.append(
                Part.makeCylinder(
                    corner_r,
                    z_hi - z_lo,
                    App.Vector(xi, yi, z_lo),
                    z_dir,
                )
            )

        if not parts:
            return None
        ribbon = parts[0]
        for extra in parts[1:]:
            ribbon = ribbon.fuse(extra)
        return ribbon.removeSplitter()

    def _build_camber_trunk_cutter(self, wing_geom, y_start, y_end):
        """Builds the horizontal camber-line trunk slit exiting only at the trailing edge."""
        _require_freecad()
        y_lo = float(y_start) - _CUTTER_Y_OVERSHOOT_MM
        y_hi = float(y_end) + _CUTTER_Y_OVERSHOOT_MM
        breaks = _panel_breakpoints(wing_geom, y_lo, y_hi)

        y_stations = set(breaks)
        for idx in range(len(breaks) - 1):
            ya, yb = breaks[idx], breaks[idx + 1]
            n_sub = max(1, int(math.ceil((yb - ya) / 30.0)))
            for k in range(1, n_sub):
                y_stations.add(ya + (yb - ya) * (k / float(n_sub)))

        half_s = 0.5 * self.slit_width_mm
        n_x = 14
        trunk_wires = []
        for y in sorted(y_stations):
            yq = max(0.0, min(wing_geom.half_span, y))
            le_x = wing_geom.get_le_position(y).x
            chord = wing_geom.get_chord_at(yq)
            x_start = le_x + self.trunk_le_stop_mm
            x_te = le_x + chord
            x_end = x_te + _TRUNK_TE_OVERSHOOT_MM

            top_pts = []
            bot_pts = []
            for i in range(n_x):
                xi = x_start + (x_end - x_start) * (i / float(n_x - 1))
                x_q = min(x_te, xi)
                zb, zt = self._query_surface_z(wing_geom, x_q, y)
                z_mid = 0.5 * (zb + zt)
                top_pts.append(App.Vector(xi, y, z_mid + half_s))
                bot_pts.append(App.Vector(xi, y, z_mid - half_s))

            poly = top_pts + list(reversed(bot_pts)) + [top_pts[0]]
            trunk_wires.append(Part.Wire(Part.makePolygon(poly)))

        return Part.makeLoft(trunk_wires, True, True)

    def _chord_line_waypoints(self, wing_geom, chord_ratio, y_lo, y_hi):
        """Returns (x, y) waypoints following a constant chord fraction across [y_lo, y_hi]."""
        breaks = _panel_breakpoints(wing_geom, y_lo, y_hi)
        pts = []
        for y in breaks:
            y_q = max(0.0, min(wing_geom.half_span, y))
            le_x = wing_geom.get_le_position(y).x
            chord = wing_geom.get_chord_at(y_q)
            pts.append((le_x + float(chord_ratio) * chord, y))
        return pts

    def _build_swept_spar_cutter(self, wing_geom, y_start, y_end):
        """Builds the main shear web slit fused with an optional swept carbon spar bore."""
        _require_freecad()
        y_lo = float(y_start) - _CUTTER_Y_OVERSHOOT_MM
        y_hi = float(y_end) + _CUTTER_Y_OVERSHOOT_MM
        web_pts = self._chord_line_waypoints(wing_geom, self.spar_chord_ratio, y_lo, y_hi)
        web_solid = self._build_polyline_ribbon(wing_geom, web_pts)
        if web_solid is None:
            return None, False

        if self.spar_diameter_mm <= 0.0:
            return web_solid, False

        min_thickness = float("inf")
        for i in range(9):
            t = i / 8.0
            yi = float(y_start) + t * (float(y_end) - float(y_start))
            xi = wing_geom.get_le_position(yi).x + self.spar_chord_ratio * wing_geom.get_chord_at(yi)
            zb, zt = self._query_surface_z(wing_geom, xi, yi)
            min_thickness = min(min_thickness, zt - zb)

        required_t = self.spar_diameter_mm + 2.0 * (self.skin_stop_mm + 0.4)
        if min_thickness < required_t:
            return web_solid, False

        spar_r = 0.5 * self.spar_diameter_mm
        breaks = _panel_breakpoints(wing_geom, y_lo, y_hi)
        cyls = []
        for idx in range(len(breaks) - 1):
            ya, yb = breaks[idx], breaks[idx + 1]
            xa = wing_geom.get_le_position(ya).x + self.spar_chord_ratio * wing_geom.get_chord_at(
                max(0.0, min(wing_geom.half_span, ya))
            )
            xb = wing_geom.get_le_position(yb).x + self.spar_chord_ratio * wing_geom.get_chord_at(
                max(0.0, min(wing_geom.half_span, yb))
            )
            zba, zta = self._query_surface_z(wing_geom, xa, ya)
            zbb, ztb = self._query_surface_z(wing_geom, xb, yb)
            p_a = App.Vector(xa, ya, 0.5 * (zba + zta))
            p_b = App.Vector(xb, yb, 0.5 * (zbb + ztb))
            axis = p_b - p_a
            length = axis.Length
            if length > 1e-4:
                cyls.append(Part.makeCylinder(spar_r, length, p_a, axis.normalize()))

        if not cyls:
            return web_solid, False

        combined = web_solid
        for cyl in cyls:
            combined = combined.fuse(cyl)
        return combined.removeSplitter(), True

    def apply_to_section(self, section_solid, wing_geom, y_start, y_end):
        """Cuts continuous-path webs, spar keyhole, and 45-deg ribs into a wing section.

        Args:
            section_solid: Solid wing section covering [y_start, y_end].
            wing_geom: WingGeometry instance for airfoil and planform queries.
            y_start: Section inboard Y coordinate (mm).
            y_end: Section outboard Y coordinate (mm).

        Returns:
            tuple[Part.Shape, dict]: (structured_solid, metadata_dict).
        """
        _require_freecad()
        y0 = float(y_start)
        y1 = float(y_end)
        y_lo = y0 - _CUTTER_Y_OVERSHOOT_MM
        y_hi = y1 + _CUTTER_Y_OVERSHOOT_MM

        cutters = []
        trunk_cutter = self._build_camber_trunk_cutter(wing_geom, y0, y1)
        if trunk_cutter is not None:
            cutters.append(trunk_cutter)

        spar_cutter, has_spar_bore = self._build_swept_spar_cutter(wing_geom, y0, y1)
        if spar_cutter is not None:
            cutters.append(spar_cutter)

        if self.include_aft_web:
            aft_pts = self._chord_line_waypoints(
                wing_geom, self.aft_web_chord_ratio, y_lo, y_hi
            )
            aft_solid = self._build_polyline_ribbon(wing_geom, aft_pts)
            if aft_solid is not None:
                cutters.append(aft_solid)

        spar_radius = 0.5 * self.spar_diameter_mm if has_spar_bore else 0.0
        dbox_pts = []
        if self.include_dbox_ribs:
            dbox_pts = plan_dbox_zigzag_ribs(
                wing_geom,
                y_lo,
                y_hi,
                spar_chord_ratio=self.spar_chord_ratio,
                spar_radius_mm=spar_radius,
                le_margin_ratio=self.le_margin_ratio,
                web_gap_mm=self.web_gap_mm,
                rib_angle_deg=self.rib_angle_deg,
            )
            if len(dbox_pts) >= 2:
                dbox_solid = self._build_polyline_ribbon(wing_geom, dbox_pts)
                if dbox_solid is not None:
                    cutters.append(dbox_solid)

        main_segs = []
        if self.include_main_ribs:
            main_segs = plan_parallel_box_ribs(
                wing_geom,
                y0,
                y1,
                spar_chord_ratio=self.spar_chord_ratio,
                aft_web_chord_ratio=self.aft_web_chord_ratio,
                spar_radius_mm=spar_radius,
                web_gap_mm=self.web_gap_mm,
                wire_chase_mm=self.wire_chase_mm,
                rib_angle_deg=self.rib_angle_deg,
                rib_pitch_mm=self.rib_pitch_mm,
                y_pad_mm=_CUTTER_Y_OVERSHOOT_MM,
            )
            for p_a, p_b in main_segs:
                blade = self._build_blade_along_segment(wing_geom, p_a, p_b)
                if blade is not None:
                    cutters.append(blade)

        result = section_solid
        for cutter in cutters:
            result = result.cut(cutter)

        try:
            cleaned = result.removeSplitter()
        except Exception:
            cleaned = result

        solids = list(cleaned.Solids)
        if len(solids) == 1:
            result = Part.Solid(solids[0].copy())
        else:
            result = cleaned

        meta = {
            "slit_width_mm": self.slit_width_mm,
            "skin_stop_mm": self.skin_stop_mm,
            "web_gap_mm": self.web_gap_mm,
            "rib_angle_deg": self.rib_angle_deg,
            "rib_pitch_mm": self.rib_pitch_mm,
            "has_swept_spar_bore": has_spar_bore,
            "spar_diameter_mm": self.spar_diameter_mm if has_spar_bore else 0.0,
            "dbox_zigzag_legs": max(0, len(dbox_pts) - 1),
            "main_box_ribs": len(main_segs),
            "solid_count": len(solids),
        }
        return result, meta


def orient_for_vertical_print(
    shape,
    print_direction="+y",
    add_brim_tabs=False,
    brim_thickness_mm=0.25,
    brim_radius_mm=6.0,
):
    """Rotates a wing section from aircraft (+Y span) to print (+Z vertical) on Z = 0.

    Args:
        shape: Wing section Part.Shape in aircraft coordinates (+Y spanwise).
        print_direction: "+y" puts inboard face on Z = 0; "-y" puts outboard/tip
            face on Z = 0 so the section grows inboard.
        add_brim_tabs: Whether to add 1-layer sacrificial brim disks at Z = 0.
        brim_thickness_mm: Sacrificial brim tab thickness along Z (mm).
        brim_radius_mm: Sacrificial brim tab radius (mm).

    Returns:
        Part.Shape: Section rotated with flat base resting on Z = 0.
    """
    _require_freecad()
    direction = str(print_direction).strip().lower()
    if direction not in ("+y", "-y"):
        raise ValueError(f"Unsupported print_direction '{print_direction}'")
    rotated = shape.copy()
    # +90 deg about +X places +Y along +Z; -90 deg places -Y along +Z (tip down).
    angle = 90.0 if direction == "+y" else -90.0
    rotated.rotate(App.Vector(0.0, 0.0, 0.0), App.Vector(1.0, 0.0, 0.0), angle)
    bb = _tight_bound_box(rotated)
    placed = rotated.translate(App.Vector(-bb.XMin, -bb.YMin, -bb.ZMin))

    if add_brim_tabs:
        placed_bb = _tight_bound_box(placed)
        cy = placed_bb.Center.y
        z_dir = App.Vector(0.0, 0.0, 1.0)
        for x_tab in (placed_bb.XMin + 2.0, placed_bb.XMax - 2.0):
            tab = Part.makeCylinder(
                float(brim_radius_mm),
                float(brim_thickness_mm),
                App.Vector(x_tab, cy, 0.0),
                z_dir,
            )
            placed = placed.fuse(tab)
        placed = placed.removeSplitter()

    return placed


def verify_single_loop_slices(
    shape,
    axis="z",
    num_slices=10,
    margin_mm=1.0,
    offset_line_widths_mm=(0.42, 0.45, 0.50),
):
    """Slices a solid along axis and verifies raw and inward-offset single loops.

    Args:
        shape: Part.Shape to inspect.
        axis: Slice normal axis ("z" for print orientation, "y" for wing frame).
        num_slices: Number of evenly spaced interior slice planes to check.
        margin_mm: Inset from bounding box ends so end faces are avoided (mm).
        offset_line_widths_mm: Slicer line widths (mm) to test via inward 2D offset.

    Returns:
        dict: Single-loop verification status, wire counts, and perimeter stats.
    """
    _require_freecad()
    bb = _tight_bound_box(shape)
    axis_key = str(axis).lower()
    if axis_key == "z":
        lo, hi = bb.ZMin, bb.ZMax
        normal = App.Vector(0.0, 0.0, 1.0)
    elif axis_key == "y":
        lo, hi = bb.YMin, bb.YMax
        normal = App.Vector(0.0, 1.0, 0.0)
    else:
        raise ValueError(f"Unsupported slice axis '{axis}', expected 'z' or 'y'")

    span = hi - lo
    inset = min(float(margin_mm), 0.1 * span)
    z_start = lo + inset
    z_end = hi - inset
    count = max(1, int(num_slices))

    wire_counts = []
    closed_flags = []
    perimeters = []
    widths = [float(w) for w in (offset_line_widths_mm or ())]
    offset_wire_counts = {f"{w:.2f}": [] for w in widths}

    for i in range(count):
        t = 0.5 if count == 1 else i / float(count - 1)
        pos = z_start + t * (z_end - z_start)
        wires = shape.slice(normal, pos)
        wire_counts.append(len(wires))
        if len(wires) == 1:
            closed_flags.append(bool(wires[0].isClosed()))
            perimeters.append(float(wires[0].Length))
            if widths:
                face = Part.Face(wires[0])
                probe_off = face.makeOffset2D(-0.5 * widths[0])
                # Ensure negative offset shrinks the cross-section inward.
                if probe_off.BoundBox.XLength >= face.BoundBox.XLength:
                    face.reverse()
                for w in widths:
                    off = face.makeOffset2D(-0.5 * w)
                    valid_wires = [
                        wi for wi in off.Wires if len(wi.Edges) > 0 and wi.isClosed()
                    ]
                    offset_wire_counts[f"{w:.2f}"].append(len(valid_wires))
        else:
            closed_flags.append(False)
            for w in widths:
                offset_wire_counts[f"{w:.2f}"].append(0)

    offsets_ok = all(all(c == 1 for c in cs) for cs in offset_wire_counts.values())
    all_single = all(c == 1 for c in wire_counts) and all(closed_flags) and offsets_ok
    mean_perim = sum(perimeters) / len(perimeters) if perimeters else 0.0
    return {
        "all_single_loop": all_single,
        "slices_checked": count,
        "wire_counts": wire_counts,
        "offset_wire_counts": offset_wire_counts,
        "mean_perimeter_mm": round(mean_perim, 2),
        "min_perimeter_mm": round(min(perimeters), 2) if perimeters else 0.0,
        "max_perimeter_mm": round(max(perimeters), 2) if perimeters else 0.0,
    }


def mirror_vertical_print_mesh(mesh):
    """Mirrors a vertically oriented right-wing mesh through YZ for the left wing.

    Preserves Z = 0 on the build plate, +Z upward growth, and upright camber.

    Args:
        mesh: Mesh.Mesh of the right-wing vertical print solid.

    Returns:
        Mesh.Mesh: Mirrored left-wing mesh with outward normals seated at origin.
    """
    _require_freecad()
    mirror_x = App.Matrix(
        -1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    )
    left_mesh = mesh.copy()
    left_mesh.transform(mirror_x)
    left_mesh.flipNormals()
    lb = left_mesh.BoundBox
    shift = App.Matrix()
    shift.move(App.Vector(-lb.XMin, -lb.YMin, -lb.ZMin))
    left_mesh.transform(shift)
    return left_mesh


def apply_aileron_continuous_path(
    aileron_solid,
    wing_geom,
    y_start,
    y_end,
    aileron_chord_ratio,
    hinge_clearance_mm=3.5,
    slit_width_mm=DEFAULT_SLIT_WIDTH_MM,
    skin_stop_mm=DEFAULT_SKIN_STOP_MM,
):
    """Cuts a trailing-edge camber trunk slit into the aileron for single-wall LW-PLA.

    Stops forward of the hinge barrels and pin bore, and preserves a solid core
    if the local aileron thickness is too thin to split safely.

    Args:
        aileron_solid: Finished aileron Part.Shape.
        wing_geom: WingGeometry instance.
        y_start: Aileron inboard Y (mm).
        y_end: Aileron outboard Y (mm).
        aileron_chord_ratio: Aileron chord fraction.
        hinge_clearance_mm: Clearance aft of hinge axis (mm).
        slit_width_mm: Micro-slit width (mm).
        skin_stop_mm: Normal skin clearance (mm).

    Returns:
        tuple[Part.Shape, dict]: (structured_aileron, metadata_dict).
    """
    _require_freecad()
    y0 = float(y_start)
    y1 = float(y_end)
    if y1 <= y0 + 2.0:
        return aileron_solid, {"applied": False, "reason": "span_too_short"}

    # Check minimum thickness at the inboard hinge-clearance line.
    le_in = wing_geom.get_le_position(y0)
    c_in = wing_geom.get_chord_at(y0)
    x_fwd_in = le_in.x + c_in * (1.0 - float(aileron_chord_ratio)) + float(hinge_clearance_mm) + 1.5
    zb_in, zt_in = wing_geom.get_surface_z(x_fwd_in, y0)
    if (zt_in - zb_in) < 2.0 * float(skin_stop_mm) + 0.8:
        return aileron_solid, {"applied": False, "reason": "too_thin"}

    half_s = 0.5 * float(slit_width_mm)
    y_lo = y0 - _CUTTER_Y_OVERSHOOT_MM
    y_hi = y1 + _CUTTER_Y_OVERSHOOT_MM
    breaks = _panel_breakpoints(wing_geom, y_lo, y_hi)
    y_stations = set(breaks)
    for idx in range(len(breaks) - 1):
        ya, yb = breaks[idx], breaks[idx + 1]
        n_sub = max(1, int(math.ceil((yb - ya) / 30.0)))
        for k in range(1, n_sub):
            y_stations.add(ya + (yb - ya) * (k / float(n_sub)))

    n_x = 10
    trunk_wires = []
    for y in sorted(y_stations):
        yq = max(0.0, min(wing_geom.half_span, y))
        le_x = wing_geom.get_le_position(y).x
        chord = wing_geom.get_chord_at(yq)
        x_start = le_x + chord * (1.0 - float(aileron_chord_ratio)) + float(hinge_clearance_mm) + 1.5
        x_te = le_x + chord
        if x_te <= x_start + 2.0:
            return aileron_solid, {"applied": False, "reason": "chord_too_narrow"}
        x_end = x_te + _TRUNK_TE_OVERSHOOT_MM

        top_pts = []
        bot_pts = []
        for i in range(n_x):
            xi = x_start + (x_end - x_start) * (i / float(n_x - 1))
            x_q = min(x_te, xi)
            zb, zt = wing_geom.get_surface_z(x_q, yq)
            z_mid = 0.5 * (zb + zt)
            top_pts.append(App.Vector(xi, y, z_mid + half_s))
            bot_pts.append(App.Vector(xi, y, z_mid - half_s))

        poly = top_pts + list(reversed(bot_pts)) + [top_pts[0]]
        trunk_wires.append(Part.Wire(Part.makePolygon(poly)))

    try:
        trunk = Part.makeLoft(trunk_wires, True, True)
        cut_aileron = aileron_solid.cut(trunk).removeSplitter()
        solids = list(cut_aileron.Solids)
        if cut_aileron.isValid() and len(solids) == 1:
            return Part.Solid(solids[0].copy()), {"applied": True, "slit_width_mm": slit_width_mm}
    except Exception:
        pass
    return aileron_solid, {"applied": False, "reason": "boolean_fallback"}
