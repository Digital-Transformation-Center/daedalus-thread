"""Spanwise printable wing sections with glued alignment joiners."""
import math
import sys

try:
    import FreeCAD as App
    import Part
except ImportError:  # Allow pure-Python station planning tests without FreeCAD
    App = None
    Part = None


# Default print-bed limit along the span (Y) axis.
DEFAULT_MAX_SEGMENT_MM = 200.0
# Clearance past motor/servo/aileron features before the first cut.
FEATURE_MARGIN_MM = 8.0
# Joiner socket geometry.
SOCKET_DEPTH_MM = 12.0
SOCKET_WIDTH_MM = 12.0
MIN_SKIN_MM = 1.8
GLUE_CLEARANCE_MM = 0.1
REBATE_MM = 0.6
# Extra gap past the inboard socket face so joiners never enter the servo pocket.
SERVO_JOINER_GAP_MM = 2.0
# Half-width of the aft linkage horn slot outboard of the spline tip (servo_pocket).
SERVO_ARM_SLOT_HALF_WIDTH_MM = 2.0
# Chordwise socket stations as fractions of local chord (forward of typical hinge).
SOCKET_CHORD_RATIOS = (0.30, 0.55)


def servo_outboard_extent(servo_y, servo_specs):
    """Returns the outboard-most Y of a side-mounted servo pocket.

    Args:
        servo_y: Servo body center Y (mm).
        servo_specs: SERVO_SPECS entry with body_height_y and boss/spline protrusions.

    Returns:
        float: Outboard Y extent of the pocket (mm).
    """
    return (
        float(servo_y)
        + 0.5 * float(servo_specs["body_height_y"])
        + float(servo_specs["boss_protrusion_y"])
        + float(servo_specs["spline_protrusion_y"])
    )


def servo_joiner_keep_y(
    servo_y,
    servo_specs,
    socket_depth_mm=SOCKET_DEPTH_MM,
    arm_slot_half_width_mm=SERVO_ARM_SLOT_HALF_WIDTH_MM,
    gap_mm=SERVO_JOINER_GAP_MM,
):
    """Returns the minimum first-cut Y that keeps joiner sockets clear of the servo.

    The inboard socket face reaches socket_depth_mm toward the root from the cut.
    The pocket also extends arm_slot_half_width_mm past the spline tip for the horn slot.

    Args:
        servo_y: Servo pocket center Y (mm).
        servo_specs: Servo dimension dict.
        socket_depth_mm: Inboard socket depth from the cut (mm).
        arm_slot_half_width_mm: Horn-slot half-width outboard of the spline (mm).
        gap_mm: Extra clearance between socket face and pocket (mm).

    Returns:
        float: Protected outboard Y (mm) for the servo/joiner pair.
    """
    return (
        servo_outboard_extent(servo_y, servo_specs)
        + float(arm_slot_half_width_mm)
        + float(socket_depth_mm)
        + float(gap_mm)
    )


def protected_outboard_y(
    motor_y,
    saddle_half_width,
    servo_y,
    servo_specs,
    aileron_y_start,
    aileron_y_end,
    max_segment_mm=DEFAULT_MAX_SEGMENT_MM,
    margin_mm=FEATURE_MARGIN_MM,
):
    """Computes the minimum outboard Y that the first cut must clear.

    Keeps the motor saddle and servo pocket inboard of the first cut. Servo
    clearance includes joiner socket depth so sockets never intersect the pocket.
    When the aileron itself fits in one print segment, its outboard end is also
    protected so the hinge stays on section 1.

    Args:
        motor_y: Motor saddle center Y (mm).
        saddle_half_width: Motor saddle half-width along span (mm).
        servo_y: Servo pocket center Y (mm).
        servo_specs: Servo dimension dict.
        aileron_y_start: Aileron inboard Y (mm).
        aileron_y_end: Aileron outboard Y (mm).
        max_segment_mm: Maximum printable segment length (mm).
        margin_mm: Extra clearance past motor and aileron features (mm).

    Returns:
        float: Protected outboard Y (mm) that the first cut must be at or beyond.
    """
    motor_keep = float(motor_y) + float(saddle_half_width) + float(margin_mm)
    servo_keep = servo_joiner_keep_y(servo_y, servo_specs)
    y_keep = max(motor_keep, servo_keep)

    aileron_span = float(aileron_y_end) - float(aileron_y_start)
    aileron_keep = float(aileron_y_end) + float(margin_mm)
    if aileron_span <= float(max_segment_mm) and aileron_keep <= float(max_segment_mm):
        y_keep = max(y_keep, aileron_keep)
    return y_keep


def plan_cut_stations(
    half_span_mm,
    y_keep_mm,
    max_segment_mm=DEFAULT_MAX_SEGMENT_MM,
):
    """Plans spanwise cut stations from root (0) to tip (half_span).

    The first cut lands in [y_keep, max_segment] when possible so motor, servo,
    and a short aileron stay on section 1. Remaining length is split into equal
    pieces each at most max_segment_mm.

    Args:
        half_span_mm: Wing half-span length (mm).
        y_keep_mm: Minimum Y of the first cut (mm).
        max_segment_mm: Maximum section length along Y (mm).

    Returns:
        dict: stations (list of Y), warning (str or None), protected_exceeds_max (bool).
    """
    half_span = float(half_span_mm)
    y_keep = max(0.0, float(y_keep_mm))
    max_seg = float(max_segment_mm)
    if half_span <= 0.0:
        raise ValueError("half_span_mm must be positive")
    if max_seg <= 0.0:
        raise ValueError("max_segment_mm must be positive")

    if half_span <= max_seg:
        return {
            "stations": [0.0, half_span],
            "warning": None,
            "protected_exceeds_max": False,
        }

    protected_exceeds = y_keep > max_seg
    warning = None
    if protected_exceeds:
        warning = (
            f"Protected zone y_keep={y_keep:.1f} mm exceeds max_segment="
            f"{max_seg:.1f} mm; keeping motor/servo intact on an oversized section 1."
        )
        first = min(half_span, y_keep)
    else:
        n_sections = max(2, int(math.ceil(half_span / max_seg)))
        ideal = half_span / float(n_sections)
        first = max(y_keep, min(max_seg, ideal))

    remaining = half_span - first
    if remaining <= 1e-9:
        return {
            "stations": [0.0, half_span],
            "warning": warning,
            "protected_exceeds_max": protected_exceeds,
        }

    n_rest = max(1, int(math.ceil(remaining / max_seg)))
    step = remaining / float(n_rest)
    stations = [0.0, round(first, 6)]
    for i in range(1, n_rest):
        stations.append(round(first + i * step, 6))
    stations.append(round(half_span, 6))
    return {
        "stations": stations,
        "warning": warning,
        "protected_exceeds_max": protected_exceeds,
    }


def plan_power_pod_stations(
    half_span_mm,
    motor_y,
    saddle_half_width,
    max_segment_mm=DEFAULT_MAX_SEGMENT_MM,
):
    """Plans spanwise cut stations with Section 1 ending at the motor saddle edge.

    Args:
        half_span_mm: Wing half-span length (mm).
        motor_y: Motor saddle center Y (mm).
        saddle_half_width: Motor saddle half-width along span (mm).
        max_segment_mm: Maximum section length along Y (mm).

    Returns:
        dict: stations (list of Y), warning (str or None), protected_exceeds_max, y_pod.
    """
    half_span = float(half_span_mm)
    max_seg = float(max_segment_mm)
    y_pod = float(motor_y) + float(saddle_half_width)
    if half_span <= 0.0:
        raise ValueError("half_span_mm must be positive")
    if max_seg <= 0.0:
        raise ValueError("max_segment_mm must be positive")

    if half_span <= y_pod + 1e-6:
        return {
            "stations": [0.0, round(half_span, 6)],
            "warning": None,
            "protected_exceeds_max": False,
            "y_pod": y_pod,
        }

    protected_exceeds = y_pod > max_seg
    warning = None
    if protected_exceeds:
        warning = (
            f"Power pod y_pod={y_pod:.1f} mm exceeds max_segment="
            f"{max_seg:.1f} mm; keeping power pod intact on section 1."
        )

    remaining = half_span - y_pod
    n_out = max(1, int(math.ceil(remaining / max_seg)))
    step = remaining / float(n_out)
    stations = [0.0, round(y_pod, 6)]
    for i in range(1, n_out):
        stations.append(round(y_pod + i * step, 6))
    stations.append(round(half_span, 6))
    return {
        "stations": stations,
        "warning": warning,
        "protected_exceeds_max": protected_exceeds,
        "y_pod": y_pod,
    }


def plan_aileron_stations(
    aileron_y_start,
    aileron_y_end,
    wing_stations,
    max_segment_mm=DEFAULT_MAX_SEGMENT_MM,
    tab_count=3,
):
    """Returns the aileron as one span, with no section cuts.

    Aileron length is capped at one print piece before this is called. Wing
    stations are not applied: cutting the aileron at those stations is what
    turned it into multiple solids. wing_stations, max_segment_mm, and
    tab_count stay in the signature for existing callers.

    Args:
        aileron_y_start: Aileron inboard Y (mm).
        aileron_y_end: Aileron outboard Y (mm).
        wing_stations: Unused. Wing Y stations including 0 and the tip.
        max_segment_mm: Unused. Wing section print limit (mm).
        tab_count: Unused. Hinge barrel count.

    Returns:
        list[float]: [inboard Y, outboard Y].
    """
    del wing_stations, max_segment_mm, tab_count
    return [float(aileron_y_start), float(aileron_y_end)]


def plan_section_print_directions(
    stations,
    aileron_y_start,
    aileron_y_end,
    servo_y=None,
    power_pod_y=None,
):
    """Chooses +y or -y vertical print orientation per section to avoid bay overhangs.

    Orients the outboard section containing aileron_y_end tip-down (-y) when it
    does not contain the servo or aileron_y_start, turning the aileron outboard
    face into a zero-overhang wall stop with no 45-deg bay taper needed.

    Args:
        stations: Ordered wing section Y stations including 0 and half_span.
        aileron_y_start: Aileron inboard Y (mm).
        aileron_y_end: Aileron outboard Y (mm).
        servo_y: Optional servo center Y (mm).
        power_pod_y: Optional Power Pod outboard Y (mm).

    Returns:
        dict: section_directions (list of "+y"/"-y") and needs_aileron_outboard_roof.
    """
    a_start = float(aileron_y_start)
    a_end = float(aileron_y_end)
    directions = []
    end_sec_dir = "+y"

    for i in range(len(stations) - 1):
        y0 = float(stations[i])
        y1 = float(stations[i + 1])
        is_pod = (i == 0) and (power_pod_y is None or y1 <= float(power_pod_y) + 1.0)
        has_servo = servo_y is not None and (y0 - 1e-6 <= float(servo_y) <= y1 + 1e-6)
        has_a_end = y0 + 1e-3 < a_end < y1 - 1e-3
        has_a_start = a_start > y0 + 1e-3

        if is_pod or has_servo:
            sec_dir = "+y"
        elif has_a_end and not has_a_start:
            sec_dir = "-y"
        else:
            sec_dir = "+y"

        directions.append(sec_dir)
        if has_a_end:
            end_sec_dir = sec_dir

    at_cut_or_tip = a_end >= float(stations[-1]) - 1e-3 or any(
        abs(a_end - float(s)) <= 1e-3 for s in stations
    )
    needs_roof = (not at_cut_or_tip) and (end_sec_dir == "+y")
    return {
        "section_directions": directions,
        "needs_aileron_outboard_roof": needs_roof,
    }


def _require_freecad():
    """Raises when geometry builders are called without FreeCAD."""
    if App is None or Part is None:
        raise RuntimeError("FreeCAD is required for wing section geometry")


def _span_slice_box(y0, y1, ref_shape=None, pad=20.0):
    """Returns an oversized axis-aligned box covering Y in [y0, y1].

    Args:
        y0: Inboard Y of the slice (mm).
        y1: Outboard Y of the slice (mm).
        ref_shape: Optional solid whose XY/Z bound box sets the cutter envelope.
        pad: Extra margin beyond the reference bound box (mm).
    """
    _require_freecad()
    y_lo = min(y0, y1) - 0.05
    y_hi = max(y0, y1) + 0.05
    if ref_shape is not None and not ref_shape.isNull():
        bb = ref_shape.BoundBox
        x0 = bb.XMin - float(pad)
        z0 = bb.ZMin - float(pad)
        return Part.makeBox(
            bb.XLength + 2.0 * float(pad),
            y_hi - y_lo,
            bb.ZLength + 2.0 * float(pad),
            App.Vector(x0, y_lo, z0),
        )
    # Fallback envelope large enough for typical half-span chords.
    return Part.makeBox(
        400.0,
        y_hi - y_lo,
        200.0,
        App.Vector(-50.0, y_lo, -100.0),
    )


def _rounded_rect_wire(x_c, y_val, z_c, width, height, radius=2.0):
    """Builds a closed rounded-rectangle Part.Wire in the XZ plane at Y = y_val."""
    _require_freecad()
    hx = 0.5 * float(width)
    hz = 0.5 * float(height)
    r = min(float(radius), hx - 0.15, hz - 0.15)
    y_v = float(y_val)

    if r <= 0.05:
        pts = [
            App.Vector(x_c - hx, y_v, z_c - hz),
            App.Vector(x_c + hx, y_v, z_c - hz),
            App.Vector(x_c + hx, y_v, z_c + hz),
            App.Vector(x_c - hx, y_v, z_c + hz),
            App.Vector(x_c - hx, y_v, z_c - hz),
        ]
        return Part.Wire(Part.makePolygon(pts))

    s2 = math.sqrt(0.5)
    pts = [
        App.Vector(x_c + hx, y_v, z_c + hz - r),
        App.Vector(x_c + hx - r + r * s2, y_v, z_c + hz - r + r * s2),
        App.Vector(x_c + hx - r, y_v, z_c + hz),
        App.Vector(x_c - hx + r, y_v, z_c + hz),
        App.Vector(x_c - hx + r - r * s2, y_v, z_c + hz - r + r * s2),
        App.Vector(x_c - hx, y_v, z_c + hz - r),
        App.Vector(x_c - hx, y_v, z_c - hz + r),
        App.Vector(x_c - hx + r - r * s2, y_v, z_c - hz + r - r * s2),
        App.Vector(x_c - hx + r, y_v, z_c - hz),
        App.Vector(x_c + hx - r, y_v, z_c - hz),
        App.Vector(x_c + hx - r + r * s2, y_v, z_c - hz + r - r * s2),
        App.Vector(x_c + hx, y_v, z_c - hz + r),
    ]
    edges = []
    corners = [
        (pts[0], pts[1], pts[2]),
        (pts[3], pts[4], pts[5]),
        (pts[6], pts[7], pts[8]),
        (pts[9], pts[10], pts[11]),
    ]
    straights = [
        (pts[2], pts[3]),
        (pts[5], pts[6]),
        (pts[8], pts[9]),
        (pts[11], pts[0]),
    ]
    for i in range(4):
        a, b, c = corners[i]
        edges.append(Part.Arc(a, b, c).toShape())
        s0, s1 = straights[i]
        edges.append(Part.LineSegment(s0, s1).toShape())
    return Part.Wire(edges)


def _rounded_rect_prism(x_c, y0, y1, z_c, width, height, radius=2.0):
    """Builds a rounded-rectangle prism extruded along +Y from y0 to y1."""
    _require_freecad()
    hy = abs(y1 - y0)
    if hy < 1e-6:
        raise ValueError("Joiner prism has zero length")
    y_start = min(y0, y1)
    wire = _rounded_rect_wire(x_c, y_start, z_c, width, height, radius=radius)
    face = Part.Face(wire)
    return face.extrude(App.Vector(0.0, hy if y1 >= y0 else -hy, 0.0))


def _socket_specs_at_cut(
    wing_geom, y_cut, hinge_x=None, spar_x=None, spar_diameter=0.0
):
    """Returns socket center specs at a cut station that fit inside the skin.

    Args:
        wing_geom: WingGeometry for local thickness sampling.
        y_cut: Cut station Y (mm).
        hinge_x: Optional aileron hinge X; sockets stay forward of this.
        spar_x: Optional carbon spar center X; sockets keep clear of this.
        spar_diameter: Optional carbon spar bore diameter (mm).

    Returns:
        list[dict]: Each entry has x, z, socket_w, socket_h, joiner_w, joiner_h.
    """
    chord = wing_geom.get_chord_at(y_cut)
    le = wing_geom.get_le_position(y_cut)
    specs = []
    for ratio in SOCKET_CHORD_RATIOS:
        x = le.x + ratio * chord
        if hinge_x is not None and x > float(hinge_x) - 4.0:
            continue
        socket_w = min(SOCKET_WIDTH_MM, 0.22 * chord)
        if spar_x is not None and float(spar_diameter) > 0.0:
            min_sep = 0.5 * socket_w + 0.5 * float(spar_diameter) + 2.0
            if abs(x - float(spar_x)) < min_sep:
                continue
        z_bot, z_top = wing_geom.get_surface_z(x, y_cut)
        thickness = z_top - z_bot
        usable = thickness - 2.0 * MIN_SKIN_MM
        if usable < 3.0:
            continue
        socket_h = usable
        joiner_h = max(2.0, usable - 2.0 * GLUE_CLEARANCE_MM)
        joiner_w = max(2.0, socket_w - 2.0 * GLUE_CLEARANCE_MM)
        specs.append(
            {
                "x": x,
                "z": 0.5 * (z_bot + z_top),
                "socket_w": socket_w,
                "socket_h": socket_h,
                "joiner_w": joiner_w,
                "joiner_h": joiner_h,
            }
        )
    return specs


def _socket_cutters(specs, y_cut, depth=SOCKET_DEPTH_MM, max_outboard_cap_mm=10.0):
    """Builds socket cavity cutters with a 45-deg self-supporting outboard roof."""
    _require_freecad()
    solids = []
    for s in specs:
        rad = min(2.0, 0.3 * s["socket_w"], 0.3 * s["socket_h"])
        prism = _rounded_rect_prism(
            s["x"],
            y_cut - depth,
            y_cut + depth,
            s["z"],
            s["socket_w"],
            s["socket_h"],
            radius=rad,
        )
        cap_len = min(
            float(max_outboard_cap_mm),
            0.5 * max(s["socket_w"], s["socket_h"]),
        )
        if cap_len > 0.5:
            w_base = _rounded_rect_wire(
                s["x"],
                y_cut + depth,
                s["z"],
                s["socket_w"],
                s["socket_h"],
                radius=rad,
            )
            w_tip = _rounded_rect_wire(
                s["x"],
                y_cut + depth + cap_len,
                s["z"],
                0.8,
                0.8,
                radius=0.2,
            )
            cap = Part.makeLoft([w_base, w_tip], True, True)
            prism = prism.fuse(cap)
        solids.append(prism)
    if not solids:
        return None
    cutter = solids[0]
    for extra in solids[1:]:
        cutter = cutter.fuse(extra)
    return cutter.removeSplitter()


def _joiner_plugs(specs, y_cut, depth=SOCKET_DEPTH_MM):
    """Builds fused joiner plugs centered on y_cut spanning both sockets."""
    _require_freecad()
    solids = []
    # Slightly short of full depth so glue can pack at the plug ends.
    half = depth - 0.15
    for s in specs:
        solids.append(
            _rounded_rect_prism(
                s["x"],
                y_cut - half,
                y_cut + half,
                s["z"],
                s["joiner_w"],
                s["joiner_h"],
                radius=min(1.8, 0.28 * s["joiner_w"], 0.28 * s["joiner_h"]),
            )
        )
    if not solids:
        return None
    plug = solids[0]
    for extra in solids[1:]:
        plug = plug.fuse(extra)
    return plug.removeSplitter()


def _perimeter_rebate_cutter(wing_slice, y_cut, into_inboard=True, depth=REBATE_MM):
    """Builds an outer-ring cutter for a female skin rebate at the cut face.

    Args:
        wing_slice: Thin solid cookie of the wing at the cut.
        y_cut: Cut station Y (mm).
        into_inboard: If True, rebate pocket sits on the inboard side of y_cut.
        depth: Rebate depth and approximate inset (mm).

    Returns:
        Part.Shape or None: Outer-ring cutter, or None when offset fails.
    """
    _require_freecad()
    if wing_slice is None or wing_slice.isNull() or wing_slice.Volume < 1e-6:
        return None
    try:
        inset = wing_slice.makeOffsetShape(-float(depth), 0.1)
    except Exception:
        return None
    if inset is None or inset.isNull() or inset.Volume < 1e-6:
        return None
    ring = wing_slice.cut(inset)
    if ring.isNull() or ring.Volume < 1e-6:
        return None
    # Extrude the ring depth into the receiving section.
    if into_inboard:
        y0, y1 = y_cut - depth, y_cut + 0.05
    else:
        y0, y1 = y_cut - 0.05, y_cut + depth
    mask = _span_slice_box(y0, y1, ref_shape=wing_slice, pad=5.0)
    return ring.common(mask)


def _refresh_solid(shape):
    """Rebuilds a solid so BoundBox and topology match the boolean result."""
    _require_freecad()
    if shape is None or shape.isNull():
        return shape
    try:
        cleaned = shape.removeSplitter()
    except Exception:
        cleaned = shape
    solids = list(cleaned.Solids)
    if not solids:
        return cleaned
    if len(solids) == 1:
        return Part.Solid(solids[0].copy())
    compound = Part.makeCompound([Part.Solid(s.copy()) for s in solids])
    return compound


def _slice_span_segment(shape, y0, y1, ref_shape=None):
    """Keeps only the portion of shape with Y in [y0, y1] by cutting away the rest.

    Boolean common against a lofted wing with cavities is unreliable, so the
    out-of-range span is removed with oversized cutters instead.

    Args:
        shape: Solid to slice.
        y0: Inboard keep bound (mm).
        y1: Outboard keep bound (mm).
        ref_shape: Optional envelope reference for cutter sizing.

    Returns:
        Part.Shape: Sliced solid.
    """
    _require_freecad()
    ref = ref_shape if ref_shape is not None else shape
    bb = ref.BoundBox
    pad = 20.0
    piece = shape
    # Cut away material inboard of y0.
    if y0 > bb.YMin + 1e-6:
        piece = piece.cut(
            _span_slice_box(bb.YMin - pad, y0, ref_shape=ref, pad=pad)
        )
    # Cut away material outboard of y1.
    if y1 < bb.YMax - 1e-6:
        piece = piece.cut(
            _span_slice_box(y1, bb.YMax + pad, ref_shape=ref, pad=pad)
        )
    return _refresh_solid(piece)


def split_wing_into_sections(
    wing_solid,
    aileron_solid,
    wing_geom,
    stations,
    aileron_stations,
    aileron_hinge_x_fn=None,
    spar_x=None,
    spar_diameter=0.0,
    spar_insertion_depth=0.0,
):
    """Slices wing and aileron solids and builds socketed joiners at each cut.

    Every section mating face is kept flat for support-free vertical printing.

    Args:
        wing_solid: Full half-wing Part.Solid.
        aileron_solid: Full aileron Part.Solid.
        wing_geom: WingGeometry for thickness sampling.
        stations: Wing Y stations including root and tip.
        aileron_stations: Aileron Y stations including its ends.
        aileron_hinge_x_fn: Optional callable(y) -> hinge X to keep sockets forward.
        spar_x: Optional carbon spar center X (mm).
        spar_diameter: Optional carbon spar bore diameter (mm).
        spar_insertion_depth: Carbon spar insertion depth from root (mm).

    Returns:
        dict: section_shapes, aileron_shapes, joiner_shapes, stations, aileron_stations.
    """
    _require_freecad()
    section_shapes = []
    for i in range(len(stations) - 1):
        y0, y1 = stations[i], stations[i + 1]
        piece = _slice_span_segment(wing_solid, y0, y1, ref_shape=wing_solid)
        section_shapes.append(piece)

    # Cut 45-deg capped alignment sockets at each internal wing station (flat faces).
    joiner_shapes = []
    for cut_i, y_cut in enumerate(stations[1:-1], start=1):
        hinge_x = aileron_hinge_x_fn(y_cut) if aileron_hinge_x_fn else None
        active_spar_x = (
            spar_x
            if (spar_x is not None and y_cut <= float(spar_insertion_depth) + 1e-6)
            else None
        )
        specs = _socket_specs_at_cut(
            wing_geom,
            y_cut,
            hinge_x=hinge_x,
            spar_x=active_spar_x,
            spar_diameter=spar_diameter,
        )
        socket_cutter = _socket_cutters(specs, y_cut) if specs else None
        if socket_cutter is not None:
            # Inboard section index is cut_i - 1; outboard is cut_i.
            inboard = section_shapes[cut_i - 1].cut(socket_cutter)
            outboard = section_shapes[cut_i].cut(socket_cutter)

            section_shapes[cut_i - 1] = _refresh_solid(inboard)
            section_shapes[cut_i] = _refresh_solid(outboard)

            plug = _joiner_plugs(specs, y_cut)
            if plug is not None:
                joiner_shapes.append(_refresh_solid(plug))
            else:
                joiner_shapes.append(None)
        else:
            joiner_shapes.append(None)
            sys.stderr.write(
                f"Notice: No joiner sockets fitted at Y={y_cut:.1f} mm "
                "(section too thin); faces rely on glue only.\n"
            )

    # One print piece. Do not boolean-slice it: the shape BoundBox after the
    # hinge booleans is often the whole wing, and those cuts split the solid.
    aileron_shapes = [aileron_solid]

    return {
        "section_shapes": section_shapes,
        "aileron_shapes": aileron_shapes,
        "joiner_shapes": joiner_shapes,
        "stations": list(stations),
        "aileron_stations": list(aileron_stations),
    }


class WingSectionPlanner:
    """Plans and builds printable spanwise wing sections for a generated wing."""

    def __init__(
        self,
        max_segment_mm=DEFAULT_MAX_SEGMENT_MM,
        saddle_half_width=14.0,
        feature_margin_mm=FEATURE_MARGIN_MM,
        power_pod_split=True,
    ):
        """Stores print and feature-clearance limits.

        Args:
            max_segment_mm: Maximum section length along span (mm).
            saddle_half_width: Motor saddle half-width (mm).
            feature_margin_mm: Clearance past protected features (mm).
            power_pod_split: When True, place cut 1 at motor_y + saddle_half_width.
        """
        self.max_segment_mm = float(max_segment_mm)
        self.saddle_half_width = float(saddle_half_width)
        self.feature_margin_mm = float(feature_margin_mm)
        self.power_pod_split = bool(power_pod_split)

    def plan(
        self,
        half_span_mm,
        motor_y,
        servo_y,
        servo_specs,
        aileron_y_start,
        aileron_y_end,
        tab_count=3,
    ):
        """Returns cut stations for the wing and aileron.

        Args:
            half_span_mm: Wing half-span (mm).
            motor_y: Motor saddle center Y (mm).
            servo_y: Servo pocket center Y (mm).
            servo_specs: Servo dimension dict.
            aileron_y_start: Aileron inboard Y (mm).
            aileron_y_end: Aileron outboard Y (mm).
            tab_count: Aileron hinge tab count for gap snapping.

        Returns:
            dict: y_keep, wing plan fields, aileron_stations.
        """
        if self.power_pod_split:
            wing_plan = plan_power_pod_stations(
                half_span_mm=half_span_mm,
                motor_y=motor_y,
                saddle_half_width=self.saddle_half_width,
                max_segment_mm=self.max_segment_mm,
            )
            y_keep = wing_plan["y_pod"]
        else:
            y_keep = protected_outboard_y(
                motor_y=motor_y,
                saddle_half_width=self.saddle_half_width,
                servo_y=servo_y,
                servo_specs=servo_specs,
                aileron_y_start=aileron_y_start,
                aileron_y_end=aileron_y_end,
                max_segment_mm=self.max_segment_mm,
                margin_mm=self.feature_margin_mm,
            )
            wing_plan = plan_cut_stations(
                half_span_mm=half_span_mm,
                y_keep_mm=y_keep,
                max_segment_mm=self.max_segment_mm,
            )
        aileron_stations = plan_aileron_stations(
            aileron_y_start=aileron_y_start,
            aileron_y_end=aileron_y_end,
            wing_stations=wing_plan["stations"],
            max_segment_mm=self.max_segment_mm,
            tab_count=tab_count,
        )
        dir_plan = plan_section_print_directions(
            stations=wing_plan["stations"],
            aileron_y_start=aileron_y_start,
            aileron_y_end=aileron_y_end,
            servo_y=servo_y,
            power_pod_y=(
                float(motor_y) + self.saddle_half_width if self.power_pod_split else None
            ),
        )
        return {
            "y_keep": y_keep,
            "stations": wing_plan["stations"],
            "warning": wing_plan["warning"],
            "protected_exceeds_max": wing_plan["protected_exceeds_max"],
            "aileron_stations": aileron_stations,
            "section_directions": dir_plan["section_directions"],
            "needs_aileron_outboard_roof": dir_plan["needs_aileron_outboard_roof"],
        }

    def build(
        self,
        wing_solid,
        aileron_solid,
        wing_geom,
        motor_y,
        servo_y,
        servo_specs,
        aileron_y_start,
        aileron_y_end,
        tab_count=3,
        aileron_hinge_x_fn=None,
        spar_x=None,
        spar_diameter=0.0,
        spar_insertion_depth=0.0,
    ):
        """Plans stations and returns sliced solids with joiners.

        Args:
            wing_solid: Full half-wing solid.
            aileron_solid: Full aileron solid.
            wing_geom: WingGeometry instance.
            motor_y: Motor saddle center Y (mm).
            servo_y: Servo pocket center Y (mm).
            servo_specs: Servo dimension dict.
            aileron_y_start: Aileron inboard Y (mm).
            aileron_y_end: Aileron outboard Y (mm).
            tab_count: Aileron hinge tab count.
            aileron_hinge_x_fn: Optional callable(y) -> hinge X.
            spar_x: Optional carbon spar center X (mm).
            spar_diameter: Optional carbon spar bore diameter (mm).
            spar_insertion_depth: Carbon spar insertion depth from root (mm).

        Returns:
            dict: Plan metadata plus section_shapes, aileron_shapes, joiner_shapes.
        """
        plan = self.plan(
            half_span_mm=wing_geom.half_span,
            motor_y=motor_y,
            servo_y=servo_y,
            servo_specs=servo_specs,
            aileron_y_start=aileron_y_start,
            aileron_y_end=aileron_y_end,
            tab_count=tab_count,
        )
        if plan["warning"]:
            sys.stderr.write(f"Warning: {plan['warning']}\n")
        geom = split_wing_into_sections(
            wing_solid=wing_solid,
            aileron_solid=aileron_solid,
            wing_geom=wing_geom,
            stations=plan["stations"],
            aileron_stations=plan["aileron_stations"],
            aileron_hinge_x_fn=aileron_hinge_x_fn,
            spar_x=spar_x,
            spar_diameter=spar_diameter,
            spar_insertion_depth=spar_insertion_depth,
        )
        geom.update(plan)
        return geom
