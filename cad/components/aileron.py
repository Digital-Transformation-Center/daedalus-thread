"""Aileron generation with printed pin hinge geometry and boolean cutter."""
import math

try:
    import FreeCAD as App
    import Part
except ImportError:  # Allow pure-Python span helpers without FreeCAD
    App = None
    Part = None

# One-piece print limit along the aileron span (Y). Change this to raise the cap.
AILERON_MAX_LENGTH_MM = 200.0
# Hinge pin bore sized for a standard 1.75 mm filament pin with FDM clearance.
DEFAULT_HINGE_PIN_DIA_MM = 2.4
# 45-deg self-supporting chamfer angle for vertical print orientation.
HINGE_CHAMFER_ANGLE_DEG = 45.0


def resolve_aileron_span(
    start_ratio,
    length_mm,
    half_span_mm,
    max_length_mm=AILERON_MAX_LENGTH_MM,
):
    """Resolves aileron start/end Y from a start ratio and length in mm.

    Args:
        start_ratio: Inboard station as a fraction of half-span (0-1).
        length_mm: Requested aileron length along span (mm).
        half_span_mm: Wing half-span (mm).
        max_length_mm: Hard print-length cap (mm). Defaults to AILERON_MAX_LENGTH_MM.

    Returns:
        dict: y_start, y_end, length_mm, start_ratio, end_ratio.
    """
    half_span = float(half_span_mm)
    if half_span <= 0.0:
        raise ValueError("half_span_mm must be positive")
    y_start = max(0.0, min(half_span, float(start_ratio) * half_span))
    length = max(0.0, min(float(length_mm), float(max_length_mm)))
    y_end = min(half_span, y_start + length)
    length = y_end - y_start
    return {
        "y_start": y_start,
        "y_end": y_end,
        "length_mm": length,
        "start_ratio": y_start / half_span,
        "end_ratio": y_end / half_span,
    }


class AileronGenerator:
    """Generates the aileron solid and wing cutting tools with true 3D alignment."""

    def __init__(
        self,
        wing_geom,
        start_ratio=0.55,
        end_ratio=0.92,
        chord_ratio=0.25,
        hinge_gap=0.6,
        bevel_angle=35.0,
        pin_dia=DEFAULT_HINGE_PIN_DIA_MM,
        tab_count=3,
        add_outboard_roof=True,
    ):
        self.wg = wing_geom
        self.y_start = float(start_ratio) * wing_geom.half_span
        self.y_end = float(end_ratio) * wing_geom.half_span
        self.chord_ratio = float(chord_ratio)
        self.hinge_gap = float(hinge_gap)
        self.bevel_angle = float(bevel_angle)
        self.pin_dia = float(pin_dia)
        self.tab_count = int(tab_count)
        self.add_outboard_roof = bool(add_outboard_roof)
        # Camber midpoint offset ratio at 75% chord for NACA 2412
        self.camber_ratio = 0.01332

    def get_hinge_point(self, y):
        """Calculates hinge center point on the profile camber line at spanwise station y."""
        chord = self.wg.get_chord_at(y)
        le = self.wg.get_le_position(y)
        hx = le.x + chord * (1.0 - self.chord_ratio)
        hy = y
        # Center precisely on the airfoil mean camber line inside the wing core
        hz = le.z + chord * self.camber_ratio
        return App.Vector(hx, hy, hz)

    def build_aileron_and_cutters(self, wing_solid):
        """Constructs the separated aileron and cutting tool for the wing.
        
        Returns:
            tuple: (wing_with_hinges, aileron_with_hinges)
        """
        p_in = self.get_hinge_point(self.y_start)
        p_out = self.get_hinge_point(self.y_end)

        chord_in = self.wg.get_chord_at(self.y_start)
        chord_out = self.wg.get_chord_at(self.y_end)
        max_chord = max(chord_in, chord_out)
        cutter_len = max_chord * self.chord_ratio + 60.0
        cutter_h = max_chord * 0.6 + 30.0
        gap = self.hinge_gap

        # 1. Lofted Raw Aileron Extraction Solid
        w_in = Part.makePolygon([
            App.Vector(p_in.x, self.y_start, p_in.z - cutter_h / 2.0),
            App.Vector(p_in.x + cutter_len, self.y_start, p_in.z - cutter_h / 2.0),
            App.Vector(p_in.x + cutter_len, self.y_start, p_in.z + cutter_h / 2.0),
            App.Vector(p_in.x, self.y_start, p_in.z + cutter_h / 2.0),
            App.Vector(p_in.x, self.y_start, p_in.z - cutter_h / 2.0)
        ])
        w_out = Part.makePolygon([
            App.Vector(p_out.x, self.y_end, p_out.z - cutter_h / 2.0),
            App.Vector(p_out.x + cutter_len, self.y_end, p_out.z - cutter_h / 2.0),
            App.Vector(p_out.x + cutter_len, self.y_end, p_out.z + cutter_h / 2.0),
            App.Vector(p_out.x, self.y_end, p_out.z + cutter_h / 2.0),
            App.Vector(p_out.x, self.y_end, p_out.z - cutter_h / 2.0)
        ])
        raw_cut_prism = Part.makeLoft([Part.Wire(w_in), Part.Wire(w_out)], True, True)
        raw_aileron = wing_solid.common(raw_cut_prism)

        # 2. Oversized Lofted Cutter to carve out Aileron Bay from Wing
        w_cut_in = Part.makePolygon([
            App.Vector(p_in.x - gap, self.y_start - gap, p_in.z - cutter_h / 2.0),
            App.Vector(p_in.x + cutter_len, self.y_start - gap, p_in.z - cutter_h / 2.0),
            App.Vector(p_in.x + cutter_len, self.y_start - gap, p_in.z + cutter_h / 2.0),
            App.Vector(p_in.x - gap, self.y_start - gap, p_in.z + cutter_h / 2.0),
            App.Vector(p_in.x - gap, self.y_start - gap, p_in.z - cutter_h / 2.0)
        ])
        w_cut_out = Part.makePolygon([
            App.Vector(p_out.x - gap, self.y_end + gap, p_out.z - cutter_h / 2.0),
            App.Vector(p_out.x + cutter_len, self.y_end + gap, p_out.z - cutter_h / 2.0),
            App.Vector(p_out.x + cutter_len, self.y_end + gap, p_out.z + cutter_h / 2.0),
            App.Vector(p_out.x - gap, self.y_end + gap, p_out.z + cutter_h / 2.0),
            App.Vector(p_out.x - gap, self.y_end + gap, p_out.z - cutter_h / 2.0)
        ])
        wing_bay_cutter = Part.makeLoft([Part.Wire(w_cut_in), Part.Wire(w_cut_out)], True, True)
        if self.add_outboard_roof:
            roof_cutter = self._build_bay_outboard_roof_cutter(p_out, cutter_len, cutter_h)
            wing_bay_cutter = wing_bay_cutter.fuse(roof_cutter).removeSplitter()
        wing_cutout = wing_solid.cut(wing_bay_cutter)

        # 3. Leading-edge bevel so the aileron can deflect without binding.
        bevel_prism = self._create_bevel_cutter()
        aileron_body = raw_aileron.cut(bevel_prism)
        # A twisted bevel can split off a paper-thin sliver. Keep the airfoil solid.
        if len(aileron_body.Solids) > 1:
            aileron_body = max(aileron_body.Solids, key=lambda solid: solid.Volume)

        # 4. Generate Clean Interlocking Hinge Barrels with Toleranced Pockets & Pin Bore
        wing_with_hinges, aileron_with_hinges = self._add_pin_hinges(
            wing_cutout, aileron_body, p_in, p_out
        )

        return wing_with_hinges, aileron_with_hinges

    def _create_bevel_cutter(self):
        """Extrudes a short V wedge along the hinge to chamfer the leading edge.

        The wedge is a constant triangle swept along the hinge axis. It only
        shaves the nose, and stays inside the hinge-barrel radius so the barrel
        still merges into one solid. A Y-plane loft sized from the full
        extraction box twisted across the trailing edge and left separated skins.

        Returns:
            Part.Shape: Solid bevel cutter.
        """
        margin = 2.0
        p0 = self.get_hinge_point(self.y_start - margin)
        p1 = self.get_hinge_point(self.y_end + margin)
        span_vec = p1 - p0
        length = span_vec.Length
        direction = App.Vector(span_vec.x / length, span_vec.y / length, span_vec.z / length)

        # Aft axis is the chord direction with the hinge component removed.
        aft = App.Vector(1.0, 0.0, 0.0)
        aft = aft - direction * aft.dot(direction)
        if aft.Length < 1e-6:
            aft = App.Vector(0.0, 0.0, 1.0)
        aft.normalize()
        up = direction.cross(aft)
        up.normalize()

        chord_in = self.wg.get_chord_at(self.y_start)
        chord_out = self.wg.get_chord_at(self.y_end)
        min_chord = min(chord_in, chord_out)
        # Stay inside the hinge barrel so the barrel still intersects the skin.
        tab_radius = max(2.5, self.pin_dia / 2.0 + 1.4)
        depth = max(0.8, 0.55 * tab_radius)
        rise = max(
            depth * math.tan(math.radians(self.bevel_angle)),
            0.15 * min_chord,
        )

        apex = p0 - aft * 0.5
        upper = p0 + aft * depth + up * rise
        lower = p0 + aft * depth - up * rise
        face = Part.Face(Part.Wire(Part.makePolygon([apex, upper, lower, apex])))
        return face.extrude(direction * length)

    def _build_bay_outboard_roof_cutter(self, p_out, cutter_len, cutter_h):
        """Builds a 45-deg pitched wedge on the outboard aileron bay end.

        Args:
            p_out: Outboard hinge point App.Vector.
            cutter_len: Chordwise cutter extent aft of the hinge line (mm).
            cutter_h: Vertical cutter height (mm).

        Returns:
            Part.Shape: 45-deg roof wedge prism for zero-support vertical printing.
        """
        gap = self.hinge_gap
        y0 = self.y_end + gap
        x0 = p_out.x - gap
        x1 = p_out.x + cutter_len
        z0 = p_out.z - cutter_h / 2.0
        dy = (x1 - x0) / math.tan(math.radians(HINGE_CHAMFER_ANGLE_DEG))
        poly = Part.makePolygon([
            App.Vector(x0, y0, z0),
            App.Vector(x1, y0, z0),
            App.Vector(x1, y0 + dy, z0),
            App.Vector(x0, y0, z0),
        ])
        return Part.Face(Part.Wire(poly)).extrude(App.Vector(0.0, 0.0, cutter_h))

    def _make_chamfered_barrel(
        self,
        radius,
        length,
        start_pt,
        dir_vec,
        chamfer_inboard=True,
        chamfer_outboard=False,
    ):
        """Builds a hinge barrel with optional 45-deg conical end chamfers.

        Args:
            radius: Outer barrel radius (mm).
            length: Total barrel length along dir_vec (mm).
            start_pt: Inboard start point App.Vector.
            dir_vec: Unit hinge axis App.Vector.
            chamfer_inboard: Taper inboard end from pin_radius at 45 deg.
            chamfer_outboard: Taper outboard end to pin_radius at 45 deg.

        Returns:
            Part.Shape: Chamfered barrel solid.
        """
        pin_r = 0.5 * self.pin_dia
        rad = float(radius)
        total_len = float(length)
        cone_len = min(max(0.0, rad - pin_r), 0.35 * total_len)
        in_len = cone_len if (chamfer_inboard and cone_len > 0.2) else 0.0
        out_len = cone_len if (chamfer_outboard and cone_len > 0.2) else 0.0
        body_len = total_len - in_len - out_len

        parts = []
        if in_len > 0.0:
            parts.append(Part.makeCone(pin_r, rad, in_len, start_pt, dir_vec))
        if body_len > 0.05:
            parts.append(
                Part.makeCylinder(rad, body_len, start_pt + (dir_vec * in_len), dir_vec)
            )
        if out_len > 0.0:
            end_base = start_pt + (dir_vec * (in_len + body_len))
            parts.append(Part.makeCone(rad, pin_r, out_len, end_base, dir_vec))

        solid = parts[0]
        for extra in parts[1:]:
            solid = solid.fuse(extra)
        return solid

    def _add_pin_hinges(self, wing_cutout, aileron_body, p_in, p_out):
        """Creates interlocking hinge barrels with 45-deg chamfers and full-span pin tunnel."""
        span_vec = App.Vector(p_out.x - p_in.x, p_out.y - p_in.y, p_out.z - p_in.z)
        total_span = span_vec.Length
        dir_vec = App.Vector(span_vec.x / total_span, span_vec.y / total_span, span_vec.z / total_span)

        tab_radius = max(2.5, self.pin_dia / 2.0 + 1.4)
        pin_radius = self.pin_dia / 2.0
        intervals = self.tab_count * 2 + 1
        seg_len = total_span / intervals
        gap = self.hinge_gap

        # Continuous pin bore cylinder that extends from inboard of aileron ALL THE WAY past the wing tip
        # Distance along dir_vec from p_in to the wing tip plane (Y = half_span)
        y_tip = self.wg.half_span
        t_tip = (y_tip - p_in.y) / dir_vec.y
        inboard_margin = 20.0
        outboard_margin = 30.0 # Well past the tip face (Y > half_span) so it punches completely through
        pin_tunnel_length = inboard_margin + t_tip + outboard_margin
        bore_start = p_in - (dir_vec * inboard_margin)

        pin_bore = Part.makeCylinder(
            pin_radius,
            pin_tunnel_length,
            bore_start,
            dir_vec
        )

        wing_tabs = []
        aileron_tabs = []
        wing_clearance_cutters = []
        aileron_clearance_cutters = []

        for i in range(intervals):
            seg_start = p_in + (dir_vec * (i * seg_len))

            # Clearance pocket cutter: full-radius over seg_len plus 45-deg transitions
            # over the axial gaps so barrels print support-free in both +y and -y.
            pocket_cutter = Part.makeCylinder(
                tab_radius + gap, seg_len, seg_start, dir_vec
            )
            if i < intervals - 1 and gap > 0.1:
                out_cone = Part.makeCone(
                    tab_radius + gap,
                    tab_radius,
                    gap,
                    seg_start + (dir_vec * seg_len),
                    dir_vec,
                )
                pocket_cutter = pocket_cutter.fuse(out_cone)
            if i > 0 and gap > 0.1:
                in_cone = Part.makeCone(
                    tab_radius,
                    tab_radius + gap,
                    gap,
                    seg_start - (dir_vec * gap),
                    dir_vec,
                )
                pocket_cutter = pocket_cutter.fuse(in_cone)

            # Actual tab barrel: bidirectional 45-deg chamfers on interior faces.
            if i == 0:
                barrel = self._make_chamfered_barrel(
                    tab_radius,
                    seg_len - gap,
                    seg_start,
                    dir_vec,
                    chamfer_inboard=False,
                    chamfer_outboard=(intervals > 1),
                )
            elif i == intervals - 1:
                barrel = self._make_chamfered_barrel(
                    tab_radius,
                    seg_len - gap,
                    seg_start + (dir_vec * gap),
                    dir_vec,
                    chamfer_inboard=True,
                    chamfer_outboard=False,
                )
            else:
                barrel = self._make_chamfered_barrel(
                    tab_radius,
                    seg_len - (2.0 * gap),
                    seg_start + (dir_vec * gap),
                    dir_vec,
                    chamfer_inboard=True,
                    chamfer_outboard=True,
                )

            if i % 2 == 0:
                # Wing tab (even): pocket cut from aileron, tab fused to wing
                wing_tabs.append(barrel)
                aileron_clearance_cutters.append(pocket_cutter)
            else:
                # Aileron tab (odd): pocket cut from wing, tab fused to aileron
                aileron_tabs.append(barrel)
                wing_clearance_cutters.append(pocket_cutter)

        # 1. Cut clearance pockets from opposite bodies so parts join smoothly
        wing = wing_cutout
        for wcc in wing_clearance_cutters:
            wing = wing.cut(wcc)

        aileron = aileron_body
        for acc in aileron_clearance_cutters:
            aileron = aileron.cut(acc)

        # 2. Fuse the barrels to their parent bodies
        for wt in wing_tabs:
            wing = wing.fuse(wt)

        for at in aileron_tabs:
            aileron = aileron.fuse(at)

        # 3. Drill continuous pin insertion bore through hinges and completely through the wing tip
        wing = wing.cut(pin_bore).removeSplitter()
        aileron = aileron.cut(pin_bore).removeSplitter()

        return wing, aileron
