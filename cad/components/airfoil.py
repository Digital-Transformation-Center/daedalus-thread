"""Airfoil parsing and geometric transformation helpers."""
import os
import FreeCAD as App
import Part

def load_airfoil_points(dat_path):
    """Parses Selig or Lednicer formatted .dat airfoil coordinates.
    
    Coordinates in dat file are normalized: X (chord), Z (thickness).
    Returns a list of FreeCAD App.Vector(x, 0, z).
    """
    if not os.path.isabs(dat_path):
        dat_path = os.path.abspath(dat_path)
        
    if not os.path.exists(dat_path):
        raise FileNotFoundError(f"Airfoil file not found: {dat_path}")

    points = []
    with open(dat_path, "r") as f:
        for line in f:
            parts = line.strip().split()
            if len(parts) == 2:
                try:
                    x = float(parts[0])
                    z = float(parts[1])
                    points.append(App.Vector(x, 0.0, z))
                except ValueError:
                    continue

    if not points:
        raise ValueError(f"No coordinate data found in {dat_path}")

    # Close the profile at trailing edge if needed
    if (points[0] - points[-1]).Length > 1e-5:
        points.append(points[0])

    return points

def _thicken_trailing_edge(upper, lower, chord, offset_x, min_te_thickness_mm):
    """Widens the trailing-edge gap linearly from LE to TE when below minimum.

    Args:
        upper: List of App.Vector points from upper TE to LE.
        lower: List of App.Vector points from LE to lower TE.
        chord: Local chord length (mm).
        offset_x: Leading-edge X position (mm).
        min_te_thickness_mm: Minimum trailing-edge thickness (mm).

    Returns:
        tuple: (upper_pts, lower_pts) with trailing-edge thickening applied.
    """
    if min_te_thickness_mm <= 0.0 or chord <= 0.0 or not upper or not lower:
        return upper, lower
    cur_te = abs(upper[0].z - lower[-1].z)
    if cur_te >= min_te_thickness_mm:
        return upper, lower
    half_add = 0.5 * (float(min_te_thickness_mm) - cur_te)

    def _shift(pt, sign):
        u = max(0.0, min(1.0, (pt.x - offset_x) / chord))
        return App.Vector(pt.x, pt.y, pt.z + sign * half_add * u)

    return [_shift(p, 1.0) for p in upper], [_shift(p, -1.0) for p in lower]


def create_profile_wire(
    raw_points, chord, offset_x, span_y, offset_z, min_te_thickness_mm=0.0
):
    """Scales normalized airfoil points and transforms them to 3D space.

    Args:
        raw_points: List of normalized App.Vector(x, 0, z).
        chord: Local chord length (mm).
        offset_x: Leading edge X position (mm).
        span_y: Y position along the half-span (mm).
        offset_z: Leading edge Z position (mm).
        min_te_thickness_mm: Optional minimum trailing-edge thickness (mm).

    Returns:
        Part.Wire: Closed wire of the airfoil cross-section.
    """
    pts = [
        App.Vector(
            (p.x * chord) + offset_x,
            span_y,
            (p.z * chord) + offset_z
        )
        for p in raw_points
    ]
    # Drop an explicit closing repeat. A single closed interpolating spline
    # piles its knots on that trailing-edge seam, and trimming the loft down
    # to the aileron tessellates that face into thousands of triangles.
    if (pts[0] - pts[-1]).Length < 1e-6:
        pts = pts[:-1]
    le_idx = min(range(len(pts)), key=lambda i: pts[i].x)
    upper = pts[: le_idx + 1]
    lower = pts[le_idx:]
    upper, lower = _thicken_trailing_edge(
        upper, lower, chord, offset_x, float(min_te_thickness_mm)
    )
    upper_edge = Part.BSplineCurve()
    upper_edge.interpolate(upper)
    lower_edge = Part.BSplineCurve()
    lower_edge.interpolate(lower)
    edges = [upper_edge.toShape(), lower_edge.toShape()]
    te_gap_start = edges[1].valueAt(edges[1].LastParameter)
    te_gap_end = edges[0].valueAt(edges[0].FirstParameter)
    if (te_gap_start - te_gap_end).Length > 1e-6:
        edges.append(Part.makeLine(te_gap_start, te_gap_end))
    return Part.Wire(edges)
