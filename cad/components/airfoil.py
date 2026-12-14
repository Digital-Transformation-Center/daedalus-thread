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

def create_profile_wire(raw_points, chord, offset_x, span_y, offset_z):
    """Scales normalized airfoil points and transforms them to 3D space.
    
    Args:
        raw_points: List of normalized App.Vector(x, 0, z)
        chord: Local chord length (mm)
        offset_x: Leading edge X position (mm)
        span_y: Y position along the half-span (mm)
        offset_z: Leading edge Z position (mm)
        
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
