"""Wing body geometry and station interpolation."""
import math

try:
    import FreeCAD as App
    import Part
    from components.airfoil import create_profile_wire
except ImportError:  # Allow pure-Python geometry queries without FreeCAD
    App = None
    Part = None
    create_profile_wire = None


class _Vec3:
    """Minimal 3D vector fallback when FreeCAD is unavailable."""

    def __init__(self, x, y, z):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

class WingGeometry:
    """Manages spanwise parameter interpolation and base loft generation."""

    def __init__(
        self,
        span,
        root_chord,
        tip_chord,
        sweep_deg,
        dihedral_deg,
        raw_points,
        sweep_kink_y_mm=None,
        outboard_sweep_deg=None,
        min_te_thickness_mm=0.0,
    ):
        self.span = float(span)
        self.half_span = self.span / 2.0
        self.root_chord = float(root_chord)
        self.tip_chord = float(tip_chord)
        self.sweep_rad = math.radians(float(sweep_deg))
        self.dihedral_rad = math.radians(float(dihedral_deg))
        self.sweep_kink_y = None if sweep_kink_y_mm is None else float(sweep_kink_y_mm)
        self.outboard_sweep_rad = (
            self.sweep_rad
            if outboard_sweep_deg is None
            else math.radians(float(outboard_sweep_deg))
        )
        self.min_te_thickness_mm = float(min_te_thickness_mm)
        self.raw_points = raw_points
        self._upper_pts, self._lower_pts = self._split_airfoil_surfaces(raw_points)

    @property
    def has_sweep_kink(self):
        """Returns True when a cranked outboard sweep angle differs from inboard sweep."""
        return (
            self.sweep_kink_y is not None
            and 0.0 < self.sweep_kink_y < self.half_span
            and abs(self.outboard_sweep_rad - self.sweep_rad) > 1e-9
        )

    @staticmethod
    def _split_airfoil_surfaces(raw_points):
        """Splits normalized airfoil points into sorted (x, z) upper and lower branches."""
        if not raw_points:
            return [], []
        le_idx = min(range(len(raw_points)), key=lambda i: raw_points[i].x)
        first_half = [(p.x, p.z) for p in raw_points[: le_idx + 1]]
        second_half = [(p.x, p.z) for p in raw_points[le_idx:]]
        first_half.sort(key=lambda pt: pt[0])
        second_half.sort(key=lambda pt: pt[0])
        # Determine which branch is upper vs lower by mean z
        mean_first = sum(pt[1] for pt in first_half) / max(1, len(first_half))
        mean_second = sum(pt[1] for pt in second_half) / max(1, len(second_half))
        if mean_first >= mean_second:
            return first_half, second_half
        return second_half, first_half

    @staticmethod
    def _interp_branch_z(branch, u):
        """Piecewise-linearly interpolates normalized z at normalized chord u in [0, 1]."""
        if u <= branch[0][0]:
            return branch[0][1]
        if u >= branch[-1][0]:
            return branch[-1][1]
        for i in range(len(branch) - 1):
            x0, z0 = branch[i]
            x1, z1 = branch[i + 1]
            if x0 <= u <= x1:
                if abs(x1 - x0) < 1e-9:
                    return 0.5 * (z0 + z1)
                t = (u - x0) / (x1 - x0)
                return z0 + t * (z1 - z0)
        return branch[-1][1]

    def get_surface_z(self, x, y):
        """Returns (z_bottom, z_top) in mm at global (x, y)."""
        chord = self.get_chord_at(y)
        le = self.get_le_position(y)
        u = max(0.0, min(1.0, (float(x) - le.x) / chord))
        z_bot = le.z + chord * self._interp_branch_z(self._lower_pts, u)
        z_top = le.z + chord * self._interp_branch_z(self._upper_pts, u)
        if self.min_te_thickness_mm > 0.0 and self._upper_pts and self._lower_pts:
            cur_te = chord * abs(self._upper_pts[-1][1] - self._lower_pts[-1][1])
            if cur_te < self.min_te_thickness_mm:
                half_add = 0.5 * (self.min_te_thickness_mm - cur_te) * u
                z_top += half_add
                z_bot -= half_add
        return z_bot, z_top

    def get_max_thickness_x(self, y):
        """Returns the global X coordinate of maximum airfoil thickness at span station y."""
        chord = self.get_chord_at(y)
        le = self.get_le_position(y)
        best_u = 0.30
        best_t = -1.0
        for i in range(1, 100):
            u = i / 100.0
            t = self._interp_branch_z(self._upper_pts, u) - self._interp_branch_z(self._lower_pts, u)
            if t > best_t:
                best_t = t
                best_u = u
        return le.x + best_u * chord

    def get_chord_at(self, y):
        """Returns the chord length at spanwise station y."""
        ratio = max(0.0, min(1.0, y / self.half_span))
        return self.root_chord + ratio * (self.tip_chord - self.root_chord)

    def get_le_position(self, y):
        """Returns leading edge (X, Y, Z) coordinates at span station y."""
        y_val = float(y)
        if not self.has_sweep_kink or y_val <= self.sweep_kink_y:
            x = y_val * math.tan(self.sweep_rad)
        else:
            x_kink = self.sweep_kink_y * math.tan(self.sweep_rad)
            x = x_kink + (y_val - self.sweep_kink_y) * math.tan(self.outboard_sweep_rad)
        z = y_val * math.tan(self.dihedral_rad)
        if App is not None:
            return App.Vector(x, y_val, z)
        return _Vec3(x, y_val, z)

    def get_profile_wire_at(self, y):
        """Returns the 3D airfoil wire at span station y."""
        if create_profile_wire is None:
            raise RuntimeError("FreeCAD is required to create profile wires")
        chord = self.get_chord_at(y)
        le = self.get_le_position(y)
        return create_profile_wire(
            self.raw_points,
            chord,
            le.x,
            y,
            le.z,
            min_te_thickness_mm=self.min_te_thickness_mm,
        )

    def build_solid(self, num_stations=2):
        """Builds a solid loft for the wing half-span."""
        if Part is None:
            raise RuntimeError("FreeCAD is required to build wing solids")
        if num_stations < 2:
            num_stations = 2

        if self.has_sweep_kink:
            y_stations = {(i / (num_stations - 1)) * self.half_span for i in range(num_stations)}
            y_stations.update((0.0, self.sweep_kink_y, self.half_span))
            wires = [self.get_profile_wire_at(y) for y in sorted(y_stations)]
            # Ruled loft keeps both inboard and outboard panels linear across the kink.
            return Part.makeLoft(wires, True, True)

        wires = []
        for i in range(num_stations):
            y = (i / (num_stations - 1)) * self.half_span
            wires.append(self.get_profile_wire_at(y))

        return Part.makeLoft(wires, True) # Solid
