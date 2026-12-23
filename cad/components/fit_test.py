"""Compact physical fit-test plate built from production feature cutters."""
import math

import FreeCAD as App
import Part

from components.motor_mount import MotorMount, make_teardrop_peg_prism
from components.root_interface import RootInterface
from components.servo_pocket import ServoPocket
from components.wire_channels import WireChannelGenerator

# Layout constants keep each standalone fit-test part compact for quick prints.
_CELL_GAP_MM = 4.0
_FLOOR_MM = 2.0
_WALL_MARGIN_MM = 3.0
_SPAR_BORE_DEPTH_MM = 12.0
_WIRE_SLOT_LENGTH_MM = 35.0
_WIRE_SLOT_SPACING_MM = 8.0
_NOTCH_W_MM = 1.5
_NOTCH_D_MM = 1.2
_NOTCH_H_MM = 1.5


class PlateHost:
    """Flat rectangular stand-in for WingGeometry used by production cutters.

    get_surface_z returns a constant slab so ServoPocket and WireChannelGenerator
    can place cutters without a lofted airfoil.
    """

    def __init__(self, thickness_mm, half_span_mm=200.0):
        self.thickness_mm = float(thickness_mm)
        self.half_span = float(half_span_mm)

    def get_surface_z(self, x, y):
        """Returns (z_bot, z_top) for a flat plate of constant thickness."""
        return 0.0, self.thickness_mm


class FitFeature:
    """Named feature that builds one printable fit-test cell."""

    def __init__(self, feature_id, build_cell):
        self.feature_id = str(feature_id)
        self._build_cell = build_cell

    def build_cell(self, params=None):
        """Builds the solid cell for this feature.

        Args:
            params: Optional dict of overrides (servo_type, servo_tolerance, ...).

        Returns:
            Part.Shape: Cell solid with the feature cut into the top face.
        """
        return self._build_cell(params or {})


def _sit_on_z0(shape):
    """Translates a solid so its lowest Z sits at 0."""
    return shape.translate(App.Vector(0.0, 0.0, -shape.BoundBox.ZMin))


def _flip_openings_up(shape):
    """Rotates a solid 180 deg about X so bottom-opening cuts face +Z."""
    bb = shape.BoundBox
    cx = bb.Center.x
    cy = bb.Center.y
    cz = bb.Center.z
    flipped = shape.copy()
    flipped.rotate(App.Vector(cx, cy, cz), App.Vector(1.0, 0.0, 0.0), 180.0)
    return _sit_on_z0(flipped)


def build_servo_cell(params=None):
    """Builds a flat block with the production press-fit servo pocket.

    Args:
        params: Optional dict with servo_type, servo_tolerance,
            connector_width_mm, connector_height_mm.

    Returns:
        Part.Shape: Servo pocket cell opening upward.
    """
    params = params or {}
    servo_type = str(params.get("servo_type", "HeeWing_FX5G")).strip("'\"")
    tolerance = float(params.get("servo_tolerance", 0.12))
    connector_width_mm = float(params.get("connector_width_mm", 6.0))
    connector_height_mm = float(params.get("connector_height_mm", 4.0))

    pocket = ServoPocket(
        servo_type=servo_type,
        tolerance=tolerance,
        connector_width_mm=connector_width_mm,
        connector_height_mm=connector_height_mm,
    )
    specs = pocket.specs

    # Footprint covers ears, body, wire boot, connector feed hole, and aft arm slot.
    side = specs.get("wire_boot_side", "-y")
    feed_half_x = (
        specs["body_length_x"] / 2.0
        + specs["wire_boot_len_y"] / 2.0
        + (connector_width_mm + 0.4) / 2.0
        if side == "+x"
        else 0.0
    )
    arm_r = 0.5 * max(pocket.arm_width_mm, specs["spline_dia"]) + tolerance
    alpha = math.radians(pocket.arm_sweep_angle_deg)
    arm_exit_dx = (
        arm_r + 0.5 * specs["body_thickness_z"] * math.sin(alpha)
    ) / math.cos(alpha)
    arm_half_x = abs(specs["spline_x_offset"]) + arm_exit_dx
    half_x = max(specs["ear_span_x"] / 2.0, feed_half_x, arm_half_x) + _WALL_MARGIN_MM
    half_y_in = (
        specs["body_height_y"] / 2.0
        + (0.0 if side == "+x" else specs["wire_boot_len_y"])
        + _WALL_MARGIN_MM
    )
    half_y_out = (
        specs["body_height_y"] / 2.0
        + specs["boss_protrusion_y"]
        + specs["spline_protrusion_y"]
        + 4.0
        + _WALL_MARGIN_MM
    )
    thickness = specs["body_thickness_z"] + _FLOOR_MM
    host = PlateHost(thickness_mm=thickness)

    cx = 0.0
    cy = 0.0
    x_size = 2.0 * half_x
    y_size = half_y_in + half_y_out
    block = Part.makeBox(
        x_size,
        y_size,
        thickness,
        App.Vector(cx - half_x, cy - half_y_in, 0.0),
    )

    cutter, _, _, _ = pocket.create_geometry(cx, cy, host)
    cell = block.cut(cutter)
    return _sit_on_z0(cell)


def _wire_slot_specs():
    """Returns (label, wire_width, wire_thickness) matching create_all_channels."""
    return (
        ("servo", 2.4, 0.8),
        ("esc_power", 3.2, 2.0),
        ("esc_data", 1.7, 1.0),
    )


def _edge_notches(x_edge, y_center, count, z_min):
    """Builds rim notches for tactile slot identification (1, 2, or 3).

    Notches are cut at z_min so that after _flip_openings_up they sit on the
    upward-facing rim next to each slot.
    """
    if count < 1:
        return None
    pitch = _NOTCH_W_MM + 1.0
    total = (count - 1) * pitch
    y0 = y_center - 0.5 * total
    notches = []
    for i in range(count):
        yi = y0 + i * pitch - 0.5 * _NOTCH_W_MM
        notches.append(
            Part.makeBox(
                _NOTCH_D_MM + 0.2,
                _NOTCH_W_MM,
                _NOTCH_H_MM + 0.2,
                App.Vector(x_edge - 0.1, yi, float(z_min) - 0.1),
            )
        )
    fused = notches[0]
    for n in notches[1:]:
        fused = fused.fuse(n)
    return fused


def build_wire_cell(params=None):
    """Builds a flat block with three short production wire-slot profiles.

    Slots open upward after a flip. Rim notches (1/2/3) identify servo,
    ESC power, and ESC data without text.

    Args:
        params: Unused; reserved for future overrides.

    Returns:
        Part.Shape: Wire-slot cell opening upward.
    """
    del params  # Reserved for future width overrides.
    specs = _wire_slot_specs()
    n_slots = len(specs)
    max_lateral = max(t for _, _, t in specs)
    y_span = (n_slots - 1) * _WIRE_SLOT_SPACING_MM + max_lateral + 2.0 * _WALL_MARGIN_MM
    x_span = _WIRE_SLOT_LENGTH_MM + 2.0 * _WALL_MARGIN_MM
    # Depth must clear the tallest slot (wire_width + extra_depth into the skin).
    max_depth = max(w for _, w, _ in specs)
    wire_gen = WireChannelGenerator()
    thickness = max_depth + wire_gen.extra_depth + _FLOOR_MM

    host = PlateHost(thickness_mm=thickness)

    block = Part.makeBox(
        x_span,
        y_span,
        thickness,
        App.Vector(-_WALL_MARGIN_MM, -0.5 * y_span, 0.0),
    )

    y_start = -0.5 * (n_slots - 1) * _WIRE_SLOT_SPACING_MM
    for i, (_, wire_w, wire_t) in enumerate(specs):
        yi = y_start + i * _WIRE_SLOT_SPACING_MM
        start_xy = (0.0, yi)
        end_xy = (_WIRE_SLOT_LENGTH_MM, yi)
        channel, _ = wire_gen.create_channel(host, start_xy, end_xy, wire_w, wire_t)
        block = block.cut(channel)

        # Cut notches on the current bottom (+ opening face) so the flip leaves
        # them on the upward rim next to each slot.
        notch = _edge_notches(
            x_edge=_WIRE_SLOT_LENGTH_MM + _WALL_MARGIN_MM - _NOTCH_D_MM,
            y_center=yi,
            count=i + 1,
            z_min=0.0,
        )
        if notch is not None:
            block = block.cut(notch)

    return _flip_openings_up(block)


def build_motor_cell(params=None):
    """Builds a flat block with motor pilot holes and peg bore along +Z.

    Uses MotorMount spacing and diameters so a printed plate matches the
    production clamshell hole pattern without the contoured shell.

    Args:
        params: Unused; reserved for future overrides.

    Returns:
        Part.Shape: Motor mounting-point cell.
    """
    del params
    mount = MotorMount()
    dy = mount.hole_spacing_y / 2.0
    dz = mount.hole_spacing_z / 2.0
    pilot_r = mount.pilot_dia / 2.0
    peg_r = mount.peg_bore_radius()
    peg_fwd_reach = peg_r * math.sqrt(2.0)
    hole_depth = mount.screw_depth + 0.5

    # Peg sits aft of the motor face pattern; place it clear of the 4-hole grid.
    peg_offset_x = max(
        mount.peg_offset_from_le - mount.protrusion,
        dy + peg_fwd_reach + 4.0,
    )

    half_x = max(peg_offset_x + peg_r, dy) + _WALL_MARGIN_MM
    half_y = max(dz, peg_r) + _WALL_MARGIN_MM
    thickness = max(hole_depth, 6.0) + _FLOOR_MM

    block = Part.makeBox(
        2.0 * half_x,
        2.0 * half_y,
        thickness,
        App.Vector(-half_x, -half_y, 0.0),
    )

    z_dir = App.Vector(0.0, 0.0, 1.0)
    # Four corner pilots: blind holes starting above _FLOOR_MM to match screw depth.
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            bore = Part.makeCylinder(
                pilot_r,
                thickness - _FLOOR_MM + 1.0,
                App.Vector(sx * dy, sy * dz, _FLOOR_MM),
                z_dir,
            )
            block = block.cut(bore)

    # Rear clamping peg bore goes all the way through, matching the wing tongue.
    peg = make_teardrop_peg_prism(
        peg_offset_x,
        0.0,
        -0.5,
        thickness + 1.0,
        peg_r,
    )
    block = block.cut(peg)
    return _sit_on_z0(block)


def build_spar_cell(params=None):
    """Builds a standalone block with the 4 mm carbon-rod spar bore along +Z.

    Uses RootInterface.spar_diameter so a printed test block matches the
    wing-root spar clearance bore in the same vertical print orientation.

    Args:
        params: Optional dict with spar_diameter override (mm).

    Returns:
        Part.Shape: Carbon-rod spar bore cell.
    """
    params = params or {}
    iface = RootInterface()
    spar_dia = float(params.get("spar_diameter", iface.spar_diameter))
    spar_r = spar_dia / 2.0
    half_xy = spar_r + _WALL_MARGIN_MM
    thickness = _SPAR_BORE_DEPTH_MM + _FLOOR_MM

    block = Part.makeBox(
        2.0 * half_xy,
        2.0 * half_xy,
        thickness,
        App.Vector(-half_xy, -half_xy, 0.0),
    )
    bore = Part.makeCylinder(
        spar_r,
        _SPAR_BORE_DEPTH_MM + 1.0,
        App.Vector(0.0, 0.0, _FLOOR_MM),
        App.Vector(0.0, 0.0, 1.0),
    )
    return _sit_on_z0(block.cut(bore))


FEATURES = {
    "servo": FitFeature("servo", build_servo_cell),
    "wire": FitFeature("wire", build_wire_cell),
    "motor": FitFeature("motor", build_motor_cell),
    "spar": FitFeature("spar", build_spar_cell),
}


def resolve_feature_ids(feature_ids=None):
    """Returns ordered feature ids, defaulting to the full registry order.

    Args:
        feature_ids: Optional iterable of feature id strings.

    Returns:
        list[str]: Validated feature ids in registry order when defaulting,
            otherwise in the caller-provided order.

    Raises:
        ValueError: If an unknown feature id is requested.
    """
    if feature_ids is None:
        return list(FEATURES.keys())
    resolved = []
    for fid in feature_ids:
        key = str(fid).strip().lower()
        if key not in FEATURES:
            known = ", ".join(FEATURES.keys())
            raise ValueError(f"Unknown fit-test feature '{fid}'. Known: {known}")
        if key not in resolved:
            resolved.append(key)
    if not resolved:
        raise ValueError("At least one fit-test feature is required")
    return resolved


def layout_cells(cell_pairs, gap_mm=_CELL_GAP_MM):
    """Places standalone cell solids side-by-side along +X sitting on Z = 0.

    Args:
        cell_pairs: Iterable of (feature_id, Part.Shape) pairs.
        gap_mm: Clearance between adjacent cells along X.

    Returns:
        dict[str, Part.Shape]: Feature id mapped to its positioned solid.
    """
    valid = [(fid, shape) for fid, shape in cell_pairs if shape is not None]
    if not valid:
        raise ValueError("layout_cells requires at least one cell solid")

    placed = {}
    cursor_x = 0.0
    for fid, cell in valid:
        bb = cell.BoundBox
        shifted = cell.translate(App.Vector(cursor_x - bb.XMin, -bb.YMin, -bb.ZMin))
        placed[fid] = _sit_on_z0(shifted.removeSplitter())
        cursor_x = placed[fid].BoundBox.XMax + float(gap_mm)
    return placed


def build_fit_test_parts(feature_ids=None, params=None):
    """Builds separate standalone fit-test solids for the selected features.

    Args:
        feature_ids: Optional iterable of feature ids. None selects all.
        params: Optional dict forwarded to each cell builder.

    Returns:
        tuple: (dict[str, Part.Shape], list_of_feature_ids)
    """
    ids = resolve_feature_ids(feature_ids)
    cell_pairs = [(fid, FEATURES[fid].build_cell(params)) for fid in ids]
    return layout_cells(cell_pairs), ids
