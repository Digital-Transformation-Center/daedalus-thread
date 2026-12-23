"""Unit and integration tests for Heewing T1S Ranger electronics CAD geometry."""
import math
import os
from types import SimpleNamespace

import pytest

from cad.components.wire_channels import (
    WireChannelGenerator,
    clamp_servo_y_to_wire_reach,
    estimate_servo_wire_length_mm,
)
from middleware.bridge_cad import find_freecad_cmd, run_headless_cad


class _FakeWingGeom:
    """Minimal wing geometry for servo wire-reach helpers."""

    def __init__(self, root_chord=150.0, tip_chord=90.0, half_span=250.0, sweep_le_x=0.0):
        self.root_chord = float(root_chord)
        self.tip_chord = float(tip_chord)
        self.half_span = float(half_span)
        self.sweep_le_x = float(sweep_le_x)

    def get_chord_at(self, y):
        t = max(0.0, min(1.0, float(y) / self.half_span))
        return self.root_chord + t * (self.tip_chord - self.root_chord)

    def get_le_position(self, y):
        t = max(0.0, min(1.0, float(y) / self.half_span))
        return SimpleNamespace(x=self.sweep_le_x + t * 20.0, y=float(y), z=0.0)


# Span/boot fields used by the wire-reach estimator (mirrors HeeWing_FX5G).
HEEWING_WIRE_SPECS = {
    "body_length_x": 20.0,
    "body_height_y": 20.2,
    "wire_boot_side": "+x",
    "wire_boot_len_y": 2.2,
    "wire_boot_y_from_base": 7.0,
    "max_wire_length": 200.0,
}


def test_pcb_wire_routing_planner():
    """Verifies non-crossing PCB waypoints, 45-deg diagonals, and even root exits."""
    root_exit_x = 83.6
    spacing = 6.0
    esc_pwr_start = (49.85, 82.5)
    esc_dat_start = (49.85, 92.5)
    servo_start = (99.6, 149.5)

    pwr_wp = WireChannelGenerator._plan_pcb_waypoints_xy(
        esc_pwr_start, root_exit_x - spacing, lead_direction="+x"
    )
    dat_wp = WireChannelGenerator._plan_pcb_waypoints_xy(
        esc_dat_start, root_exit_x, lead_direction="+x"
    )
    srv_wp = WireChannelGenerator._plan_pcb_waypoints_xy(
        servo_start, root_exit_x + spacing, lead_direction="-y"
    )

    # ESC traces exit straight aft (+X) out of the rear motor mount slot
    for wp in (pwr_wp, dat_wp):
        assert wp[1][1] == pytest.approx(wp[0][1])
        assert wp[1][0] > wp[0][0]

    # Evenly spaced root exits ordered fore-to-aft
    assert pwr_wp[-1] == pytest.approx((root_exit_x - spacing, -3.0))
    assert dat_wp[-1] == pytest.approx((root_exit_x, -3.0))
    assert srv_wp[-1] == pytest.approx((root_exit_x + spacing, -3.0))

    # Final bus segments are parallel along -Y (constant X) for at least ~18 mm
    for wp in (pwr_wp, dat_wp, srv_wp):
        assert len(wp) == 4
        assert wp[-2][0] == pytest.approx(wp[-1][0])
        assert wp[-2][1] >= 18.0

    # Diagonal segment entering the parallel bus is 45 degrees (|dx| == |dy|)
    for wp in (pwr_wp, dat_wp, srv_wp):
        dx = abs(wp[-2][0] - wp[-3][0])
        dy = abs(wp[-2][1] - wp[-3][1])
        assert dx == pytest.approx(dy, abs=1e-6)

    # Filleted sampling produces unit tangents, >= 1.5 mm station spacing, and monotonic Y
    for wp in (pwr_wp, dat_wp, srv_wp):
        samples = WireChannelGenerator._sample_filleted_path(wp, fillet_radius=8.0)
        assert len(samples) >= 8
        for x, y, tx, ty in samples:
            assert math.hypot(tx, ty) == pytest.approx(1.0, abs=1e-6)
        dists = [
            math.hypot(samples[i + 1][0] - samples[i][0], samples[i + 1][1] - samples[i][1])
            for i in range(len(samples) - 1)
        ]
        assert all(d >= 1.5 - 1e-6 for d in dists)
        ys = [s[1] for s in samples]
        assert all(ys[i] >= ys[i + 1] - 1e-9 for i in range(len(ys) - 1))
        # Final tangent points straight along -Y
        assert samples[-1][2] == pytest.approx(0.0, abs=1e-6)
        assert samples[-1][3] == pytest.approx(-1.0, abs=1e-6)


def test_clamp_servo_y_pulls_inboard_for_wire_budget():
    """Far candidate Y is pulled in until planned lead fits max_wire_length."""
    wg = _FakeWingGeom()
    esc_xy = (50.0, 87.5)
    root_exit_x = 70.0
    y_far = 220.0
    far_len = estimate_servo_wire_length_mm(
        wing_geom=wg,
        y_servo=y_far,
        root_exit_x=root_exit_x,
        esc_inboard_xy=esc_xy,
        servo_specs=HEEWING_WIRE_SPECS,
    )
    assert far_len > HEEWING_WIRE_SPECS["max_wire_length"]

    y_clamped = clamp_servo_y_to_wire_reach(
        wing_geom=wg,
        y_desired=y_far,
        root_exit_x=root_exit_x,
        esc_inboard_xy=esc_xy,
        servo_specs=HEEWING_WIRE_SPECS,
        max_wire_length_mm=HEEWING_WIRE_SPECS["max_wire_length"],
    )
    assert y_clamped < y_far
    clamped_len = estimate_servo_wire_length_mm(
        wing_geom=wg,
        y_servo=y_clamped,
        root_exit_x=root_exit_x,
        esc_inboard_xy=esc_xy,
        servo_specs=HEEWING_WIRE_SPECS,
    )
    assert clamped_len <= HEEWING_WIRE_SPECS["max_wire_length"] + 0.05


def test_clamp_servo_y_keeps_short_reach_unchanged():
    """Inboard candidate within the lead budget is left alone."""
    wg = _FakeWingGeom()
    y_near = 40.0
    y_out = clamp_servo_y_to_wire_reach(
        wing_geom=wg,
        y_desired=y_near,
        root_exit_x=70.0,
        esc_inboard_xy=(50.0, 87.5),
        servo_specs=HEEWING_WIRE_SPECS,
        max_wire_length_mm=HEEWING_WIRE_SPECS["max_wire_length"],
    )
    assert y_out == pytest.approx(y_near)


def test_short_chord_root_exit_shifts_aft():
    """Verifies short-chord wings shift the root bus aft so ESC slots never bend forward."""
    spacing = 6.0
    lead_out = 6.0
    esc_inboard_x = 49.85

    # Default wide chord (root_exit_x = 83.6) stays unchanged
    assert WireChannelGenerator.resolve_root_exit_x(
        83.6, esc_inboard_x, channel_spacing=spacing, lead_out_y=lead_out
    ) == pytest.approx(83.6)

    # Short chord (nominal root_exit_x = 50.0) shifts aft so esc_power clears lead_out
    resolved_x = WireChannelGenerator.resolve_root_exit_x(
        50.0, esc_inboard_x, channel_spacing=spacing, lead_out_y=lead_out
    )
    assert resolved_x == pytest.approx(esc_inboard_x + 2.0 * lead_out + spacing)

    esc_pwr_start = (esc_inboard_x, 82.5)
    esc_dat_start = (esc_inboard_x, 92.5)
    servo_start = (48.25, 146.3)

    pwr_wp = WireChannelGenerator._plan_pcb_waypoints_xy(
        esc_pwr_start, resolved_x - spacing, lead_out_y=lead_out, lead_direction="+x"
    )
    dat_wp = WireChannelGenerator._plan_pcb_waypoints_xy(
        esc_dat_start, resolved_x, lead_out_y=lead_out, lead_direction="+x"
    )
    srv_wp = WireChannelGenerator._plan_pcb_waypoints_xy(
        servo_start, resolved_x + spacing, lead_out_y=lead_out, lead_direction="-y"
    )

    # Both ESC paths must be monotonically non-decreasing in X (never bend forward)
    for wp in (pwr_wp, dat_wp):
        samples = WireChannelGenerator._sample_filleted_path(wp, fillet_radius=8.0)
        xs = [s[0] for s in samples]
        ys = [s[1] for s in samples]
        assert all(xs[i + 1] >= xs[i] - 1e-9 for i in range(len(xs) - 1))
        assert all(ys[i] >= ys[i + 1] - 1e-9 for i in range(len(ys) - 1))

    # Non-crossing fore-to-aft root exit order preserved: esc_power < esc_data < servo
    assert pwr_wp[-1][0] < dat_wp[-1][0] < srv_wp[-1][0]
    assert dat_wp[-1][0] - pwr_wp[-1][0] == pytest.approx(spacing)
    assert srv_wp[-1][0] - dat_wp[-1][0] == pytest.approx(spacing)


def _segments_intersect(a0, a1, b0, b1):
    """Returns True if 2D closed segments (a0, a1) and (b0, b1) intersect."""
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def on_seg(p, q, r):
        return (
            min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9
            and min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9
        )

    o1 = orient(a0, a1, b0)
    o2 = orient(a0, a1, b1)
    o3 = orient(b0, b1, a0)
    o4 = orient(b0, b1, a1)
    if (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0):
        return True
    return (
        (abs(o1) < 1e-9 and on_seg(a0, b0, a1))
        or (abs(o2) < 1e-9 and on_seg(a0, b1, a1))
        or (abs(o3) < 1e-9 and on_seg(b0, a0, b1))
        or (abs(o4) < 1e-9 and on_seg(b0, a1, b1))
    )


def _polylines_intersect(wp_a, wp_b):
    """Returns True if any segment of polyline wp_a intersects any segment of wp_b."""
    for i in range(len(wp_a) - 1):
        for j in range(len(wp_b) - 1):
            if _segments_intersect(wp_a[i], wp_a[i + 1], wp_b[j], wp_b[j + 1]):
                return True
    return False


def test_non_crossing_route_planner_inboard_and_outboard_servo():
    """Verifies zero channel crossings for side-entry ESC routes with inboard and outboard servos."""
    # Case 1: Compact swept wing with servo feed hole inboard of motor mount and ahead of ESC.
    plan_inboard = WireChannelGenerator.plan_all_channel_routes(
        servo_feed_xy=(22.0, 32.55),
        esc_inboard_xy=(28.0, 73.0),
        root_exit_x=65.0,
    )
    assert plan_inboard["exit_order"] == ("servo", "esc_power", "esc_data")
    assert not _polylines_intersect(
        plan_inboard["servo_waypoints"], plan_inboard["esc_pwr_waypoints"]
    )
    assert not _polylines_intersect(
        plan_inboard["servo_waypoints"], plan_inboard["esc_dat_waypoints"]
    )
    assert not _polylines_intersect(
        plan_inboard["esc_pwr_waypoints"], plan_inboard["esc_dat_waypoints"]
    )
    for key in ("esc_pwr_waypoints", "esc_dat_waypoints"):
        samples = WireChannelGenerator._sample_filleted_path(plan_inboard[key])
        ys = [s[1] for s in samples]
        assert all(ys[i] >= ys[i + 1] - 1e-9 for i in range(len(ys) - 1))

    # Case 2: Outboard servo close to motor mount with feed hole forward of ESC diagonal.
    plan_outboard = WireChannelGenerator.plan_all_channel_routes(
        servo_feed_xy=(48.25, 101.3),
        esc_inboard_xy=(24.8, 73.0),
        root_exit_x=68.5,
        root_x_min=51.4,
        root_x_max=85.6,
    )
    assert plan_outboard["exit_order"] == ("esc_power", "esc_data", "servo")
    assert not _polylines_intersect(
        plan_outboard["servo_waypoints"], plan_outboard["esc_pwr_waypoints"]
    )
    assert not _polylines_intersect(
        plan_outboard["servo_waypoints"], plan_outboard["esc_dat_waypoints"]
    )
    assert not _polylines_intersect(
        plan_outboard["esc_pwr_waypoints"], plan_outboard["esc_dat_waypoints"]
    )
    for key in ("esc_pwr_waypoints", "esc_dat_waypoints"):
        wp = plan_outboard[key]
        samples = WireChannelGenerator._sample_filleted_path(wp)
        ys = [s[1] for s in samples]
        assert all(ys[i] >= ys[i + 1] - 1e-9 for i in range(len(ys) - 1))
        straight_end_y = WireChannelGenerator._first_straight_end_y(wp, fillet_radius=8.0)
        y_saddle_in = wp[0][1] + 0.5
        assert straight_end_y < y_saddle_in - 3.5


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_heewing_electronics_cad_generation(tmp_path):
    """Verifies motor nacelle, ESC bay, side servo pocket, and wire channels."""
    out_dir = str(tmp_path / "heewing_wing")
    res = run_headless_cad(
        params={},
        output_dir=out_dir,
        export_step=True,
        export_stl=True,
        mock=False,
    )

    assert res["status"] == "success"
    assert res["half_volume_mm3"] > 0

    elec = res["electronics"]
    assert 85.0 <= elec["motor"]["y_center_mm"] <= 90.0
    assert elec["motor"]["esc_cavity_depth_mm"] >= 42.0
    assert elec["motor"]["peg_x_mm"] > elec["motor"]["x_face_mm"]
    assert elec["wire_channels_mm"]["servo_channel_mm"] + 20.0 <= 200.0
    assert elec["wire_channels_mm"]["esc_power_channel_mm"] < 150.0
    assert elec["wire_channels_mm"]["esc_data_channel_mm"] < 150.0
    assert elec["control_horn"]["hole_count"] == 4
    assert elec["control_horn"]["hole_dia_mm"] == pytest.approx(2.0)
    assert elec["control_horn"]["blade_height_mm"] == pytest.approx(15.0)
    assert elec["control_horn"]["blade_thickness_mm"] == pytest.approx(2.0)

    root_mount = res["root_mount"]
    mouth = root_mount["cavity_mouth_wing"]
    assert mouth["xmin"] <= elec["root_wire_exit_x_mm"] <= mouth["xmax"]
    assert root_mount["spar_diameter_mm"] == pytest.approx(4.4, abs=0.05)
    assert root_mount["insert_od_mm"] == pytest.approx(3.1, abs=0.05)
    assert root_mount["spar_insertion_depth_mm"] == pytest.approx(150.0, abs=0.05)
    assert len(root_mount["insert_centers_wing_xz_mm"]) == 2
    assert root_mount["cavity_depth_mm"] == pytest.approx(10.0, abs=0.05)
    assert root_mount["cavity_top_skin_mm"] == pytest.approx(2.5, abs=0.05)
    assert root_mount["cavity_z_ceiling_mm"] > root_mount["cavity_z_floor_mm"]

    assert os.path.isfile(os.path.join(out_dir, "wing_assembly.step"))
    assert os.path.getsize(os.path.join(out_dir, "wing_assembly.step")) > 0
    stl_names = (
        "wing_main.stl",
        "wing_aileron.stl",
        "aileron_horn.stl",
        "motor_mount_top.stl",
        "motor_mount_bottom.stl",
        "wing_assembly.stl",
    )
    for side in ("right", "left"):
        for fname in stl_names:
            fpath = os.path.join(out_dir, side, fname)
            assert os.path.isfile(fpath)
            assert os.path.getsize(fpath) > 0


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_wire_slots_cleanly_cut_from_wing():
    """Verifies all three wire slots are 100% cut out of the wing solid with zero residual."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = (
        "import sys; sys.path.insert(0, 'cad'); "
        "from components.airfoil import load_airfoil_points; "
        "from components.wing_body import WingGeometry; "
        "from components.aileron import AileronGenerator; "
        "from components.servo_pocket import ServoPocket; "
        "from components.motor_mount import MotorMount; "
        "from components.wire_channels import WireChannelGenerator; "
        "raw = load_airfoil_points('cad/airfoils/NACA_2412.dat'); "
        "wg = WingGeometry(1400.0, 212.0, 138.0, 3.5, 2.0, raw); "
        "raw_wing = wg.build_solid(2); "
        "wing, _ = AileronGenerator(wg, 0.20, 0.70, 0.25, 0.6, 35.0, 1.6, 3).build_aileron_and_cutters(raw_wing); "
        "mm = MotorMount(87.5, 12.0); "
        "wing = wing.cut(mm.build_wing_saddle_cutter(wg)); "
        "_, _, esc_xy, motor_info = mm.build_clamshell_brackets(wg, raw_wing, wing); "
        "sc, tabs, sxy, _ = ServoPocket('HeeWing_FX5G').create_geometry(107.3, 157.5, wg); "
        "wing = wing.cut(sc); "
        "wing = wing.fuse(tabs) if tabs is not None else wing; "
        "root_exit_x = wg.get_max_thickness_x(0.0) + 20.0; "
        "wc, _ = WireChannelGenerator().create_all_channels("
        "wg, sxy, esc_xy, root_exit_x, "
        "esc_taper_start_y=motor_info['esc_taper_start_y_mm'], "
        "esc_saddle_inboard_y=motor_info['esc_saddle_inboard_y_mm'], "
        "esc_recess_depth=mm.recess_depth, "
        "esc_z_c=motor_info['z_center_mm']"
        "); "
        "wf = wing.cut(wc); "
        "assert wf.isValid(); "
        "assert len(wc.Solids) == 3; "
        "assert all(wf.common(s).Volume < 1e-3 for s in wc.Solids); "
        "print('SLOTS_CLEAN_OK')"
    )
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "SLOTS_CLEAN_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_esc_side_entry_clears_fixed_spar_and_peg():
    """Verifies side-entry ESC routing clears the fixed carbon spar and keeps peg tongue solid."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = """
import sys
sys.path.insert(0, 'cad')
import FreeCAD as App, MeshPart, Part
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.motor_mount import MotorMount, clamp_sweep_for_spar
from components.root_interface import RootInterface
from components.root_mount import RootMount
from components.wire_channels import WireChannelGenerator

pts = load_airfoil_points('cad/airfoils/NACA_2412.dat')
iface = RootInterface()
sx, _ = iface.seat_origin_wing_xz()
mm = MotorMount(87.5, 12.0)
eff_sw, _, _ = clamp_sweep_for_spar(
    3.5, seat_x=sx, spar_diameter=iface.spar_diameter,
    motor_span_y=mm.span_y, saddle_length=mm.saddle_length,
)
wg = WingGeometry(800.0, 193.9, 126.1, eff_sw, 2.0, pts)
raw_wing = wg.build_solid(2)
wing = raw_wing.cut(mm.build_wing_saddle_cutter(wg))
top, bot, esc_xy, motor_info = mm.build_clamshell_brackets(wg, raw_wing, wing)

assert motor_info['esc_entry_side'] == '-y'
cavity_mouth = iface.cavity_mouth_wing_rect()
wire_targets = iface.wire_exit_targets_wing()
wgen = WireChannelGenerator()
wc, _ = wgen.create_all_channels(
    wg,
    servo_feed_xy=(95.0, 140.0),
    esc_inboard_xy=esc_xy,
    root_exit_x=float(wire_targets['root_exit_x']),
    esc_taper_start_y=motor_info['esc_taper_start_y_mm'],
    esc_saddle_inboard_y=motor_info['esc_saddle_inboard_y_mm'],
    esc_recess_depth=mm.recess_depth,
    esc_z_c=motor_info['z_center_mm'],
    y_root_out=float(wire_targets['y_root_out']),
    root_x_min=cavity_mouth['xmin'],
    root_x_max=cavity_mouth['xmax'],
)
wing_w = wing.cut(wc)
rm = RootMount(interface=iface)
spar = rm.build_spar_cutter()
wing_final, _ = rm.apply(wing_w, wg)

assert top.isValid() and len(top.Solids) == 1
assert bot.isValid() and len(bot.Solids) == 1
assert wing_final.isValid() and len(wing_final.Solids) == 1
assert bot.common(wing_final).Volume < 1e-3
from export_printables import STL_MESH_KWARGS
assert MeshPart.meshFromShape(Shape=bot, **STL_MESH_KWARGS).isSolid()
assert len(wc.Solids) == 3

# Zero overlap between all three wire channels and the fixed carbon spar bore.
for s in wc.Solids:
    assert s.common(spar).Volume < 1e-3
dists = sorted(round(s.distToShape(spar)[0], 2) for s in wc.Solids)
assert dists[0] >= 0.70, f'Expected esc_power clearance >= 0.70 mm, got {dists}'
assert dists[1] >= 1.80, f'Expected esc_data clearance >= 1.80 mm, got {dists}'

# No thin vertical bay-wall post remains behind the side wire cutout.
xf, y_c, z_c, _ = mm.get_mount_frame(wg)
x_esc_end = mm._esc_end_x(xf)
y_bay_in = y_c - mm._bay_half_width()
y_esc_in = y_c - mm.esc_cavity_width / 2.0
zb_aft, _ = wg.get_surface_z(x_esc_end - 0.5, y_bay_in)
aft_post_probe = Part.makeBox(
    1.3,
    (y_esc_in - 0.1) - (y_bay_in + 0.1),
    (z_c - 0.2) - (zb_aft + mm.recess_depth + 0.5),
    App.Vector(x_esc_end - 1.4, y_bay_in + 0.1, zb_aft + mm.recess_depth + 0.5),
)
assert bot.common(aft_post_probe).Volume < 1e-3

# Wing tongue on both sides of the rear clamping peg stays solid (no aft wire slots).
x_peg = motor_info['peg_x_mm']
zb_p, _ = wg.get_surface_z(x_peg, y_c)
z_probe = zb_p + mm.recess_depth + 0.5
for sy in (-5.0, 5.0):
    wall = Part.makeBox(2.0, 1.5, 1.0, App.Vector(x_peg - 1.0, y_c + sy - 0.75, z_probe))
    assert wing_final.common(wall).Volume > 2.5

print('ESC_SIDE_ENTRY_OK')
"""
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "ESC_SIDE_ENTRY_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_short_chord_wire_slots_cleanly_cut_from_wing():
    """Verifies short-chord wing shifts root exits aft and cuts 3 non-crossing slots cleanly."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = (
        "import sys; sys.path.insert(0, 'cad'); "
        "from components.airfoil import load_airfoil_points; "
        "from components.wing_body import WingGeometry; "
        "from components.aileron import AileronGenerator; "
        "from components.servo_pocket import ServoPocket; "
        "from components.motor_mount import MotorMount; "
        "from components.wire_channels import WireChannelGenerator; "
        "raw = load_airfoil_points('cad/airfoils/NACA_2412.dat'); "
        "wg = WingGeometry(1100.0, 105.0, 75.0, 3.5, 2.0, raw); "
        "raw_wing = wg.build_solid(2); "
        "wing, _ = AileronGenerator(wg, 0.20, 0.70, 0.25, 0.6, 35.0, 1.6, 3).build_aileron_and_cutters(raw_wing); "
        "mm = MotorMount(87.5, 12.0); "
        "wing = wing.cut(mm.build_wing_saddle_cutter(wg)); "
        "_, _, esc_xy, motor_info = mm.build_clamshell_brackets(wg, raw_wing, wing); "
        "y_s = 0.225 * wg.half_span; "
        "x_s = wg.get_le_position(y_s).x + 0.50 * wg.get_chord_at(y_s); "
        "sc, tabs, sxy, _ = ServoPocket('HeeWing_FX5G').create_geometry(x_s, y_s, wg); "
        "wing = wing.cut(sc); "
        "wing = wing.fuse(tabs) if tabs is not None else wing; "
        "nominal_root_x = wg.get_max_thickness_x(0.0) + 20.0; "
        "resolved_root_x = WireChannelGenerator.resolve_root_exit_x(nominal_root_x, esc_xy[0]); "
        "assert resolved_root_x >= nominal_root_x; "
        "wc, _ = WireChannelGenerator().create_all_channels("
        "wg, sxy, esc_xy, nominal_root_x, "
        "esc_taper_start_y=motor_info['esc_taper_start_y_mm'], "
        "esc_saddle_inboard_y=motor_info['esc_saddle_inboard_y_mm'], "
        "esc_recess_depth=mm.recess_depth, "
        "esc_z_c=motor_info['z_center_mm']"
        "); "
        "wf = wing.cut(wc); "
        "assert wf.isValid(); "
        "assert len(wc.Solids) == 3; "
        "assert all(wf.common(s).Volume < 1e-3 for s in wc.Solids); "
        "print('SHORT_CHORD_SLOTS_OK')"
    )
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "SHORT_CHORD_SLOTS_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_inboard_servo_wire_slots_non_crossing():
    """Verifies compact swept wing with inboard servo cuts 3 separate non-crossing slots."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = (
        "import sys; sys.path.insert(0, 'cad'); "
        "from components.airfoil import load_airfoil_points; "
        "from components.wing_body import WingGeometry; "
        "from components.aileron import AileronGenerator; "
        "from components.servo_pocket import ServoPocket; "
        "from components.motor_mount import MotorMount; "
        "from components.wire_channels import WireChannelGenerator; "
        "raw = load_airfoil_points('cad/airfoils/NACA_2412.dat'); "
        "wg = WingGeometry(500.0, 150.0, 90.0, 12.0, 1.0, raw); "
        "raw_wing = wg.build_solid(2); "
        "wing, _ = AileronGenerator(wg, 0.10, 0.40, 0.20, 0.6, 35.0, 1.6, 3).build_aileron_and_cutters(raw_wing); "
        "mm = MotorMount(87.5, 12.0); "
        "wing = wing.cut(mm.build_wing_saddle_cutter(wg)); "
        "_, _, esc_xy, motor_info = mm.build_clamshell_brackets(wg, raw_wing, wing); "
        "y_s = (0.10 + 0.25 * (0.40 - 0.10)) * wg.half_span; "
        "x_s = wg.get_le_position(y_s).x + 0.50 * wg.get_chord_at(y_s); "
        "sc, tabs, sxy, _ = ServoPocket('HeeWing_FX5G').create_geometry(x_s, y_s, wg); "
        "wing = wing.cut(sc); "
        "wing = wing.fuse(tabs) if tabs is not None else wing; "
        "nominal_root_x = wg.get_max_thickness_x(0.0) + 20.0; "
        "wc, _ = WireChannelGenerator().create_all_channels("
        "wg, sxy, esc_xy, nominal_root_x, "
        "esc_taper_start_y=motor_info['esc_taper_start_y_mm'], "
        "esc_saddle_inboard_y=motor_info['esc_saddle_inboard_y_mm'], "
        "esc_recess_depth=mm.recess_depth, "
        "esc_z_c=motor_info['z_center_mm']"
        "); "
        "wf = wing.cut(wc); "
        "assert wf.isValid(); "
        "assert len(wc.Solids) == 3; "
        "assert all(wf.common(s).Volume < 1e-3 for s in wc.Solids); "
        "print('INBOARD_SERVO_SLOTS_OK')"
    )
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "INBOARD_SERVO_SLOTS_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_servo_model_and_press_fit_cutout():
    """Verifies clean servo model validity and zero-undercut press-in wing cutout."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = (
        "import sys; sys.path.insert(0, 'cad'); "
        "import FreeCAD as App, Part; "
        "from components.airfoil import load_airfoil_points; "
        "from components.wing_body import WingGeometry; "
        "from components.servo_model import ServoModel; "
        "from components.servo_pocket import ServoPocket; "
        "from components.fit_test import PlateHost; "
        "raw = load_airfoil_points('cad/airfoils/NACA_2412.dat'); "
        "wg = WingGeometry(1400.0, 212.0, 138.0, 3.5, 2.0, raw); "
        "wing = wg.build_solid(2); "
        "sp = ServoPocket('HeeWing_FX5G', tolerance=0.12); "
        "sc, tabs, _, info = sp.create_geometry(107.3, 157.5, wg); "
        "assert tabs is None; "
        "assert info['tolerance_mm'] == 0.12; "
        "assert info['ear_bottom_clearance_mm'] == 1.0; "
        "assert info['skin_pitch_deg'] < -2.0; "
        "nominal = sp.build_nominal_servo(107.3, 157.5, wg); "
        "assert nominal.isValid() and nominal.Volume > 3000.0; "
        "wing_cut = wing.cut(sc); "
        "assert wing_cut.isValid(); "
        "assert wing_cut.common(nominal).Volume < 1e-3; "
        "sweep_0 = sp.build_zero_tol_press_sweep(107.3, 157.5, wg, extra_top_mm=20.0); "
        "assert wing_cut.common(sweep_0).Volume < 1e-3; "
        "flat_sc, _, _, flat_info = sp.create_geometry(0.0, 0.0, PlateHost(10.4)); "
        "assert flat_info['ear_bottom_clearance_mm'] == 1.0; "
        "flat_plate = Part.makeBox(40.0, 40.0, 10.4, App.Vector(-20.0, -20.0, 0.0)).cut(flat_sc); "
        "assert flat_plate.isValid(); "
        "assert all(flat_plate.common(Part.makeBox(1.0, 0.1, 3.0, App.Vector(ex - 0.5, 5.70, 5.0))).Volume < 1e-3 for ex in (-12.0, 12.0)); "
        "assert all(flat_plate.common(Part.makeBox(1.0, 0.1, 3.0, App.Vector(ex - 0.5, 5.90, 5.0))).Volume > 0.2 for ex in (-12.0, 12.0)); "
        "assert all(flat_plate.common(Part.makeBox(1.0, 0.8, 3.0, App.Vector(ex - 0.5, 3.10, 5.0))).Volume < 1e-3 for ex in (-12.0, 12.0)); "
        "assert all(flat_plate.common(Part.makeBox(1.0, 0.1, 3.0, App.Vector(ex - 0.5, 2.80, 5.0))).Volume > 0.2 for ex in (-12.0, 12.0)); "
        "frame = sp._compute_skin_frame(107.3, 157.5, wg); "
        "cz_ear = frame['local_floor_z'] + 0.5 * sp.specs['body_thickness_z']; "
        "w_probes = [(Part.makeBox(1.0, 0.8, 3.0, App.Vector(ex - 0.5, 3.10, cz_ear - 1.5)), Part.makeBox(1.0, 0.1, 3.0, App.Vector(ex - 0.5, 2.80, cz_ear - 1.5))) for ex in (-12.0, 12.0)]; "
        "[p.transformShape(frame['matrix']) for pair in w_probes for p in pair]; "
        "assert all(wing_cut.common(p_open).Volume < 1e-3 and wing_cut.common(p_wall).Volume > 0.2 for p_open, p_wall in w_probes); "
        "assert info['feed_width_mm'] == 6.4; "
        "assert info['feed_height_mm'] == 4.4; "
        "assert abs(info['feed_x_mm'] - (107.3 + 11.1)) < 0.5; "
        "assert abs(info['feed_y_mm'] - (157.5 - 10.1 + 7.0)) < 0.5; "
        "sx, sy = sp.model.get_spline_center_xy(107.3, 157.5); "
        "assert abs(sy - (157.5 + 10.1 + 3.6 + 3.7)) < 1e-6; "
        "zb, zt = wg.get_surface_z(info['feed_x_mm'], info['feed_y_mm']); "
        "mid = App.Vector(info['feed_x_mm'], info['feed_y_mm'], 0.5 * (zb + zt)); "
        "top = App.Vector(info['feed_x_mm'] + 2.2, info['feed_y_mm'], zt - 0.4); "
        "assert not wing_cut.isInside(mid, 1e-6, True); "
        "assert not wing_cut.isInside(top, 1e-6, True); "
        "print('SERVO_PRESS_FIT_OK')"
    )
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "SERVO_PRESS_FIT_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_sweep_clamped_for_150mm_spar(tmp_path):
    """Verifies aggressive sweep is clamped so motor saddle + peg stay ahead of 150 mm spar."""
    res = run_headless_cad(
        params={
            "span": 800.0,
            "root_chord": 150.0,
            "tip_chord": 90.0,
            "sweep_deg": 12.0,
            "dihedral_deg": 1.0,
            "spar_x_from_le": 45.0,
            "wing_root_forward_mm": 4.0,
            "wing_root_down_mm": 3.0,
            "spar_insertion_depth": 150.0,
        },
        output_dir=str(tmp_path / "clamped_sweep"),
        export_step=False,
        export_stl=False,
        mock=False,
    )
    assert res["status"] == "success"
    assert res["sweep_clamped"] is True
    assert res["sweep_deg"] <= res["max_sweep_deg"] + 1e-4
    assert res["electronics"]["motor"]["esc_saddle_end_x_mm"] + 2.0 <= 49.0 - 2.2 + 0.05


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_servo_angled_arm_cutout_swing_limits():
    """Verifies the 6 mm servo arm swings +-60 deg from vertical and stops before +-80 deg."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = """
import sys
sys.path.insert(0, 'cad')
import FreeCAD as App, Part
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.servo_pocket import ServoPocket
from components.fit_test import PlateHost
raw = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(800.0, 150.0, 90.0, 1.8, 1.0, raw)
wing = wg.build_solid(2)
sp = ServoPocket('HeeWing_FX5G', tolerance=0.12)
sc, _, _, info = sp.create_geometry(71.08, 90.0, wg)
assert info['arm_width_mm'] == 6.0
assert info['arm_sweep_angle_deg'] == 60.0
assert sc.isValid() and len(sc.Solids) == 1
flat_cutter, _, _, _ = sp.create_geometry(0.0, 0.0, PlateHost(10.4))
assert len(flat_cutter.Faces) < 35, f'Expected simplified topology, got {len(flat_cutter.Faces)} faces'
for f in flat_cutter.Faces:
    bb = f.BoundBox
    if bb.YMax > 9.5:
        assert f.Area >= 1.0, f'Sliver face area={f.Area}'
        assert not (0.001 < bb.YLength < 0.5), f'Thin Y sliver dY={bb.YLength}'
wing_cut = wing.cut(sc)
assert wing_cut.isValid()
nominal = sp.build_nominal_servo(71.08, 90.0, wg)
sweep_0 = sp.build_zero_tol_press_sweep(71.08, 90.0, wg, extra_top_mm=20.0)
assert wing_cut.common(nominal).Volume < 1e-3
assert wing_cut.common(sweep_0).Volume < 1e-3
frame = sp._compute_skin_frame(71.08, 90.0, wg)
sx, sy = sp.model.get_spline_center_xy(0.0, 0.0)
cz = frame['local_floor_z'] + 0.5 * sp.specs['body_thickness_z']
def make_arm(deg):
    arm = Part.makeBox(6.0, 2.0, 16.0, App.Vector(-3.0, -1.0, 0.0))
    arm.rotate(App.Vector(0, 0, 0), App.Vector(0, 1, 0), deg)
    arm.translate(App.Vector(sx, sy, cz))
    arm.transformShape(frame['matrix'])
    return arm
for deg in (-60.0, -30.0, 0.0, 30.0, 60.0):
    assert wing_cut.common(make_arm(deg)).Volume < 1e-3, f'Blocked at {deg}'
for deg in (-80.0, 80.0):
    assert wing_cut.common(make_arm(deg)).Volume > 1.0, f'Not blocked at {deg}'
r = 0.5 * 6.0 + sp.tolerance
under_probe = Part.makeBox(4.0, 2.0, 2.0, App.Vector(sx - 2.0, sy - 1.0, cz - r - 2.5))
under_probe.transformShape(frame['matrix'])
assert wing_cut.common(under_probe).Volume > 10.0
print('SERVO_ANGLED_ARM_OK')
"""
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "SERVO_ANGLED_ARM_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_aileron_control_horn_geometry_and_pocket():
    """Verifies standalone glue-in aileron horn, 4x2mm holes, 3mm offset, and flush pocket."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = """
import sys
sys.path.insert(0, 'cad')
import FreeCAD as App, Part
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.aileron import AileronGenerator, resolve_aileron_span
from components.servo_pocket import ServoPocket
from components.control_horn import AileronControlHorn

raw = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(800.0, 150.0, 90.0, 1.8, 1.0, raw)
raw_wing = wg.build_solid(2)
aspan = resolve_aileron_span(0.25, 180.0, wg.half_span)
_, aileron = AileronGenerator(
    wg, aspan['start_ratio'], aspan['end_ratio'], 0.20, 0.6, 35.0, 2.2, 3
).build_aileron_and_cutters(raw_wing)

y_servo = (aspan['start_ratio'] + 0.25 * (aspan['end_ratio'] - aspan['start_ratio'])) * wg.half_span
x_servo = wg.get_le_position(y_servo).x + 0.50 * wg.get_chord_at(y_servo)
sp = ServoPocket('HeeWing_FX5G', tolerance=0.12)
_, _, _, sinfo = sp.create_geometry(x_servo, y_servo, wg)

horn_gen = AileronControlHorn()
horn, pocket_cutter, hinfo = horn_gen.build(
    wing_geom=wg,
    y_arm_outer=sinfo['arm_outer_y_mm'],
    aileron_y_start=aspan['y_start'],
    aileron_y_end=aspan['y_end'],
    aileron_chord_ratio=0.20,
    hinge_clearance_mm=3.1,
)
aileron_cut = aileron.cut(pocket_cutter)
assert horn.isValid() and len(horn.Solids) == 1
assert aileron_cut.isValid() and len(aileron_cut.Solids) == 1
assert aileron_cut.common(horn).Volume < 1e-3

assert hinfo['blade_height_mm'] == 15.0
assert hinfo['blade_thickness_mm'] == 2.0
assert hinfo['base_length_mm'] == 12.0
assert hinfo['base_width_mm'] == 8.0
assert hinfo['hole_dia_mm'] == 2.0
assert hinfo['hole_count'] == 4
assert hinfo['hole_from_front_mm'] == 3.0
assert hinfo['face_to_face_gap_mm'] == 3.0
assert abs(((hinfo['y_center_mm'] - 1.0) - sinfo['arm_outer_y_mm']) - 3.0) < 0.05

hole_faces = [
    f for f in horn.Faces
    if hasattr(f.Surface, 'Radius') and abs(f.Surface.Radius - 1.0) < 0.05
]
assert len(hole_faces) == 4, f'Expected 4x2mm holes, got {len(hole_faces)}'

# Verify blade protrudes ~15mm above the aileron surface and bottom skin stays intact
_, zt = wg.get_surface_z(hinfo['x_center_mm'], hinfo['y_center_mm'])
assert horn.BoundBox.ZMax - zt > 14.0
zb_c, _ = wg.get_surface_z(hinfo['x_center_mm'], hinfo['y_center_mm'])
bot_probe = Part.makeBox(8.0, 6.0, 0.3, App.Vector(hinfo['x_center_mm'] - 4.0, hinfo['y_center_mm'] - 3.0, zb_c + 0.1))
assert aileron_cut.common(bot_probe).Volume > 1.0
print('CONTROL_HORN_OK')
"""
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "CONTROL_HORN_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_motor_mount_teardrop_peg_geometry_and_clearance():
    """Verifies teardrop clamping peg profile, 45-deg bottom faces, and 0.2 mm clearance."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = """
import math
import sys
sys.path.insert(0, 'cad')
import FreeCAD as App, MeshPart, Part
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.motor_mount import MotorMount, make_teardrop_peg_prism

pts = load_airfoil_points('cad/airfoils/NACA_2412.dat')
configs = (
    (1400.0, 212.0, 138.0, 3.5, 2.0),
    (800.0, 150.0, 90.0, 1.8, 1.0),
)

for span, rc, tc, sw, dih in configs:
    wg = WingGeometry(span, rc, tc, sw, dih, pts)
    raw = wg.build_solid(2)
    mm = MotorMount()
    assert mm.peg_clearance == 0.2
    assert mm.peg_tip_radius == 0.5
    rec = raw.cut(mm.build_wing_saddle_cutter(wg))
    top, bot, _, info = mm.build_clamshell_brackets(wg, raw, rec)
    assert info['peg_clearance_mm'] == 0.2
    assert info['peg_tip_radius_mm'] == 0.5

    assert rec.isValid() and len(rec.Solids) == 1
    assert top.isValid() and len(top.Solids) == 1
    assert bot.isValid() and len(bot.Solids) == 1
    assert top.common(rec).Volume < 1e-3
    assert bot.common(rec).Volume < 1e-3
    assert top.common(bot).Volume < 1e-3

    xf, yc, zc, le = mm.get_mount_frame(wg)
    x_peg = le.x + mm.peg_offset_from_le
    peg_r = mm.peg_radius()
    bore_r = mm.peg_bore_radius()
    assert abs(bore_r - peg_r - 0.2) < 1e-9

    # Top peg must have exactly one outer cylindrical arc at peg_r and no leftover bore_r pillar.
    peg_arc_faces = [
        f for f in top.Faces
        if hasattr(f.Surface, 'Radius')
        and abs(f.Surface.Axis.z) > 0.9
        and abs(f.Surface.Center.x - x_peg) < 0.1
        and abs(f.Surface.Center.y - yc) < 0.1
        and abs(f.Surface.Radius - peg_r) < 1e-3
    ]
    assert len(peg_arc_faces) == 1, f'Expected 1 peg arc face, got {len(peg_arc_faces)}'
    leftover_pillar_faces = [
        f for f in top.Faces
        if hasattr(f.Surface, 'Radius')
        and abs(f.Surface.Axis.z) > 0.9
        and abs(f.Surface.Center.x - x_peg) < 0.1
        and abs(f.Surface.Center.y - yc) < 0.1
        and abs(f.Surface.Radius - bore_r) < 0.05
    ]
    assert len(leftover_pillar_faces) == 0

    # Two planar 45-deg faces on the print-bottom (-X) side meeting the tangent tip fillet.
    rt = mm.peg_tip_radius
    flat_45_faces = []
    s2 = math.sqrt(0.5)
    for f in top.Faces:
        if f.Surface.TypeId == 'Part::GeomPlane':
            n = f.normalAt(f.Surface.parameter(f.CenterOfMass)[0], f.Surface.parameter(f.CenterOfMass)[1])
            bb = f.BoundBox
            if (
                abs(n.z) < 1e-3
                and n.x < -0.5
                and abs(abs(n.x) - s2) < 1e-3
                and abs(abs(n.y) - s2) < 1e-3
                and abs(bb.Center.x - (x_peg - 1.06 * peg_r)) < 0.6
                and abs(bb.Center.y - yc) < peg_r
            ):
                flat_45_faces.append(f)
    assert len(flat_45_faces) == 2, f'Expected two 45-deg faces, got {len(flat_45_faces)}'
    expected_fillet_x = x_peg - (peg_r * math.sqrt(2.0) - rt * s2)
    assert abs(min(f.BoundBox.XMin for f in flat_45_faces) - expected_fillet_x) < 1e-3

    # Rounded tip face on top peg at R = rt (0.5 mm).
    tip_arc_faces = [
        f for f in top.Faces
        if hasattr(f.Surface, 'Radius')
        and abs(f.Surface.Axis.z) > 0.9
        and abs(f.Surface.Radius - rt) < 1e-3
        and abs(f.Surface.Center.x - (x_peg - (peg_r - rt) * math.sqrt(2.0))) < 1e-3
        and abs(f.Surface.Center.y - yc) < 1e-3
    ]
    assert len(tip_arc_faces) == 1, f'Expected 1 rounded tip face, got {len(tip_arc_faces)}'
    expected_tip_xmin = x_peg - (peg_r * math.sqrt(2.0) - rt * (math.sqrt(2.0) - 1.0))
    assert abs(tip_arc_faces[0].BoundBox.XMin - expected_tip_xmin) < 1e-3

    # Wing bore has -X teardrop faces, +Y 45-deg roof apex, and 180-deg +X/-Y arc.
    bore_tip_arcs = [
        f for f in rec.Faces
        if hasattr(f.Surface, 'Radius')
        and abs(f.Surface.Axis.z) > 0.9
        and abs(f.Surface.Radius - rt) < 0.1
        and abs(f.Surface.Center.y - yc) < 1.0
    ]
    assert len(bore_tip_arcs) == 0
    bore_45_faces = []
    for f in rec.Faces:
        if f.Surface.TypeId == 'Part::GeomPlane':
            n = f.normalAt(f.Surface.parameter(f.CenterOfMass)[0], f.Surface.parameter(f.CenterOfMass)[1])
            bb = f.BoundBox
            if (
                abs(n.z) < 1e-3
                and n.x > 0.5
                and abs(abs(n.x) - s2) < 1e-3
                and abs(abs(n.y) - s2) < 1e-3
                and abs(bb.Center.x - x_peg) < 1.5 * bore_r
                and abs(bb.Center.y - yc) < 1.5 * bore_r
            ):
                bore_45_faces.append(f)
    assert len(bore_45_faces) == 2
    assert abs(min(f.BoundBox.XMin for f in bore_45_faces) - (x_peg - bore_r * math.sqrt(2.0))) < 1e-3
    assert abs(max(f.BoundBox.YMax for f in bore_45_faces) - (yc + bore_r * math.sqrt(2.0))) < 1e-3

    # Verify uniform 0.2 mm radial/normal clearance between peg and wing bore.
    probe_in = make_teardrop_peg_prism(x_peg, yc, zc - 1.0, 2.0, peg_r + 0.19)
    probe_out = make_teardrop_peg_prism(x_peg, yc, zc - 1.0, 2.0, peg_r + 0.21)
    assert rec.common(probe_in).Volume < 1e-3
    assert rec.common(probe_out).Volume > 0.1

    # Directional probes: +X circle top, -Y circle side, +Y 45-deg roof apex, and -X diagonals.
    top_in = Part.makeBox(0.1, 0.4, 2.0, App.Vector(x_peg + peg_r + 0.09, yc - 0.2, zc - 1.0))
    top_out = Part.makeBox(0.1, 0.4, 2.0, App.Vector(x_peg + peg_r + 0.21, yc - 0.2, zc - 1.0))
    assert rec.common(top_in).Volume < 1e-3
    assert rec.common(top_out).Volume > 1e-3

    # -Y circular arc clearance
    y_in = yc - (peg_r + 0.09) - 0.05
    y_out = yc - (peg_r + 0.21) - 0.05
    side_in = Part.makeBox(0.4, 0.1, 2.0, App.Vector(x_peg - 0.2, y_in, zc - 1.0))
    side_out = Part.makeBox(0.4, 0.1, 2.0, App.Vector(x_peg - 0.2, y_out, zc - 1.0))
    assert rec.common(side_in).Volume < 1e-3
    assert rec.common(side_out).Volume > 1e-3

    # +Y 45-deg roof apex at yc + bore_r * sqrt(2)
    apex_y = yc + bore_r * math.sqrt(2.0)
    roof_in = Part.makeBox(0.2, 0.1, 2.0, App.Vector(x_peg - 0.1, apex_y - 0.2, zc - 1.0))
    roof_out = Part.makeBox(0.2, 0.1, 2.0, App.Vector(x_peg - 0.1, apex_y + 0.1, zc - 1.0))
    assert rec.common(roof_in).Volume < 1e-3
    assert rec.common(roof_out).Volume > 1e-3

    for sy in (-1.0, 1.0):
        # Midpoint of 45-deg segment from (-r*sqrt(2), 0) to (-r*s2, sy*r*s2), shifted along outward normal (-s2, sy*s2).
        nx, ny = -s2, sy * s2
        mx = x_peg - 0.75 * math.sqrt(2.0) * peg_r
        my = yc + sy * 0.5 * s2 * peg_r
        diag_in = Part.makeBox(0.08, 0.08, 2.0, App.Vector(mx + 0.12 * nx - 0.04, my + 0.12 * ny - 0.04, zc - 1.0))
        diag_out = Part.makeBox(0.08, 0.08, 2.0, App.Vector(mx + 0.26 * nx - 0.04, my + 0.26 * ny - 0.04, zc - 1.0))
        assert rec.common(diag_in).Volume < 1e-3
        assert rec.common(diag_out).Volume > 1e-3

    aft = Part.makeBox(20.0, 40.0, 60.0, App.Vector(le.x + 36.0, yc - 20.0, zc - 30.0))
    assert top.common(aft).cut(raw).Volume < 1e-2

    from export_printables import STL_MESH_KWARGS
    m_top = MeshPart.meshFromShape(Shape=top, **STL_MESH_KWARGS)
    m_bot = MeshPart.meshFromShape(Shape=bot, **STL_MESH_KWARGS)
    assert m_top.isSolid() and m_bot.isSolid()

print('TEARDROP_PEG_OK')
"""
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "TEARDROP_PEG_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_spar_bore_has_45deg_chamfered_end():
    """Verifies the carbon spar bore ends in a 45-deg conical taper for support-free printing."""
    import subprocess

    freecad_cmd = find_freecad_cmd()
    check_script = """
import math
import sys
sys.path.insert(0, 'cad')
import FreeCAD as App, Part
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.root_interface import RootInterface
from components.root_mount import RootMount

pts = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(800.0, 193.9, 126.1, 2.5, 2.0, pts)
wing = wg.build_solid(2)
iface = RootInterface()
rm = RootMount(interface=iface)
wing_cut, info = rm.apply(wing, wg)

assert wing_cut.isValid() and len(wing_cut.Solids) == 1
assert info['spar_end_chamfer_angle_deg'] == 45.0

sx, sz = iface.seat_origin_wing_xz()
conical_faces = [
    f for f in wing_cut.Faces
    if f.Surface.TypeId == 'Part::GeomCone'
    and abs(f.Surface.Apex.x - sx) < 0.1
    and abs(f.Surface.Apex.z - sz) < 0.1
]
assert len(conical_faces) == 1, f'Expected 1 spar end cone face, got {len(conical_faces)}'
cone_face = conical_faces[0]
assert abs(abs(math.degrees(cone_face.Surface.SemiAngle)) - 45.0) < 1e-3
assert abs(cone_face.BoundBox.YMin - 150.0) < 1e-3
assert abs(cone_face.BoundBox.YMax - 152.2) < 1e-3

p_in = Part.makeCylinder(1.4, 0.2, App.Vector(sx, 150.5, sz), App.Vector(0, 1, 0))
p_out = Part.makeCylinder(1.85, 0.2, App.Vector(sx, 150.5, sz), App.Vector(0, 1, 0))
p_above = Part.makeCylinder(0.5, 0.5, App.Vector(sx, 152.5, sz), App.Vector(0, 1, 0))
assert wing_cut.common(p_in).Volume < 1e-3
assert wing_cut.common(p_out).Volume > 0.1
assert wing_cut.common(p_above).Volume > 0.3

print('SPAR_CHAMFER_OK')
"""
    proc = subprocess.run([freecad_cmd, "-c", check_script], capture_output=True, text=True, check=True)
    assert "SPAR_CHAMFER_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_root_cavity_and_section1_passthrough(tmp_path):
    """Verifies rectangular root cavity, internal servo passthrough, and Section-1-only slots."""
    out_dir = str(tmp_path / "power_pod_wing")
    res = run_headless_cad(
        params={
            "span": 800.0,
            "root_chord": 193.9,
            "tip_chord": 126.1,
            "sweep_deg": 3.5,
            "dihedral_deg": 2.0,
            "sweep_kink_y_mm": 115.0,
            "outboard_sweep_deg": 15.0,
        },
        output_dir=out_dir,
        export_stl=True,
        export_sections=True,
        mock=False,
    )
    assert res["status"] == "success"
    assert res["root_mount"]["cavity_depth_mm"] == pytest.approx(10.0)
    assert "cavity_roof_chamfer_angle_deg" not in res["root_mount"]
    assert res["root_mount"]["servo_passthrough_y_end_mm"] == pytest.approx(101.5)
    assert res["electronics"]["wire_channels_mm"]["servo_channel_mode"] == "internal"
    assert res["printable_sections"]["stations"] == pytest.approx([0.0, 101.5, 250.75, 400.0])
