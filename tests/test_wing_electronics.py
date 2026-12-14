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
    """Verifies zero channel crossings for both inboard-servo and tight outboard-servo wings."""
    # Case 1: Compact swept wing (MBSE_Params.FCStd: span=500, chord=150, sweep=12)
    # Servo feed hole is inboard of the motor mount and forward of the ESC descent.
    plan_inboard = WireChannelGenerator.plan_all_channel_routes(
        servo_feed_xy=(71.05, 32.55),
        esc_inboard_xy=(63.10, 87.5),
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
        xs = [s[0] for s in samples]
        assert all(xs[i + 1] >= xs[i] - 1e-9 for i in range(len(xs) - 1))

    # Case 2: Outboard servo close to motor mount with feed hole forward of ESC diagonal.
    plan_outboard = WireChannelGenerator.plan_all_channel_routes(
        servo_feed_xy=(48.25, 101.3),
        esc_inboard_xy=(49.85, 87.5),
        root_exit_x=50.0,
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
    # Servo jogs +X first while still outboard of ESC data
    assert plan_outboard["servo_waypoints"][1][1] == pytest.approx(101.3)
    assert plan_outboard["servo_waypoints"][1][0] > 48.25

    # Straight ESC lead-out extends past the tapered entry overlap before curving
    for plan in (plan_inboard, plan_outboard):
        for key in ("esc_pwr_waypoints", "esc_dat_waypoints"):
            wp = plan[key]
            straight_end_x = WireChannelGenerator._first_straight_end_x(wp, fillet_radius=8.0)
            x_saddle_end = wp[0][0] - 0.5
            assert straight_end_x > x_saddle_end + 3.5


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

    root_mount = res["root_mount"]
    mouth = root_mount["cavity_mouth_wing"]
    assert mouth["xmin"] <= elec["root_wire_exit_x_mm"] <= mouth["xmax"]
    assert root_mount["spar_diameter_mm"] == pytest.approx(4.2, abs=0.05)
    assert len(root_mount["insert_centers_wing_xz_mm"]) == 2
    assert root_mount["cavity_depth_mm"] == pytest.approx(10.0, abs=0.05)
    assert root_mount["cavity_top_skin_mm"] == pytest.approx(2.5, abs=0.05)
    assert root_mount["cavity_z_ceiling_mm"] > root_mount["cavity_z_floor_mm"]

    expected_files = (
        "wing_assembly.step",
        "wing_main.stl",
        "wing_aileron.stl",
        "motor_mount_top.stl",
        "motor_mount_bottom.stl",
        "wing_assembly.stl",
    )
    for fname in expected_files:
        fpath = os.path.join(out_dir, fname)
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
        "esc_taper_start_x=motor_info['esc_taper_start_x_mm'], "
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
        "assert resolved_root_x > nominal_root_x; "
        "wc, _ = WireChannelGenerator().create_all_channels("
        "wg, sxy, esc_xy, nominal_root_x, "
        "esc_taper_start_x=motor_info['esc_taper_start_x_mm'], "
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
        "esc_taper_start_x=motor_info['esc_taper_start_x_mm'], "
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
        "raw = load_airfoil_points('cad/airfoils/NACA_2412.dat'); "
        "wg = WingGeometry(1400.0, 212.0, 138.0, 3.5, 2.0, raw); "
        "wing = wg.build_solid(2); "
        "sp = ServoPocket('HeeWing_FX5G', tolerance=0.12); "
        "sc, tabs, _, info = sp.create_geometry(107.3, 157.5, wg); "
        "assert tabs is None; "
        "assert info['tolerance_mm'] == 0.12; "
        "nominal = sp.build_nominal_servo(107.3, 157.5, wg); "
        "assert nominal.isValid() and nominal.Volume > 3000.0; "
        "wing_cut = wing.cut(sc); "
        "assert wing_cut.isValid(); "
        "assert wing_cut.common(nominal).Volume < 1e-3; "
        "sweep_0 = ServoModel('HeeWing_FX5G').build_press_cutter_solid("
        "107.3, 157.5, info['floor_z_mm'], nominal.BoundBox.ZMax + 20.0, tolerance=0.0"
        "); "
        "assert wing_cut.common(sweep_0).Volume < 1e-3; "
        "assert info['feed_width_mm'] == 6.4; "
        "assert info['feed_height_mm'] == 4.4; "
        "assert abs(info['feed_x_mm'] - (107.3 + 11.1)) < 0.05; "
        "assert abs(info['feed_y_mm'] - (157.5 - 10.1 + 7.0)) < 0.05; "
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
