"""Tests for printable spanwise wing section planning and FreeCAD splits."""
import subprocess

import pytest

from cad.components.aileron import AILERON_MAX_LENGTH_MM, resolve_aileron_span
from cad.components.wing_sections import (
    GLUE_CLEARANCE_MM,
    SOCKET_DEPTH_MM,
    SERVO_ARM_SLOT_HALF_WIDTH_MM,
    SERVO_JOINER_GAP_MM,
    WingSectionPlanner,
    _socket_specs_at_cut,
    plan_aileron_stations,
    plan_cut_stations,
    plan_power_pod_stations,
    protected_outboard_y,
    servo_joiner_keep_y,
    servo_outboard_extent,
)
from middleware.bridge_cad import find_freecad_cmd


# Mirrors cad.components.servo_model.SERVO_SPECS["HeeWing_FX5G"] span envelope fields
# so planner tests run without importing FreeCAD-backed servo_model.
HEEWING_SPECS = {
    "body_height_y": 20.2,
    "boss_protrusion_y": 3.6,
    "spline_protrusion_y": 3.7,
}


def test_servo_outboard_extent_matches_pocket_envelope():
    """Servo outboard Y includes body half-height plus boss and spline."""
    y = 43.75
    expected = (
        y
        + 0.5 * HEEWING_SPECS["body_height_y"]
        + HEEWING_SPECS["boss_protrusion_y"]
        + HEEWING_SPECS["spline_protrusion_y"]
    )
    assert servo_outboard_extent(y, HEEWING_SPECS) == pytest.approx(expected)


def test_resolve_aileron_span_clamps_to_max_length():
    """Requested length above the print cap resolves to AILERON_MAX_LENGTH_MM."""
    span = resolve_aileron_span(
        start_ratio=0.10,
        length_mm=350.0,
        half_span_mm=700.0,
    )
    assert span["length_mm"] == pytest.approx(AILERON_MAX_LENGTH_MM)
    assert span["y_start"] == pytest.approx(70.0)
    assert span["y_end"] == pytest.approx(70.0 + AILERON_MAX_LENGTH_MM)
    assert span["end_ratio"] == pytest.approx(span["y_end"] / 700.0)


def test_resolve_aileron_span_stops_at_tip():
    """Length that would pass the tip is truncated to half-span."""
    span = resolve_aileron_span(
        start_ratio=0.80,
        length_mm=200.0,
        half_span_mm=250.0,
    )
    assert span["y_start"] == pytest.approx(200.0)
    assert span["y_end"] == pytest.approx(250.0)
    assert span["length_mm"] == pytest.approx(50.0)


def test_protected_zone_keeps_motor_servo_and_short_aileron():
    """Current compact wing protects motor, servo, and one-piece aileron."""
    y_keep = protected_outboard_y(
        motor_y=87.5,
        saddle_half_width=14.0,
        servo_y=43.75,
        servo_specs=HEEWING_SPECS,
        aileron_y_start=25.0,
        aileron_y_end=100.0,
        max_segment_mm=200.0,
        margin_mm=8.0,
    )
    # Motor outboard 101.5 + 8 = 109.5; aileron end 100 + 8 = 108.
    # Servo joiner keep is lower (~75.7), so motor still sets y_keep.
    assert y_keep == pytest.approx(109.5)


def test_protected_zone_keeps_joiner_sockets_clear_of_servo():
    """When the servo is the outboard feature, y_keep clears socket depth."""
    servo_y = 160.0
    y_keep = protected_outboard_y(
        motor_y=87.5,
        saddle_half_width=14.0,
        servo_y=servo_y,
        servo_specs=HEEWING_SPECS,
        aileron_y_start=25.0,
        aileron_y_end=100.0,
        max_segment_mm=200.0,
        margin_mm=8.0,
    )
    expected = servo_joiner_keep_y(servo_y, HEEWING_SPECS)
    assert expected == pytest.approx(
        servo_outboard_extent(servo_y, HEEWING_SPECS)
        + SERVO_ARM_SLOT_HALF_WIDTH_MM
        + SOCKET_DEPTH_MM
        + SERVO_JOINER_GAP_MM
    )
    assert y_keep == pytest.approx(expected)
    # Inboard socket face at y_keep - SOCKET_DEPTH stays outboard of the pocket.
    socket_inboard = y_keep - SOCKET_DEPTH_MM
    pocket_out = (
        servo_outboard_extent(servo_y, HEEWING_SPECS) + SERVO_ARM_SLOT_HALF_WIDTH_MM
    )
    assert socket_inboard >= pocket_out + SERVO_JOINER_GAP_MM - 1e-6


def test_plan_stations_current_half_span_two_equal_sections():
    """250 mm half-span with y_keep near 110 yields stations [0, 125, 250]."""
    plan = plan_cut_stations(half_span_mm=250.0, y_keep_mm=109.5, max_segment_mm=200.0)
    assert plan["stations"] == pytest.approx([0.0, 125.0, 250.0])
    assert plan["warning"] is None
    assert plan["protected_exceeds_max"] is False
    lengths = [
        plan["stations"][i + 1] - plan["stations"][i]
        for i in range(len(plan["stations"]) - 1)
    ]
    assert all(length <= 200.0 + 1e-6 for length in lengths)


def test_plan_stations_long_wing_keeps_first_cut_in_window():
    """700 mm half-span with protected zone near 185 keeps first cut in [185, 200]."""
    plan = plan_cut_stations(half_span_mm=700.0, y_keep_mm=185.0, max_segment_mm=200.0)
    stations = plan["stations"]
    assert stations[0] == pytest.approx(0.0)
    assert stations[-1] == pytest.approx(700.0)
    first_cut = stations[1]
    assert 185.0 - 1e-6 <= first_cut <= 200.0 + 1e-6
    lengths = [stations[i + 1] - stations[i] for i in range(len(stations) - 1)]
    assert all(length <= 200.0 + 1e-6 for length in lengths)


def test_plan_stations_warns_when_protected_exceeds_max():
    """Oversized protected zone stays intact and emits a warning flag."""
    plan = plan_cut_stations(half_span_mm=700.0, y_keep_mm=220.0, max_segment_mm=200.0)
    assert plan["protected_exceeds_max"] is True
    assert plan["warning"]
    assert plan["stations"][1] == pytest.approx(220.0)
    # Remaining pieces still respect the print limit.
    lengths = [
        plan["stations"][i + 1] - plan["stations"][i]
        for i in range(1, len(plan["stations"]) - 1)
    ]
    assert all(length <= 200.0 + 1e-6 for length in lengths)


def test_aileron_stays_one_piece_when_under_limit():
    """Short aileron returns a single [start, end] station pair."""
    stations = plan_aileron_stations(
        aileron_y_start=25.0,
        aileron_y_end=100.0,
        wing_stations=[0.0, 125.0, 250.0],
        max_segment_mm=200.0,
        tab_count=3,
    )
    assert stations == pytest.approx([25.0, 100.0])


def test_aileron_is_not_split_at_wing_cuts():
    """Wing stations inside the aileron do not section it."""
    stations = plan_aileron_stations(
        aileron_y_start=50.0,
        aileron_y_end=450.0,
        wing_stations=[0.0, 200.0, 400.0, 600.0],
        max_segment_mm=200.0,
        tab_count=3,
    )
    assert stations == pytest.approx([50.0, 450.0])


def test_glue_clearance_and_socket_specs_tolerance():
    """GLUE_CLEARANCE_MM is 0.1 mm per side (0.2 mm total width/height delta)."""
    assert GLUE_CLEARANCE_MM == pytest.approx(0.1)

    class _DummyVec:
        def __init__(self, x):
            self.x = x

    class _DummyWingGeom:
        def get_chord_at(self, _y):
            return 150.0

        def get_le_position(self, _y):
            return _DummyVec(0.0)

        def get_surface_z(self, _x, _y):
            return (-6.0, 12.0)

    specs = _socket_specs_at_cut(_DummyWingGeom(), y_cut=125.0)
    assert len(specs) == 2
    for spec in specs:
        assert spec["socket_w"] - spec["joiner_w"] == pytest.approx(0.2)
        assert spec["socket_h"] - spec["joiner_h"] == pytest.approx(0.2)


def test_plan_power_pod_stations_phase1_profiles():
    """Power pod split puts Section 1 at 101.5 mm across all three Phase 1 wings."""
    base = plan_power_pod_stations(400.0, motor_y=87.5, saddle_half_width=14.0)
    assert base["stations"] == pytest.approx([0.0, 101.5, 250.75, 400.0])

    compact = plan_power_pod_stations(365.0, motor_y=87.5, saddle_half_width=14.0)
    assert compact["stations"] == pytest.approx([0.0, 101.5, 233.25, 365.0])

    endurance = plan_power_pod_stations(500.0, motor_y=87.5, saddle_half_width=14.0)
    assert endurance["stations"] == pytest.approx([0.0, 101.5, 300.75, 500.0])


def test_planner_end_to_end_for_current_wing_params():
    """WingSectionPlanner supports both power_pod_split and legacy protected mode."""
    pod_planner = WingSectionPlanner(
        max_segment_mm=200.0, saddle_half_width=14.0, power_pod_split=True
    )
    pod_plan = pod_planner.plan(
        half_span_mm=250.0,
        motor_y=87.5,
        servo_y=43.75,
        servo_specs=HEEWING_SPECS,
        aileron_y_start=25.0,
        aileron_y_end=100.0,
        tab_count=3,
    )
    assert pod_plan["stations"] == pytest.approx([0.0, 101.5, 250.0])
    assert pod_plan["y_keep"] == pytest.approx(101.5)

    planner = WingSectionPlanner(
        max_segment_mm=200.0, saddle_half_width=14.0, power_pod_split=False
    )
    plan = planner.plan(
        half_span_mm=250.0,
        motor_y=87.5,
        servo_y=43.75,
        servo_specs=HEEWING_SPECS,
        aileron_y_start=25.0,
        aileron_y_end=100.0,
        tab_count=3,
    )
    assert plan["stations"] == pytest.approx([0.0, 125.0, 250.0])
    assert plan["aileron_stations"] == pytest.approx([25.0, 100.0])
    assert plan["y_keep"] == pytest.approx(109.5)


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_swept_aileron_stays_one_solid_through_the_trailing_edge():
    """A long swept aileron stays one solid and keeps its trailing edge."""
    freecad_cmd = find_freecad_cmd()
    check_script = """
import FreeCAD as App
import sys
sys.path.insert(0, 'cad')
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.aileron import AileronGenerator
raw = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(1200.0, 150.0, 90.0, 12.0, 1.0, raw)
gen = AileronGenerator(wg, 0.40, 0.70, 0.20, 0.6, 35.0, 2.2, 3)
wing, ail = gen.build_aileron_and_cutters(wg.build_solid(2))
assert len(ail.Solids) == 1
assert ail.isValid()
y = 0.5 * (gen.y_start + gen.y_end)
hinge = gen.get_hinge_point(y)
te_x = wg.get_le_position(y).x + wg.get_chord_at(y)
zb, zt = wg.get_surface_z(te_x - 1.0, y)
assert ail.isInside(App.Vector(te_x - 1.0, y, 0.5 * (zb + zt)), 0.3, True)
xs = [hinge.x + i for i in range(int(te_x - hinge.x) + 1)]
kept = 0
for x in xs:
    z0, z1 = wg.get_surface_z(x, y)
    if ail.isInside(App.Vector(x, y, 0.5 * (z0 + z1)), 0.25, True):
        kept += 1
assert kept > 0.7 * wg.get_chord_at(y) * gen.chord_ratio
print('AILERON_SOLID_OK')
"""
    proc = subprocess.run(
        [freecad_cmd, "-c", check_script],
        capture_output=True,
        text=True,
        check=False,
        timeout=180,
    )
    if proc.returncode != 0 or "AILERON_SOLID_OK" not in proc.stdout:
        raise AssertionError(
            "FreeCAD aileron solid check failed\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_printable_sections_fit_and_contain_features():
    """Builds the current compact wing and checks section containment and joiners."""
    freecad_cmd = find_freecad_cmd()
    check_script = (
        "import sys; sys.path.insert(0, 'cad'); "
        "from components.airfoil import load_airfoil_points; "
        "from components.wing_body import WingGeometry; "
        "from components.aileron import AileronGenerator; "
        "from components.servo_pocket import ServoPocket; "
        "from components.servo_model import SERVO_SPECS; "
        "from components.motor_mount import MotorMount; "
        "from components.wing_sections import WingSectionPlanner; "
        "raw = load_airfoil_points('cad/airfoils/NACA_2412.dat'); "
        "wg = WingGeometry(500.0, 150.0, 90.0, 12.0, 1.0, raw); "
        "raw_wing = wg.build_solid(2); "
        "aileron_start, aileron_end, aileron_chord = 0.10, 0.40, 0.20; "
        "wing, aileron = AileronGenerator("
        "wg, aileron_start, aileron_end, aileron_chord, 0.6, 35.0, 2.2, 3"
        ").build_aileron_and_cutters(raw_wing); "
        "mm = MotorMount(87.5, 12.0); "
        "wing = wing.cut(mm.build_wing_saddle_cutter(wg)); "
        "_, _, esc_xy, motor_info = mm.build_clamshell_brackets(wg, raw_wing, wing); "
        "y_s = (aileron_start + 0.25 * (aileron_end - aileron_start)) * wg.half_span; "
        "x_s = wg.get_le_position(y_s).x + 0.50 * wg.get_chord_at(y_s); "
        "sc, tabs, sxy, servo_info = ServoPocket('HeeWing_FX5G').create_geometry(x_s, y_s, wg); "
        "wing = wing.cut(sc); "
        "wing = wing.fuse(tabs) if tabs is not None else wing; "
        "motor_y = motor_info['y_center_mm']; "
        "servo_y = servo_info['y_center_mm']; "
        "aileron_y0 = aileron_start * wg.half_span; "
        "aileron_y1 = aileron_end * wg.half_span; "
        "planner = WingSectionPlanner(max_segment_mm=200.0, saddle_half_width=mm.saddle_half_width); "
        "built = planner.build("
        "wing, aileron, wg, motor_y, servo_y, SERVO_SPECS['HeeWing_FX5G'], "
        "aileron_y0, aileron_y1, tab_count=3, "
        "aileron_hinge_x_fn=lambda y: wg.get_le_position(y).x + wg.get_chord_at(y) * (1.0 - aileron_chord)"
        "); "
        "secs = built['section_shapes']; "
        "assert len(secs) == 2; "
        "s0ys = [v.Y for v in secs[0].Vertexes]; "
        "s1ys = [v.Y for v in secs[1].Vertexes]; "
        "assert max(s0ys) - min(s0ys) <= 200.5; "
        "assert max(s1ys) - min(s1ys) <= 200.5; "
        "assert min(s0ys) <= 0.5; "
        "assert max(s0ys) >= motor_y + mm.saddle_half_width - 0.5; "
        "ails = built['aileron_shapes']; "
        "assert len(ails) == 1; "
        "ays = [v.Y for v in ails[0].Vertexes]; "
        "assert min(ays) >= min(s0ys) - 1.0; "
        "assert max(ays) <= max(s0ys) + 1.0; "
        "y_cut = built['stations'][1]; "
        "joiners = [j for j in built['joiner_shapes'] if j is not None]; "
        "assert len(joiners) == 1; "
        "j = joiners[0]; "
        "jys = [v.Y for v in j.Vertexes]; "
        "assert min(jys) < y_cut < max(jys); "
        "assert wing.common(j).Volume > 0.85 * j.Volume; "
        "assert min(jys) >= min(s0ys) - 1.0; "
        "assert max(jys) <= max(s1ys) + 1.0; "
        "overlap = secs[0].common(secs[1]).Volume; "
        "assert overlap < 50.0; "
        "print('WING_SECTIONS_OK')"
    )
    proc = subprocess.run(
        [freecad_cmd, "-c", check_script],
        capture_output=True,
        text=True,
        check=False,
        timeout=180,
    )
    if proc.returncode != 0 or "WING_SECTIONS_OK" not in proc.stdout:
        raise AssertionError(
            "FreeCAD section check failed\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
    assert "WING_SECTIONS_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_aileron_hinge_pin_bore_exact_diameter():
    """Verifies the default aileron hinge pin bore has an exact 2.4 mm diameter."""
    freecad_cmd = find_freecad_cmd()
    check_script = """
import FreeCAD as App
import Part
import sys
sys.path.insert(0, 'cad')
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.aileron import AileronGenerator, DEFAULT_HINGE_PIN_DIA_MM
raw = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(500.0, 150.0, 90.0, 12.0, 1.0, raw)
gen = AileronGenerator(wg, 0.10, 0.40, 0.20, 0.6, 35.0, tab_count=3)
assert DEFAULT_HINGE_PIN_DIA_MM == 2.4
assert gen.pin_dia == 2.4
wing, ail = gen.build_aileron_and_cutters(wg.build_solid(2))
p_in = gen.get_hinge_point(gen.y_start)
p_out = gen.get_hinge_point(gen.y_end)
span_vec = p_out - p_in
total_span = span_vec.Length
dir_vec = App.Vector(
    span_vec.x / total_span,
    span_vec.y / total_span,
    span_vec.z / total_span,
)
probe_235 = Part.makeCylinder(2.35 / 2.0, total_span, p_in, dir_vec)
probe_245 = Part.makeCylinder(2.45 / 2.0, total_span, p_in, dir_vec)
assert ail.common(probe_235).Volume < 1e-3
assert wing.common(probe_235).Volume < 1e-3
assert ail.common(probe_245).Volume > 1e-3
assert wing.common(probe_245).Volume > 1e-3
print('PIN_BORE_OK')
"""
    proc = subprocess.run(
        [freecad_cmd, "-c", check_script],
        capture_output=True,
        text=True,
        check=False,
        timeout=180,
    )
    if proc.returncode != 0 or "PIN_BORE_OK" not in proc.stdout:
        raise AssertionError(
            "FreeCAD pin bore check failed\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )


def test_cranked_wing_geometry_le_continuity():
    """Verifies cranked-sweep LE coordinates, kink continuity, and 2-deg dihedral."""
    import math
    from cad.components.wing_body import WingGeometry

    wg = WingGeometry(
        span=800.0,
        root_chord=193.9,
        tip_chord=126.1,
        sweep_deg=-0.7857,
        dihedral_deg=2.0,
        raw_points=[],
        sweep_kink_y_mm=115.0,
        outboard_sweep_deg=15.0,
    )
    assert wg.has_sweep_kink is True

    le_root = wg.get_le_position(0.0)
    le_kink = wg.get_le_position(115.0)
    le_tip = wg.get_le_position(400.0)

    expected_kink_x = 115.0 * math.tan(math.radians(-0.7857))
    expected_tip_x = expected_kink_x + (400.0 - 115.0) * math.tan(math.radians(15.0))
    assert le_root.x == pytest.approx(0.0)
    assert le_kink.x == pytest.approx(expected_kink_x, abs=1e-6)
    assert le_tip.x == pytest.approx(expected_tip_x, abs=1e-6)
    assert le_tip.z == pytest.approx(400.0 * math.tan(math.radians(2.0)), abs=1e-6)


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_cranked_wing_cad_solids_and_sections(tmp_path):
    """Builds the cranked +15 deg Phase 1 baseline wing and verifies STLs and sections."""
    import os
    from middleware.bridge_cad import run_headless_cad

    out_dir = str(tmp_path / "cranked_baseline")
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
        export_step=False,
        export_stl=True,
        export_sections=True,
        export_mount=True,
        mock=False,
    )
    assert res["status"] == "success"
    assert res["sweep_clamped"] is True
    assert res["sweep_kink_y_mm"] == pytest.approx(115.0)
    assert res["outboard_sweep_deg"] == pytest.approx(15.0)
    assert res["electronics"]["wire_channels_mm"]["servo_channel_mm"] + 20.0 <= 200.0

    for side in ("right", "left"):
        for fname in (
            "wing_main.stl",
            "wing_aileron.stl",
            "wing_section_01.stl",
            "wing_section_02.stl",
            "wing_joiner_01.stl",
            "mount_bracket.stl",
        ):
            fpath = os.path.join(out_dir, side, fname)
            assert os.path.isfile(fpath)
            assert os.path.getsize(fpath) > 0


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for real CAD solid verification",
)
def test_power_pod_flat_faces_and_45deg_socket_cap():
    """Verifies Section 1 ends at 101.5 mm with flat faces and 45-deg socket cap."""
    freecad_cmd = find_freecad_cmd()
    check_script = """
import sys
sys.path.insert(0, 'cad')
import FreeCAD as App
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.wing_sections import WingSectionPlanner
from components.servo_model import SERVO_SPECS

pts = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(800.0, 193.9, 126.1, 0.0, 2.0, pts, 115.0, 15.0)
raw = wg.build_solid(2)
ail_dummy = raw.copy()
planner = WingSectionPlanner(max_segment_mm=200.0, saddle_half_width=14.0, power_pod_split=True)
built = planner.build(
    raw, ail_dummy, wg,
    motor_y=87.5, servo_y=125.0, servo_specs=SERVO_SPECS['HeeWing_FX5G'],
    aileron_y_start=120.0, aileron_y_end=320.0, tab_count=3,
    spar_x=45.0, spar_diameter=4.4, spar_insertion_depth=150.0,
)
assert built['stations'] == [0.0, 101.5, 250.75, 400.0]
secs = built['section_shapes']
assert len(secs) == 3
s0_ys = [v.Y for v in secs[0].Vertexes]
s1_ys = [v.Y for v in secs[1].Vertexes]
assert max(s0_ys) <= 101.55
assert min(s1_ys) >= 101.45
# Aft alignment socket at 55% chord (~100 mm) has 45-deg tapered cap past 113.5 mm.
x_aft = wg.get_le_position(101.5).x + 0.55 * wg.get_chord_at(101.5)
zb, zt = wg.get_surface_z(x_aft, 101.5)
zc = 0.5 * (zb + zt)
assert not secs[1].isInside(App.Vector(x_aft, 113.0, zc), 0.1, True)
assert not secs[1].isInside(App.Vector(x_aft, 114.5, zc), 0.05, True)
print('POWER_POD_SECTIONS_OK')
"""
    proc = subprocess.run(
        [freecad_cmd, "-c", check_script],
        capture_output=True,
        text=True,
        check=False,
        timeout=180,
    )
    if proc.returncode != 0 or "POWER_POD_SECTIONS_OK" not in proc.stdout:
        raise AssertionError(
            f"Power pod section check failed\nstdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
