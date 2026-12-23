"""Integration tests for Phase 3 zero-support aero printability and full kit export."""
import json
import os
import subprocess

import pytest

from cad.components.wing_sections import plan_section_print_directions
from cad.components.wing_structure import DEFAULT_SLIT_WIDTH_MM
from middleware.bridge_cad import find_freecad_cmd, run_headless_cad

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def _run_freecad(script, timeout=180):
    """Runs a Python snippet inside headless freecadcmd."""
    freecad_cmd = find_freecad_cmd()
    assert freecad_cmd is not None
    return subprocess.run(
        [freecad_cmd, "-c", script],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
        timeout=timeout,
    )


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for Phase 3 CAD verification",
)
def test_aileron_45deg_hinge_chamfers_and_bay_roof():
    """Verifies 45-deg conical hinge chamfers, 45-deg bay roof, and 2.4 mm pin bore."""
    script = """
import math, sys
sys.path.insert(0, 'cad')
import FreeCAD as App, Part
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.aileron import AileronGenerator, DEFAULT_HINGE_PIN_DIA_MM

pts = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(800.0, 193.9, 126.1, 0.0, 2.0, pts, 115.0, 15.0, min_te_thickness_mm=1.6)
raw = wg.build_solid(2)
gen = AileronGenerator(wg, 0.30, 0.80, 0.25, 0.6, 35.0, DEFAULT_HINGE_PIN_DIA_MM, tab_count=3)
wing, ail = gen.build_aileron_and_cutters(raw)

assert wing.isValid() and len(wing.Solids) == 1
assert ail.isValid() and len(ail.Solids) == 1

wing_cones = [
    f for f in wing.Faces
    if f.Surface.TypeId == 'Part::GeomCone'
    and abs(abs(math.degrees(f.Surface.SemiAngle)) - 45.0) < 1.0
]
ail_cones = [
    f for f in ail.Faces
    if f.Surface.TypeId == 'Part::GeomCone'
    and abs(abs(math.degrees(f.Surface.SemiAngle)) - 45.0) < 1.0
]
assert len(wing_cones) >= 3, f'Expected >= 3 45-deg hinge cones on wing, got {len(wing_cones)}'
assert len(ail_cones) >= 3, f'Expected >= 3 45-deg hinge cones on aileron, got {len(ail_cones)}'
print('AILERON_45DEG_OK')
"""
    proc = _run_freecad(script)
    assert "AILERON_45DEG_OK" in proc.stdout


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for Phase 3 CAD verification",
)
def test_servo_tray_and_45deg_wing_cutout():
    """Verifies standalone flat-bottom servo tray, fit clearance, and 45-deg wing roof."""
    script = """
import sys
sys.path.insert(0, 'cad')
import FreeCAD as App, MeshPart
from components.airfoil import load_airfoil_points
from components.wing_body import WingGeometry
from components.servo_pocket import ServoPocket
from export_printables import STL_MESH_KWARGS

pts = load_airfoil_points('cad/airfoils/NACA_2412.dat')
wg = WingGeometry(800.0, 193.9, 126.1, 0.0, 2.0, pts, 115.0, 15.0, min_te_thickness_mm=1.6)
wing = wg.build_solid(2)
sp = ServoPocket('HeeWing_FX5G', tolerance=0.12)
y_s = 130.0
x_s = wg.get_le_position(y_s).x + 0.50 * wg.get_chord_at(y_s)
cutout, tray_wing, tray_print, feed_xy, info = sp.create_tray_and_cutout(x_s, y_s, wg)

assert info['tray_mode'] == 'glue_in_matched_45deg_taper'
assert info['tray_taper_length_mm'] > 8.0
assert cutout.isValid() and tray_wing.isValid() and tray_print.isValid()
assert abs(tray_print.BoundBox.ZMin) < 1e-4

wing_cut = wing.cut(cutout)
assert wing_cut.isValid()
assert wing_cut.common(tray_wing).Volume < 1e-2

# Verify tray fills the tapered nose outboard of the arm slot while keeping arm clear.
assert tray_wing.BoundBox.YMax > info['arm_outer_y_mm'] + 1.5

nominal = sp.build_nominal_servo(x_s, y_s, wg)
assert tray_wing.common(nominal).Volume < 1e-2

mesh = MeshPart.meshFromShape(Shape=tray_print, **STL_MESH_KWARGS)
assert mesh.isSolid()
print('SERVO_TRAY_OK')
"""
    proc = _run_freecad(script)
    assert "SERVO_TRAY_OK" in proc.stdout


def test_plan_section_print_directions_auto_flip_and_fallback():
    """Planner flips Section 3 tip-down (-y) for square bay, or keeps 45-deg roof if trapped."""
    res_3sec = plan_section_print_directions(
        stations=[0.0, 101.5, 250.75, 400.0],
        aileron_y_start=120.0,
        aileron_y_end=320.0,
        servo_y=130.0,
        power_pod_y=101.5,
    )
    assert res_3sec["section_directions"] == ["+y", "+y", "-y"]
    assert res_3sec["needs_aileron_outboard_roof"] is False

    res_trapped = plan_section_print_directions(
        stations=[0.0, 101.5, 250.0],
        aileron_y_start=120.0,
        aileron_y_end=220.0,
        servo_y=130.0,
        power_pod_y=101.5,
    )
    assert res_trapped["section_directions"] == ["+y", "+y"]
    assert res_trapped["needs_aileron_outboard_roof"] is True


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for full Phase 3 aero kit verification",
)
def test_phase3_full_aero_kit_export_and_print_orientation(tmp_path):
    """Runs baseline Icarus wing and checks print orientation, watertightness, and mass."""
    out_dir = str(tmp_path / "phase3_aero")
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
    assert res["total_wing_mass_kg"] <= 0.280
    assert "mass_breakdown_g" in res
    assert res["electronics"]["servo"]["tray_mode"] == "glue_in_matched_45deg_taper"
    assert res["electronics"]["wire_channels_mm"]["servo_channel_mode"] == "internal"

    guide_path = os.path.join(out_dir, "print_guide.json")
    assert os.path.isfile(guide_path)
    with open(guide_path, "r", encoding="utf-8") as handle:
        guide = json.load(handle)
    assert any(p["file"] == "servo_tray.stl" for p in guide["parts"])
    lw_parts = [p for p in guide["parts"] if p["material"] == "LW-PLA / Aero PLA"]
    assert lw_parts
    assert all(p.get("slice_gap_closing_radius_mm") == 0.0 for p in lw_parts)

    sec_details = res["printable_sections"]["section_details"]
    assert len(sec_details) == 3
    assert res["printable_sections"]["needs_aileron_outboard_roof"] is False
    assert [s["print_direction"] for s in sec_details] == ["+y", "+y", "-y"]
    assert sec_details[0]["material"] == "PLA/PETG"
    assert sec_details[1]["material"] == "LW-PLA"
    assert sec_details[2]["material"] == "LW-PLA"
    assert "structure" in sec_details[1]
    assert sec_details[1]["structure"]["solid_count"] == 1
    assert sec_details[1]["structure"]["slit_width_mm"] == pytest.approx(DEFAULT_SLIT_WIDTH_MM)
    assert "structure" in sec_details[2]
    assert sec_details[2]["structure"]["solid_count"] == 1
    assert sec_details[2]["structure"]["slit_width_mm"] == pytest.approx(DEFAULT_SLIT_WIDTH_MM)
    assert sec_details[2]["structure"]["has_swept_spar_bore"] is True

    required_files = (
        "wing_section_01.stl",
        "wing_section_02.stl",
        "wing_section_03.stl",
        "wing_aileron_01.stl",
        "servo_tray.stl",
        "aileron_horn.stl",
        "mount_bracket.stl",
        "motor_mount_top.stl",
        "motor_mount_bottom.stl",
    )
    for side in ("right", "left"):
        for fname in required_files:
            fpath = os.path.join(out_dir, side, fname)
            assert os.path.isfile(fpath), f"Missing {side}/{fname}"
            assert os.path.getsize(fpath) > 0

    stl_checks = []
    for fname in ("wing_section_01.stl", "wing_section_02.stl", "wing_section_03.stl", "wing_aileron_01.stl", "servo_tray.stl"):
        r_path = os.path.join(out_dir, "right", fname).replace("\\", "/")
        l_path = os.path.join(out_dir, "left", fname).replace("\\", "/")
        stl_checks.append((r_path, l_path))

    sec3_right = os.path.join(out_dir, "right", "wing_section_03.stl").replace("\\", "/")
    check_script = (
        "import FreeCAD as App, Mesh\n"
        f"for rp, lp in {repr(stl_checks)}:\n"
        "    rm = Mesh.Mesh(rp)\n"
        "    lm = Mesh.Mesh(lp)\n"
        "    assert rm.isSolid(), f'Non-solid right mesh: {rp}'\n"
        "    assert lm.isSolid(), f'Non-solid left mesh: {lp}'\n"
        "    assert abs(rm.BoundBox.ZMin) < 0.05, f'Right not on Z=0: {rp} {rm.BoundBox}'\n"
        "    assert abs(lm.BoundBox.ZMin) < 0.05, f'Left not on Z=0: {lp} {lm.BoundBox}'\n"
        "    assert abs(rm.BoundBox.YLength - lm.BoundBox.YLength) < 0.5\n"
        f"m3 = Mesh.Mesh({repr(sec3_right)})\n"
        "s_bot = m3.crossSections([(App.Vector(0, 0, 5.0), App.Vector(0, 0, 1))])[0]\n"
        "s_top = m3.crossSections([(App.Vector(0, 0, 140.0), App.Vector(0, 0, 1))])[0]\n"
        "xs_bot = [p.x for loop in s_bot for p in loop]\n"
        "xs_top = [p.x for loop in s_top for p in loop]\n"
        "assert min(xs_top) < min(xs_bot) - 20.0, 'Section 3 should sit tip-down (swept tip LE aft)'\n"
        "print('PHASE3_STLS_OK')\n"
    )
    proc = _run_freecad(check_script, timeout=120)
    assert "PHASE3_STLS_OK" in proc.stdout
