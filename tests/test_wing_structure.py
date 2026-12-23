"""Tests for continuous-path wing structure planning and FreeCAD coupon export."""
import json
import math
import os
import subprocess

import pytest

from cad.components.wing_body import WingGeometry
from cad.components.wing_structure import (
    DEFAULT_LW_PLA_DENSITY_G_CM3,
    DEFAULT_SLICE_GAP_CLOSING_RADIUS_MM,
    DEFAULT_SLIT_WIDTH_MM,
    estimate_continuous_path_mass_g,
    plan_dbox_zigzag_ribs,
    plan_parallel_box_ribs,
)
from middleware.bridge_cad import find_freecad_cmd

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
COUPON_SCRIPT = os.path.join(REPO_ROOT, "cad", "build_wing_coupon.py").replace("\\", "/")


class _Pt:
    """Minimal normalized airfoil point for pure-Python WingGeometry tests."""

    def __init__(self, x, z):
        self.x = float(x)
        self.z = float(z)


def _sample_naca_points():
    """Returns a closed diamond-like NACA-like profile for pure-Python unit tests."""
    return [
        _Pt(1.0, 0.001),
        _Pt(0.7, 0.045),
        _Pt(0.3, 0.080),
        _Pt(0.0, 0.000),
        _Pt(0.3, -0.040),
        _Pt(0.7, -0.015),
        _Pt(1.0, -0.001),
    ]


def _make_test_wing(min_te_thickness_mm=0.0):
    """Builds an icarus-baseline-like WingGeometry without FreeCAD."""
    return WingGeometry(
        span=800.0,
        root_chord=193.9,
        tip_chord=126.1,
        sweep_deg=0.0,
        dihedral_deg=2.0,
        raw_points=_sample_naca_points(),
        sweep_kink_y_mm=115.0,
        outboard_sweep_deg=15.0,
        min_te_thickness_mm=min_te_thickness_mm,
    )


def _run_freecad_script(python_snippet, timeout=180):
    """Runs a Python snippet inside headless freecadcmd."""
    freecad_cmd = find_freecad_cmd()
    assert freecad_cmd is not None
    return subprocess.run(
        [freecad_cmd, "-c", python_snippet],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=True,
        timeout=timeout,
    )


def test_dbox_zigzag_stays_within_bay_and_has_45deg_legs():
    """D-box zig-zag waypoints stay inside the bay and respect 45-deg max slope."""
    wg = _make_test_wing()
    spar_ratio = 0.28
    spar_r = 2.2
    web_gap = 1.0
    le_margin = 0.06
    waypoints = plan_dbox_zigzag_ribs(
        wg,
        y_start=120.0,
        y_end=240.0,
        spar_chord_ratio=spar_ratio,
        spar_radius_mm=spar_r,
        le_margin_ratio=le_margin,
        web_gap_mm=web_gap,
        rib_angle_deg=45.0,
    )
    assert len(waypoints) >= 4

    for x, y in waypoints:
        le_x = wg.get_le_position(y).x
        chord = wg.get_chord_at(y)
        x_fwd = le_x + max(8.0, le_margin * chord)
        x_aft = le_x + spar_ratio * chord - (spar_r + web_gap)
        assert x >= x_fwd - 1e-6
        assert x <= x_aft + 1e-6

    for (x0, y0), (x1, y1) in zip(waypoints[:-1], waypoints[1:]):
        dy = y1 - y0
        assert dy > 0.0
        assert abs(x1 - x0) / dy <= math.tan(math.radians(45.0)) + 1e-6


def test_parallel_main_ribs_do_not_intersect_and_respect_wire_chase():
    """Parallel main-box ribs maintain constant slope, stay in-bounds, and never cross."""
    wg = _make_test_wing()
    spar_ratio = 0.28
    aft_ratio = 0.72
    web_gap = 1.0
    wire_chase = 10.0
    segs = plan_parallel_box_ribs(
        wg,
        y_start=120.0,
        y_end=240.0,
        spar_chord_ratio=spar_ratio,
        aft_web_chord_ratio=aft_ratio,
        spar_radius_mm=2.2,
        web_gap_mm=web_gap,
        wire_chase_mm=wire_chase,
        rib_angle_deg=45.0,
        rib_pitch_mm=38.0,
    )
    assert len(segs) >= 3

    for (x0, y0), (x1, y1) in segs:
        assert 120.0 - 1e-6 <= y0 < y1 <= 240.0 + 1e-6
        slope = (x1 - x0) / (y1 - y0)
        assert slope == pytest.approx(-1.0, abs=1e-5)

        for x, y in ((x0, y0), (x1, y1)):
            le_x = wg.get_le_position(y).x
            chord = wg.get_chord_at(y)
            x_fwd = le_x + spar_ratio * chord + wire_chase
            x_aft = le_x + aft_ratio * chord - web_gap
            assert x >= x_fwd - 1e-5
            assert x <= x_aft + 1e-5

    # Intercepts x + y at fixed y ordering must be strictly monotonic (no crossing).
    intercepts = [p0[0] + p0[1] for p0, _ in segs]
    assert all(b > a + 1.0 for a, b in zip(intercepts[:-1], intercepts[1:]))


def test_blunt_te_thickening_in_wing_geometry():
    """min_te_thickness_mm widens the trailing edge at root and tip without breaking default."""
    wg_sharp = _make_test_wing(min_te_thickness_mm=0.0)
    wg_blunt = _make_test_wing(min_te_thickness_mm=0.9)

    for y in (0.0, wg_blunt.half_span):
        x_te = wg_blunt.get_le_position(y).x + wg_blunt.get_chord_at(y)
        zb_s, zt_s = wg_sharp.get_surface_z(x_te, y)
        zb_b, zt_b = wg_blunt.get_surface_z(x_te, y)
        assert (zt_s - zb_s) < 0.5
        assert (zt_b - zb_b) >= 0.9 - 1e-6


def test_estimate_continuous_path_mass_g():
    """Mass helper matches single-wall volume * effective Aero PLA density."""
    mass = estimate_continuous_path_mass_g(
        mean_perimeter_mm=600.0,
        span_mm=120.0,
        line_width_mm=0.45,
        density_g_cm3=DEFAULT_LW_PLA_DENSITY_G_CM3,
    )
    expected = round(600.0 * 120.0 * 0.45 * DEFAULT_LW_PLA_DENSITY_G_CM3 / 1000.0, 2)
    assert mass == pytest.approx(expected)


def test_default_slit_width_supports_filament_fusion():
    """Default micro-slit width is narrow enough to fuse while gap-closing is disabled."""
    assert 0.0 < DEFAULT_SLIT_WIDTH_MM <= 0.04
    assert DEFAULT_SLICE_GAP_CLOSING_RADIUS_MM == 0.0


@pytest.mark.skipif(
    find_freecad_cmd() is None,
    reason="freecadcmd is required for continuous-path wing coupon verification",
)
def test_wing_coupon_single_loop_and_watertight_stl(tmp_path):
    """Builds a 120 mm wing coupon and verifies single-loop slices and watertight STL."""
    out_dir = str(tmp_path / "coupon").replace("\\", "/")
    args_list = [
        COUPON_SCRIPT,
        "--output-dir",
        out_dir,
        "--export-stl",
    ]
    python_snippet = (
        f"import sys; "
        f"sys.argv = {repr(args_list)}; "
        f"exec(open({repr(COUPON_SCRIPT)}).read())"
    )
    proc = _run_freecad_script(python_snippet, timeout=180)

    marker = "__CAD_RESULT_JSON__:"
    payload = None
    for line in proc.stdout.splitlines():
        if marker in line:
            payload = json.loads(line.split(marker, 1)[1].strip())
            break
    assert payload is not None, f"Missing CAD result JSON in:\n{proc.stdout}"
    assert payload["status"] == "success"
    assert payload["structure"]["slit_width_mm"] == pytest.approx(DEFAULT_SLIT_WIDTH_MM)
    assert payload["recommended_slicer_settings"]["slice_gap_closing_radius_mm"] == 0.0

    slc = payload["single_loop_check"]
    assert slc["slices_checked"] >= 10
    assert slc["all_single_loop"] is True, f"Expected single loop on all slices: {slc}"
    for lw_key in ("0.42", "0.45", "0.50"):
        assert slc["offset_wire_counts"][lw_key] == [1] * slc["slices_checked"]
    # Unbroken airfoil skin + camber trunk + webs + ribs gives ~750-850 mm perimeter.
    assert slc["mean_perimeter_mm"] > 650.0

    env = payload["build_envelope_mm"]
    assert env["z_min"] == pytest.approx(0.0, abs=1e-4)
    assert env["z_length"] == pytest.approx(120.0, abs=0.2)
    assert 15.0 < payload["estimated_lw_pla_mass_g"] < 45.0

    stl_path = os.path.join(out_dir, "wing_coupon.stl").replace("\\", "/")
    assert os.path.isfile(stl_path)
    assert os.path.getsize(stl_path) > 0

    mesh_check = (
        f"import FreeCAD as App, Mesh\n"
        f"m = Mesh.Mesh({repr(stl_path)})\n"
        f"assert m.isSolid(), 'Non-watertight wing coupon STL'\n"
        f"assert not m.hasNonManifolds(), 'Non-manifold edges in wing coupon STL'\n"
        f"secs = m.crossSections([(App.Vector(0, 0, 60.0), App.Vector(0, 0, 1))])\n"
        f"assert len(secs[0]) == 1, f'Expected 1 STL cross-section loop, got {{len(secs[0])}}'\n"
        f"print('COUPON_STL_OK')\n"
    )
    mesh_proc = _run_freecad_script(mesh_check, timeout=60)
    assert "COUPON_STL_OK" in mesh_proc.stdout
