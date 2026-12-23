"""Unit and integration tests for the calibrated flight performance checker."""

import os
import pytest

from middleware.flight_performance import (
    T1SBenchCalibration,
    analyze_wing,
    evaluate_battery_slide,
    load_generated_wing,
)


def test_benchmark_calibration_reproduces_750g_and_62mm_tip_cg():
    """Original -0.79 deg wing with battery at nose reproduces 750 g AUW and 62 mm tip CG."""
    orig_dir = os.path.join("output", "phase1_wings", "icarus-baseline")
    if not os.path.isfile(os.path.join(orig_dir, "verification_report.json")):
        pytest.skip("Original baseline output not present")

    cal = T1SBenchCalibration()
    wing = load_generated_wing(orig_dir)
    pt = evaluate_battery_slide(wing, cal, battery_slide_mm=0.0)

    assert pt["auw_g"] == pytest.approx(750.0, abs=0.5)
    assert pt["fingertip_check_mm"] == pytest.approx(62.0, abs=0.5)
    assert pt["static_margin_pct"] < 5.0


def test_cranked_wing_stl_detection_and_battery_strap_range():
    """Generated cranked wing in output/phase1_run detects +15 deg sweep and straps near nose."""
    run_dir = os.path.join("output", "phase1_run")
    if not os.path.isfile(os.path.join(run_dir, "verification_report.json")):
        pytest.skip("output/phase1_run not present")

    res = analyze_wing(run_dir)
    w = res["wing"]
    assert w["stl_detected"] is True
    assert w["tip_le_x_mm"] > 70.0
    assert w["sweep_kink_y_mm"] == pytest.approx(115.0)

    m25 = res["strap_recommendations"]["maiden_25_mac"]
    assert m25["required_nose_ballast_g"] == 0.0
    assert 0.0 <= m25["battery_slide_mm"] <= 15.0
    assert m25["metrics"]["static_margin_pct"] >= 14.0


def test_moving_battery_aft_trends():
    """Moving the battery aft lowers static margin, tail downforce, and stall speed."""
    run_dir = os.path.join("output", "phase1_run")
    if not os.path.isfile(os.path.join(run_dir, "verification_report.json")):
        pytest.skip("output/phase1_run not present")

    cal = T1SBenchCalibration()
    wing = load_generated_wing(run_dir)
    p0 = evaluate_battery_slide(wing, cal, 0.0)
    p40 = evaluate_battery_slide(wing, cal, 40.0)
    p80 = evaluate_battery_slide(wing, cal, 80.0)

    assert p0["static_margin_pct"] > p40["static_margin_pct"] > p80["static_margin_pct"]
    assert p0["trimmed_stall_speed_mps"] > p40["trimmed_stall_speed_mps"] > p80["trimmed_stall_speed_mps"]
    assert p0["trimmed_ld"] < p40["trimmed_ld"] < p80["trimmed_ld"]
    assert p0["tail_lift_n"] < p40["tail_lift_n"] < p80["tail_lift_n"]


def test_original_unswept_wing_requires_nose_ballast_for_25_mac():
    """Original -0.79 deg wing cannot reach 25% MAC on battery slide alone."""
    orig_dir = os.path.join("output", "phase1_wings", "icarus-baseline")
    if not os.path.isfile(os.path.join(orig_dir, "verification_report.json")):
        pytest.skip("Original baseline output not present")

    res = analyze_wing(orig_dir)
    m25 = res["strap_recommendations"]["maiden_25_mac"]
    assert m25["battery_slide_mm"] == 0.0
    assert 50.0 <= m25["required_nose_ballast_g"] <= 85.0


def test_wing_dir_is_portable_relative_path(tmp_path):
    """load_generated_wing never serializes absolute local machine paths."""
    import json

    sample_dir = tmp_path / "sample_wing"
    sample_dir.mkdir()
    report = {
        "cad_summary": {
            "span_mm": 800.0,
            "root_chord_mm": 193.9,
            "tip_chord_mm": 126.1,
            "total_wing_mass_kg": 0.17,
            "center_of_gravity": [86.9, 172.0, 12.0],
        },
        "aero_summary": {
            "wing_area_m2": 0.128,
            "aspect_ratio": 5.0,
        },
    }
    (sample_dir / "verification_report.json").write_text(json.dumps(report), encoding="utf-8")

    spec = load_generated_wing(str(sample_dir))
    assert spec.wing_dir == "sample_wing"
    assert "\\" not in spec.wing_dir
    assert not os.path.isabs(spec.wing_dir)

    run_dir = os.path.join("output", "phase1_run")
    if os.path.isfile(os.path.join(run_dir, "verification_report.json")):
        in_repo_spec = load_generated_wing(os.path.abspath(run_dir))
        assert in_repo_spec.wing_dir == "output/phase1_run"
