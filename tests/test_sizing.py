"""Unit tests for aerodynamic and mission parameter sizing calculations."""

import pytest
from middleware.sizing.aero import size_wing, AeroSizingResult
from middleware.sizing.platform import OVONIC_4S_1550_MASS_KG


def _legacy_kwargs():
    """Returns sizing inputs for the pre-T1-S convergence behavior."""
    return {
        "stall_speed_max_mps": 11.0,
        "cruise_speed_min_mps": 18.0,
        "span_limit_mm": 1800.0,
        "airfoil_max_cl": 1.4,
        "target_aspect_ratio": 8.0,
        "target_span_mm": None,
        "fixed_battery_mass_kg": None,
        "specific_energy_wh_kg": 180.0,
        "cots_base_mass_kg": 0.42,
        "hardware_mass_g": 58.0,
    }


def test_size_wing_baseline():
    """Validates that an explicit mass still produces a compliant planform."""
    result = size_wing(total_mass_kg=2.4, **_legacy_kwargs())

    assert isinstance(result, AeroSizingResult)
    assert result.calculated_stall_speed_mps <= 11.0
    assert result.stall_margin_percent > 0.0
    assert result.span_mm <= 1800.0
    assert result.span_mm > 800.0

    calculated_area_mm2 = ((result.root_chord_mm + result.tip_chord_mm) / 2.0) * result.span_mm
    calculated_area_m2 = calculated_area_mm2 / 1e6
    assert pytest.approx(result.wing_area_m2, rel=0.02) == calculated_area_m2

    expected_ar = ((result.span_mm / 1000.0) ** 2.0) / result.wing_area_m2
    assert pytest.approx(result.aspect_ratio, abs=0.05) == expected_ar


def test_size_wing_heavy_payload():
    """Validates that higher mass correctly expands required wing area."""
    light = size_wing(total_mass_kg=2.0, **_legacy_kwargs())
    heavy = size_wing(total_mass_kg=3.5, **_legacy_kwargs())

    assert heavy.wing_area_m2 > light.wing_area_m2
    assert heavy.root_chord_mm > light.root_chord_mm


def test_t1s_baseline_uses_fixed_ovonic_pack_and_800mm_span():
    """Baseline Icarus wing matches the T1-S Ranger and the shared flight pack."""
    result = size_wing()

    assert result.span_mm == 800.0
    assert result.battery_mass_kg == OVONIC_4S_1550_MASS_KG
    assert result.payload_mass_kg == 0.08
    assert result.calculated_stall_speed_mps <= 8.5
    assert result.achievable_duration_min >= 20.0
    assert result.estimated_wing_mass_kg <= 0.28


def test_t1s_profiles_keep_the_same_battery():
    """Compact and endurance wings change planform only."""
    compact = size_wing(
        cruise_speed_min_mps=22.0,
        stall_speed_max_mps=10.0,
        target_span_mm=730.0,
        flight_duration_min=15.0,
        target_aspect_ratio=4.6,
    )
    endurance = size_wing(
        cruise_speed_min_mps=13.0,
        stall_speed_max_mps=8.0,
        target_span_mm=1000.0,
        flight_duration_min=30.0,
        target_aspect_ratio=6.0,
    )

    assert compact.span_mm == 730.0
    assert endurance.span_mm == 1000.0
    assert compact.battery_mass_kg == endurance.battery_mass_kg == OVONIC_4S_1550_MASS_KG
    assert compact.calculated_stall_speed_mps <= 10.0
    assert endurance.calculated_stall_speed_mps <= 8.0
    assert compact.achievable_duration_min >= 15.0
    assert endurance.achievable_duration_min >= 30.0


def test_mission_duration_does_not_resize_the_fixed_pack():
    """A longer target does not change the Ovonic pack mass."""
    short_mission = size_wing(flight_duration_min=15.0)
    long_mission = size_wing(flight_duration_min=40.0)

    assert short_mission.battery_mass_kg == long_mission.battery_mass_kg


def test_battery_grows_when_pack_is_not_fixed():
    """Validates automatic pack sizing when the caller does not pin a battery."""
    short_mission = size_wing(
        payload_mass_kg=1.0,
        flight_duration_min=20.0,
        **_legacy_kwargs(),
    )
    long_mission = size_wing(
        payload_mass_kg=1.0,
        flight_duration_min=50.0,
        **_legacy_kwargs(),
    )

    assert long_mission.battery_mass_kg > short_mission.battery_mass_kg
    assert long_mission.total_mass_kg > short_mission.total_mass_kg
    assert long_mission.wing_area_m2 > short_mission.wing_area_m2


def test_mission_span_limit_clamping():
    """Validates that a strict span limit clamps the wingspan."""
    wide = _legacy_kwargs()
    wide["span_limit_mm"] = 2200.0
    unclamped = size_wing(payload_mass_kg=1.5, **wide)

    narrow = _legacy_kwargs()
    narrow["span_limit_mm"] = 1300.0
    clamped = size_wing(payload_mass_kg=1.5, **narrow)

    assert clamped.span_mm <= 1300.0
    assert clamped.aspect_ratio < unclamped.aspect_ratio


def test_mission_infeasible_inputs():
    """Validates that physically invalid inputs raise clear exceptions."""
    with pytest.raises(ValueError, match="Stall speed limit .* must be strictly less"):
        size_wing(cruise_speed_min_mps=12.0, stall_speed_max_mps=15.0)

    with pytest.raises(ValueError, match="Flight duration target must be positive"):
        size_wing(flight_duration_min=-5.0)

    with pytest.raises(ValueError, match="Payload mass must be positive"):
        size_wing(payload_mass_kg=0.0)


def test_auto_sweep_solves_healthy_stability_margin_across_spans():
    """Default T1-S sizing automatically sweeps outboard wing for >=14% SM and <=25% CG."""
    baseline = size_wing()
    compact = size_wing(
        cruise_speed_min_mps=22.0,
        stall_speed_max_mps=10.0,
        target_span_mm=730.0,
        flight_duration_min=15.0,
        target_aspect_ratio=4.6,
    )
    endurance = size_wing(
        cruise_speed_min_mps=13.0,
        stall_speed_max_mps=8.0,
        target_span_mm=1000.0,
        flight_duration_min=30.0,
        target_aspect_ratio=6.0,
    )
    max_span = size_wing(
        cruise_speed_min_mps=13.0,
        stall_speed_max_mps=8.0,
        target_span_mm=1100.0,
        flight_duration_min=30.0,
        target_aspect_ratio=6.5,
    )

    for res in (baseline, compact, endurance, max_span):
        assert res.auto_sweep_applied is True
        assert res.outboard_sweep_deg is not None
        assert res.predicted_static_margin_pct is not None
        assert res.predicted_cg_pct_mac is not None
        assert res.predicted_static_margin_pct >= 13.5
        assert res.predicted_cg_pct_mac <= 25.5

    assert compact.outboard_sweep_deg > baseline.outboard_sweep_deg > endurance.outboard_sweep_deg


def test_manual_outboard_sweep_overrides_auto_solver():
    """Passing an explicit outboard_sweep_deg disables automatic sweep solving."""
    res = size_wing(outboard_sweep_deg=10.0)
    assert res.auto_sweep_applied is False
    assert res.outboard_sweep_deg == pytest.approx(10.0)
