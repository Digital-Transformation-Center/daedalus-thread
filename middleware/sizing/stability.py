"""Automatic stability-driven outboard sweep solver for Daedalus Thread wings.

Uses the calibrated HeeWing T1-S Ranger longitudinal balance model so every
generated wing defaults to a healthy static margin and <=25% MAC CG with the
4S 1550 mAh pack near the nose stop (zero lead ballast).
"""

import math
from dataclasses import dataclass
from typing import Optional


@dataclass
class AutoSweepResult:
    """Solved outboard sweep angle and resulting longitudinal stability state."""

    outboard_sweep_deg: float
    cg_pct_mac: float
    neutral_point_pct_mac: float
    static_margin_pct: float
    nominal_battery_slide_mm: float
    clamped: bool


_DEFAULT_INBOARD_SWEEP_DEG = -0.7857
_PRINT_MASS_FACTOR = 1.15
_BASE_AIRFRAME_EXCL_PAYLOAD_G = 290.5
_BATTERY_MASS_G = 184.0
_BATTERY_NOSE_CENTER_FROM_ROD_MM = -203.0
_FIXED_MOMENT_FROM_ROD_GMM = 42802.0
_SPAR_X_FROM_LE_MM = 45.0
_H_TAIL_AREA_M2 = 0.01725
_TAIL_ARM_M = 0.340


def evaluate_t1s_longitudinal_balance(
    span_mm: float,
    root_chord_mm: float,
    tip_chord_mm: float,
    cad_wing_mass_g: float,
    outboard_sweep_deg: float,
    sweep_kink_y_mm: Optional[float] = 115.0,
    inboard_sweep_deg: float = _DEFAULT_INBOARD_SWEEP_DEG,
    battery_slide_mm: float = 10.0,
    payload_mass_g: float = 80.0,
) -> tuple[float, float, float]:
    """Evaluates (cg_pct_mac, neutral_point_pct_mac, static_margin_pct) on the T1-S.

    Args:
        span_mm: Total wingspan in millimeters.
        root_chord_mm: Root chord in millimeters.
        tip_chord_mm: Tip chord in millimeters.
        cad_wing_mass_g: CAD/estimated wing mass in grams before print factor.
        outboard_sweep_deg: Outboard LE sweep angle beyond the kink in degrees.
        sweep_kink_y_mm: Spanwise kink station in millimeters, or None for straight LE.
        inboard_sweep_deg: Inboard LE sweep angle in degrees.
        battery_slide_mm: Battery front-edge offset aft of the nose stop in millimeters.
        payload_mass_g: Payload mass in grams.

    Returns:
        Tuple of (cg_pct_mac, neutral_point_pct_mac, static_margin_pct).
    """
    half_span_mm = 0.5 * span_mm
    in_tan = math.tan(math.radians(inboard_sweep_deg))
    out_tan = math.tan(math.radians(outboard_sweep_deg))

    n_strips = 300
    dy = half_span_mm / n_strips
    area_mm2 = 0.0
    int_c2 = 0.0
    int_xle_c = 0.0
    int_vol = 0.0
    int_x_vol = 0.0

    for idx in range(n_strips):
        y = (idx + 0.5) * dy
        frac = y / half_span_mm
        chord = root_chord_mm + frac * (tip_chord_mm - root_chord_mm)
        if sweep_kink_y_mm is not None and y > sweep_kink_y_mm:
            x_le = sweep_kink_y_mm * in_tan + (y - sweep_kink_y_mm) * out_tan
        else:
            x_le = y * in_tan

        area_mm2 += chord * dy
        int_c2 += chord * chord * dy
        int_xle_c += x_le * chord * dy
        vol = chord * chord * dy
        int_vol += vol
        int_x_vol += (x_le + 0.405 * chord) * vol

    mac_mm = int_c2 / area_mm2
    x_le_mac_mm = int_xle_c / area_mm2
    x_wing_cg_mm = int_x_vol / int_vol

    real_wing_mass_g = cad_wing_mass_g * _PRINT_MASS_FACTOR
    fixed_non_wing_g = _BASE_AIRFRAME_EXCL_PAYLOAD_G + payload_mass_g
    auw_g = fixed_non_wing_g + real_wing_mass_g + _BATTERY_MASS_G

    x_batt_rod = _BATTERY_NOSE_CENTER_FROM_ROD_MM + battery_slide_mm
    wing_cg_rod = x_wing_cg_mm - _SPAR_X_FROM_LE_MM
    total_mom_gmm = (
        _FIXED_MOMENT_FROM_ROD_GMM
        + _BATTERY_MASS_G * x_batt_rod
        + real_wing_mass_g * wing_cg_rod
    )

    x_cg_root_le_mm = _SPAR_X_FROM_LE_MM + total_mom_gmm / auw_g
    cg_pct_mac = ((x_cg_root_le_mm - x_le_mac_mm) / mac_mm) * 100.0

    wing_area_m2 = (2.0 * area_mm2) / 1e6
    mac_m = mac_mm / 1000.0
    vh = (_H_TAIL_AREA_M2 * _TAIL_ARM_M) / (wing_area_m2 * mac_m)
    np_pct_mac = min(52.0, max(34.0, 25.0 + 55.0 * vh))
    sm_pct = np_pct_mac - cg_pct_mac
    return cg_pct_mac, np_pct_mac, sm_pct


def solve_stable_outboard_sweep(
    span_mm: float,
    root_chord_mm: float,
    tip_chord_mm: float,
    cad_wing_mass_g: float,
    sweep_kink_y_mm: float = 115.0,
    inboard_sweep_deg: float = _DEFAULT_INBOARD_SWEEP_DEG,
    payload_mass_g: float = 80.0,
    target_static_margin_pct: float = 14.0,
    max_cg_pct_mac: float = 25.0,
    nominal_battery_slide_mm: float = 10.0,
    min_sweep_deg: float = 0.0,
    max_sweep_deg: float = 26.0,
) -> AutoSweepResult:
    """Solves outboard LE sweep angle for longitudinal stability without nose ballast.

    Uses 40-step bisection in [min_sweep_deg, max_sweep_deg] so that with the
    battery at nominal_battery_slide_mm aft of the nose stop, CG <= max_cg_pct_mac
    and static margin >= target_static_margin_pct.
    """
    lo = float(min_sweep_deg)
    hi = float(max_sweep_deg)

    for _ in range(40):
        mid = 0.5 * (lo + hi)
        cg_pct, np_pct, _ = evaluate_t1s_longitudinal_balance(
            span_mm=span_mm,
            root_chord_mm=root_chord_mm,
            tip_chord_mm=tip_chord_mm,
            cad_wing_mass_g=cad_wing_mass_g,
            outboard_sweep_deg=mid,
            sweep_kink_y_mm=sweep_kink_y_mm,
            inboard_sweep_deg=inboard_sweep_deg,
            battery_slide_mm=nominal_battery_slide_mm,
            payload_mass_g=payload_mass_g,
        )
        target_cg = min(max_cg_pct_mac, np_pct - target_static_margin_pct)
        if cg_pct > target_cg:
            lo = mid
        else:
            hi = mid

    solved = round(0.5 * (lo + hi), 1)
    solved = max(min_sweep_deg, min(max_sweep_deg, solved))
    clamped = solved <= min_sweep_deg + 1e-6 or solved >= max_sweep_deg - 1e-6

    cg_pct, np_pct, sm_pct = evaluate_t1s_longitudinal_balance(
        span_mm=span_mm,
        root_chord_mm=root_chord_mm,
        tip_chord_mm=tip_chord_mm,
        cad_wing_mass_g=cad_wing_mass_g,
        outboard_sweep_deg=solved,
        sweep_kink_y_mm=sweep_kink_y_mm,
        inboard_sweep_deg=inboard_sweep_deg,
        battery_slide_mm=nominal_battery_slide_mm,
        payload_mass_g=payload_mass_g,
    )

    return AutoSweepResult(
        outboard_sweep_deg=solved,
        cg_pct_mac=round(cg_pct, 2),
        neutral_point_pct_mac=round(np_pct, 2),
        static_margin_pct=round(sm_pct, 2),
        nominal_battery_slide_mm=nominal_battery_slide_mm,
        clamped=clamped,
    )
