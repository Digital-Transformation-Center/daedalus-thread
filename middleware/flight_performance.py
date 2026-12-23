"""Calibrated flight performance and battery-strap position checker.

Reads generated Daedalus Thread wing artifacts (verification_report.json,
mount_interface.json, and binary right/wing_main.stl when present), solves
trimmed longitudinal equilibrium on the COTS HeeWing T1-S Ranger airframe,
and computes exact battery strap locations and flight performance curves.
"""

import argparse
import json
import math
import os
import struct
from dataclasses import asdict, dataclass
from typing import Any, Dict, List, Optional, Tuple


AIR_DENSITY_KG_M3 = 1.225
GRAVITY_MPS2 = 9.80665


@dataclass
class T1SBenchCalibration:
    """Physical HeeWing T1-S Ranger benchmark calibrated from bench measurement."""

    benchmark_auw_g: float = 750.0
    benchmark_cg_tip_le_mm: float = 62.0
    benchmark_cad_wing_g: float = 170.0
    benchmark_wing_cg_x_mm: float = 63.35
    print_mass_factor: float = 1.15
    battery_mass_g: float = 184.0
    battery_energy_wh: float = 22.94
    usable_dod: float = 0.80
    battery_length_mm: float = 73.0
    spar_x_from_le_mm: float = 45.0
    battery_nose_center_from_rod_mm: float = -203.0
    cabin_rail_max_slide_mm: float = 140.0
    h_tail_area_m2: float = 0.01725
    h_tail_span_m: float = 0.230
    tail_arm_m: float = 0.340
    cm_ac: float = -0.05
    cl_max_wing: float = 1.20
    cd0: float = 0.032
    oswald_e_wing: float = 0.80
    oswald_e_tail: float = 0.75
    prop_efficiency: float = 0.62
    avionics_watts: float = 10.0
    max_static_thrust_n: float = 10.2
    prop_pitch_speed_mps: float = 34.0
    nose_ballast_arm_from_rod_mm: float = 210.0

    def benchmark_wing_mass_g(self) -> float:
        """Returns actual printed wing mass on the benchmark build (g)."""
        return self.benchmark_cad_wing_g * self.print_mass_factor

    def fixed_non_wing_mass_g(self) -> float:
        """Returns fixed fuselage, tail, motors, ESCs, RX, and FPV mass (g)."""
        return self.benchmark_auw_g - self.battery_mass_g - self.benchmark_wing_mass_g()

    def fixed_moment_from_rod_gmm(self) -> float:
        """Back-solves fixed fuselage/avionics moment about the 45 mm spar rod (g*mm)."""
        inboard_sw = math.atan2(45.0 - 2.2 - 42.0 - 2.0, 87.5)
        bench_tip_le_x = 400.0 * math.tan(inboard_sw)
        bench_cg_root_le = self.benchmark_cg_tip_le_mm + bench_tip_le_x
        bench_cg_rod = bench_cg_root_le - self.spar_x_from_le_mm
        wing_cg_rod = self.benchmark_wing_cg_x_mm - self.spar_x_from_le_mm
        return (
            self.benchmark_auw_g * bench_cg_rod
            - self.battery_mass_g * self.battery_nose_center_from_rod_mm
            - self.benchmark_wing_mass_g() * wing_cg_rod
        )

    def to_dict(self) -> Dict[str, Any]:
        """Serializes calibration fields plus derived fixed mass/moment."""
        data = asdict(self)
        data["fixed_non_wing_mass_g"] = round(self.fixed_non_wing_mass_g(), 2)
        data["fixed_moment_from_rod_gmm"] = round(self.fixed_moment_from_rod_gmm(), 2)
        return data


@dataclass
class GeneratedWingSpec:
    """Geometric and mass properties extracted from a generated wing directory."""

    wing_id: str
    label: str
    wing_dir: str
    span_mm: float
    root_chord_mm: float
    tip_chord_mm: float
    wing_area_m2: float
    aspect_ratio: float
    cad_wing_mass_g: float
    cad_wing_cg_x_mm: float
    spar_x_from_le_mm: float
    inboard_sweep_deg: float
    sweep_kink_y_mm: Optional[float]
    outboard_sweep_deg: float
    tip_le_x_mm: float
    mac_mm: float
    x_le_mac_mm: float
    y_mac_mm: float
    mission_cruise_mps: float
    stl_detected: bool

    def to_dict(self) -> Dict[str, Any]:
        """Serializes wing geometry specification."""
        return asdict(self)


def _read_binary_stl_le_points(stl_path: str, half_span_mm: float) -> Optional[Dict[str, float]]:
    """Extracts inboard/outboard LE sweep and tip LE X from a binary wing_main.stl."""
    if not os.path.isfile(stl_path):
        return None
    with open(stl_path, "rb") as handle:
        header = handle.read(80)
        if header.lstrip().startswith(b"solid mock"):
            return None
        count_bytes = handle.read(4)
        if len(count_bytes) < 4:
            return None
        tri_count = struct.unpack("<I", count_bytes)[0]
        if tri_count <= 0 or tri_count > 2_000_000:
            return None

        # Bin Y stations into 10 mm slices to isolate clean LE X away from motor clamshell.
        bins: Dict[int, float] = {}
        for _ in range(tri_count):
            raw = handle.read(50)
            if len(raw) < 50:
                break
            vals = struct.unpack("<12fH", raw)
            for idx in (3, 6, 9):
                vx, vy = vals[idx], vals[idx + 1]
                if 0.0 <= vy <= half_span_mm + 1.0:
                    b = int(round(vy / 10.0)) * 10
                    if b not in bins or vx < bins[b]:
                        bins[b] = vx

    if not bins:
        return None

    inboard_pts = [(float(y), x) for y, x in sorted(bins.items()) if 10 <= y <= 60]
    outboard_pts = [(float(y), x) for y, x in sorted(bins.items()) if 130 <= y <= half_span_mm - 10]
    tip_bin = max(bins.keys())
    tip_le_x = float(bins[tip_bin])

    def fit_slope_deg(pts: List[Tuple[float, float]]) -> float:
        if len(pts) < 2:
            return -0.7857
        ym = sum(p[0] for p in pts) / len(pts)
        xm = sum(p[1] for p in pts) / len(pts)
        den = sum((p[0] - ym) ** 2 for p in pts)
        if den < 1e-9:
            return 0.0
        slope = sum((p[0] - ym) * (p[1] - xm) for p in pts) / den
        return math.degrees(math.atan(slope))

    in_deg = fit_slope_deg(inboard_pts)
    out_deg = fit_slope_deg(outboard_pts)
    has_kink = abs(out_deg - in_deg) > 2.5
    return {
        "inboard_sweep_deg": round(in_deg, 3),
        "outboard_sweep_deg": round(out_deg, 3),
        "sweep_kink_y_mm": 115.0 if has_kink else None,
        "tip_le_x_mm": round(tip_le_x, 2),
    }


def _integrate_mac(
    half_span_mm: float,
    root_chord_mm: float,
    tip_chord_mm: float,
    inboard_sweep_deg: float,
    sweep_kink_y_mm: Optional[float],
    outboard_sweep_deg: float,
) -> Tuple[float, float, float, float]:
    """Integrates MAC, X_LE_MAC, Y_MAC, and Tip LE X across 400 spanwise strips."""
    in_tan = math.tan(math.radians(inboard_sweep_deg))
    out_tan = math.tan(math.radians(outboard_sweep_deg))
    n = 400
    dy = half_span_mm / n
    area = 0.0
    int_c2 = 0.0
    int_xle_c = 0.0
    int_y_c2 = 0.0

    for i in range(n):
        y = (i + 0.5) * dy
        frac = y / half_span_mm
        c = root_chord_mm + frac * (tip_chord_mm - root_chord_mm)
        if sweep_kink_y_mm is not None and y > sweep_kink_y_mm:
            xle = sweep_kink_y_mm * in_tan + (y - sweep_kink_y_mm) * out_tan
        else:
            xle = y * in_tan
        area += c * dy
        int_c2 += c * c * dy
        int_xle_c += xle * c * dy
        int_y_c2 += y * c * c * dy

    mac = int_c2 / area
    x_le_mac = int_xle_c / area
    y_mac = int_y_c2 / int_c2
    if sweep_kink_y_mm is not None and half_span_mm > sweep_kink_y_mm:
        tip_le_x = sweep_kink_y_mm * in_tan + (half_span_mm - sweep_kink_y_mm) * out_tan
    else:
        tip_le_x = half_span_mm * in_tan
    return mac, x_le_mac, y_mac, tip_le_x


def _normalize_wing_dir(wing_dir: str) -> str:
    """Returns a portable POSIX path for a wing directory.

    Args:
        wing_dir: Path to a generated wing output directory.

    Returns:
        Repo-relative POSIX path when inside the repository, or the directory
        basename when outside it.
    """
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    abs_dir = os.path.abspath(wing_dir)
    try:
        if os.path.commonpath([repo_root, abs_dir]) == repo_root:
            return os.path.relpath(abs_dir, repo_root).replace("\\", "/")
    except ValueError:
        pass
    return os.path.basename(os.path.normpath(abs_dir))


def load_generated_wing(wing_dir: str, wing_id: Optional[str] = None, label: Optional[str] = None) -> GeneratedWingSpec:
    """Loads wing geometry and mass properties from a generated output folder."""
    report_path = os.path.join(wing_dir, "verification_report.json")
    if not os.path.isfile(report_path):
        raise FileNotFoundError(f"Missing verification_report.json in {wing_dir}")

    with open(report_path, "r", encoding="utf-8") as handle:
        report = json.load(handle)

    cad = report["cad_summary"]
    aero = report["aero_summary"]
    span_mm = float(cad["span_mm"])
    half_span_mm = 0.5 * span_mm
    root_chord_mm = float(cad["root_chord_mm"])
    tip_chord_mm = float(cad["tip_chord_mm"])
    cad_mass_g = float(cad["total_wing_mass_kg"]) * 1000.0
    cad_cg_x_mm = float(cad["center_of_gravity"][0])

    spar_x_mm = 45.0
    mount_path = os.path.join(wing_dir, "mount_interface.json")
    if os.path.isfile(mount_path):
        with open(mount_path, "r", encoding="utf-8") as handle:
            mount_data = json.load(handle)
        spar_x_mm = float(mount_data.get("spar_x_from_le", 45.0))

    stl_path = os.path.join(wing_dir, "right", "wing_main.stl")
    if not os.path.isfile(stl_path):
        stl_path = os.path.join(wing_dir, "wing_main.stl")

    stl_info = _read_binary_stl_le_points(stl_path, half_span_mm)
    if stl_info is not None:
        in_sw = float(stl_info["inboard_sweep_deg"])
        out_sw = float(stl_info["outboard_sweep_deg"])
        kink_y = stl_info["sweep_kink_y_mm"]
        stl_detected = True
    else:
        in_sw = -0.7857
        kink_y = aero.get("sweep_kink_y_mm")
        out_sw = float(aero.get("outboard_sweep_deg") if aero.get("outboard_sweep_deg") is not None else in_sw)
        stl_detected = False

    mac_mm, x_le_mac_mm, y_mac_mm, tip_le_x_mm = _integrate_mac(
        half_span_mm, root_chord_mm, tip_chord_mm, in_sw, kink_y, out_sw
    )

    resolved_id = wing_id or os.path.basename(os.path.normpath(wing_dir))
    resolved_label = label or resolved_id
    return GeneratedWingSpec(
        wing_id=resolved_id,
        label=resolved_label,
        wing_dir=_normalize_wing_dir(wing_dir),
        span_mm=round(span_mm, 1),
        root_chord_mm=round(root_chord_mm, 1),
        tip_chord_mm=round(tip_chord_mm, 1),
        wing_area_m2=float(aero["wing_area_m2"]),
        aspect_ratio=float(aero["aspect_ratio"]),
        cad_wing_mass_g=round(cad_mass_g, 1),
        cad_wing_cg_x_mm=round(cad_cg_x_mm, 2),
        spar_x_from_le_mm=round(spar_x_mm, 1),
        inboard_sweep_deg=round(in_sw, 2),
        sweep_kink_y_mm=kink_y,
        outboard_sweep_deg=round(out_sw, 2),
        tip_le_x_mm=round(tip_le_x_mm, 2),
        mac_mm=round(mac_mm, 2),
        x_le_mac_mm=round(x_le_mac_mm, 2),
        y_mac_mm=round(y_mac_mm, 2),
        mission_cruise_mps=float(report.get("mission_summary", {}).get("cruise_speed_mps", 16.0)),
        stl_detected=stl_detected,
    )


def _classify_stability(static_margin_pct: float, cg_pct_mac: float) -> str:
    """Returns concise stability verdict from static margin and CG % MAC."""
    if cg_pct_mac < 18.0:
        return "NOSE-HEAVY"
    if static_margin_pct >= 12.0:
        return "STABLE (OPTIMAL)"
    if static_margin_pct >= 8.0:
        return "STABLE (CRUISE)"
    if static_margin_pct >= 3.0:
        return "CAUTION (AFT)"
    return "UNSTABLE"


def evaluate_battery_slide(
    wing: GeneratedWingSpec,
    cal: T1SBenchCalibration,
    battery_slide_mm: float,
    nose_ballast_g: float = 0.0,
) -> Dict[str, Any]:
    """Evaluates trimmed flight performance and CG at a given battery strap offset."""
    m_fixed = cal.fixed_non_wing_mass_g()
    m_wing = wing.cad_wing_mass_g * cal.print_mass_factor
    m_batt = cal.battery_mass_g
    m_ballast = max(0.0, float(nose_ballast_g))
    auw_g = m_fixed + m_wing + m_batt + m_ballast
    auw_kg = auw_g / 1000.0
    weight_n = auw_kg * GRAVITY_MPS2

    x_batt_rod = cal.battery_nose_center_from_rod_mm + float(battery_slide_mm)
    wing_cg_rod = wing.cad_wing_cg_x_mm - wing.spar_x_from_le_mm
    total_mom_gmm = (
        cal.fixed_moment_from_rod_gmm()
        + m_batt * x_batt_rod
        + m_wing * wing_cg_rod
        - m_ballast * cal.nose_ballast_arm_from_rod_mm
    )
    x_cg_root_le_mm = wing.spar_x_from_le_mm + total_mom_gmm / auw_g
    cg_pct_mac = ((x_cg_root_le_mm - wing.x_le_mac_mm) / wing.mac_mm) * 100.0

    area_m2 = wing.wing_area_m2
    mac_m = wing.mac_mm / 1000.0
    ar = wing.aspect_ratio
    ar_h = (cal.h_tail_span_m ** 2) / cal.h_tail_area_m2
    vh = (cal.h_tail_area_m2 * cal.tail_arm_m) / (area_m2 * mac_m)
    np_pct_mac = min(52.0, max(34.0, 25.0 + 55.0 * vh))
    sm_pct = np_pct_mac - cg_pct_mac

    # Longitudinal trim balance: Lw + Lt = W, Lt = (Lw * dx_cg_ac + M_ac) / l_tail.
    x_ac_root_le_m = (wing.x_le_mac_mm / 1000.0) + 0.25 * mac_m
    dx_cg_ac = (x_cg_root_le_mm / 1000.0) - x_ac_root_le_m
    l_tail = max(0.15, cal.tail_arm_m - dx_cg_ac)

    k_stall = (dx_cg_ac + (cal.cm_ac / cal.cl_max_wing) * mac_m) / l_tail
    lw_ratio_stall = max(0.75, 1.0 / max(0.25, 1.0 + k_stall))
    v_stall = math.sqrt((2.0 * weight_n * lw_ratio_stall) / (AIR_DENSITY_KG_M3 * area_m2 * cal.cl_max_wing))

    def perf_at_speed(speed_mps: float) -> Tuple[float, float, float, float]:
        q = 0.5 * AIR_DENSITY_KG_M3 * speed_mps * speed_mps
        m_ac = q * area_m2 * mac_m * cal.cm_ac
        lw = (weight_n - m_ac / l_tail) / (1.0 + dx_cg_ac / l_tail)
        lt = weight_n - lw
        cl_w = lw / (q * area_m2)
        cl_h = lt / (q * cal.h_tail_area_m2)
        cd_ind_w = (cl_w ** 2) / (math.pi * ar * cal.oswald_e_wing)
        cd_ind_h = (cal.h_tail_area_m2 / area_m2) * (cl_h ** 2) / (math.pi * ar_h * cal.oswald_e_tail)
        cd_trim_prof = 0.004 * abs(cl_h) * (cal.h_tail_area_m2 / area_m2)
        cd_tot = cal.cd0 + cd_ind_w + cd_ind_h + cd_trim_prof
        drag = q * area_m2 * cd_tot
        ld = weight_n / max(drag, 1e-6)
        p_elec = (drag * speed_mps) / cal.prop_efficiency + cal.avionics_watts
        elev_deg = -cl_h / 0.045
        return ld, p_elec, lt, elev_deg

    best_ld = 0.0
    best_v = max(v_stall * 1.25, 12.0)
    best_p = 30.0
    best_lt = 0.0
    best_elev = 0.0
    for iv in range(90, 260, 2):
        v = iv / 10.0
        if v < v_stall * 1.15:
            continue
        ld, p_elec, lt, elev_deg = perf_at_speed(v)
        if ld > best_ld:
            best_ld = ld
            best_v = v
            best_p = p_elec
            best_lt = lt
            best_elev = elev_deg

    usable_wh = cal.battery_energy_wh * cal.usable_dod
    endurance_min = (usable_wh / best_p) * 60.0
    range_km = (best_v * endurance_min * 60.0) / 1000.0

    m_v = max(v_stall * 1.2, wing.mission_cruise_mps)
    _, m_p, _, _ = perf_at_speed(m_v)
    m_endur = (usable_wh / m_p) * 60.0

    v_climb = max(v_stall * 1.35, 11.5)
    t_avail = cal.max_static_thrust_n * max(0.15, 1.0 - 0.72 * (v_climb / cal.prop_pitch_speed_mps))
    q_cl = 0.5 * AIR_DENSITY_KG_M3 * v_climb * v_climb
    cl_cl = weight_n / (q_cl * area_m2)
    drag_cl = q_cl * area_m2 * (cal.cd0 + (cl_cl ** 2) / (math.pi * ar * cal.oswald_e_wing))
    max_climb_mps = max(0.0, (t_avail - drag_cl) * v_climb / weight_n)

    # Fingertip balance mark: on cranked wings, measure from inboard/kink LE; on straight wings, from tip LE.
    if wing.sweep_kink_y_mm is not None and wing.outboard_sweep_deg > 5.0:
        fingertip_ref = "from inboard/kink LE"
        fingertip_mm = x_cg_root_le_mm
    else:
        fingertip_ref = "from wingtip LE"
        fingertip_mm = x_cg_root_le_mm - wing.tip_le_x_mm

    return {
        "battery_slide_mm": round(float(battery_slide_mm), 1),
        "auw_g": round(auw_g, 1),
        "wing_loading_g_dm2": round(auw_g / (area_m2 * 100.0), 1),
        "x_cg_root_le_mm": round(x_cg_root_le_mm, 1),
        "cg_pct_mac": round(cg_pct_mac, 1),
        "neutral_point_pct_mac": round(np_pct_mac, 1),
        "static_margin_pct": round(sm_pct, 1),
        "stability_verdict": _classify_stability(sm_pct, cg_pct_mac),
        "fingertip_ref_label": fingertip_ref,
        "fingertip_check_mm": round(fingertip_mm, 1),
        "trimmed_stall_speed_mps": round(v_stall, 2),
        "best_cruise_speed_mps": round(best_v, 1),
        "trimmed_ld": round(best_ld, 2),
        "best_cruise_power_w": round(best_p, 1),
        "endurance_min": round(endurance_min, 1),
        "range_km": round(range_km, 1),
        "mission_cruise_mps": round(m_v, 1),
        "mission_power_w": round(m_p, 1),
        "mission_endurance_min": round(m_endur, 1),
        "max_climb_mps": round(max_climb_mps, 1),
        "static_twr": round(cal.max_static_thrust_n / weight_n, 2),
        "tail_lift_n": round(best_lt, 2),
        "elevator_trim_deg": round(best_elev, 1),
    }


def _solve_slide_for_target_pct_mac(
    wing: GeneratedWingSpec, cal: T1SBenchCalibration, target_pct_mac: float
) -> Tuple[float, float]:
    """Solves exact battery slide (mm) for target % MAC, plus nose ballast if < 0."""
    m_fixed = cal.fixed_non_wing_mass_g()
    m_wing = wing.cad_wing_mass_g * cal.print_mass_factor
    m_batt = cal.battery_mass_g
    auw_g = m_fixed + m_wing + m_batt

    target_x_root_le = wing.x_le_mac_mm + (target_pct_mac / 100.0) * wing.mac_mm
    target_x_rod = target_x_root_le - wing.spar_x_from_le_mm
    wing_cg_rod = wing.cad_wing_cg_x_mm - wing.spar_x_from_le_mm

    needed_batt_rod = (
        auw_g * target_x_rod - cal.fixed_moment_from_rod_gmm() - m_wing * wing_cg_rod
    ) / m_batt
    raw_slide = needed_batt_rod - cal.battery_nose_center_from_rod_mm
    if raw_slide >= 0.0:
        return min(cal.cabin_rail_max_slide_mm, round(raw_slide, 1)), 0.0

    # Even at 0 mm nose stop, CG is aft of target -> compute nose ballast needed.
    eval_nose = evaluate_battery_slide(wing, cal, 0.0)
    dx_mm = eval_nose["x_cg_root_le_mm"] - target_x_root_le
    arm = cal.nose_ballast_arm_from_rod_mm + (target_x_root_le - wing.spar_x_from_le_mm)
    ballast_g = max(0.0, (auw_g * dx_mm) / max(100.0, arm))
    return 0.0, round(ballast_g, 0)


def analyze_wing(
    wing_dir: str,
    calibration: Optional[T1SBenchCalibration] = None,
    wing_id: Optional[str] = None,
    label: Optional[str] = None,
) -> Dict[str, Any]:
    """Runs full calibrated flight performance and battery-strap analysis on a wing dir."""
    cal = calibration or T1SBenchCalibration()
    wing = load_generated_wing(wing_dir, wing_id=wing_id, label=label)

    sweep = [
        evaluate_battery_slide(wing, cal, float(s))
        for s in range(0, int(cal.cabin_rail_max_slide_mm) + 1, 5)
    ]

    maiden_slide, req_ballast_g = _solve_slide_for_target_pct_mac(wing, cal, 25.0)
    maiden_pt = evaluate_battery_slide(wing, cal, maiden_slide)

    # Optimal cruise: highest endurance with SM >= 12% and CG <= 28.5% MAC.
    opt_candidates = [
        pt for pt in sweep if pt["static_margin_pct"] >= 12.0 and pt["cg_pct_mac"] <= 28.5
    ]
    optimal_pt = max(opt_candidates, key=lambda p: p["endurance_min"]) if opt_candidates else maiden_pt

    # Hard aft limit: SM >= 8.0%.
    aft_candidates = [pt for pt in sweep if pt["static_margin_pct"] >= 8.0]
    aft_limit_pt = aft_candidates[-1] if aft_candidates else sweep[0]

    return {
        "wing": wing.to_dict(),
        "calibration": cal.to_dict(),
        "strap_recommendations": {
            "maiden_25_mac": {
                "battery_slide_mm": maiden_slide,
                "required_nose_ballast_g": req_ballast_g,
                "metrics": maiden_pt,
            },
            "optimal_cruise": {
                "battery_slide_mm": optimal_pt["battery_slide_mm"],
                "metrics": optimal_pt,
            },
            "aft_limit": {
                "battery_slide_mm": aft_limit_pt["battery_slide_mm"],
                "metrics": aft_limit_pt,
            },
        },
        "battery_sweep": sweep,
    }


def format_text_report(analysis: Dict[str, Any]) -> str:
    """Formats a human-readable terminal report for a generated wing."""
    w = analysis["wing"]
    rec = analysis["strap_recommendations"]
    m25 = rec["maiden_25_mac"]
    opt = rec["optimal_cruise"]
    aft = rec["aft_limit"]
    m_pt = m25["metrics"]

    lines = [
        "=" * 76,
        f"DAEDALUS THREAD FLIGHT PERFORMANCE & BATTERY STRAP CHECKER: {w['label']}",
        "=" * 76,
        f"Wing Planform : {w['span_mm']} mm span | {w['root_chord_mm']}/{w['tip_chord_mm']} mm chord | "
        f"AR {w['aspect_ratio']} | Area {w['wing_area_m2']} m^2",
        f"Sweep Profile : inboard {w['inboard_sweep_deg']} deg, kink {w['sweep_kink_y_mm']} mm, "
        f"outboard {w['outboard_sweep_deg']} deg (Tip LE {w['tip_le_x_mm']:+.1f} mm)",
        f"Calibrated AUW: {m_pt['auw_g']:.0f} g (Wing {w['cad_wing_mass_g']} g CAD -> "
        f"{w['cad_wing_mass_g'] * analysis['calibration']['print_mass_factor']:.0f} g real, Wing Loading {m_pt['wing_loading_g_dm2']} g/dm^2)",
        "-" * 76,
        "WHERE TO STRAP THE 4S 1550 mAh BATTERY (measured aft from front nose stop):",
    ]
    if m25["required_nose_ballast_g"] > 0:
        lines.append(
            f"  [!] Even at 0 mm (nose stop), CG is {m_pt['cg_pct_mac']}% MAC (SM {m_pt['static_margin_pct']:+.1f}%). "
            f"Add {m25['required_nose_ballast_g']:.0f} g at nose tip to reach 25% MAC."
        )
    else:
        lines.append(
            f"  * Maiden Target (25% MAC) : Strap front edge +{m25['battery_slide_mm']:.1f} mm aft of nose stop "
            f"(SM {m_pt['static_margin_pct']:+.1f}%, check {m_pt['fingertip_check_mm']:.1f} mm {m_pt['fingertip_ref_label']})"
        )
        lines.append(
            f"  * Optimal Cruise          : Strap front edge +{opt['battery_slide_mm']:.1f} mm aft of nose stop "
            f"(SM {opt['metrics']['static_margin_pct']:+.1f}%, L/D {opt['metrics']['trimmed_ld']}, {opt['metrics']['endurance_min']} min)"
        )
        lines.append(
            f"  * Hard Aft Limit (8% SM)  : Do not exceed +{aft['battery_slide_mm']:.1f} mm aft of nose stop"
        )

    lines.extend([
        "-" * 76,
        "HOW MOVING THE BATTERY CHANGES FLIGHT PERFORMANCE:",
        "Slide(mm) | CG(%MAC) | SM(%)  | Stall(m/s) | Best(m/s) | L/D   | Endur(m) | ElevTrim",
        "-" * 76,
    ])
    for pt in analysis["battery_sweep"]:
        if pt["battery_slide_mm"] in (0.0, 10.0, 25.0, 40.0, 60.0, 80.0, 100.0):
            lines.append(
                f"{pt['battery_slide_mm']:8.0f}  | {pt['cg_pct_mac']:7.1f}% | {pt['static_margin_pct']:+5.1f}% | "
                f"{pt['trimmed_stall_speed_mps']:10.2f} | {pt['best_cruise_speed_mps']:9.1f} | "
                f"{pt['trimmed_ld']:5.2f} | {pt['endurance_min']:8.1f} | {pt['elevator_trim_deg']:+6.1f} deg"
            )
    lines.append("=" * 76)
    return "\n".join(lines)


def discover_generated_wings(repo_root: str) -> List[Tuple[str, str, str]]:
    """Returns (wing_id, label, dir_path) for all generated wings in output/."""
    candidates: List[Tuple[str, str, str]] = []
    run_dir = os.path.join(repo_root, "output", "phase1_run")
    if os.path.isfile(os.path.join(run_dir, "verification_report.json")):
        candidates.append(("phase1-run", "Phase 1 Default (output/phase1_run)", run_dir))

    wings_root = os.path.join(repo_root, "output", "phase1_wings")
    if os.path.isdir(wings_root):
        for entry in sorted(os.listdir(wings_root)):
            sub = os.path.join(wings_root, entry)
            if os.path.isfile(os.path.join(sub, "verification_report.json")):
                candidates.append((entry, f"Profile: {entry}", sub))
    return candidates


def main() -> int:
    """CLI entry point for analyzing generated wings and exporting web JSON."""
    parser = argparse.ArgumentParser(description="Daedalus Thread Calibrated Flight Performance Checker")
    parser.add_argument("wing_dir", nargs="?", default=None, help="Generated wing directory (e.g. output/phase1_run)")
    parser.add_argument("--all", action="store_true", help="Analyze all generated wings in output/")
    parser.add_argument("--export-web", action="store_true", help="Write web/daedalus-thread/public/data/flight_performance.json")
    parser.add_argument("--bench-auw-g", type=float, default=750.0, help="Measured AUW on original printed wing (g)")
    args = parser.parse_args()

    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    cal = T1SBenchCalibration(benchmark_auw_g=args.bench_auw_g)

    targets: List[Tuple[str, str, str]] = []
    if args.all or args.wing_dir is None:
        targets = discover_generated_wings(repo_root)
    else:
        targets = [(os.path.basename(os.path.normpath(args.wing_dir)), args.wing_dir, args.wing_dir)]

    analyses = []
    for wid, label, wdir in targets:
        res = analyze_wing(wdir, calibration=cal, wing_id=wid, label=label)
        out_json = os.path.join(wdir, "flight_performance.json")
        with open(out_json, "w", encoding="utf-8") as handle:
            json.dump(res, handle, indent=2)
        print(format_text_report(res))
        analyses.append(res)

    if args.export_web:
        web_json = os.path.join(repo_root, "web", "daedalus-thread", "public", "data", "flight_performance.json")
        os.makedirs(os.path.dirname(web_json), exist_ok=True)
        with open(web_json, "w", encoding="utf-8") as handle:
            json.dump({"calibration": cal.to_dict(), "wings": analyses}, handle, indent=2)
        print(f"Exported web performance manifest -> {web_json}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
