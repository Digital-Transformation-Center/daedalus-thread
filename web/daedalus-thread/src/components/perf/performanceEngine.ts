/**
 * Calibrated HeeWing T1-S Ranger trimmed aerodynamic and battery-strap solver.
 * Mirrors middleware/flight_performance.py for live interactive browser updates.
 */

export interface WingSpec {
  wing_id: string;
  label: string;
  span_mm: number;
  root_chord_mm: number;
  tip_chord_mm: number;
  wing_area_m2: number;
  aspect_ratio: number;
  cad_wing_mass_g: number;
  cad_wing_cg_x_mm: number;
  spar_x_from_le_mm: number;
  inboard_sweep_deg: number;
  sweep_kink_y_mm: number | null;
  outboard_sweep_deg: number;
  tip_le_x_mm: number;
  mac_mm: number;
  x_le_mac_mm: number;
  y_mac_mm: number;
  mission_cruise_mps: number;
}

export interface CalibrationParams {
  benchmark_auw_g: number;
  benchmark_cg_tip_le_mm: number;
  benchmark_cad_wing_g: number;
  benchmark_wing_cg_x_mm: number;
  print_mass_factor: number;
  battery_mass_g: number;
  battery_energy_wh: number;
  usable_dod: number;
  battery_length_mm: number;
  spar_x_from_le_mm: number;
  battery_nose_center_from_rod_mm: number;
  cabin_rail_max_slide_mm: number;
  h_tail_area_m2: number;
  h_tail_span_m: number;
  tail_arm_m: number;
  cm_ac: number;
  cl_max_wing: number;
  cd0: number;
  oswald_e_wing: number;
  oswald_e_tail: number;
  prop_efficiency: number;
  avionics_watts: number;
  max_static_thrust_n: number;
  prop_pitch_speed_mps: number;
  nose_ballast_arm_from_rod_mm: number;
}

export interface PerfPoint {
  battery_slide_mm: number;
  auw_g: number;
  wing_loading_g_dm2: number;
  x_cg_root_le_mm: number;
  cg_pct_mac: number;
  neutral_point_pct_mac: number;
  static_margin_pct: number;
  stability_verdict: string;
  fingertip_ref_label: string;
  fingertip_check_mm: number;
  trimmed_stall_speed_mps: number;
  best_cruise_speed_mps: number;
  trimmed_ld: number;
  best_cruise_power_w: number;
  endurance_min: number;
  range_km: number;
  max_climb_mps: number;
  static_twr: number;
  tail_lift_n: number;
  elevator_trim_deg: number;
}

const AIR_DENSITY = 1.225;
const GRAVITY = 9.80665;

/** Computes fixed non-wing mass and moment from the 750 g benchmark measurement. */
export function computeFixedBenchmark(cal: CalibrationParams): {
  fixedMassG: number;
  fixedMomentGmm: number;
} {
  const benchWingG = cal.benchmark_cad_wing_g * cal.print_mass_factor;
  const fixedMassG = cal.benchmark_auw_g - cal.battery_mass_g - benchWingG;
  const inboardSw = Math.atan2(45.0 - 2.2 - 42.0 - 2.0, 87.5);
  const benchTipLeX = 400.0 * Math.tan(inboardSw);
  const benchCgRootLe = cal.benchmark_cg_tip_le_mm + benchTipLeX;
  const benchCgRod = benchCgRootLe - cal.spar_x_from_le_mm;
  const wingCgRod = cal.benchmark_wing_cg_x_mm - cal.spar_x_from_le_mm;
  const fixedMomentGmm =
    cal.benchmark_auw_g * benchCgRod -
    cal.battery_mass_g * cal.battery_nose_center_from_rod_mm -
    benchWingG * wingCgRod;
  return { fixedMassG, fixedMomentGmm };
}

function classifyStability(smPct: number, cgPct: number): string {
  if (cgPct < 18) return 'NOSE-HEAVY';
  if (smPct >= 12) return 'STABLE (OPTIMAL)';
  if (smPct >= 8) return 'STABLE (CRUISE)';
  if (smPct >= 3) return 'CAUTION (AFT)';
  return 'UNSTABLE';
}

/** Evaluates trimmed aerodynamic flight performance at a given battery strap offset. */
export function evaluateBatterySlide(
  wing: WingSpec,
  cal: CalibrationParams,
  batterySlideMm: number,
  noseBallastG = 0
): PerfPoint {
  const { fixedMassG, fixedMomentGmm } = computeFixedBenchmark(cal);
  const mWing = wing.cad_wing_mass_g * cal.print_mass_factor;
  const mBatt = cal.battery_mass_g;
  const mBallast = Math.max(0, noseBallastG);
  const auwG = fixedMassG + mWing + mBatt + mBallast;
  const auwKg = auwG / 1000;
  const weightN = auwKg * GRAVITY;

  const xBattRod = cal.battery_nose_center_from_rod_mm + batterySlideMm;
  const wingCgRod = wing.cad_wing_cg_x_mm - wing.spar_x_from_le_mm;
  const totalMomGmm =
    fixedMomentGmm +
    mBatt * xBattRod +
    mWing * wingCgRod -
    mBallast * cal.nose_ballast_arm_from_rod_mm;
  const xCgRootLeMm = wing.spar_x_from_le_mm + totalMomGmm / auwG;
  const cgPctMac = ((xCgRootLeMm - wing.x_le_mac_mm) / wing.mac_mm) * 100;

  const areaM2 = wing.wing_area_m2;
  const macM = wing.mac_mm / 1000;
  const ar = wing.aspect_ratio;
  const arH = (cal.h_tail_span_m * cal.h_tail_span_m) / cal.h_tail_area_m2;
  const vh = (cal.h_tail_area_m2 * cal.tail_arm_m) / (areaM2 * macM);
  const npPctMac = Math.min(52, Math.max(34, 25 + 55 * vh));
  const smPct = npPctMac - cgPctMac;

  const xAcRootLeM = wing.x_le_mac_mm / 1000 + 0.25 * macM;
  const dxCgAc = xCgRootLeMm / 1000 - xAcRootLeM;
  const lTail = Math.max(0.15, cal.tail_arm_m - dxCgAc);

  const kStall = (dxCgAc + (cal.cm_ac / cal.cl_max_wing) * macM) / lTail;
  const lwRatioStall = Math.max(0.75, 1 / Math.max(0.25, 1 + kStall));
  const vStall = Math.sqrt(
    (2 * weightN * lwRatioStall) / (AIR_DENSITY * areaM2 * cal.cl_max_wing)
  );

  const perfAtSpeed = (speedMps: number) => {
    const q = 0.5 * AIR_DENSITY * speedMps * speedMps;
    const mAc = q * areaM2 * macM * cal.cm_ac;
    const lw = (weightN - mAc / lTail) / (1 + dxCgAc / lTail);
    const lt = weightN - lw;
    const clW = lw / (q * areaM2);
    const clH = lt / (q * cal.h_tail_area_m2);
    const cdIndW = (clW * clW) / (Math.PI * ar * cal.oswald_e_wing);
    const cdIndH =
      (cal.h_tail_area_m2 / areaM2) *
      ((clH * clH) / (Math.PI * arH * cal.oswald_e_tail));
    const cdTrimProf = 0.004 * Math.abs(clH) * (cal.h_tail_area_m2 / areaM2);
    const cdTot = cal.cd0 + cdIndW + cdIndH + cdTrimProf;
    const drag = q * areaM2 * cdTot;
    const ld = weightN / Math.max(drag, 1e-6);
    const pElec = (drag * speedMps) / cal.prop_efficiency + cal.avionics_watts;
    const elevDeg = -clH / 0.045;
    return { ld, pElec, lt, elevDeg };
  };

  let bestLd = 0;
  let bestV = Math.max(vStall * 1.25, 12);
  let bestP = 30;
  let bestLt = 0;
  let bestElev = 0;
  for (let iv = 90; iv < 260; iv += 2) {
    const v = iv / 10;
    if (v < vStall * 1.15) continue;
    const r = perfAtSpeed(v);
    if (r.ld > bestLd) {
      bestLd = r.ld;
      bestV = v;
      bestP = r.pElec;
      bestLt = r.lt;
      bestElev = r.elevDeg;
    }
  }

  const usableWh = cal.battery_energy_wh * cal.usable_dod;
  const enduranceMin = (usableWh / bestP) * 60;
  const rangeKm = (bestV * enduranceMin * 60) / 1000;

  const vClimb = Math.max(vStall * 1.35, 11.5);
  const tAvail =
    cal.max_static_thrust_n *
    Math.max(0.15, 1 - 0.72 * (vClimb / cal.prop_pitch_speed_mps));
  const qCl = 0.5 * AIR_DENSITY * vClimb * vClimb;
  const clCl = weightN / (qCl * areaM2);
  const dragCl =
    qCl * areaM2 * (cal.cd0 + (clCl * clCl) / (Math.PI * ar * cal.oswald_e_wing));
  const maxClimbMps = Math.max(0, ((tAvail - dragCl) * vClimb) / weightN);

  const isCranked = wing.sweep_kink_y_mm !== null && wing.outboard_sweep_deg > 5;
  return {
    battery_slide_mm: batterySlideMm,
    auw_g: auwG,
    wing_loading_g_dm2: auwG / (areaM2 * 100),
    x_cg_root_le_mm: xCgRootLeMm,
    cg_pct_mac: cgPctMac,
    neutral_point_pct_mac: npPctMac,
    static_margin_pct: smPct,
    stability_verdict: classifyStability(smPct, cgPctMac),
    fingertip_ref_label: isCranked ? 'from inboard/kink LE' : 'from wingtip LE',
    fingertip_check_mm: isCranked ? xCgRootLeMm : xCgRootLeMm - wing.tip_le_x_mm,
    trimmed_stall_speed_mps: vStall,
    best_cruise_speed_mps: bestV,
    trimmed_ld: bestLd,
    best_cruise_power_w: bestP,
    endurance_min: enduranceMin,
    range_km: rangeKm,
    max_climb_mps: maxClimbMps,
    static_twr: cal.max_static_thrust_n / weightN,
    tail_lift_n: bestLt,
    elevator_trim_deg: bestElev,
  };
}

/** Solves exact battery slide (mm) for a target % MAC and optional nose ballast. */
export function solveSlideForTargetMac(
  wing: WingSpec,
  cal: CalibrationParams,
  targetPctMac: number
): { slideMm: number; requiredBallastG: number } {
  const { fixedMassG, fixedMomentGmm } = computeFixedBenchmark(cal);
  const mWing = wing.cad_wing_mass_g * cal.print_mass_factor;
  const mBatt = cal.battery_mass_g;
  const auwG = fixedMassG + mWing + mBatt;

  const targetXRootLe = wing.x_le_mac_mm + (targetPctMac / 100) * wing.mac_mm;
  const targetXRod = targetXRootLe - wing.spar_x_from_le_mm;
  const wingCgRod = wing.cad_wing_cg_x_mm - wing.spar_x_from_le_mm;

  const neededBattRod =
    (auwG * targetXRod - fixedMomentGmm - mWing * wingCgRod) / mBatt;
  const rawSlide = neededBattRod - cal.battery_nose_center_from_rod_mm;
  if (rawSlide >= 0) {
    return {
      slideMm: Math.min(cal.cabin_rail_max_slide_mm, Math.round(rawSlide * 10) / 10),
      requiredBallastG: 0,
    };
  }
  const atNose = evaluateBatterySlide(wing, cal, 0, 0);
  const dxMm = atNose.x_cg_root_le_mm - targetXRootLe;
  const arm = cal.nose_ballast_arm_from_rod_mm + (targetXRootLe - wing.spar_x_from_le_mm);
  return {
    slideMm: 0,
    requiredBallastG: Math.max(0, Math.round((auwG * dxMm) / Math.max(100, arm))),
  };
}
