/**
 * COTS HeeWing T1-S Ranger airframe specifications, Phase 1 wing presets,
 * and analytical aerodynamic + inertial model synthesis.
 */

export interface WingConfig {
  id: string;
  name: string;
  description: string;
  spanMm: number;
  aspectRatio: number;
  taperRatio: number;
  inboardSweepDeg: number;
  sweepKinkYMm: number | null;
  outboardSweepDeg: number;
  dihedralDeg: number;
  wingMassKg: number;
  noseBallastG: number;
  batterySlideMm: number;
  cgOverridePctMac?: number;
}

export interface AeroModel {
  config: WingConfig;
  spanM: number;
  halfSpanM: number;
  rootChordM: number;
  tipChordM: number;
  wingAreaM2: number;
  macM: number;
  yMacM: number;
  xLeMacM: number;
  xWingCgM: number;
  totalMassKg: number;
  xCgFromRootLeM: number;
  cgPctMac: number;
  neutralPointPctMac: number;
  staticMargin: number;
  vh: number;
  vv: number;
  ixx: number;
  iyy: number;
  izz: number;
  cl0: number;
  clAlpha: number;
  clMax: number;
  cd0: number;
  oswaldE: number;
  stallSpeedMps: number;
  cruiseSpeedMps: number;
  cmTrim: number;
  cmDe: number;
  cmq: number;
  clDa: number;
  clp: number;
  clBeta: number;
  cnBeta: number;
  cnr: number;
  cyBeta: number;
}

/** Fixed COTS HeeWing T1-S Ranger dimensions, propulsion, and mass allocation. */
export const T1S_PLATFORM = {
  fuselageLengthM: 0.715,
  podLengthM: 0.26,
  podWidthM: 0.062,
  podHeightM: 0.066,
  wingMountXFromNoseM: 0.215,
  sparXFromRootLeM: 0.045,
  tailArmM: 0.34,
  hTailSpanM: 0.23,
  hTailChordM: 0.075,
  hTailAreaM2: 0.01725,
  vTailHeightM: 0.115,
  vTailChordM: 0.085,
  vTailAreaM2: 0.00978,
  motorSpanYM: 0.0875,
  maxStaticThrustPerMotorN: 5.1,
  propPitchSpeedMps: 34.0,
  cotsBaseMassKg: 0.22,
  payloadMassKg: 0.08,
  batteryMassKg: 0.184,
  batteryEnergyWh: 22.94,
  batteryVoltageV: 14.8,
  motorsMassKg: 0.065,
  // Calibrated from physical T1-S + printed wing CG check (62 mm behind tip LE on -0.79 deg wing).
  xFuseFromRodM: 0.0167,
  xMotorsFromRootLeM: 0.005,
  noseBallastArmFromRodM: 0.21,
} as const;

export const AIR_DENSITY_KG_M3 = 1.225;
export const GRAVITY_MPS2 = 9.80665;

/** Five swappable wing presets for the HeeWing T1-S Ranger. */
export const WING_PRESETS: WingConfig[] = [
  {
    id: 'icarus-baseline-cranked',
    name: 'Phase 1 Baseline (+15 deg Cranked)',
    description: '800 mm cranked-sweep LW-PLA wing. Fixed 45 mm spar, naturally balanced at ~24% MAC.',
    spanMm: 800,
    aspectRatio: 5.0,
    taperRatio: 0.65,
    inboardSweepDeg: -0.7857,
    sweepKinkYMm: 115,
    outboardSweepDeg: 15.0,
    dihedralDeg: 2.0,
    wingMassKg: 0.17,
    noseBallastG: 0,
    batterySlideMm: 0,
  },
  {
    id: 'icarus-baseline-legacy',
    name: 'Phase 1 Original (-0.8 deg, Tail-Heavy)',
    description: 'Un-swept 800 mm wing. Demonstrates tail-heavy (~36% MAC) divergence unless nose ballast is added.',
    spanMm: 800,
    aspectRatio: 5.0,
    taperRatio: 0.65,
    inboardSweepDeg: -0.7857,
    sweepKinkYMm: null,
    outboardSweepDeg: -0.7857,
    dihedralDeg: 2.0,
    wingMassKg: 0.17,
    noseBallastG: 0,
    batterySlideMm: 0,
  },
  {
    id: 'icarus-compact',
    name: 'Phase 1 Compact (+15 deg)',
    description: '730 mm high-speed planform (AR 4.6). Snappier roll rate, higher stall speed.',
    spanMm: 730,
    aspectRatio: 4.6,
    taperRatio: 0.65,
    inboardSweepDeg: -0.7857,
    sweepKinkYMm: 115,
    outboardSweepDeg: 15.0,
    dihedralDeg: 2.0,
    wingMassKg: 0.155,
    noseBallastG: 0,
    batterySlideMm: 0,
  },
  {
    id: 'icarus-endurance',
    name: 'Phase 1 Endurance (+15 deg)',
    description: '1000 mm long-span wing (AR 6.0). Higher L/D glide ratio, lower stall speed, heavier roll inertia.',
    spanMm: 1000,
    aspectRatio: 6.0,
    taperRatio: 0.65,
    inboardSweepDeg: -0.7857,
    sweepKinkYMm: 115,
    outboardSweepDeg: 15.0,
    dihedralDeg: 2.5,
    wingMassKg: 0.221,
    noseBallastG: 0,
    batterySlideMm: 0,
  },
  {
    id: 't1s-stock-epp',
    name: 'Stock HeeWing T1-S EPP Wing',
    description: 'Factory 730 mm molded EPP foam wing (~85 g) balanced at 25% MAC.',
    spanMm: 730,
    aspectRatio: 5.6,
    taperRatio: 0.72,
    inboardSweepDeg: 2.5,
    sweepKinkYMm: null,
    outboardSweepDeg: 2.5,
    dihedralDeg: 2.0,
    wingMassKg: 0.085,
    noseBallastG: 0,
    batterySlideMm: 0,
    cgOverridePctMac: 25.0,
  },
];

/**
 * Returns local leading-edge X (m) aft of root LE at spanwise station yM.
 */
export function getWingLeXM(cfg: WingConfig, yM: number): number {
  const inRad = (cfg.inboardSweepDeg * Math.PI) / 180;
  if (cfg.sweepKinkYMm === null || cfg.sweepKinkYMm <= 0) {
    return yM * Math.tan(inRad);
  }
  const kinkM = cfg.sweepKinkYMm / 1000;
  if (yM <= kinkM) {
    return yM * Math.tan(inRad);
  }
  const outRad = (cfg.outboardSweepDeg * Math.PI) / 180;
  return kinkM * Math.tan(inRad) + (yM - kinkM) * Math.tan(outRad);
}

/**
 * Computes the complete aerodynamic, mass, CG, and inertia model for a wing configuration.
 */
export function computeAeroModel(cfg: WingConfig): AeroModel {
  const spanM = cfg.spanMm / 1000;
  const halfSpanM = spanM * 0.5;
  const wingAreaM2 = (spanM * spanM) / cfg.aspectRatio;
  const rootChordM = (2 * wingAreaM2) / (spanM * (1 + cfg.taperRatio));
  const tipChordM = rootChordM * cfg.taperRatio;

  // Strip-integrate MAC, aerodynamic center X, and wing solid CG along half-span.
  const nStrips = 200;
  const dy = halfSpanM / nStrips;
  let areaHalf = 0;
  let intC2 = 0;
  let intXleC = 0;
  let intYC2 = 0;
  let intVol = 0;
  let intXVol = 0;

  for (let i = 0; i < nStrips; i += 1) {
    const y = (i + 0.5) * dy;
    const frac = y / halfSpanM;
    const c = rootChordM + frac * (tipChordM - rootChordM);
    const xle = getWingLeXM(cfg, y);
    areaHalf += c * dy;
    intC2 += c * c * dy;
    intXleC += xle * c * dy;
    intYC2 += y * c * c * dy;
    const v = c * c * dy;
    intVol += v;
    intXVol += (xle + 0.405 * c) * v;
  }

  const macM = intC2 / areaHalf;
  const xLeMacM = intXleC / areaHalf;
  const yMacM = intYC2 / intC2;
  const xWingCgM = intXVol / intVol;

  const fuseNonWingMass = T1S_PLATFORM.cotsBaseMassKg + T1S_PLATFORM.payloadMassKg + T1S_PLATFORM.batteryMassKg;
  const ballastKg = Math.max(0, cfg.noseBallastG) / 1000;
  const totalMassKg = fuseNonWingMass + T1S_PLATFORM.motorsMassKg + cfg.wingMassKg + ballastKg;

  // Fuselage/battery CG relative to the 45 mm spar rod, adjusted by battery slide and nose ballast.
  const batterySlideShiftM = (cfg.batterySlideMm / 1000) * T1S_PLATFORM.batteryMassKg;
  const momentFromRod =
    fuseNonWingMass * T1S_PLATFORM.xFuseFromRodM +
    batterySlideShiftM +
    cfg.wingMassKg * (xWingCgM - T1S_PLATFORM.sparXFromRootLeM) +
    T1S_PLATFORM.motorsMassKg * (T1S_PLATFORM.xMotorsFromRootLeM - T1S_PLATFORM.sparXFromRootLeM) -
    ballastKg * T1S_PLATFORM.noseBallastArmFromRodM;

  let xCgFromRootLeM = T1S_PLATFORM.sparXFromRootLeM + momentFromRod / totalMassKg;
  let cgPctMac = ((xCgFromRootLeM - xLeMacM) / macM) * 100;

  if (cfg.cgOverridePctMac !== undefined) {
    cgPctMac = cfg.cgOverridePctMac;
    xCgFromRootLeM = xLeMacM + (cgPctMac / 100) * macM;
  }

  const vh = (T1S_PLATFORM.hTailAreaM2 * T1S_PLATFORM.tailArmM) / (wingAreaM2 * macM);
  const vv = (T1S_PLATFORM.vTailAreaM2 * T1S_PLATFORM.tailArmM) / (wingAreaM2 * spanM);

  // Finite-wing lift slope (Helmbold formula for low-to-moderate AR).
  const ar = cfg.aspectRatio;
  const clAlpha = (2 * Math.PI * ar) / (2 + Math.sqrt(4 + ar * ar));
  const neutralPointPctMac = Math.min(52, Math.max(34, 25.0 + 55.0 * vh));
  const staticMargin = (neutralPointPctMac - cgPctMac) / 100;

  // Principal moments of inertia (kg*m^2) built from wing span + fuselage/tail/ballast components.
  const ixx =
    0.0005 +
    (1 / 12) * cfg.wingMassKg * (spanM * spanM * 0.72) +
    T1S_PLATFORM.motorsMassKg * (T1S_PLATFORM.motorSpanYM * T1S_PLATFORM.motorSpanYM);
  const iyy =
    0.0022 +
    fuseNonWingMass * (0.14 * 0.14) +
    0.045 * (T1S_PLATFORM.tailArmM * T1S_PLATFORM.tailArmM) +
    ballastKg * (T1S_PLATFORM.noseBallastArmFromRodM * T1S_PLATFORM.noseBallastArmFromRodM);
  const izz = ixx + iyy * 0.85;

  const cl0 = 0.2;
  const clMax = 1.2;
  const oswaldE = 0.8;
  const cd0 = 0.028 + 0.004 * (cfg.wingMassKg > 0.12 ? 1 : 0);
  const stallSpeedMps = Math.sqrt(
    (2 * totalMassKg * GRAVITY_MPS2) / (AIR_DENSITY_KG_M3 * wingAreaM2 * clMax)
  );
  const cruiseSpeedMps = Math.max(13.0, Math.min(22.0, stallSpeedMps * 1.9));

  // Level-flight trim CL at nominal cruise speed; trim Cm cancels static pitching moment at trim alpha.
  const clTrim = (2 * totalMassKg * GRAVITY_MPS2) / (AIR_DENSITY_KG_M3 * cruiseSpeedMps * cruiseSpeedMps * wingAreaM2);
  const alphaTrim = (clTrim - cl0) / clAlpha;
  const cm0 = -0.04;
  const cmTrim = -cm0 + clAlpha * Math.max(0.02, staticMargin) * alphaTrim;

  const dihedralRad = (cfg.dihedralDeg * Math.PI) / 180;
  const outSweepRad = (Math.max(-5, cfg.outboardSweepDeg) * Math.PI) / 180;

  return {
    config: cfg,
    spanM,
    halfSpanM,
    rootChordM,
    tipChordM,
    wingAreaM2,
    macM,
    yMacM,
    xLeMacM,
    xWingCgM,
    totalMassKg,
    xCgFromRootLeM,
    cgPctMac,
    neutralPointPctMac,
    staticMargin,
    vh,
    vv,
    ixx,
    iyy,
    izz,
    cl0,
    clAlpha,
    clMax,
    cd0,
    oswaldE,
    stallSpeedMps,
    cruiseSpeedMps,
    cmTrim,
    cmDe: -0.95 * Math.max(0.25, vh / 0.3),
    cmq: -12.0 * Math.max(0.4, vh / 0.3),
    clDa: 0.24,
    clp: -0.45 * Math.min(1.3, ar / 5.0),
    clBeta: -0.06 - 0.55 * dihedralRad - 0.08 * Math.sin(outSweepRad),
    cnBeta: 0.055 + 0.35 * vv,
    cnr: -0.14 - 0.45 * vv,
    cyBeta: -0.32,
  };
}
