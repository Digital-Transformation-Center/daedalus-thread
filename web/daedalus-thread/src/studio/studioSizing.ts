/**
 * Unified mission sizing, internal physical calibration, pre-flight balance,
 * and 6-DOF simulator coupling for Daedalus Thread Studio.
 */

import {
  AIR_DENSITY_KG_M3,
  computeAeroModel,
  GRAVITY_MPS2,
  type AeroModel,
  type WingConfig,
} from '../sim/t1sSpecs';

export interface MissionInputs {
  presetId: string;
  cruiseSpeedMps: number;
  stallSpeedMaxMps: number;
  payloadMassG: number;
  targetSpanMm: number;
  durationTargetMin: number;
  aspectRatio: number;
  autoPlanform?: boolean;
  crankedSweep: boolean;
  autoSweep: boolean;
  outboardSweepDeg: number;
  dihedralDeg: number;
}

export interface DesignedWing {
  inputs: MissionInputs;
  spanMm: number;
  aspectRatio: number;
  taperRatio: number;
  rootChordMm: number;
  tipChordMm: number;
  wingAreaM2: number;
  inboardSweepDeg: number;
  sweepKinkYMm: number | null;
  outboardSweepDeg: number;
  autoPlanformApplied: boolean;
  autoSweepApplied: boolean;
  nominalCgPctMac: number;
  nominalStaticMarginPct: number;
  dihedralDeg: number;
  cadWingMassG: number;
  realWingMassG: number;
  macMm: number;
  xLeMacMm: number;
  yMacMm: number;
  tipLeXMm: number;
  xWingCgMm: number;
  sparXFromLeMm: number;
  missionCruisePowerW: number;
  missionDurationMin: number;
  missionStallMps: number;
  checks: {
    stallPass: boolean;
    spanPass: boolean;
    massPass: boolean;
    durationPass: boolean;
    payloadPass: boolean;
  };
}

export interface PreFlightState {
  batterySlideMm: number;
  noseBallastG: number;
  auwG: number;
  wingLoadingGDm2: number;
  xCgRootLeMm: number;
  cgPctMac: number;
  neutralPointPctMac: number;
  staticMarginPct: number;
  verdict: string;
  fingertipRefLabel: string;
  fingertipCheckMm: number;
  trimmedStallMps: number;
  bestCruiseMps: number;
  trimmedLd: number;
  bestCruisePowerW: number;
  enduranceMin: number;
  rangeKm: number;
  maxClimbMps: number;
  staticTwr: number;
  tailLiftN: number;
  elevatorTrimDeg: number;
}

export interface BatteryRecommendations {
  maidenSlideMm: number;
  requiredNoseBallastG: number;
  optimalSlideMm: number;
  aftLimitSlideMm: number;
}

/**
 * Internal physical calibration parameters derived from bench-measured T1-S
 * airframe mass distribution and spar datum. Kept internal to physics solvers.
 */
const INTERNAL_T1S_CAL = {
  printMassFactor: 1.15,
  baseAirframeExclPayloadG: 290.5,
  batteryMassG: 184.0,
  batteryEnergyWh: 22.94,
  usableDod: 0.8,
  batteryLengthMm: 73.0,
  sparXFromLeMm: 45.0,
  batteryNoseCenterFromRodMm: -203.0,
  cabinRailMaxSlideMm: 140.0,
  noseBallastArmFromRodMm: 210.0,
  fixedMomentFromRodGmm: 42802.0,
  hTailAreaM2: 0.01725,
  hTailSpanM: 0.23,
  tailArmM: 0.34,
  cmAc: -0.05,
  clMaxWing: 1.2,
  cd0: 0.032,
  oswaldEWing: 0.8,
  oswaldETail: 0.75,
  propEfficiency: 0.62,
  avionicsWatts: 10.0,
  maxStaticThrustN: 10.2,
  propPitchSpeedMps: 34.0,
} as const;

export const MISSION_PRESETS: Record<string, MissionInputs> = {
  baseline: {
    presetId: 'baseline',
    cruiseSpeedMps: 16.0,
    stallSpeedMaxMps: 8.5,
    payloadMassG: 80,
    targetSpanMm: 800,
    durationTargetMin: 20,
    aspectRatio: 5.0,
    autoPlanform: true,
    crankedSweep: true,
    autoSweep: true,
    outboardSweepDeg: 16.3,
    dihedralDeg: 2.0,
  },
  compact: {
    presetId: 'compact',
    cruiseSpeedMps: 22.0,
    stallSpeedMaxMps: 10.0,
    payloadMassG: 80,
    targetSpanMm: 730,
    durationTargetMin: 15,
    aspectRatio: 4.6,
    autoPlanform: true,
    crankedSweep: true,
    autoSweep: true,
    outboardSweepDeg: 18.9,
    dihedralDeg: 2.0,
  },
  endurance: {
    presetId: 'endurance',
    cruiseSpeedMps: 13.0,
    stallSpeedMaxMps: 8.0,
    payloadMassG: 80,
    targetSpanMm: 1000,
    durationTargetMin: 30,
    aspectRatio: 6.0,
    autoPlanform: true,
    crankedSweep: true,
    autoSweep: true,
    outboardSweepDeg: 14.2,
    dihedralDeg: 2.5,
  },
};

function estimateCadWingMassG(spanMm: number, rootChordMm: number, tipChordMm: number): number {
  const meanChord = 0.5 * (rootChordMm + tipChordMm);
  const halfSpan = 0.5 * spanMm;
  const areaCross = 0.68 * meanChord * (meanChord * 0.12);
  const bothVol = areaCross * halfSpan * 2.0;
  return Math.round(bothVol * 0.000085 + 30.0);
}

function integratePlanform(
  halfSpanMm: number,
  rootChordMm: number,
  tipChordMm: number,
  inboardSweepDeg: number,
  kinkYMm: number | null,
  outboardSweepDeg: number
): { macMm: number; xLeMacMm: number; yMacMm: number; tipLeXMm: number; xWingCgMm: number } {
  const inTan = Math.tan((inboardSweepDeg * Math.PI) / 180);
  const outTan = Math.tan((outboardSweepDeg * Math.PI) / 180);
  const n = 300;
  const dy = halfSpanMm / n;
  let area = 0;
  let intC2 = 0;
  let intXleC = 0;
  let intYC2 = 0;
  let intVol = 0;
  let intXVol = 0;

  for (let i = 0; i < n; i += 1) {
    const y = (i + 0.5) * dy;
    const c = rootChordMm + (y / halfSpanMm) * (tipChordMm - rootChordMm);
    const xle =
      kinkYMm !== null && y > kinkYMm
        ? kinkYMm * inTan + (y - kinkYMm) * outTan
        : y * inTan;
    area += c * dy;
    intC2 += c * c * dy;
    intXleC += xle * c * dy;
    intYC2 += y * c * c * dy;
    const v = c * c * dy;
    intVol += v;
    intXVol += (xle + 0.405 * c) * v;
  }

  const tipLeXMm =
    kinkYMm !== null && halfSpanMm > kinkYMm
      ? kinkYMm * inTan + (halfSpanMm - kinkYMm) * outTan
      : halfSpanMm * inTan;

  return {
    macMm: intC2 / area,
    xLeMacMm: intXleC / area,
    yMacMm: intYC2 / intC2,
    tipLeXMm,
    xWingCgMm: intXVol / intVol,
  };
}

function evalNominalBalance(
  spanMm: number,
  rootChordMm: number,
  tipChordMm: number,
  wingAreaM2: number,
  cadWingMassG: number,
  inboardSweepDeg: number,
  kinkYMm: number | null,
  outboardSweepDeg: number,
  payloadMassG: number,
  batterySlideMm = 10.0
): { cgPctMac: number; npPctMac: number; smPct: number } {
  const cal = INTERNAL_T1S_CAL;
  const geo = integratePlanform(
    spanMm * 0.5,
    rootChordMm,
    tipChordMm,
    inboardSweepDeg,
    kinkYMm,
    outboardSweepDeg
  );
  const realWingG = cadWingMassG * cal.printMassFactor;
  const auwG = cal.baseAirframeExclPayloadG + payloadMassG + realWingG + cal.batteryMassG;
  const xBattRod = cal.batteryNoseCenterFromRodMm + batterySlideMm;
  const wingCgRod = geo.xWingCgMm - cal.sparXFromLeMm;
  const totalMomGmm =
    cal.fixedMomentFromRodGmm + cal.batteryMassG * xBattRod + realWingG * wingCgRod;
  const xCgRootLeMm = cal.sparXFromLeMm + totalMomGmm / auwG;
  const cgPctMac = ((xCgRootLeMm - geo.xLeMacMm) / geo.macMm) * 100.0;
  const vh = (cal.hTailAreaM2 * cal.tailArmM) / (wingAreaM2 * (geo.macMm / 1000.0));
  const npPctMac = Math.min(52, Math.max(34, 25 + 55 * vh));
  return { cgPctMac, npPctMac, smPct: npPctMac - cgPctMac };
}

function solveAutoOutboardSweep(
  spanMm: number,
  rootChordMm: number,
  tipChordMm: number,
  wingAreaM2: number,
  cadWingMassG: number,
  inboardSweepDeg: number,
  kinkYMm: number,
  payloadMassG: number
): number {
  let lo = 0.0;
  let hi = 26.0;
  for (let iter = 0; iter < 40; iter += 1) {
    const mid = 0.5 * (lo + hi);
    const bal = evalNominalBalance(
      spanMm,
      rootChordMm,
      tipChordMm,
      wingAreaM2,
      cadWingMassG,
      inboardSweepDeg,
      kinkYMm,
      mid,
      payloadMassG,
      10.0
    );
    const targetCg = Math.min(25.0, bal.npPctMac - 14.0);
    if (bal.cgPctMac > targetCg) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return Math.max(0.0, Math.min(26.0, Math.round(0.5 * (lo + hi) * 10) / 10));
}

/**
 * Runs the Daedalus Thread mission sizing solver for the provided inputs.
 */
export function sizeMissionWing(rawInputs: MissionInputs): DesignedWing {
  const inputs: MissionInputs = { ...rawInputs };
  const autoPlanformApplied = inputs.autoPlanform !== false;
  const spanLimitMm = 1100.0;
  const spanMm = Math.min(inputs.targetSpanMm, spanLimitMm);
  const spanM = spanMm / 1000.0;
  const taperRatio = autoPlanformApplied
    ? Math.max(0.48, Math.min(0.76, 0.74 - ((inputs.cruiseSpeedMps - 11) / 14) * 0.24))
    : 0.65;
  const dihedralDeg = autoPlanformApplied
    ? Math.round(
        Math.max(
          1.2,
          Math.min(
            3.6,
            1.5 + ((inputs.durationTargetMin - 10) / 35) * 1.8 - ((inputs.cruiseSpeedMps - 16) / 10) * 0.4
          )
        ) * 10
      ) / 10
    : inputs.dihedralDeg;

  const payloadKg = Math.max(0.02, inputs.payloadMassG / 1000.0);
  const battKg = INTERNAL_T1S_CAL.batteryMassG / 1000.0;
  const baseKg = 0.22;

  let mVehicleKg = payloadKg + baseKg + battKg + 0.17;
  let aspectRatio = inputs.aspectRatio;
  let wingAreaM2 = (spanM * spanM) / aspectRatio;
  let rootChordMm = 193.9;
  let tipChordMm = 126.1;
  let cadWingMassG = 170;
  let cruisePowerW = 28.9;
  let durationMin = 38.2;

  for (let iter = 0; iter < 30; iter += 1) {
    if (autoPlanformApplied) {
      const sStall =
        (2 * mVehicleKg * GRAVITY_MPS2) /
        (AIR_DENSITY_KG_M3 * inputs.stallSpeedMaxMps * inputs.stallSpeedMaxMps * INTERNAL_T1S_CAL.clMaxWing);
      const sCruise =
        (2 * mVehicleKg * GRAVITY_MPS2) /
        (AIR_DENSITY_KG_M3 * inputs.cruiseSpeedMps * inputs.cruiseSpeedMps * 0.32);
      const sAero = Math.max(sStall * 0.94, 0.38 * sStall + 0.62 * sCruise);
      const arTarget = Math.max(
        3.6,
        Math.min(
          7.5,
          3.9 +
            ((inputs.durationTargetMin - 10) / 35) * 3.1 +
            (spanM - 0.8) * 1.2 -
            ((inputs.cruiseSpeedMps - 16) / 10) * 0.35
        )
      );
      const sFromAr = (spanM * spanM) / arTarget;
      const sFinal = Math.max(sStall * 0.94, 0.55 * sAero + 0.45 * sFromAr);
      aspectRatio = Math.max(3.2, Math.min(8.2, (spanM * spanM) / sFinal));
      wingAreaM2 = (spanM * spanM) / aspectRatio;
    } else {
      aspectRatio = inputs.aspectRatio;
      wingAreaM2 = (spanM * spanM) / aspectRatio;
      for (let relax = 0; relax < 12; relax += 1) {
        const stallNow = Math.sqrt(
          (2 * mVehicleKg * GRAVITY_MPS2) /
            (AIR_DENSITY_KG_M3 * wingAreaM2 * INTERNAL_T1S_CAL.clMaxWing)
        );
        if (stallNow <= inputs.stallSpeedMaxMps || aspectRatio <= 3.2) break;
        aspectRatio = Math.max(3.2, aspectRatio - 0.3);
        wingAreaM2 = (spanM * spanM) / aspectRatio;
      }
    }

    const rootM = (2 * wingAreaM2) / (spanM * (1 + taperRatio));
    rootChordMm = Math.round(rootM * 10000) / 10;
    tipChordMm = Math.round(rootM * taperRatio * 10000) / 10;
    cadWingMassG = estimateCadWingMassG(spanMm, rootChordMm, tipChordMm);

    const clCruise =
      (2 * mVehicleKg * GRAVITY_MPS2) /
      (AIR_DENSITY_KG_M3 * inputs.cruiseSpeedMps * inputs.cruiseSpeedMps * wingAreaM2);
    const cdTotal = 0.026 + (clCruise * clCruise) / (Math.PI * aspectRatio * 0.8);
    const ld = Math.max(1.0, clCruise / cdTotal);
    const thrustN = (mVehicleKg * GRAVITY_MPS2) / ld;
    cruisePowerW = (thrustN * inputs.cruiseSpeedMps) / 0.65 + 12.0;
    const usableWh = INTERNAL_T1S_CAL.batteryEnergyWh * INTERNAL_T1S_CAL.usableDod;
    durationMin = (usableWh / cruisePowerW) * 60.0;

    const mNew = payloadKg + battKg + cadWingMassG / 1000.0 + baseKg;
    if (Math.abs(mNew - mVehicleKg) < 0.002) {
      mVehicleKg = mNew;
      break;
    }
    mVehicleKg = 0.5 * mVehicleKg + 0.5 * mNew;
  }

  if (autoPlanformApplied) {
    inputs.aspectRatio = Math.round(aspectRatio * 100) / 100;
    inputs.dihedralDeg = dihedralDeg;
  }

  const missionStallMps = Math.sqrt(
    (2 * mVehicleKg * GRAVITY_MPS2) /
      (AIR_DENSITY_KG_M3 * wingAreaM2 * INTERNAL_T1S_CAL.clMaxWing)
  );

  const inboardSweepDeg = -0.7857;
  const kinkYMm = inputs.crankedSweep ? 115.0 : null;
  let outboardSweepDeg = inputs.crankedSweep ? inputs.outboardSweepDeg : inboardSweepDeg;
  let autoSweepApplied = false;
  if (inputs.crankedSweep && inputs.autoSweep && kinkYMm !== null && spanMm * 0.5 > kinkYMm) {
    outboardSweepDeg = solveAutoOutboardSweep(
      spanMm,
      rootChordMm,
      tipChordMm,
      wingAreaM2,
      cadWingMassG,
      inboardSweepDeg,
      kinkYMm,
      inputs.payloadMassG
    );
    inputs.outboardSweepDeg = outboardSweepDeg;
    autoSweepApplied = true;
  }

  const geo = integratePlanform(
    spanMm * 0.5,
    rootChordMm,
    tipChordMm,
    inboardSweepDeg,
    kinkYMm,
    outboardSweepDeg
  );
  const nominalBal = evalNominalBalance(
    spanMm,
    rootChordMm,
    tipChordMm,
    wingAreaM2,
    cadWingMassG,
    inboardSweepDeg,
    kinkYMm,
    outboardSweepDeg,
    inputs.payloadMassG,
    10.0
  );

  return {
    inputs,
    spanMm,
    aspectRatio: Math.round(aspectRatio * 100) / 100,
    taperRatio,
    rootChordMm,
    tipChordMm,
    wingAreaM2: Math.round(wingAreaM2 * 10000) / 10000,
    inboardSweepDeg,
    sweepKinkYMm: kinkYMm,
    outboardSweepDeg,
    autoPlanformApplied,
    autoSweepApplied,
    nominalCgPctMac: Math.round(nominalBal.cgPctMac * 10) / 10,
    nominalStaticMarginPct: Math.round(nominalBal.smPct * 10) / 10,
    dihedralDeg,
    cadWingMassG,
    realWingMassG: Math.round(cadWingMassG * INTERNAL_T1S_CAL.printMassFactor),
    macMm: geo.macMm,
    xLeMacMm: geo.xLeMacMm,
    yMacMm: geo.yMacMm,
    tipLeXMm: geo.tipLeXMm,
    xWingCgMm: geo.xWingCgMm,
    sparXFromLeMm: INTERNAL_T1S_CAL.sparXFromLeMm,
    missionCruisePowerW: Math.round(cruisePowerW * 10) / 10,
    missionDurationMin: Math.round(durationMin * 10) / 10,
    missionStallMps: Math.round(missionStallMps * 100) / 100,
    checks: {
      stallPass: missionStallMps <= inputs.stallSpeedMaxMps,
      spanPass: spanMm <= spanLimitMm,
      massPass: cadWingMassG <= 280,
      durationPass: durationMin >= inputs.durationTargetMin,
      payloadPass: inputs.payloadMassG >= 80,
    },
  };
}

function classifyVerdict(smPct: number, cgPct: number): string {
  if (cgPct < 18) return 'Nose-Heavy';
  if (smPct >= 12) return 'Optimal';
  if (smPct >= 8) return 'Cruise';
  if (smPct >= 3) return 'Caution';
  return 'Unstable';
}

/**
 * Evaluates pre-flight balance and trimmed aerodynamic performance at a battery strap offset.
 */
export function evaluatePreFlight(
  wing: DesignedWing,
  batterySlideMm: number,
  noseBallastG = 0
): PreFlightState {
  const cal = INTERNAL_T1S_CAL;
  const fixedNonWingG = cal.baseAirframeExclPayloadG + wing.inputs.payloadMassG;
  const mWingG = wing.realWingMassG;
  const mBattG = cal.batteryMassG;
  const mBallastG = Math.max(0, noseBallastG);
  const auwG = fixedNonWingG + mWingG + mBattG + mBallastG;
  const weightN = (auwG / 1000.0) * GRAVITY_MPS2;

  const xBattRod = cal.batteryNoseCenterFromRodMm + batterySlideMm;
  const wingCgRod = wing.xWingCgMm - wing.sparXFromLeMm;
  const totalMomGmm =
    cal.fixedMomentFromRodGmm +
    mBattG * xBattRod +
    mWingG * wingCgRod -
    mBallastG * cal.noseBallastArmFromRodMm;

  const xCgRootLeMm = wing.sparXFromLeMm + totalMomGmm / auwG;
  const cgPctMac = ((xCgRootLeMm - wing.xLeMacMm) / wing.macMm) * 100.0;

  const areaM2 = wing.wingAreaM2;
  const macM = wing.macMm / 1000.0;
  const ar = wing.aspectRatio;
  const arH = (cal.hTailSpanM * cal.hTailSpanM) / cal.hTailAreaM2;
  const vh = (cal.hTailAreaM2 * cal.tailArmM) / (areaM2 * macM);
  const npPctMac = Math.min(52, Math.max(34, 25 + 55 * vh));
  const smPct = npPctMac - cgPctMac;

  const xAcRootLeM = wing.xLeMacMm / 1000.0 + 0.25 * macM;
  const dxCgAc = xCgRootLeMm / 1000.0 - xAcRootLeM;
  const lTail = Math.max(0.15, cal.tailArmM - dxCgAc);

  const kStall = (dxCgAc + (cal.cmAc / cal.clMaxWing) * macM) / lTail;
  const lwRatioStall = Math.max(0.75, 1.0 / Math.max(0.25, 1.0 + kStall));
  const trimmedStallMps = Math.sqrt(
    (2 * weightN * lwRatioStall) / (AIR_DENSITY_KG_M3 * areaM2 * cal.clMaxWing)
  );

  const perfAtSpeed = (v: number) => {
    const q = 0.5 * AIR_DENSITY_KG_M3 * v * v;
    const mAc = q * areaM2 * macM * cal.cmAc;
    const lw = (weightN - mAc / lTail) / (1.0 + dxCgAc / lTail);
    const lt = weightN - lw;
    const clW = lw / (q * areaM2);
    const clH = lt / (q * cal.hTailAreaM2);
    const cdIndW = (clW * clW) / (Math.PI * ar * cal.oswaldEWing);
    const cdIndH =
      (cal.hTailAreaM2 / areaM2) * ((clH * clH) / (Math.PI * arH * cal.oswaldETail));
    const cdTrimProf = 0.004 * Math.abs(clH) * (cal.hTailAreaM2 / areaM2);
    const drag = q * areaM2 * (cal.cd0 + cdIndW + cdIndH + cdTrimProf);
    const ld = weightN / Math.max(drag, 1e-6);
    const pElec = (drag * v) / cal.propEfficiency + cal.avionicsWatts;
    const elevDeg = -clH / 0.045;
    return { ld, pElec, lt, elevDeg };
  };

  let bestLd = 0;
  let bestV = Math.max(trimmedStallMps * 1.25, 12.0);
  let bestP = 30.0;
  let bestLt = 0;
  let bestElev = 0;
  for (let iv = 90; iv < 260; iv += 2) {
    const v = iv / 10;
    if (v < trimmedStallMps * 1.15) continue;
    const r = perfAtSpeed(v);
    if (r.ld > bestLd) {
      bestLd = r.ld;
      bestV = v;
      bestP = r.pElec;
      bestLt = r.lt;
      bestElev = r.elevDeg;
    }
  }

  const usableWh = cal.batteryEnergyWh * cal.usableDod;
  const enduranceMin = (usableWh / bestP) * 60.0;
  const rangeKm = (bestV * enduranceMin * 60.0) / 1000.0;

  const vClimb = Math.max(trimmedStallMps * 1.35, 11.5);
  const tAvail =
    cal.maxStaticThrustN * Math.max(0.15, 1.0 - 0.72 * (vClimb / cal.propPitchSpeedMps));
  const qCl = 0.5 * AIR_DENSITY_KG_M3 * vClimb * vClimb;
  const clCl = weightN / (qCl * areaM2);
  const dragCl =
    qCl * areaM2 * (cal.cd0 + (clCl * clCl) / (Math.PI * ar * cal.oswaldEWing));
  const maxClimbMps = Math.max(0, ((tAvail - dragCl) * vClimb) / weightN);

  const isCranked = wing.sweepKinkYMm !== null && wing.outboardSweepDeg > 5;
  return {
    batterySlideMm,
    noseBallastG: mBallastG,
    auwG,
    wingLoadingGDm2: auwG / (areaM2 * 100.0),
    xCgRootLeMm,
    cgPctMac,
    neutralPointPctMac: npPctMac,
    staticMarginPct: smPct,
    verdict: classifyVerdict(smPct, cgPctMac),
    fingertipRefLabel: isCranked ? 'aft of inboard LE' : 'aft of wingtip LE',
    fingertipCheckMm: isCranked ? xCgRootLeMm : xCgRootLeMm - wing.tipLeXMm,
    trimmedStallMps,
    bestCruiseMps: bestV,
    trimmedLd: bestLd,
    bestCruisePowerW: bestP,
    enduranceMin,
    rangeKm,
    maxClimbMps,
    staticTwr: cal.maxStaticThrustN / weightN,
    tailLiftN: bestLt,
    elevatorTrimDeg: bestElev,
  };
}

/**
 * Computes Maiden (25% MAC), Optimal Cruise, and Aft Limit battery strap offsets.
 */
export function solveBatteryRecommendations(
  wing: DesignedWing,
  noseBallastG = 0
): BatteryRecommendations {
  const cal = INTERNAL_T1S_CAL;
  const fixedNonWingG = cal.baseAirframeExclPayloadG + wing.inputs.payloadMassG;
  const mWingG = wing.realWingMassG;
  const mBattG = cal.batteryMassG;
  const mBallastG = Math.max(0, noseBallastG);
  const auwG = fixedNonWingG + mWingG + mBattG + mBallastG;

  const vh = (cal.hTailAreaM2 * cal.tailArmM) / (wing.wingAreaM2 * (wing.macMm / 1000.0));
  const npPctMac = Math.min(52, Math.max(34, 25 + 55 * vh));
  const targetCgPct = Math.min(25.0, npPctMac - 14.0);
  const targetXRootLe = wing.xLeMacMm + (targetCgPct / 100.0) * wing.macMm;
  const targetXRod = targetXRootLe - wing.sparXFromLeMm;
  const wingCgRod = wing.xWingCgMm - wing.sparXFromLeMm;

  const neededBattRod =
    (auwG * targetXRod -
      cal.fixedMomentFromRodGmm -
      mWingG * wingCgRod +
      mBallastG * cal.noseBallastArmFromRodMm) /
    mBattG;
  const rawSlide = neededBattRod - cal.batteryNoseCenterFromRodMm;

  let maidenSlideMm = 0;
  let requiredNoseBallastG = 0;
  if (rawSlide >= 0) {
    maidenSlideMm = Math.min(cal.cabinRailMaxSlideMm, Math.round(rawSlide * 10) / 10);
  } else {
    const atNose = evaluatePreFlight(wing, 0, noseBallastG);
    const dxMm = atNose.xCgRootLeMm - targetXRootLe;
    const arm = cal.noseBallastArmFromRodMm + (targetXRootLe - wing.sparXFromLeMm);
    requiredNoseBallastG = Math.max(0, Math.round((auwG * dxMm) / Math.max(100, arm)));
  }

  let optimalSlideMm = maidenSlideMm;
  let bestEndur = -1;
  let aftLimitSlideMm = 0;
  for (let s = 0; s <= cal.cabinRailMaxSlideMm; s += 2) {
    const pt = evaluatePreFlight(wing, s, noseBallastG);
    if (pt.staticMarginPct >= 12.0 && pt.cgPctMac <= 28.5 && pt.enduranceMin > bestEndur) {
      bestEndur = pt.enduranceMin;
      optimalSlideMm = s;
    }
    if (pt.staticMarginPct >= 8.0) {
      aftLimitSlideMm = s;
    }
  }

  return {
    maidenSlideMm,
    requiredNoseBallastG,
    optimalSlideMm,
    aftLimitSlideMm,
  };
}

/**
 * Exports the exact designed and balanced plane into a 6-DOF simulator model.
 */
export function buildSimAeroModel(
  wing: DesignedWing,
  batterySlideMm: number,
  noseBallastG: number
): { wingConfig: WingConfig; aeroModel: AeroModel } {
  const wingConfig: WingConfig = {
    id: wing.inputs.presetId,
    name: `Designed (${wing.spanMm} mm)`,
    description: '',
    spanMm: wing.spanMm,
    aspectRatio: wing.aspectRatio,
    taperRatio: wing.taperRatio,
    inboardSweepDeg: wing.inboardSweepDeg,
    sweepKinkYMm: wing.sweepKinkYMm,
    outboardSweepDeg: wing.outboardSweepDeg,
    dihedralDeg: wing.dihedralDeg,
    wingMassKg: wing.realWingMassG / 1000.0,
    noseBallastG,
    batterySlideMm,
  };

  const aeroModel = computeAeroModel(wingConfig);
  // Sync exact pre-flight CG, AUW, and static margin into the 6-DOF model.
  const pf = evaluatePreFlight(wing, batterySlideMm, noseBallastG);
  aeroModel.totalMassKg = pf.auwG / 1000.0;
  aeroModel.xCgFromRootLeM = pf.xCgRootLeMm / 1000.0;
  aeroModel.cgPctMac = pf.cgPctMac;
  aeroModel.neutralPointPctMac = pf.neutralPointPctMac;
  aeroModel.staticMargin = pf.staticMarginPct / 100.0;
  aeroModel.stallSpeedMps = pf.trimmedStallMps;
  return { wingConfig, aeroModel };
}

export { INTERNAL_T1S_CAL };
