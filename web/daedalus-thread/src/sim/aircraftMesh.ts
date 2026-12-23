/**
 * Procedural Three.js 3D model for the HeeWing T1-S Ranger fuselage, carbon boom,
 * airfoil empennage, motor nacelles, 3830 propellers, and parametric NACA 2412 wings.
 *
 * Body frame: +X right wing, +Y up, -Z forward (nose).
 */

import * as THREE from 'three';
import type { FlightControls, FlightState } from './flightDynamics';
import {
  buildFlushCanopyLoft,
  buildLoftedAirfoilSurface,
  buildLoftedVerticalFin,
  buildMotorNacelleGeometry,
  buildOgiveSpinnerGeometry,
  buildPropellerBladeGeometry,
  buildSuperellipseLoft,
  sampleNaca4Loop,
  sampleNaca4PartialLoop,
  type AirfoilStation,
  type SuperellipseStation,
} from './loftGeometry';
import { getWingLeXM, T1S_PLATFORM, type AeroModel, type WingConfig } from './t1sSpecs';

const NACA_2412_LOOP = sampleNaca4Loop(0.02, 0.4, 0.12, 22);
const NACA_2412_BAY_LOOP = sampleNaca4PartialLoop(0.02, 0.4, 0.12, 0.0, 0.745, 18);
const NACA_2412_AILERON_LOOP = sampleNaca4PartialLoop(0.02, 0.4, 0.12, 0.76, 1.0, 8);
const NACA_0009_LOOP = sampleNaca4Loop(0.0, 0.0, 0.09, 18);
const NACA_0009_HSTAB_LOOP = sampleNaca4PartialLoop(0.0, 0.0, 0.09, 0.0, 0.65, 14);
const NACA_0009_ELEV_LOOP = sampleNaca4PartialLoop(0.0, 0.0, 0.09, 0.65, 1.0, 10);

function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = Math.max(0, Math.min(1, (x - edge0) / (edge1 - edge0)));
  return t * t * (3 - 2 * t);
}

/**
 * Evaluates the continuous HeeWing T1-S fuselage cross-section at body Z.
 */
function sampleT1SFuselageStation(z: number, zNose: number, zPodEnd: number): SuperellipseStation {
  const u = Math.max(0, Math.min(1, (z - zNose) / (zPodEnd - zNose)));

  let rx = 0.031;
  let ryTop = 0.03;
  let ryBot = 0.034;
  let cy = -0.002;
  let expTop = 2.2;
  let expBot = 2.85;

  if (u < 0.22) {
    // Rounded FPV nose dome transitioning smoothly into main pod.
    const t = u / 0.22;
    const dome = Math.pow(Math.sin(t * Math.PI * 0.5), 0.72);
    rx = 0.007 + 0.024 * dome;
    ryTop = 0.007 + 0.023 * dome;
    ryBot = 0.007 + 0.027 * dome;
    cy = -0.003 + 0.001 * smoothstep(0, 1, t);
    expTop = 2.0 + 0.2 * t;
    expBot = 2.0 + 0.85 * t;
  } else if (u <= 0.62) {
    // Main battery/avionics pod and wing-root saddle region.
    const t = (u - 0.22) / 0.4;
    const swell = Math.sin(t * Math.PI) * 0.0015;
    rx = 0.031 + swell;
    ryTop = 0.03 + swell;
    ryBot = 0.034 + swell * 0.5;
    cy = -0.002;
    expTop = 2.2;
    expBot = 2.85;
  } else {
    // Smooth cosine aft fuselage taper sweeping up into the tail boom socket.
    const t = (u - 0.62) / 0.38;
    const blend = 0.5 * (1 + Math.cos(t * Math.PI)); // 1 -> 0
    rx = 0.0095 + 0.0215 * blend;
    ryTop = 0.0095 + 0.0205 * blend;
    ryBot = 0.0095 + 0.0245 * blend;
    cy = 0.005 - 0.007 * blend;
    expTop = 2.0 + 0.2 * blend;
    expBot = 2.0 + 0.85 * blend;
  }

  return { z, rx, ryTop, ryBot, cy, expTop, expBot };
}

interface ExplodablePart {
  object: THREE.Object3D;
  basePos: THREE.Vector3;
  explodeDelta: THREE.Vector3;
}

/**
 * Manages the 3D HeeWing T1-S + parametric wing mesh, animations, and force arrows.
 */
export class AircraftMeshBuilder {
  public readonly rootGroup = new THREE.Group();
  private airframeGroup = new THREE.Group();
  private wingGroup = new THREE.Group();
  private arrowsGroup = new THREE.Group();
  private joinerGroup: THREE.Group | null = null;
  private explodableParts: ExplodablePart[] = [];
  private currentExplode = 0;

  private leftAileronPivot: THREE.Group | null = null;
  private rightAileronPivot: THREE.Group | null = null;
  private elevatorPivot: THREE.Group | null = null;
  private leftPropGroup: THREE.Group | null = null;
  private rightPropGroup: THREE.Group | null = null;
  private leftPropBlurMat: THREE.MeshBasicMaterial | null = null;
  private rightPropBlurMat: THREE.MeshBasicMaterial | null = null;

  private liftArrow: THREE.ArrowHelper;
  private dragArrow: THREE.ArrowHelper;
  private thrustArrow: THREE.ArrowHelper;
  private weightArrow: THREE.ArrowHelper;
  private cgMarker: THREE.Mesh;
  private npMarker: THREE.Mesh;

  private leftTipLocal = new THREE.Vector3(-0.428, 0.014, 0.08);
  private rightTipLocal = new THREE.Vector3(0.428, 0.014, 0.08);

  // Shared monochrome hardware materials.
  private readonly eppMat = new THREE.MeshStandardMaterial({
    color: 0x3a3a3c,
    roughness: 0.7,
    metalness: 0.08,
  });
  private readonly canopyMat = new THREE.MeshStandardMaterial({
    color: 0x161618,
    roughness: 0.24,
    metalness: 0.42,
  });
  private readonly lensMat = new THREE.MeshStandardMaterial({
    color: 0x09090b,
    roughness: 0.08,
    metalness: 0.85,
  });
  private readonly carbonMat = new THREE.MeshStandardMaterial({
    color: 0x1c1c1e,
    roughness: 0.34,
    metalness: 0.55,
  });
  private readonly polymerMat = new THREE.MeshStandardMaterial({
    color: 0x262629,
    roughness: 0.44,
    metalness: 0.3,
  });
  private readonly elevMat = new THREE.MeshStandardMaterial({
    color: 0x636366,
    roughness: 0.42,
    metalness: 0.22,
  });
  private readonly motorBellMat = new THREE.MeshStandardMaterial({
    color: 0x222226,
    roughness: 0.26,
    metalness: 0.82,
  });
  private readonly motorRingMat = new THREE.MeshStandardMaterial({
    color: 0x8e8e93,
    roughness: 0.28,
    metalness: 0.85,
  });
  private readonly propMat = new THREE.MeshStandardMaterial({
    color: 0x141416,
    roughness: 0.3,
    metalness: 0.28,
  });
  private readonly hornMat = new THREE.MeshStandardMaterial({
    color: 0xdc2626,
    roughness: 0.38,
    metalness: 0.15,
  });

  constructor() {
    this.rootGroup.add(this.airframeGroup);
    this.rootGroup.add(this.wingGroup);
    this.rootGroup.add(this.arrowsGroup);

    this.liftArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 0.4, 0x22c55e, 0.09, 0.05);
    this.dragArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.25, 0xef4444, 0.08, 0.04);
    this.thrustArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(), 0.25, 0x38bdf8, 0.08, 0.04);
    this.weightArrow = new THREE.ArrowHelper(new THREE.Vector3(0, -1, 0), new THREE.Vector3(), 0.35, 0xf59e0b, 0.09, 0.05);
    this.arrowsGroup.add(this.liftArrow, this.dragArrow, this.thrustArrow, this.weightArrow);

    this.cgMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.014, 14, 14),
      new THREE.MeshBasicMaterial({ color: 0xf59e0b })
    );
    this.npMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.014, 14, 14),
      new THREE.MeshBasicMaterial({ color: 0x38bdf8 })
    );
    this.arrowsGroup.add(this.cgMarker, this.npMarker);
    this.arrowsGroup.visible = false;
  }

  /**
   * Rebuilds the stock T1-S fuselage/tail and the parametric NACA 2412 wings.
   */
  public rebuild(cfg: WingConfig, aero: AeroModel): void {
    this.disposeGroup(this.airframeGroup);
    this.disposeGroup(this.wingGroup);
    this.leftAileronPivot = null;
    this.rightAileronPivot = null;
    this.elevatorPivot = null;
    this.leftPropGroup = null;
    this.rightPropGroup = null;
    this.leftPropBlurMat = null;
    this.rightPropBlurMat = null;
    this.joinerGroup = null;
    this.explodableParts = [];

    this.buildT1SFuselageAndTail(aero);
    this.buildParametricWings(cfg, aero);
    this.setExplodeAmount(this.currentExplode);

    const npFromRootLe = aero.xLeMacM + (aero.neutralPointPctMac / 100) * aero.macM;
    this.cgMarker.position.set(0, 0.025, 0);
    this.npMarker.position.set(0, 0.025, npFromRootLe - aero.xCgFromRootLeM);
  }

  private disposeGroup(group: THREE.Group): void {
    while (group.children.length > 0) {
      const child = group.children[0];
      group.remove(child);
      child.traverse((obj) => {
        const mesh = obj as THREE.Mesh;
        if (mesh.geometry) {
          mesh.geometry.dispose();
        }
      });
    }
  }

  private buildT1SFuselageAndTail(aero: AeroModel): void {
    const zOffset = -aero.xCgFromRootLeM;
    const zNose = zOffset - T1S_PLATFORM.wingMountXFromNoseM;
    const zPodEnd = zOffset + 0.165;

    // 1. Continuous C1-smooth lofted EPP fuselage pod (48 stations x 32 radial).
    const nFuseStations = 48;
    const fuseStations: SuperellipseStation[] = [];
    for (let i = 0; i < nFuseStations; i += 1) {
      const u = i / (nFuseStations - 1);
      const z = zNose + u * (zPodEnd - zNose);
      fuseStations.push(sampleT1SFuselageStation(z, zNose, zPodEnd));
    }
    const fuseGeom = buildSuperellipseLoft(fuseStations, 32, true, true);
    const fuseMesh = new THREE.Mesh(fuseGeom, this.eppMat);
    fuseMesh.castShadow = true;
    fuseMesh.receiveShadow = true;
    this.airframeGroup.add(fuseMesh);

    // 2. Flush contoured dual-hatch upper canopy following the dorsal fuselage spline.
    const canopyGeom = buildFlushCanopyLoft(
      (z) => sampleT1SFuselageStation(z, zNose, zPodEnd),
      zNose + 0.052,
      zOffset + 0.048,
      24,
      16,
      0.0038
    );
    const canopyMesh = new THREE.Mesh(canopyGeom, this.canopyMat);
    canopyMesh.castShadow = true;
    this.airframeGroup.add(canopyMesh);

    // Thin matte-polymer latch/split seam dividing front battery hatch and rear FC hatch.
    const seamZ = zNose + 0.155;
    const seamSt = sampleT1SFuselageStation(seamZ, zNose, zPodEnd);
    const seamRing = new THREE.Mesh(
      new THREE.TorusGeometry(seamSt.rx * 0.72, 0.0014, 8, 20, Math.PI * 0.65),
      this.polymerMat
    );
    seamRing.position.set(0, seamSt.cy + seamSt.ryTop * 0.42, seamZ);
    seamRing.rotation.z = Math.PI * 0.175;
    this.airframeGroup.add(seamRing);

    // 3. Recessed FPV camera bezel, optical lens, and cheek cooling vents at the nose.
    const fpvBezel = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.0125, 0.008, 20), this.polymerMat);
    fpvBezel.rotation.x = Math.PI * 0.5;
    fpvBezel.position.set(0, -0.003, zNose + 0.002);
    this.airframeGroup.add(fpvBezel);

    const fpvLens = new THREE.Mesh(new THREE.SphereGeometry(0.0085, 16, 12), this.lensMat);
    fpvLens.scale.set(1, 1, 0.55);
    fpvLens.position.set(0, -0.003, zNose - 0.001);
    this.airframeGroup.add(fpvLens);

    for (const side of [-1, 1]) {
      const vent = new THREE.Mesh(new THREE.BoxGeometry(0.004, 0.009, 0.022), this.polymerMat);
      vent.position.set(side * 0.0225, -0.006, zNose + 0.056);
      vent.rotation.y = side * 0.24;
      this.airframeGroup.add(vent);
    }

    // 4. Integrated protective belly landing skid runner.
    const skidStations: SuperellipseStation[] = [
      { z: zNose + 0.065, rx: 0.003, ryTop: 0.002, ryBot: 0.002, cy: -0.032, expTop: 2.0, expBot: 2.2 },
      { z: zNose + 0.09, rx: 0.007, ryTop: 0.004, ryBot: 0.004, cy: -0.0345, expTop: 2.2, expBot: 2.6 },
      { z: zOffset + 0.065, rx: 0.007, ryTop: 0.004, ryBot: 0.004, cy: -0.0345, expTop: 2.2, expBot: 2.6 },
      { z: zOffset + 0.095, rx: 0.0025, ryTop: 0.002, ryBot: 0.002, cy: -0.03, expTop: 2.0, expBot: 2.2 },
    ];
    const skidMesh = new THREE.Mesh(buildSuperellipseLoft(skidStations, 14, true, true), this.polymerMat);
    this.airframeGroup.add(skidMesh);

    // 5. Rear quick-release boom clamp collar & tapered carbon tail boom.
    const tailCenterZ = zOffset + T1S_PLATFORM.sparXFromRootLeM + T1S_PLATFORM.tailArmM;
    const collarMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.0105, 0.0125, 0.024, 20), this.polymerMat);
    collarMesh.rotation.x = Math.PI * 0.5;
    collarMesh.position.set(0, 0.005, zPodEnd - 0.004);
    this.airframeGroup.add(collarMesh);

    const boomStartZ = zPodEnd - 0.012;
    const boomLen = Math.max(0.16, tailCenterZ - boomStartZ + 0.036);
    const boom = new THREE.Mesh(new THREE.CylinderGeometry(0.0052, 0.0068, boomLen, 20), this.carbonMat);
    boom.rotation.x = Math.PI * 0.5;
    boom.position.set(0, 0.005, boomStartZ + boomLen * 0.5);
    boom.castShadow = true;
    this.airframeGroup.add(boom);

    // 6. Sculpted quick-release empennage mounting saddle pod at tail.
    const tailSaddleStations: SuperellipseStation[] = [
      { z: tailCenterZ - 0.052, rx: 0.006, ryTop: 0.006, ryBot: 0.006, cy: 0.005, expTop: 2.0, expBot: 2.0 },
      { z: tailCenterZ - 0.032, rx: 0.0105, ryTop: 0.0105, ryBot: 0.009, cy: 0.0055, expTop: 2.2, expBot: 2.4 },
      { z: tailCenterZ + 0.024, rx: 0.0105, ryTop: 0.011, ryBot: 0.009, cy: 0.0055, expTop: 2.2, expBot: 2.4 },
      { z: tailCenterZ + 0.046, rx: 0.004, ryTop: 0.004, ryBot: 0.004, cy: 0.005, expTop: 2.0, expBot: 2.0 },
    ];
    const tailSaddle = new THREE.Mesh(buildSuperellipseLoft(tailSaddleStations, 18, true, true), this.polymerMat);
    tailSaddle.castShadow = true;
    this.airframeGroup.add(tailSaddle);

    // 7. NACA 0009 Lofted Horizontal Stabilizer + Rounded Tips + Hinged Airfoil Elevator.
    const hHalfSpan = T1S_PLATFORM.hTailSpanM * 0.5;
    const hRootChord = 0.08;
    const hTipChord = 0.054;
    const hSweep = 0.015;
    const hLeRootZ = tailCenterZ - 0.04;
    const hY = 0.006;

    const buildHTailStations = (tipOnlyScale?: boolean): AirfoilStation[] => {
      const sts: AirfoilStation[] = [];
      const spInner = 0.004;
      const spMainEnd = hHalfSpan - 0.01;
      const addAt = (sp: number, tipScale = 1, cScale = 1) => {
        const f = sp / hHalfSpan;
        const c = (hRootChord + f * (hTipChord - hRootChord)) * cScale;
        const leZ = hLeRootZ + f * hSweep + (1 - cScale) * 0.35 * hTipChord;
        sts.push({
          spanPos: sp,
          leZ,
          yOffset: hY,
          chord: c,
          thicknessScale: tipOnlyScale ? tipScale : tipScale,
        });
      };
      addAt(spInner, 1, 1);
      addAt(spMainEnd, 1, 1);
      for (let i = 1; i <= 3; i += 1) {
        const t = i / 3;
        const sp = spMainEnd + t * 0.01;
        const round = Math.cos(t * Math.PI * 0.44);
        addAt(sp, Math.max(0.35, round), 0.72 + 0.28 * round);
      }
      return sts;
    };

    const hStabStations = buildHTailStations();
    for (const side of [-1, 1] as const) {
      const hStabMesh = new THREE.Mesh(
        buildLoftedAirfoilSurface(hStabStations, NACA_0009_HSTAB_LOOP, side),
        this.eppMat
      );
      hStabMesh.castShadow = true;
      hStabMesh.receiveShadow = true;
      this.airframeGroup.add(hStabMesh);
    }

    // Hinged airfoil elevator pivot placed at 65% chord of root.
    const hingeZ = hLeRootZ + hRootChord * 0.65 + hSweep * 0.25;
    this.elevatorPivot = new THREE.Group();
    this.elevatorPivot.position.set(0, hY, hingeZ);

    const elevStations = hStabStations.map((st) => ({
      ...st,
      spanPos: st.spanPos * 0.96,
      yOffset: 0,
    }));
    for (const side of [-1, 1] as const) {
      const elevMesh = new THREE.Mesh(
        buildLoftedAirfoilSurface(elevStations, NACA_0009_ELEV_LOOP, side, hingeZ),
        this.elevMat
      );
      elevMesh.castShadow = true;
      this.elevatorPivot.add(elevMesh);
    }
    const elevHorn = new THREE.Mesh(new THREE.BoxGeometry(0.0025, 0.01, 0.009), this.hornMat);
    elevHorn.position.set(0.016, 0.007, 0.008);
    this.elevatorPivot.add(elevHorn);
    this.airframeGroup.add(this.elevatorPivot);

    // 8. NACA 0009 Swept Vertical Stabilizer with Dorsal Strake + Ventral Skid Fin.
    const vH = T1S_PLATFORM.vTailHeightM;
    const vRootC = 0.098;
    const vTipC = 0.048;
    const vSweep = 0.046;
    const vLeRootZ = tailCenterZ - 0.052;
    const vBaseY = 0.008;

    const vFinStations: AirfoilStation[] = [
      { spanPos: vBaseY, leZ: vLeRootZ - 0.024, yOffset: 0, chord: vRootC + 0.024, thicknessScale: 0.9 },
      { spanPos: vBaseY + 0.018, leZ: vLeRootZ + 0.005, yOffset: 0, chord: vRootC * 0.94, thicknessScale: 1.0 },
      { spanPos: vBaseY + vH - 0.014, leZ: vLeRootZ + vSweep * 0.88, yOffset: 0, chord: vTipC * 1.06, thicknessScale: 1.0 },
    ];
    for (let i = 1; i <= 3; i += 1) {
      const t = i / 3;
      const y = vBaseY + vH - 0.014 + t * 0.014;
      const round = Math.cos(t * Math.PI * 0.44);
      vFinStations.push({
        spanPos: y,
        leZ: vLeRootZ + vSweep * (0.88 + 0.12 * t) + (1 - round) * 0.012,
        yOffset: 0,
        chord: vTipC * (0.62 + 0.44 * round),
        thicknessScale: Math.max(0.35, round),
      });
    }
    const vFinMesh = new THREE.Mesh(buildLoftedVerticalFin(vFinStations, NACA_0009_LOOP), this.eppMat);
    vFinMesh.castShadow = true;
    this.airframeGroup.add(vFinMesh);

    // Subtle ventral tail-skid fin beneath the tail saddle.
    const vSkidStations: AirfoilStation[] = [
      { spanPos: 0.003, leZ: tailCenterZ - 0.022, yOffset: 0, chord: 0.052, thicknessScale: 0.9 },
      { spanPos: -0.016, leZ: tailCenterZ - 0.004, yOffset: 0, chord: 0.032, thicknessScale: 0.8 },
    ];
    const vSkidMesh = new THREE.Mesh(buildLoftedVerticalFin(vSkidStations, NACA_0009_LOOP), this.polymerMat);
    this.airframeGroup.add(vSkidMesh);
  }

  private buildParametricWings(cfg: WingConfig, aero: AeroModel): void {
    const isStockEpp = cfg.id === 't1s-stock-epp';
    const wingMat = new THREE.MeshStandardMaterial({
      color: isStockEpp ? 0x636366 : 0xe5e5ea,
      roughness: isStockEpp ? 0.68 : 0.32,
      metalness: isStockEpp ? 0.08 : 0.18,
    });

    const dihedralTan = Math.tan((cfg.dihedralDeg * Math.PI) / 180);
    const xWingStart = 0.023; // Tuck 5 mm inside fuselage saddle so no gap appears.
    const kinkY =
      cfg.sweepKinkYMm !== null && cfg.sweepKinkYMm > 0 && cfg.sweepKinkYMm < aero.halfSpanM * 1000 - 15
        ? cfg.sweepKinkYMm / 1000
        : null;
    const tipBlendStart = Math.max(0.05, aero.halfSpanM - 0.012);

    const ailStartY = cfg.sweepKinkYMm ? Math.max(0.08, cfg.sweepKinkYMm / 1000 + 0.006) : 0.08;
    const ailEndY = Math.min(tipBlendStart - 0.008, ailStartY + 0.2);
    const hasAileronCutout = ailEndY > ailStartY + 0.03;

    const makeWingStation = (yAbs: number, isRoot = false): AirfoilStation => {
      const frac = yAbs / aero.halfSpanM;
      const chord = aero.rootChordM + frac * (aero.tipChordM - aero.rootChordM);
      const xLe = getWingLeXM(cfg, yAbs);
      return {
        spanPos: isRoot ? xWingStart : 0.028 + yAbs,
        leZ: xLe - aero.xCgFromRootLeM,
        yOffset: yAbs * dihedralTan,
        chord,
        thicknessScale: 1.0,
      };
    };

    const buildSegmentStations = (y0: number, y1: number, includeRoot: boolean, includeTipCap: boolean): AirfoilStation[] => {
      const sts: AirfoilStation[] = [makeWingStation(y0, includeRoot)];
      if (kinkY !== null && kinkY > y0 + 1e-4 && kinkY < y1 - 1e-4) {
        sts.push(makeWingStation(kinkY, false));
      }
      sts.push(makeWingStation(y1, false));
      if (includeTipCap) {
        for (let i = 1; i <= 4; i += 1) {
          const t = i / 4;
          const yAbs = y1 + t * (aero.halfSpanM - y1);
          const round = Math.cos(t * Math.PI * 0.45);
          const frac = yAbs / aero.halfSpanM;
          const baseChord = aero.rootChordM + frac * (aero.tipChordM - aero.rootChordM);
          const chord = baseChord * (0.66 + 0.34 * round);
          const xLe = getWingLeXM(cfg, yAbs) + (baseChord - chord) * 0.34;
          sts.push({
            spanPos: 0.028 + yAbs,
            leZ: xLe - aero.xCgFromRootLeM,
            yOffset: yAbs * dihedralTan,
            chord,
            thicknessScale: Math.max(0.32, round),
          });
        }
      }
      return sts;
    };

    const wingSegments: Array<{ stations: AirfoilStation[]; loop: Array<[number, number]> }> = hasAileronCutout
      ? [
          { stations: buildSegmentStations(0, ailStartY, true, false), loop: NACA_2412_LOOP },
          { stations: buildSegmentStations(ailStartY, ailEndY, false, false), loop: NACA_2412_BAY_LOOP },
          { stations: buildSegmentStations(ailEndY, tipBlendStart, false, true), loop: NACA_2412_LOOP },
        ]
      : [{ stations: buildSegmentStations(0, tipBlendStart, true, true), loop: NACA_2412_LOOP }];

    const nacelleGeom = buildMotorNacelleGeometry(0.068, 0.0112);
    const spinnerGeom = buildOgiveSpinnerGeometry(0.0062, 0.011);
    const cwBladeGeom = buildPropellerBladeGeometry(0.04825, 0.0762, true);
    const ccwBladeGeom = buildPropellerBladeGeometry(0.04825, 0.0762, false);

    this.joinerGroup = new THREE.Group();
    this.joinerGroup.visible = false;
    this.wingGroup.add(this.joinerGroup);

    const registerExplodable = (object: THREE.Object3D, explodeDelta: THREE.Vector3) => {
      this.explodableParts.push({
        object,
        basePos: object.position.clone(),
        explodeDelta,
      });
    };

    const evalChordAt = (yM: number) =>
      aero.rootChordM + (yM / aero.halfSpanM) * (aero.tipChordM - aero.rootChordM);

    for (const side of [-1, 1] as const) {
      const podGroup = new THREE.Group();
      this.wingGroup.add(podGroup);

      const segMeshes: THREE.Mesh[] = [];
      for (let segIdx = 0; segIdx < wingSegments.length; segIdx += 1) {
        const seg = wingSegments[segIdx];
        const segGeom = buildLoftedAirfoilSurface(seg.stations, seg.loop, side);
        const segMesh = new THREE.Mesh(segGeom, wingMat);
        segMesh.castShadow = true;
        segMesh.receiveShadow = true;
        segMeshes.push(segMesh);

        if (segIdx === 0) {
          podGroup.add(segMesh);
        } else {
          this.wingGroup.add(segMesh);
        }
      }

      registerExplodable(podGroup, new THREE.Vector3(side * 0.034, 0.034 * dihedralTan, 0));
      if (hasAileronCutout && segMeshes.length >= 3) {
        registerExplodable(segMeshes[1], new THREE.Vector3(side * 0.096, 0.096 * dihedralTan, 0));
        registerExplodable(segMeshes[2], new THREE.Vector3(side * 0.158, 0.158 * dihedralTan, 0));
      }

      // Leading-edge motor nacelle + FX-1406 outrunner + twisted 3830 2-blade propeller.
      const yMot = T1S_PLATFORM.motorSpanYM;
      const xLeMot = getWingLeXM(cfg, yMot);
      const zMot = xLeMot - aero.xCgFromRootLeM;
      const xWorldMot = side * (0.028 + yMot);
      const yWorldMot = yMot * dihedralTan + 0.0025;

      const nacelle = new THREE.Mesh(nacelleGeom, this.polymerMat);
      nacelle.position.set(xWorldMot, yWorldMot, zMot - 0.013);
      nacelle.castShadow = true;
      podGroup.add(nacelle);

      // FX-1406 brushless motor stator base + anodized bell + stator ring.
      const motorMount = new THREE.Mesh(new THREE.CylinderGeometry(0.0096, 0.0108, 0.004, 20), this.polymerMat);
      motorMount.rotation.x = Math.PI * 0.5;
      motorMount.position.set(xWorldMot, yWorldMot, zMot - 0.015);
      podGroup.add(motorMount);

      const motorBell = new THREE.Mesh(new THREE.CylinderGeometry(0.0088, 0.0092, 0.011, 20), this.motorBellMat);
      motorBell.rotation.x = Math.PI * 0.5;
      motorBell.position.set(xWorldMot, yWorldMot, zMot - 0.022);
      motorBell.castShadow = true;
      podGroup.add(motorBell);

      const statorBand = new THREE.Mesh(new THREE.CylinderGeometry(0.0094, 0.0094, 0.0025, 20), this.motorRingMat);
      statorBand.rotation.x = Math.PI * 0.5;
      statorBand.position.set(xWorldMot, yWorldMot, zMot - 0.0185);
      podGroup.add(statorBand);

      // Counter-rotating 3830 2-blade propeller + ogive spinner + subtle flight blur disc.
      const propGroup = new THREE.Group();
      propGroup.position.set(xWorldMot, yWorldMot, zMot - 0.029);
      propGroup.rotation.z = side < 0 ? 0.45 : -0.45;

      const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.0056, 0.006, 0.005, 18), this.propMat);
      hub.rotation.x = Math.PI * 0.5;
      propGroup.add(hub);

      const spinner = new THREE.Mesh(spinnerGeom, this.motorRingMat);
      spinner.position.set(0, 0, -0.002);
      propGroup.add(spinner);

      const bladeSource = side < 0 ? cwBladeGeom : ccwBladeGeom;
      const blade1 = new THREE.Mesh(bladeSource, this.propMat);
      blade1.castShadow = true;
      const blade2 = new THREE.Mesh(bladeSource, this.propMat);
      blade2.rotation.z = Math.PI;
      blade2.castShadow = true;
      propGroup.add(blade1, blade2);

      const blurMat = new THREE.MeshBasicMaterial({
        color: 0xd4d4d8,
        transparent: true,
        opacity: 0,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const blurDisc = new THREE.Mesh(new THREE.CircleGeometry(0.048, 32), blurMat);
      blurDisc.position.set(0, 0, -0.001);
      propGroup.add(blurDisc);

      podGroup.add(propGroup);

      if (side < 0) {
        this.leftPropGroup = propGroup;
        this.leftPropBlurMat = blurMat;
      } else {
        this.rightPropGroup = propGroup;
        this.rightPropBlurMat = blurMat;
      }

      // Lofted airfoil-wedge animated aileron seated inside the trailing-edge cutout bay.
      const ailPad = 0.002;
      const ailBayStart = ailStartY + ailPad;
      const ailBayEnd = Math.max(ailBayStart + 0.02, ailEndY - ailPad);
      const ailMidY = 0.5 * (ailBayStart + ailBayEnd);

      const hingeZ = (yM: number) => getWingLeXM(cfg, yM) + evalChordAt(yM) * 0.76 - aero.xCgFromRootLeM;

      const pivotZ = hingeZ(ailMidY);
      const pivotY = ailMidY * dihedralTan;
      const pivot = new THREE.Group();
      pivot.position.set(side * (0.028 + ailMidY), pivotY, pivotZ);

      const ailStations: AirfoilStation[] = [ailBayStart, ailBayEnd].map((yM) => ({
        spanPos: 0.028 + yM - (0.028 + ailMidY),
        leZ: getWingLeXM(cfg, yM) - aero.xCgFromRootLeM,
        yOffset: yM * dihedralTan - pivotY,
        chord: evalChordAt(yM),
        thicknessScale: 1.0,
      }));
      const ailMesh = new THREE.Mesh(
        buildLoftedAirfoilSurface(ailStations, NACA_2412_AILERON_LOOP, side, pivotZ),
        this.elevMat
      );
      ailMesh.castShadow = true;

      const ailLen = Math.max(0.08, ailEndY - ailStartY);
      const midChord = evalChordAt(ailMidY);
      const horn = new THREE.Mesh(new THREE.BoxGeometry(0.0025, 0.012, 0.01), this.hornMat);
      horn.position.set(-side * (ailLen * 0.34), 0.007, midChord * 0.06);
      pivot.add(ailMesh, horn);
      this.wingGroup.add(pivot);
      registerExplodable(pivot, new THREE.Vector3(side * 0.096, 0.096 * dihedralTan, 0.034));

      // Internal root carbon spar and PETG section joiner pegs revealed during exploded view.
      const sparRod = new THREE.Mesh(
        new THREE.CylinderGeometry(0.0022, 0.0022, 0.056, 12),
        this.carbonMat
      );
      sparRod.rotation.z = Math.PI * 0.5;
      sparRod.position.set(
        side * (0.028 + 0.016),
        0.003,
        T1S_PLATFORM.sparXFromRootLeM - aero.xCgFromRootLeM
      );
      this.joinerGroup.add(sparRod);

      if (hasAileronCutout) {
        const peg1 = new THREE.Mesh(
          new THREE.BoxGeometry(0.048, 0.007, 0.016),
          this.polymerMat
        );
        peg1.position.set(
          side * (0.028 + ailStartY),
          ailStartY * dihedralTan + 0.002,
          getWingLeXM(cfg, ailStartY) + evalChordAt(ailStartY) * 0.34 - aero.xCgFromRootLeM
        );
        this.joinerGroup.add(peg1);
        registerExplodable(peg1, new THREE.Vector3(side * 0.065, 0.065 * dihedralTan, 0));

        const peg2 = new THREE.Mesh(
          new THREE.BoxGeometry(0.044, 0.006, 0.014),
          this.polymerMat
        );
        peg2.position.set(
          side * (0.028 + ailEndY),
          ailEndY * dihedralTan + 0.002,
          getWingLeXM(cfg, ailEndY) + evalChordAt(ailEndY) * 0.34 - aero.xCgFromRootLeM
        );
        this.joinerGroup.add(peg2);
        registerExplodable(peg2, new THREE.Vector3(side * 0.127, 0.127 * dihedralTan, 0));
      }

      if (side < 0) {
        this.leftAileronPivot = pivot;
      } else {
        this.rightAileronPivot = pivot;
      }
    }

    // Store wingtip local coordinates for ribbon trails.
    const tipLeX = getWingLeXM(cfg, aero.halfSpanM);
    const tipZ = tipLeX + aero.tipChordM * 0.85 - aero.xCgFromRootLeM;
    const tipY = aero.halfSpanM * dihedralTan;
    const tipX = 0.028 + aero.halfSpanM;
    this.leftTipLocal.set(-tipX, tipY, tipZ);
    this.rightTipLocal.set(tipX, tipY, tipZ);
  }

  /**
   * Sets a uniform visual-only scale multiplier on the aircraft mesh.
   * Used in LOS mode to preserve silhouette readability at long range without
   * altering aerodynamic physics.
   */
  public setVisualScale(scale: number): void {
    const safeScale = Math.max(0.1, scale);
    this.rootGroup.scale.setScalar(safeScale);
  }

  public getWingtipWorldPositions(outLeft: THREE.Vector3, outRight: THREE.Vector3): void {
    const scale = this.rootGroup.scale.x;
    outLeft
      .copy(this.leftTipLocal)
      .multiplyScalar(scale)
      .applyQuaternion(this.rootGroup.quaternion)
      .add(this.rootGroup.position);
    outRight
      .copy(this.rightTipLocal)
      .multiplyScalar(scale)
      .applyQuaternion(this.rootGroup.quaternion)
      .add(this.rootGroup.position);
  }

  /**
   * Separates printable wing sections, ailerons, and internal joiner pegs along
   * the spanwise dihedral axis for exploded-view inspection.
   *
   * @param amount Normalized explosion factor in [0, 1], where 0 is assembled.
   */
  public setExplodeAmount(amount: number): void {
    const clamped = Math.max(0, Math.min(1, amount));
    this.currentExplode = clamped;
    for (const part of this.explodableParts) {
      part.object.position.copy(part.basePos).addScaledVector(part.explodeDelta, clamped);
    }
    if (this.joinerGroup) {
      this.joinerGroup.visible = clamped > 0.005;
    }
  }

  /**
   * Animates propellers and control surfaces for ambient showcase views
   * without requiring full 6-DOF FlightState.
   *
   * @param dt Frame delta time in seconds.
   * @param throttle Normalized throttle level in [0, 1].
   * @param aileron Normalized aileron deflection in [-1, 1].
   * @param elevator Normalized elevator deflection in [-1, 1].
   */
  public animateSurfaces(
    dt: number,
    throttle: number,
    aileron: number,
    elevator: number
  ): void {
    const maxDeflRad = 0.38;
    if (this.leftAileronPivot) {
      this.leftAileronPivot.rotation.x = aileron * maxDeflRad;
    }
    if (this.rightAileronPivot) {
      this.rightAileronPivot.rotation.x = -aileron * maxDeflRad;
    }
    if (this.elevatorPivot) {
      this.elevatorPivot.rotation.x = elevator * maxDeflRad;
    }

    const clampedThrottle = Math.max(0, Math.min(1, throttle));
    const spinRate = 6 + clampedThrottle * 48;
    if (this.leftPropGroup) {
      this.leftPropGroup.rotation.z += spinRate * dt;
    }
    if (this.rightPropGroup) {
      this.rightPropGroup.rotation.z -= spinRate * dt;
    }
    const blurOpacity = clampedThrottle * 0.18;
    if (this.leftPropBlurMat) {
      this.leftPropBlurMat.opacity = blurOpacity;
    }
    if (this.rightPropBlurMat) {
      this.rightPropBlurMat.opacity = blurOpacity;
    }
  }

  /**
   * Syncs aircraft 3D pose, animated control surfaces, spinning props, and force arrows.
   */
  public updateVisuals(
    state: FlightState,
    controls: FlightControls,
    dt: number,
    showVectors: boolean
  ): void {
    this.rootGroup.position.copy(state.position);
    this.rootGroup.quaternion.copy(state.orientation);

    // Animate ailerons and elevator.
    const maxDeflRad = 0.42;
    if (this.leftAileronPivot) {
      this.leftAileronPivot.rotation.x = controls.aileron * maxDeflRad;
    }
    if (this.rightAileronPivot) {
      this.rightAileronPivot.rotation.x = -controls.aileron * maxDeflRad;
    }
    if (this.elevatorPivot) {
      this.elevatorPivot.rotation.x = controls.elevator * maxDeflRad;
    }

    // Spin counter-rotating propellers and update subtle flight motion-blur disc.
    const spinRate = (th: number) => 6 + th * 14;
    if (this.leftPropGroup) {
      this.leftPropGroup.rotation.z += spinRate(state.thrustLeftN) * dt;
    }
    if (this.rightPropGroup) {
      this.rightPropGroup.rotation.z -= spinRate(state.thrustRightN) * dt;
    }
    if (this.leftPropBlurMat) {
      this.leftPropBlurMat.opacity = Math.min(0.2, Math.max(0, state.thrustLeftN / 5.1) * 0.2);
    }
    if (this.rightPropBlurMat) {
      this.rightPropBlurMat.opacity = Math.min(0.2, Math.max(0, state.thrustRightN / 5.1) * 0.2);
    }

    // Optional 3D Force Vectors in world directions mapped back into local group display.
    this.arrowsGroup.visible = showVectors;
    if (showVectors) {
      const qInv = state.orientation.clone().invert();
      const forceScale = 0.065;
      const updateArrow = (arrow: THREE.ArrowHelper, worldVec: THREE.Vector3) => {
        const localDir = worldVec.clone().applyQuaternion(qInv);
        const len = Math.max(0.05, Math.min(1.1, localDir.length() * forceScale));
        if (localDir.lengthSq() > 1e-6) {
          arrow.setDirection(localDir.normalize());
        }
        arrow.setLength(len, Math.min(0.12, len * 0.28), Math.min(0.06, len * 0.14));
      };

      updateArrow(this.liftArrow, state.forces.liftWorld);
      updateArrow(this.dragArrow, state.forces.dragWorld);
      updateArrow(this.thrustArrow, state.forces.thrustWorld);
      updateArrow(this.weightArrow, state.forces.weightWorld);
    }
  }
}
