/**
 * Single full-viewport, scroll-choreographed 3D HeeWing T1-S backdrop for the
 * Daedalus Thread front page. Smoothly interpolates camera framing, aircraft
 * attitude, wing preset, and backdrop opacity across DOM [data-airframe-stage]
 * anchors while frosted editorial cards pass over and beside the aircraft.
 */

import * as THREE from 'three';
import { AircraftMeshBuilder } from '../../sim/aircraftMesh';
import type { AeroModel, WingConfig } from '../../sim/t1sSpecs';
import {
  buildSimAeroModel,
  evaluatePreFlight,
  MISSION_PRESETS,
  sizeMissionWing,
  solveBatteryRecommendations,
} from '../../studio/studioSizing';
import { isDarkTheme, observeThemeChange } from './themeObserver';

export type PresetKey = 'compact' | 'baseline' | 'endurance';

interface StageKeyframe {
  presetKey: PresetKey;
  yaw: number;
  pitch: number;
  distance: number;
  offsetFracX: number;
  offsetFracY: number;
  rollRad: number;
  pitchRad: number;
  opacity: number;
  explode: number;
  animateProps: boolean;
}

interface PreparedPreset {
  wingConfig: WingConfig;
  aeroModel: AeroModel;
  spanLabel: string;
  sweepLabel: string;
  smLabel: string;
}

const STAGE_KEYFRAMES: StageKeyframe[] = [
  // Stage 0: Hero (positioned cleanly right and slightly lower so wing clears top-left text)
  {
    presetKey: 'baseline',
    yaw: 2.46,
    pitch: 0.28,
    distance: 1.30,
    offsetFracX: -0.25,
    offsetFracY: -0.08,
    rollRad: 0.04,
    pitchRad: 0.0,
    opacity: 1.0,
    explode: 0.0,
    animateProps: false,
  },
  // Stage 1: 01 / SysML v2 Requirements (left card -> aircraft right-center)
  {
    presetKey: 'compact',
    yaw: 2.08,
    pitch: 0.34,
    distance: 1.14,
    offsetFracX: -0.18,
    offsetFracY: 0.0,
    rollRad: 0.06,
    pitchRad: 0.0,
    opacity: 1.0,
    explode: 0.0,
    animateProps: false,
  },
  // Stage 2: 02 / Auto-Sweep Stability (right card -> aircraft left-center, planform view)
  {
    presetKey: 'baseline',
    yaw: 3.14,
    pitch: 1.15,
    distance: 1.26,
    offsetFracX: 0.18,
    offsetFracY: 0.0,
    rollRad: 0.0,
    pitchRad: 0.0,
    opacity: 1.0,
    explode: 0.0,
    animateProps: false,
  },
  // Stage 3: 03 / Ready for Your 3D Printer (left card -> aircraft right-center, exploded sections)
  {
    presetKey: 'endurance',
    yaw: 2.38,
    pitch: 0.48,
    distance: 1.44,
    offsetFracX: -0.17,
    offsetFracY: 0.0,
    rollRad: -0.04,
    pitchRad: 0.02,
    opacity: 1.0,
    explode: 1.0,
    animateProps: false,
  },
  // Stage 4: 04 / Pre-Flight & 6-DOF Flight (right card -> aircraft left-center, reassembled climbing chase)
  {
    presetKey: 'baseline',
    yaw: 0.54,
    pitch: 0.22,
    distance: 1.08,
    offsetFracX: 0.15,
    offsetFracY: 0.0,
    rollRad: 0.26,
    pitchRad: -0.06,
    opacity: 1.0,
    explode: 0.0,
    animateProps: true,
  },
  // Stage 5: Lower sections (Explorer, Studio, Architecture, Roadmap) -> soft centered depth
  {
    presetKey: 'baseline',
    yaw: 2.25,
    pitch: 0.32,
    distance: 1.52,
    offsetFracX: 0.0,
    offsetFracY: 0.0,
    rollRad: 0.02,
    pitchRad: 0.0,
    opacity: 0.22,
    explode: 0.0,
    animateProps: false,
  },
];

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

function smoothstep01(t: number): number {
  const c = Math.max(0, Math.min(1, t));
  return c * c * (3 - 2 * c);
}

/**
 * Manages the single fixed-viewport 3D HeeWing T1-S backdrop and scroll choreography.
 */
export class AmbientAirframeController {
  private backdropEl: HTMLElement;
  private canvasMount: HTMLElement;
  private pillEl: HTMLElement | null;
  private dotEls: HTMLButtonElement[];
  private stageEls: HTMLElement[] = [];

  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private renderer: THREE.WebGLRenderer;
  private aircraft: AircraftMeshBuilder;
  private shadowMat: THREE.ShadowMaterial;
  private hemiLight: THREE.HemisphereLight;

  private presets: Record<PresetKey, PreparedPreset>;
  private currentPresetKey: PresetKey = 'baseline';
  private userExplorerPreset: PresetKey = 'baseline';
  private nearestStage = 0;

  private targetYaw = STAGE_KEYFRAMES[0].yaw;
  private targetPitch = STAGE_KEYFRAMES[0].pitch;
  private targetDistance = STAGE_KEYFRAMES[0].distance;
  private targetOffsetX = STAGE_KEYFRAMES[0].offsetFracX;
  private targetOffsetY = STAGE_KEYFRAMES[0].offsetFracY;
  private targetRoll = STAGE_KEYFRAMES[0].rollRad;
  private targetAttitudePitch = STAGE_KEYFRAMES[0].pitchRad;
  private targetOpacity = STAGE_KEYFRAMES[0].opacity;
  private targetExplode = STAGE_KEYFRAMES[0].explode;

  private curYaw = STAGE_KEYFRAMES[0].yaw;
  private curPitch = STAGE_KEYFRAMES[0].pitch;
  private curDistance = STAGE_KEYFRAMES[0].distance;
  private curOffsetX = STAGE_KEYFRAMES[0].offsetFracX;
  private curOffsetY = STAGE_KEYFRAMES[0].offsetFracY;
  private curRoll = STAGE_KEYFRAMES[0].rollRad;
  private curAttitudePitch = STAGE_KEYFRAMES[0].pitchRad;
  private curOpacity = STAGE_KEYFRAMES[0].opacity;
  private curExplode = STAGE_KEYFRAMES[0].explode;

  private reducedMotion: boolean;
  private rafId: number | null = null;
  private scrollPending = false;
  private lastTimeMs = performance.now();
  private elapsedSec = 0;
  private cleanupTheme: () => void;

  constructor(backdropEl: HTMLElement) {
    this.backdropEl = backdropEl;
    const mount = backdropEl.querySelector<HTMLElement>('.dt-ambient-canvas');
    if (!mount) {
      throw new Error('Missing .dt-ambient-canvas mount inside AmbientAirframeBackdrop');
    }
    this.canvasMount = mount;
    this.pillEl = backdropEl.querySelector<HTMLElement>('.dt-ambient-pill');
    this.dotEls = Array.from(backdropEl.querySelectorAll<HTMLButtonElement>('.dt-ambient-dot'));
    this.reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

    this.presets = {
      compact: this.preparePreset('compact'),
      baseline: this.preparePreset('baseline'),
      endurance: this.preparePreset('endurance'),
    };

    this.scene = new THREE.Scene();
    const w = Math.max(1, window.innerWidth);
    const h = Math.max(1, window.innerHeight);
    this.camera = new THREE.PerspectiveCamera(36, w / h, 0.05, 30);

    this.renderer = new THREE.WebGLRenderer({
      alpha: true,
      antialias: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.canvasMount.appendChild(this.renderer.domElement);

    // Studio 3-point lighting matching Daedalus Studio
    this.hemiLight = new THREE.HemisphereLight(0xffffff, 0xd4d4d8, 0.95);
    this.scene.add(this.hemiLight);

    const key = new THREE.DirectionalLight(0xffffff, 1.45);
    key.position.set(1.8, 2.8, 1.6);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    key.shadow.camera.near = 0.2;
    key.shadow.camera.far = 10;
    const d = 1.25;
    key.shadow.camera.left = -d;
    key.shadow.camera.right = d;
    key.shadow.camera.top = d;
    key.shadow.camera.bottom = -d;
    this.scene.add(key);

    const rim = new THREE.DirectionalLight(0xffffff, 0.55);
    rim.position.set(-2.0, 1.2, -1.8);
    this.scene.add(rim);

    this.shadowMat = new THREE.ShadowMaterial({ opacity: 0.14 });
    const shadowPlane = new THREE.Mesh(new THREE.PlaneGeometry(4.0, 4.0), this.shadowMat);
    shadowPlane.rotation.x = -Math.PI * 0.5;
    shadowPlane.position.y = -0.15;
    shadowPlane.receiveShadow = true;
    this.scene.add(shadowPlane);

    this.aircraft = new AircraftMeshBuilder();
    this.scene.add(this.aircraft.rootGroup);
    this.applyPreset('baseline');

    this.applyTheme(isDarkTheme());
    this.cleanupTheme = observeThemeChange((dark) => this.applyTheme(dark));

    this.collectStages();
    this.bindEvents();
    this.updateFromScroll();
    this.renderFrame(0);
    this.startLoop();
  }

  private preparePreset(key: PresetKey): PreparedPreset {
    const designed = sizeMissionWing({ ...MISSION_PRESETS[key] });
    const rec = solveBatteryRecommendations(designed, 0);
    const pf = evaluatePreFlight(designed, rec.maidenSlideMm, 0);
    const { wingConfig, aeroModel } = buildSimAeroModel(designed, rec.maidenSlideMm, 0);
    return {
      wingConfig,
      aeroModel,
      spanLabel: `${designed.spanMm} mm`,
      sweepLabel: `+${designed.outboardSweepDeg.toFixed(1)} deg`,
      smLabel: `SM +${pf.staticMarginPct.toFixed(1)}%`,
    };
  }

  private collectStages(): void {
    const found = Array.from(document.querySelectorAll<HTMLElement>('[data-airframe-stage]'));
    found.sort((a, b) => {
      const idxA = parseInt(a.dataset.airframeStage || '0', 10);
      const idxB = parseInt(b.dataset.airframeStage || '0', 10);
      return idxA - idxB;
    });
    this.stageEls = found;
  }

  private applyTheme(isDark: boolean): void {
    this.shadowMat.opacity = isDark ? 0.34 : 0.14;
    this.hemiLight.groundColor.setHex(isDark ? 0x27272a : 0xd4d4d8);
  }

  private applyPreset(key: PresetKey): void {
    this.currentPresetKey = key;
    const p = this.presets[key];
    this.aircraft.rebuild(p.wingConfig, p.aeroModel);
    this.updatePillReadout(p);
  }

  private updatePillReadout(p: PreparedPreset): void {
    if (!this.pillEl) return;
    const textEl = this.pillEl.querySelector<HTMLElement>('.dt-ambient-pill-text');
    if (textEl) {
      const nameMap: Record<PresetKey, string> = {
        compact: 'Compact / 730 mm / ~24 min flight',
        baseline: 'Baseline / 800 mm / ~38 min flight',
        endurance: 'Endurance / 1000 mm / ~45 min flight',
      };
      textEl.textContent = nameMap[this.currentPresetKey] ?? `${p.spanLabel} / ${p.sweepLabel}`;
    }
  }

  private bindEvents(): void {
    window.addEventListener('resize', () => {
      const w = Math.max(1, window.innerWidth);
      const h = Math.max(1, window.innerHeight);
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w, h);
      this.updateFromScroll();
      this.renderFrame(0);
    });

    window.addEventListener(
      'scroll',
      () => {
        if (this.scrollPending) return;
        this.scrollPending = true;
        requestAnimationFrame(() => {
          this.scrollPending = false;
          this.updateFromScroll();
        });
      },
      { passive: true }
    );

    window.addEventListener('daedalus:preview-preset', ((evt: CustomEvent<{ presetKey: PresetKey }>) => {
      const key = evt.detail?.presetKey;
      if (key && this.presets[key]) {
        this.userExplorerPreset = key;
        if (this.nearestStage >= 5 && this.currentPresetKey !== key) {
          this.applyPreset(key);
        }
      }
    }) as EventListener);

    this.dotEls.forEach((dot) => {
      dot.addEventListener('click', () => {
        const stageIdx = parseInt(dot.dataset.dotStage || '1', 10);
        const target = this.stageEls.find(
          (el) => parseInt(el.dataset.airframeStage || '-1', 10) === stageIdx
        );
        if (target) {
          target.scrollIntoView({
            behavior: this.reducedMotion ? 'auto' : 'smooth',
            block: 'center',
          });
        }
      });
    });

    window.addEventListener('beforeunload', () => this.cleanupTheme(), { once: true });
  }

  private updateFromScroll(): void {
    if (this.stageEls.length === 0) {
      this.collectStages();
      if (this.stageEls.length === 0) return;
    }

    const viewportMid = window.innerHeight * 0.5;
    const centers = this.stageEls.map((el) => {
      const r = el.getBoundingClientRect();
      return r.top + r.height * 0.5;
    });

    // Determine bracketing stage indices for continuous interpolation
    let idxA = 0;
    let idxB = 0;
    let t = 0;

    if (viewportMid <= centers[0]) {
      idxA = 0;
      idxB = 0;
      t = 0;
    } else if (viewportMid >= centers[centers.length - 1]) {
      idxA = centers.length - 1;
      idxB = centers.length - 1;
      t = 0;
    } else {
      for (let i = 0; i < centers.length - 1; i += 1) {
        if (viewportMid >= centers[i] && viewportMid <= centers[i + 1]) {
          idxA = i;
          idxB = i + 1;
          const span = Math.max(1, centers[i + 1] - centers[i]);
          t = smoothstep01((viewportMid - centers[i]) / span);
          break;
        }
      }
    }

    const stageIdxA = Math.min(
      STAGE_KEYFRAMES.length - 1,
      parseInt(this.stageEls[idxA].dataset.airframeStage || '0', 10)
    );
    const stageIdxB = Math.min(
      STAGE_KEYFRAMES.length - 1,
      parseInt(this.stageEls[idxB].dataset.airframeStage || '0', 10)
    );

    const kfA = STAGE_KEYFRAMES[stageIdxA];
    const kfB = STAGE_KEYFRAMES[stageIdxB];

    const isMobile = window.innerWidth < 960;
    const aspect = window.innerWidth / Math.max(1, window.innerHeight);
    const portraitDistMult = aspect < 1 ? Math.max(1.0, 0.95 / Math.max(0.42, aspect)) : 1.0;
    const distMult = isMobile ? Math.max(1.26, portraitDistMult) : 1.0;

    this.targetYaw = lerp(kfA.yaw, kfB.yaw, t);
    this.targetPitch = lerp(kfA.pitch, kfB.pitch, t);
    this.targetDistance = lerp(kfA.distance, kfB.distance, t) * distMult;
    this.targetOffsetX = isMobile ? 0 : lerp(kfA.offsetFracX, kfB.offsetFracX, t);
    this.targetOffsetY = isMobile
      ? lerp(stageIdxA === 0 ? -0.24 : -0.04, stageIdxB === 0 ? -0.24 : -0.04, t)
      : lerp(kfA.offsetFracY, kfB.offsetFracY, t);
    this.targetRoll = lerp(kfA.rollRad, kfB.rollRad, t);
    this.targetAttitudePitch = lerp(kfA.pitchRad, kfB.pitchRad, t);
    this.targetExplode = lerp(kfA.explode, kfB.explode, t);

    const rawOpacity = lerp(kfA.opacity, kfB.opacity, t);
    if (isMobile) {
      const mobileCap = stageIdxA === 0 && t < 0.35 ? 0.92 : 0.26;
      this.targetOpacity = Math.min(rawOpacity, mobileCap);
    } else {
      this.targetOpacity = rawOpacity;
    }

    const nearest = t < 0.5 ? stageIdxA : stageIdxB;
    this.nearestStage = nearest;
    const desiredPreset = nearest >= 5 ? this.userExplorerPreset : STAGE_KEYFRAMES[nearest].presetKey;
    if (desiredPreset !== this.currentPresetKey) {
      this.applyPreset(desiredPreset);
    }

    // Sync subtle bottom-right stage pill (visible during Chapters 1-4)
    if (this.pillEl) {
      const showPill = nearest >= 1 && nearest <= 4;
      this.pillEl.classList.toggle('visible', showPill);
      this.dotEls.forEach((dot) => {
        const dStage = parseInt(dot.dataset.dotStage || '0', 10);
        dot.classList.toggle('active', dStage === nearest);
      });
    }
  }

  private renderFrame(dt: number): void {
    this.elapsedSec += dt;
    const factor = this.reducedMotion ? 1.0 : 1 - Math.exp(-7.0 * Math.max(0.001, dt));

    this.curYaw = lerp(this.curYaw, this.targetYaw, factor);
    this.curPitch = lerp(this.curPitch, this.targetPitch, factor);
    this.curDistance = lerp(this.curDistance, this.targetDistance, factor);
    this.curOffsetX = lerp(this.curOffsetX, this.targetOffsetX, factor);
    this.curOffsetY = lerp(this.curOffsetY, this.targetOffsetY, factor);
    this.curRoll = lerp(this.curRoll, this.targetRoll, factor);
    this.curAttitudePitch = lerp(this.curAttitudePitch, this.targetAttitudePitch, factor);
    this.curOpacity = lerp(this.curOpacity, this.targetOpacity, factor);
    this.curExplode = lerp(this.curExplode, this.targetExplode, factor);

    this.aircraft.setExplodeAmount(this.curExplode);
    this.backdropEl.style.opacity = this.curOpacity.toFixed(3);

    const idleYaw = this.reducedMotion ? 0 : Math.sin(this.elapsedSec * 0.34) * 0.08;
    const yaw = this.curYaw + idleYaw;

    const w = Math.max(1, window.innerWidth);
    const h = Math.max(1, window.innerHeight);
    this.camera.setViewOffset(w, h, this.curOffsetX * w, this.curOffsetY * h, w, h);

    this.camera.position.set(
      this.curDistance * Math.cos(this.curPitch) * Math.sin(yaw),
      this.curDistance * Math.sin(this.curPitch),
      this.curDistance * Math.cos(this.curPitch) * Math.cos(yaw)
    );
    this.camera.lookAt(0, 0.01, 0.04);

    const idleRoll = this.reducedMotion ? 0 : Math.sin(this.elapsedSec * 0.55) * 0.018;
    this.aircraft.rootGroup.rotation.z = this.curRoll + idleRoll;
    this.aircraft.rootGroup.rotation.x = this.curAttitudePitch;

    const activeStage = STAGE_KEYFRAMES[this.nearestStage];
    if (activeStage?.animateProps && !this.reducedMotion) {
      const aileron = Math.sin(this.elapsedSec * 1.4) * 0.45;
      const elevator = Math.cos(this.elapsedSec * 1.1) * 0.25;
      this.aircraft.animateSurfaces(dt, 0.55, aileron, elevator);
    } else {
      this.aircraft.animateSurfaces(0, 0, 0, 0);
    }

    this.renderer.render(this.scene, this.camera);
  }

  private startLoop(): void {
    const tick = (now: number) => {
      const dt = Math.min(0.05, Math.max(0, (now - this.lastTimeMs) / 1000));
      this.lastTimeMs = now;
      this.renderFrame(dt);
      this.rafId = requestAnimationFrame(tick);
    };
    this.rafId = requestAnimationFrame(tick);
  }
}
