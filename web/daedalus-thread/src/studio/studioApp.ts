/**
 * Unified Daedalus Thread Studio controller orchestrating:
 *   1. Wing Design (mission parameters -> live 3D turntable)
 *   2. Pre-Flight Balance (battery strap position & trimmed performance)
 *   3. 3D Flight Simulator (RadioMaster Pocket ELRS USB HID + keyboard)
 */

import * as THREE from 'three';
import { AircraftMeshBuilder } from '../sim/aircraftMesh';
import { FlightDynamics, type FlightState } from '../sim/flightDynamics';
import { RadioInputManager, type ControlChannel, type RadioStatus } from '../sim/radioInput';
import { WorldSceneManager, type CameraMode } from '../sim/worldScene';
import { DesignTurntable } from './designViewport';
import { renderPerfCurvesSvg, renderPlanformSvg, renderSideProfileSvg } from './preflightViews';
import {
  buildSimAeroModel,
  evaluatePreFlight,
  MISSION_PRESETS,
  sizeMissionWing,
  solveBatteryRecommendations,
  type DesignedWing,
  type MissionInputs,
} from './studioSizing';

export type StudioStep = 'design' | 'preflight' | 'flight';

interface PersistedStudioState {
  mission: MissionInputs;
  batterySlideMm: number;
  noseBallastG: number;
  theme: 'light' | 'dark';
}

const STUDIO_STORAGE_KEY = 'daedalus_studio_v1';

/**
 * Coordinates all three Daedalus Thread Studio stages as one unified app.
 */
export class StudioApp {
  private mission: MissionInputs;
  private designedWing: DesignedWing;
  private batterySlideMm = 3.0;
  private noseBallastG = 0.0;
  private wingDirtyForPreflight = false;

  private activeStep: StudioStep;
  private theme: 'light' | 'dark' = 'light';

  private turntable: DesignTurntable | null = null;
  private simWorld: WorldSceneManager | null = null;
  private simAircraft: AircraftMeshBuilder | null = null;
  private simDynamics: FlightDynamics | null = null;
  private radio: RadioInputManager | null = null;

  private isPaused = false;
  private showVectors = false;
  private simLastTimeMs = performance.now();
  private leftTipWorld = new THREE.Vector3();
  private rightTipWorld = new THREE.Vector3();

  constructor(initialStep: StudioStep) {
    this.activeStep = initialStep;
    const saved = this.loadState();
    this.mission = saved?.mission
      ? {
          ...MISSION_PRESETS.baseline,
          ...saved.mission,
          autoPlanform: saved.mission.autoPlanform ?? true,
          autoSweep: saved.mission.autoSweep ?? true,
        }
      : { ...MISSION_PRESETS.baseline };
    this.designedWing = sizeMissionWing(this.mission);
    this.batterySlideMm = saved?.batterySlideMm ?? solveBatteryRecommendations(this.designedWing, 0).maidenSlideMm;
    this.noseBallastG = saved?.noseBallastG ?? 0;
    this.theme = saved?.theme ?? 'light';

    this.applyTheme(this.theme);
    this.initStep1Turntable();
    this.initStep3Flight();
    this.bindUi();
    this.syncDesignUi();
    this.syncPreflightUi();
    this.goToStep(initialStep, false);
  }

  private el<T extends HTMLElement>(id: string): T | null {
    return document.getElementById(id) as T | null;
  }

  private loadState(): PersistedStudioState | null {
    try {
      const raw = localStorage.getItem(STUDIO_STORAGE_KEY);
      return raw ? (JSON.parse(raw) as PersistedStudioState) : null;
    } catch {
      return null;
    }
  }

  private saveState(): void {
    try {
      const payload: PersistedStudioState = {
        mission: this.mission,
        batterySlideMm: this.batterySlideMm,
        noseBallastG: this.noseBallastG,
        theme: this.theme,
      };
      localStorage.setItem(STUDIO_STORAGE_KEY, JSON.stringify(payload));
    } catch {
      // Ignore storage failures.
    }
  }

  private applyTheme(theme: 'light' | 'dark'): void {
    this.theme = theme;
    document.documentElement.dataset.theme = theme;
    const btn = this.el('btn-theme');
    if (btn) btn.textContent = theme === 'dark' ? 'Light' : 'Dark';
    this.turntable?.setTheme(theme === 'dark');
    this.saveState();
  }

  private initStep1Turntable(): void {
    const mount = this.el('design-canvas-mount');
    if (!mount) return;
    this.turntable = new DesignTurntable(mount);
    this.turntable.setTheme(this.theme === 'dark');
    const { wingConfig, aeroModel } = buildSimAeroModel(this.designedWing, this.batterySlideMm, this.noseBallastG);
    this.turntable.updateWing(wingConfig, aeroModel);
  }

  private initStep3Flight(): void {
    const mount = this.el('sim-canvas-mount');
    if (!mount) return;
    const { wingConfig, aeroModel } = buildSimAeroModel(this.designedWing, this.batterySlideMm, this.noseBallastG);
    this.simDynamics = new FlightDynamics(aeroModel);
    this.radio = new RadioInputManager();
    this.simAircraft = new AircraftMeshBuilder();
    this.simAircraft.rebuild(wingConfig, aeroModel);
    this.simWorld = new WorldSceneManager(mount);
    this.simWorld.scene.add(this.simAircraft.rootGroup);
    this.syncRadioDrawerUi();
    requestAnimationFrame((now) => this.tickFlight(now));
  }

  public goToStep(step: StudioStep, pushHistory = true): void {
    this.activeStep = step;

    if (step === 'preflight' && this.wingDirtyForPreflight) {
      const rec = solveBatteryRecommendations(this.designedWing, this.noseBallastG);
      this.batterySlideMm = rec.maidenSlideMm;
      this.wingDirtyForPreflight = false;
      this.saveState();
    }

    if (step === 'flight' && this.simDynamics && this.simAircraft && this.simWorld) {
      const { wingConfig, aeroModel } = buildSimAeroModel(this.designedWing, this.batterySlideMm, this.noseBallastG);
      this.simDynamics.setAeroModel(aeroModel);
      this.simAircraft.rebuild(wingConfig, aeroModel);
      this.syncFlightSummaryUi();
    }

    document.querySelectorAll<HTMLElement>('[data-step-panel]').forEach((panel) => {
      panel.classList.toggle('active', panel.getAttribute('data-step-panel') === step);
    });
    document.querySelectorAll<HTMLButtonElement>('[data-step-btn]').forEach((btn) => {
      btn.classList.toggle('active', btn.getAttribute('data-step-btn') === step);
    });

    if (step === 'flight' && this.simWorld) {
      const mount = this.el('sim-canvas-mount');
      if (mount) {
        this.simWorld.onResize(mount);
        requestAnimationFrame(() => this.simWorld?.onResize(mount));
      }
    }

    const radioBtn = this.el('btn-radio-setup');
    const radioPill = this.el('radio-pill');
    if (radioBtn) radioBtn.style.display = step === 'flight' ? 'inline-flex' : 'none';
    if (radioPill) radioPill.style.display = step === 'flight' ? 'inline-flex' : 'none';
    if (step !== 'flight') {
      this.el('radio-drawer')?.classList.remove('open');
    }

    this.turntable?.setActive(step === 'design');
    if (step === 'preflight') {
      this.syncPreflightUi();
    }

    if (pushHistory) {
      const routeMap: Record<StudioStep, string> = {
        design: '/daedalus-thread/configurator/',
        preflight: '/daedalus-thread/performance/',
        flight: '/daedalus-thread/simulator/',
      };
      window.history.replaceState({}, '', routeMap[step]);
    }
  }

  private onMissionChanged(): void {
    this.designedWing = sizeMissionWing(this.mission);
    this.wingDirtyForPreflight = true;
    const { wingConfig, aeroModel } = buildSimAeroModel(this.designedWing, this.batterySlideMm, this.noseBallastG);
    this.turntable?.updateWing(wingConfig, aeroModel);
    this.syncDesignUi();
    this.saveState();
  }

  private bindUi(): void {
    this.el('btn-theme')?.addEventListener('click', () => {
      this.applyTheme(this.theme === 'light' ? 'dark' : 'light');
    });

    document.querySelectorAll<HTMLButtonElement>('[data-step-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const s = btn.getAttribute('data-step-btn') as StudioStep;
        if (s) this.goToStep(s);
      });
    });

    this.el('btn-to-preflight')?.addEventListener('click', () => this.goToStep('preflight'));
    this.el('btn-to-flight')?.addEventListener('click', () => this.goToStep('flight'));
    this.el('btn-back-design')?.addEventListener('click', () => this.goToStep('design'));

    // Step 1: Mission presets & sliders.
    document.querySelectorAll<HTMLButtonElement>('[data-mission-preset]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const id = btn.getAttribute('data-mission-preset') ?? 'baseline';
        const preset = MISSION_PRESETS[id];
        if (preset) {
          this.mission = { ...preset };
          this.onMissionChanged();
        }
      });
    });

    const bindSlider = (id: string, cb: (val: number) => void) => {
      const input = this.el<HTMLInputElement>(id);
      if (!input) return;
      input.addEventListener('input', () => cb(parseFloat(input.value)));
    };

    bindSlider('sl-cruise', (v) => { this.mission.presetId = 'custom'; this.mission.cruiseSpeedMps = v; this.onMissionChanged(); });
    bindSlider('sl-stall', (v) => { this.mission.presetId = 'custom'; this.mission.stallSpeedMaxMps = v; this.onMissionChanged(); });
    bindSlider('sl-payload', (v) => { this.mission.presetId = 'custom'; this.mission.payloadMassG = v; this.onMissionChanged(); });
    bindSlider('sl-span', (v) => { this.mission.presetId = 'custom'; this.mission.targetSpanMm = v; this.onMissionChanged(); });
    bindSlider('sl-duration', (v) => { this.mission.presetId = 'custom'; this.mission.durationTargetMin = v; this.onMissionChanged(); });
    bindSlider('sl-ar', (v) => {
      this.mission.presetId = 'custom';
      this.mission.autoPlanform = false;
      this.mission.aspectRatio = v;
      this.onMissionChanged();
    });
    bindSlider('sl-sweep', (v) => {
      this.mission.presetId = 'custom';
      this.mission.autoSweep = false;
      this.mission.outboardSweepDeg = v;
      this.onMissionChanged();
    });
    bindSlider('sl-dihedral', (v) => {
      this.mission.presetId = 'custom';
      this.mission.autoPlanform = false;
      this.mission.dihedralDeg = v;
      this.onMissionChanged();
    });

    this.el<HTMLInputElement>('chk-auto-planform')?.addEventListener('change', (e) => {
      this.mission.autoPlanform = (e.target as HTMLInputElement).checked;
      this.onMissionChanged();
    });

    this.el<HTMLInputElement>('chk-cranked')?.addEventListener('change', (e) => {
      this.mission.presetId = 'custom';
      this.mission.crankedSweep = (e.target as HTMLInputElement).checked;
      this.onMissionChanged();
    });
    this.el<HTMLInputElement>('chk-auto-sweep')?.addEventListener('change', (e) => {
      this.mission.autoSweep = (e.target as HTMLInputElement).checked;
      this.onMissionChanged();
    });

    // Step 2: Pre-Flight battery strap & ballast.
    bindSlider('sl-batt-slide', (v) => {
      this.batterySlideMm = v;
      this.syncPreflightUi();
      this.saveState();
    });
    bindSlider('sl-perf-ballast', (v) => {
      this.noseBallastG = v;
      this.syncPreflightUi();
      this.saveState();
    });

    this.el('btn-snap-maiden')?.addEventListener('click', () => {
      this.batterySlideMm = solveBatteryRecommendations(this.designedWing, this.noseBallastG).maidenSlideMm;
      this.syncPreflightUi();
      this.saveState();
    });
    this.el('btn-snap-optimal')?.addEventListener('click', () => {
      this.batterySlideMm = solveBatteryRecommendations(this.designedWing, this.noseBallastG).optimalSlideMm;
      this.syncPreflightUi();
      this.saveState();
    });
    this.el('btn-snap-nose')?.addEventListener('click', () => {
      this.batterySlideMm = 0;
      this.syncPreflightUi();
      this.saveState();
    });

    // Step 3: Flight controls, cameras, and RadioMaster Pocket drawer.
    this.el('btn-launch')?.addEventListener('click', () => {
      this.radio?.setKeyboardThrottle(0.75);
      this.simDynamics?.resetHandLaunch();
      this.simWorld?.clearTrails();
    });
    this.el('btn-cruise')?.addEventListener('click', () => {
      this.radio?.setKeyboardThrottle(0.45);
      this.simDynamics?.resetCruise();
      this.simWorld?.clearTrails();
    });
    this.el('btn-pause')?.addEventListener('click', () => this.togglePause());

    document.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const mode = btn.getAttribute('data-cam') as CameraMode;
        if (mode) this.setCameraMode(mode);
      });
    });

    this.el('btn-flight-opts')?.addEventListener('click', () => {
      this.el('flight-opts-pop')?.classList.toggle('open');
    });
    bindSlider('sl-wind', (v) => {
      this.simDynamics?.setWind(v, 45);
      const lbl = this.el('val-wind');
      if (lbl) lbl.textContent = `${v.toFixed(1)} m/s`;
    });
    this.el<HTMLInputElement>('chk-vectors')?.addEventListener('change', (e) => {
      this.showVectors = (e.target as HTMLInputElement).checked;
    });
    this.el<HTMLInputElement>('chk-trails')?.addEventListener('change', (e) => {
      this.simWorld?.setTrailsEnabled((e.target as HTMLInputElement).checked);
    });
    this.el<HTMLInputElement>('chk-yaw-assist')?.addEventListener('change', (e) => {
      this.simDynamics?.setAutoYawAssist((e.target as HTMLInputElement).checked);
    });
    this.el<HTMLInputElement>('chk-los-optics')?.addEventListener('change', (e) => {
      this.simWorld?.setLosOpticsEnabled((e.target as HTMLInputElement).checked);
    });

    // RadioMaster setup drawer.
    const drawer = this.el('radio-drawer');
    this.el('btn-radio-setup')?.addEventListener('click', () => drawer?.classList.toggle('open'));
    this.el('btn-radio-close')?.addEventListener('click', () => {
      drawer?.classList.remove('open');
      this.radio?.cancelDetect();
    });
    const radioPresetSel = this.el<HTMLSelectElement>('radio-preset-select');
    radioPresetSel?.addEventListener('change', () => {
      this.radio?.applyPreset(radioPresetSel.value);
      this.syncRadioDrawerUi();
    });

    const channels: ControlChannel[] = ['aileron', 'elevator', 'throttle', 'rudder'];
    for (const ch of channels) {
      const axisSel = this.el<HTMLSelectElement>(`map-axis-${ch}`);
      const invChk = this.el<HTMLInputElement>(`map-inv-${ch}`);
      const detectBtn = this.el<HTMLButtonElement>(`btn-detect-${ch}`);
      axisSel?.addEventListener('change', () => {
        this.radio?.setChannelBinding(ch, parseInt(axisSel.value, 10), Boolean(invChk?.checked));
      });
      invChk?.addEventListener('change', () => {
        this.radio?.setChannelBinding(ch, parseInt(axisSel?.value ?? '0', 10), invChk.checked);
      });
      detectBtn?.addEventListener('click', () => {
        if (!this.radio) return;
        const ok = this.radio.startDetect(ch, () => {
          detectBtn.textContent = 'Detect Stick';
          detectBtn.classList.remove('detecting');
          this.syncRadioDrawerUi();
        });
        if (ok) {
          detectBtn.textContent = 'Move Stick...';
          detectBtn.classList.add('detecting');
        }
      });
    }

    bindSlider('sl-expo', (v) => {
      const dz = parseFloat(this.el<HTMLInputElement>('sl-deadzone')?.value ?? '0.03');
      this.radio?.setDeadzoneExpo(dz, v);
      const lbl = this.el('val-expo');
      if (lbl) lbl.textContent = `${Math.round(v * 100)}%`;
    });
    bindSlider('sl-deadzone', (v) => {
      const ex = parseFloat(this.el<HTMLInputElement>('sl-expo')?.value ?? '0.2');
      this.radio?.setDeadzoneExpo(v, ex);
      const lbl = this.el('val-deadzone');
      if (lbl) lbl.textContent = `${Math.round(v * 100)}%`;
    });

    window.addEventListener('keydown', (e) => {
      if (this.activeStep !== 'flight') return;
      if (e.code === 'Space') {
        e.preventDefault();
        this.radio?.setKeyboardThrottle(0.75);
        this.simDynamics?.resetHandLaunch();
        this.simWorld?.clearTrails();
      } else if (e.code === 'KeyX') {
        this.radio?.setKeyboardThrottle(0.45);
        this.simDynamics?.resetCruise();
        this.simWorld?.clearTrails();
      } else if (e.code === 'KeyP') {
        this.togglePause();
      } else if (e.code === 'KeyC') {
        const modes: CameraMode[] = ['chase', 'fpv', 'los', 'orbit'];
        const cur = this.simWorld?.getCameraMode() ?? 'chase';
        this.setCameraMode(modes[(modes.indexOf(cur) + 1) % modes.length]);
      }
    });
  }

  private togglePause(): void {
    this.isPaused = !this.isPaused;
    const btn = this.el('btn-pause');
    if (btn) btn.textContent = this.isPaused ? 'Resume' : 'Pause';
  }

  private setCameraMode(mode: CameraMode): void {
    this.simWorld?.setCameraMode(mode);
    document.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((btn) => {
      btn.classList.toggle('active', btn.getAttribute('data-cam') === mode);
    });
  }

  private syncDesignUi(): void {
    const m = this.mission;
    const w = this.designedWing;
    const pf = evaluatePreFlight(w, this.batterySlideMm, this.noseBallastG);

    const setInput = (id: string, valId: string, num: number, suffix: string, digits = 0) => {
      const inp = this.el<HTMLInputElement>(id);
      const lbl = this.el(valId);
      if (inp) inp.value = String(num);
      if (lbl) lbl.textContent = `${num.toFixed(digits)}${suffix}`;
    };

    setInput('sl-cruise', 'val-cruise', m.cruiseSpeedMps, ' m/s', 1);
    setInput('sl-stall', 'val-stall', m.stallSpeedMaxMps, ' m/s', 1);
    setInput('sl-payload', 'val-payload', m.payloadMassG, ' g', 0);
    setInput('sl-span', 'val-span', m.targetSpanMm, ' mm', 0);
    setInput('sl-duration', 'val-duration', m.durationTargetMin, ' min', 0);
    setInput(
      'sl-ar',
      'val-ar',
      w.aspectRatio,
      w.autoPlanformApplied ? ' (Auto)' : '',
      1
    );
    setInput(
      'sl-sweep',
      'val-sweep',
      w.outboardSweepDeg,
      w.autoSweepApplied ? ' deg (Auto)' : ' deg',
      1
    );
    setInput(
      'sl-dihedral',
      'val-dihedral',
      w.dihedralDeg,
      w.autoPlanformApplied ? ' deg (Auto)' : ' deg',
      1
    );

    const chkPlanform = this.el<HTMLInputElement>('chk-auto-planform');
    if (chkPlanform) chkPlanform.checked = w.autoPlanformApplied;

    const chk = this.el<HTMLInputElement>('chk-cranked');
    if (chk) chk.checked = m.crankedSweep;
    const chkAuto = this.el<HTMLInputElement>('chk-auto-sweep');
    if (chkAuto) chkAuto.checked = m.autoSweep;

    document.querySelectorAll<HTMLButtonElement>('[data-mission-preset]').forEach((btn) => {
      btn.classList.toggle('active', btn.getAttribute('data-mission-preset') === m.presetId);
    });

    const setText = (id: string, txt: string) => {
      const n = this.el(id);
      if (n) n.textContent = txt;
    };

    setText('des-span', `${w.spanMm} mm`);
    setText('des-chords', `${w.rootChordMm.toFixed(1)} / ${w.tipChordMm.toFixed(1)} mm`);
    setText('des-area', `${w.wingAreaM2.toFixed(3)} m²`);
    setText('des-wmass', `${w.realWingMassG} g`);
    setText('des-auw', `${pf.auwG.toFixed(0)} g`);

    const setPill = (id: string, ok: boolean, label: string) => {
      const p = this.el(id);
      if (!p) return;
      p.textContent = label;
      p.className = `req-pill ${ok ? 'ok' : 'fail'}`;
    };
    setPill('req-stall', w.checks.stallPass, `Stall ${w.missionStallMps.toFixed(1)} m/s`);
    setPill('req-mass', w.checks.massPass, `Wing ${w.cadWingMassG} g`);
    setPill('req-dur', w.checks.durationPass, `Dur ${w.missionDurationMin.toFixed(0)} min`);
    setPill(
      'req-stability',
      w.nominalStaticMarginPct >= 8.0,
      `SM ${w.nominalStaticMarginPct >= 0 ? '+' : ''}${w.nominalStaticMarginPct.toFixed(1)}% · ${w.outboardSweepDeg.toFixed(1)}°`
    );
  }

  private syncPreflightUi(): void {
    const w = this.designedWing;
    const pf = evaluatePreFlight(w, this.batterySlideMm, this.noseBallastG);
    const rec = solveBatteryRecommendations(w, this.noseBallastG);

    const slSlide = this.el<HTMLInputElement>('sl-batt-slide');
    const slBallast = this.el<HTMLInputElement>('sl-perf-ballast');
    if (slSlide) slSlide.value = String(this.batterySlideMm);
    if (slBallast) slBallast.value = String(this.noseBallastG);

    const setText = (id: string, txt: string) => {
      const n = this.el(id);
      if (n) n.textContent = txt;
    };

    setText('val-batt-slide', `+${this.batterySlideMm.toFixed(1)} mm`);
    setText('val-perf-ballast', `${this.noseBallastG.toFixed(0)} g`);
    setText('pf-auw', `${pf.auwG.toFixed(0)} g`);
    setText('pf-loading', `${pf.wingLoadingGDm2.toFixed(1)} g/dm²`);
    setText('pf-cg', `${pf.cgPctMac.toFixed(1)}% MAC`);
    setText('pf-sm', `${pf.staticMarginPct >= 0 ? '+' : ''}${pf.staticMarginPct.toFixed(1)}%`);
    setText('pf-stall', `${pf.trimmedStallMps.toFixed(2)} m/s`);
    setText('pf-cruise', `${pf.bestCruiseMps.toFixed(1)} m/s`);
    setText('pf-ld', `${pf.trimmedLd.toFixed(2)}`);
    setText('pf-endur', `${pf.enduranceMin.toFixed(1)} min (${pf.rangeKm.toFixed(0)} km)`);
    setText('pf-climb', `${pf.maxClimbMps.toFixed(1)} m/s · T/W ${pf.staticTwr.toFixed(2)}`);
    setText('pf-trim', `${pf.elevatorTrimDeg >= 0 ? '+' : ''}${pf.elevatorTrimDeg.toFixed(1)}°`);
    setText('pf-finger', `${pf.fingertipCheckMm.toFixed(1)} mm ${pf.fingertipRefLabel}`);

    const badge = this.el('pf-verdict-badge');
    if (badge) {
      badge.textContent = pf.verdict;
      badge.className = 'status-dot-badge';
      if (pf.staticMarginPct < 3 || pf.cgPctMac < 18) badge.classList.add('danger');
      else if (pf.staticMarginPct < 8) badge.classList.add('warn');
      else badge.classList.add('ok');
    }

    const note = this.el('pf-strap-note');
    if (note) {
      if (rec.requiredNoseBallastG > 0 && this.noseBallastG < rec.requiredNoseBallastG) {
        note.textContent = `Aft-heavy at 0 mm. Strap battery at 0 mm and add ~${rec.requiredNoseBallastG} g nose ballast, or enable cranked sweep in Step 1.`;
      } else {
        note.textContent = `Strap the 184 g 4S pack +${this.batterySlideMm.toFixed(1)} mm aft of the nose stop (aft limit +${rec.aftLimitSlideMm.toFixed(0)} mm).`;
      }
    }

    const sideSvg = this.el<SVGSVGElement>('svg-side-profile');
    const planSvg = this.el<SVGSVGElement>('svg-planform');
    const curveSvg = this.el<SVGSVGElement>('svg-perf-curves');
    if (sideSvg) renderSideProfileSvg(sideSvg, w, pf);
    if (planSvg) renderPlanformSvg(planSvg, w, pf);
    if (curveSvg) renderPerfCurvesSvg(curveSvg, w, pf);
  }

  private syncFlightSummaryUi(): void {
    const pf = evaluatePreFlight(this.designedWing, this.batterySlideMm, this.noseBallastG);
    const lbl = this.el('flight-plane-pill');
    if (lbl) {
      lbl.textContent = `${this.designedWing.spanMm} mm · ${pf.auwG.toFixed(0)} g · SM ${pf.staticMarginPct >= 0 ? '+' : ''}${pf.staticMarginPct.toFixed(1)}%`;
    }
  }

  private syncRadioDrawerUi(): void {
    if (!this.radio) return;
    const map = this.radio.getMapping();
    const presetSel = this.el<HTMLSelectElement>('radio-preset-select');
    if (presetSel) {
      presetSel.value =
        map.presetId in { 'edgetx-aetr': 1, 'edgetx-taer': 1, 'gamepad-mode2': 1 }
          ? map.presetId
          : 'edgetx-aetr';
    }
    const channels: ControlChannel[] = ['aileron', 'elevator', 'throttle', 'rudder'];
    for (const ch of channels) {
      const axisSel = this.el<HTMLSelectElement>(`map-axis-${ch}`);
      const invChk = this.el<HTMLInputElement>(`map-inv-${ch}`);
      if (axisSel) axisSel.value = String(map.channels[ch].axis);
      if (invChk) invChk.checked = map.channels[ch].invert;
    }
  }

  private updateFlightHud(s: FlightState, radio: RadioStatus): void {
    const set = (id: string, txt: string) => {
      const n = this.el(id);
      if (n) n.textContent = txt;
    };
    set('hud-ias', `${s.airspeedMps.toFixed(1)} m/s`);
    set('hud-alt', `${Math.max(0, s.position.y).toFixed(1)} m`);
    set('hud-thr', `${Math.round(radio.controls.throttle * 100)}%`);
    set('hud-aoa', `${s.alphaDeg.toFixed(1)}°`);
    set('hud-ld', `${s.liftToDrag.toFixed(1)}`);
    set('hud-pwr', `${s.powerWatts.toFixed(0)} W`);

    const pill = this.el('radio-pill');
    if (pill) {
      if (radio.connected) {
        pill.textContent = radio.deviceId?.slice(0, 20) ?? 'HID Connected';
        pill.className = 'nav-pill connected';
      } else {
        pill.textContent = 'Keyboard';
        pill.className = 'nav-pill';
      }
    }

    for (let i = 0; i < 6; i += 1) {
      const bar = this.el(`raw-bar-${i}`);
      const valNode = this.el(`raw-val-${i}`);
      const v = radio.rawAxes[i] ?? 0;
      if (bar) bar.style.width = `${Math.max(0, Math.min(100, (v + 1) * 50)).toFixed(1)}%`;
      if (valNode) valNode.textContent = radio.connected ? v.toFixed(2) : '--';
    }

    const horizon = this.el('horizon-inner');
    if (horizon) {
      const pitchPx = Math.max(-24, Math.min(24, s.pitchDeg * 1.0));
      horizon.style.transform = `translateY(${pitchPx.toFixed(1)}px) rotate(${(-s.rollDeg).toFixed(1)}deg)`;
    }

    const warnBanner = this.el('flight-warning');
    if (warnBanner) {
      if (s.isStalling) {
        warnBanner.textContent = 'STALL';
        warnBanner.style.display = 'block';
      } else {
        warnBanner.style.display = 'none';
      }
    }
  }

  private tickFlight(nowMs: number): void {
    requestAnimationFrame((t) => this.tickFlight(t));
    if (this.activeStep !== 'flight' || !this.radio || !this.simDynamics || !this.simAircraft || !this.simWorld) {
      this.simLastTimeMs = nowMs;
      return;
    }
    const dt = Math.min(0.05, Math.max(0.001, (nowMs - this.simLastTimeMs) * 0.001));
    this.simLastTimeMs = nowMs;

    const radioStatus = this.radio.poll(dt);
    const state = this.isPaused ? this.simDynamics.getState() : this.simDynamics.step(dt, radioStatus.controls);
    const losScale = this.simWorld.stepLosOptics(state.position, dt);
    this.simAircraft.setVisualScale(losScale);
    this.simAircraft.updateVisuals(state, radioStatus.controls, dt, this.showVectors);
    this.simAircraft.getWingtipWorldPositions(this.leftTipWorld, this.rightTipWorld);
    this.simWorld.update(state.position, state.orientation, this.leftTipWorld, this.rightTipWorld, dt);
    this.updateFlightHud(state, radioStatus);
  }
}
