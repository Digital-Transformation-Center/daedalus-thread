/**
 * Main controller wiring the 6-DOF aerodynamics, RadioMaster Pocket HID input,
 * parametric HeeWing T1-S 3D mesh, flying field, and HUD telemetry.
 */

import * as THREE from 'three';
import { AircraftMeshBuilder } from './aircraftMesh';
import { FlightDynamics, type FlightState } from './flightDynamics';
import {
  RadioInputManager,
  type ControlChannel,
  type RadioStatus,
} from './radioInput';
import {
  computeAeroModel,
  WING_PRESETS,
  type AeroModel,
  type WingConfig,
} from './t1sSpecs';
import { WorldSceneManager, type CameraMode } from './worldScene';

/**
 * Bootstraps and runs the interactive 3D Daedalus Thread flight simulator.
 */
export class SimulatorApp {
  private currentConfig: WingConfig;
  private aero: AeroModel;
  private dynamics: FlightDynamics;
  private radio: RadioInputManager;
  private aircraft: AircraftMeshBuilder;
  private world: WorldSceneManager;

  private isPaused = false;
  private showVectors = false;
  private lastTimeMs = performance.now();
  private leftTipWorld = new THREE.Vector3();
  private rightTipWorld = new THREE.Vector3();

  constructor(viewportEl: HTMLElement) {
    this.currentConfig = { ...WING_PRESETS[0] };
    this.aero = computeAeroModel(this.currentConfig);
    this.dynamics = new FlightDynamics(this.aero);
    this.radio = new RadioInputManager();
    this.aircraft = new AircraftMeshBuilder();
    this.world = new WorldSceneManager(viewportEl);

    this.aircraft.rebuild(this.currentConfig, this.aero);
    this.world.scene.add(this.aircraft.rootGroup);

    this.bindUiEvents();
    this.syncWingUiFromConfig();
    this.syncRadioDrawerUi();
    this.updateAeroSummaryUi();

    requestAnimationFrame((now) => this.tick(now));
  }

  private el<T extends HTMLElement>(id: string): T | null {
    return document.getElementById(id) as T | null;
  }

  private applyWingConfig(cfg: WingConfig, resetPose = false): void {
    this.currentConfig = { ...cfg };
    this.aero = computeAeroModel(this.currentConfig);
    this.dynamics.setAeroModel(this.aero);
    this.aircraft.rebuild(this.currentConfig, this.aero);
    if (resetPose) {
      this.dynamics.resetCruise();
      this.world.clearTrails();
    }
    this.syncWingUiFromConfig();
    this.updateAeroSummaryUi();
  }

  private bindUiEvents(): void {
    // Wing preset selector.
    const presetSel = this.el<HTMLSelectElement>('wing-preset-select');
    if (presetSel) {
      presetSel.innerHTML = '';
      for (const p of WING_PRESETS) {
        const opt = document.createElement('option');
        opt.value = p.id;
        opt.textContent = p.name;
        presetSel.appendChild(opt);
      }
      presetSel.value = this.currentConfig.id;
      presetSel.addEventListener('change', () => {
        const found = WING_PRESETS.find((w) => w.id === presetSel.value);
        if (found) {
          this.applyWingConfig({ ...found }, false);
        }
      });
    }

    // Live wing geometry & balance sliders.
    const bindSlider = (id: string, onChange: (val: number) => void) => {
      const input = this.el<HTMLInputElement>(id);
      if (!input) return;
      input.addEventListener('input', () => {
        onChange(parseFloat(input.value));
      });
    };

    bindSlider('sl-span', (v) => {
      this.currentConfig.spanMm = v;
      this.applyWingConfig(this.currentConfig);
    });
    bindSlider('sl-ar', (v) => {
      this.currentConfig.aspectRatio = v;
      this.applyWingConfig(this.currentConfig);
    });
    bindSlider('sl-sweep', (v) => {
      this.currentConfig.outboardSweepDeg = v;
      if (this.currentConfig.sweepKinkYMm === null) {
        this.currentConfig.inboardSweepDeg = v;
      }
      this.applyWingConfig(this.currentConfig);
    });
    bindSlider('sl-dihedral', (v) => {
      this.currentConfig.dihedralDeg = v;
      this.applyWingConfig(this.currentConfig);
    });
    bindSlider('sl-ballast', (v) => {
      this.currentConfig.noseBallastG = v;
      this.currentConfig.cgOverridePctMac = undefined;
      this.applyWingConfig(this.currentConfig);
    });
    bindSlider('sl-wind', (v) => {
      this.dynamics.setWind(v, 45);
      const lbl = this.el('val-wind');
      if (lbl) lbl.textContent = `${v.toFixed(1)} m/s`;
    });

    // Action buttons.
    this.el('btn-launch')?.addEventListener('click', () => {
      this.radio.setKeyboardThrottle(0.75);
      this.dynamics.resetHandLaunch();
      this.world.clearTrails();
    });
    this.el('btn-cruise')?.addEventListener('click', () => {
      this.radio.setKeyboardThrottle(0.45);
      this.dynamics.resetCruise();
      this.world.clearTrails();
    });
    this.el('btn-pause')?.addEventListener('click', () => {
      this.togglePause();
    });

    // Camera buttons.
    document.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const mode = btn.getAttribute('data-cam') as CameraMode;
        this.setCameraMode(mode);
      });
    });

    // Visual toggles.
    this.el<HTMLInputElement>('chk-vectors')?.addEventListener('change', (e) => {
      this.showVectors = (e.target as HTMLInputElement).checked;
    });
    this.el<HTMLInputElement>('chk-trails')?.addEventListener('change', (e) => {
      this.world.setTrailsEnabled((e.target as HTMLInputElement).checked);
    });
    this.el<HTMLInputElement>('chk-yaw-assist')?.addEventListener('change', (e) => {
      this.dynamics.setAutoYawAssist((e.target as HTMLInputElement).checked);
    });
    this.el<HTMLInputElement>('chk-los-optics')?.addEventListener('change', (e) => {
      this.world.setLosOpticsEnabled((e.target as HTMLInputElement).checked);
    });

    // RadioMaster Pocket drawer controls.
    const drawer = this.el('radio-drawer');
    this.el('btn-radio-setup')?.addEventListener('click', () => {
      drawer?.classList.toggle('open');
    });
    this.el('btn-radio-close')?.addEventListener('click', () => {
      drawer?.classList.remove('open');
      this.radio.cancelDetect();
    });

    const radioPresetSel = this.el<HTMLSelectElement>('radio-preset-select');
    radioPresetSel?.addEventListener('change', () => {
      this.radio.applyPreset(radioPresetSel.value);
      this.syncRadioDrawerUi();
    });

    const channels: ControlChannel[] = ['aileron', 'elevator', 'throttle', 'rudder'];
    for (const ch of channels) {
      const axisSel = this.el<HTMLSelectElement>(`map-axis-${ch}`);
      const invChk = this.el<HTMLInputElement>(`map-inv-${ch}`);
      const detectBtn = this.el<HTMLButtonElement>(`btn-detect-${ch}`);

      axisSel?.addEventListener('change', () => {
        this.radio.setChannelBinding(ch, parseInt(axisSel.value, 10), Boolean(invChk?.checked));
      });
      invChk?.addEventListener('change', () => {
        this.radio.setChannelBinding(ch, parseInt(axisSel?.value ?? '0', 10), invChk.checked);
      });
      detectBtn?.addEventListener('click', () => {
        const started = this.radio.startDetect(ch, () => {
          detectBtn.textContent = 'Detect Stick';
          detectBtn.classList.remove('detecting');
          this.syncRadioDrawerUi();
        });
        if (started) {
          detectBtn.textContent = 'Move Stick...';
          detectBtn.classList.add('detecting');
        }
      });
    }

    bindSlider('sl-expo', (v) => {
      const dz = parseFloat(this.el<HTMLInputElement>('sl-deadzone')?.value ?? '0.03');
      this.radio.setDeadzoneExpo(dz, v);
      const lbl = this.el('val-expo');
      if (lbl) lbl.textContent = `${Math.round(v * 100)}%`;
    });
    bindSlider('sl-deadzone', (v) => {
      const ex = parseFloat(this.el<HTMLInputElement>('sl-expo')?.value ?? '0.2');
      this.radio.setDeadzoneExpo(v, ex);
      const lbl = this.el('val-deadzone');
      if (lbl) lbl.textContent = `${Math.round(v * 100)}%`;
    });

    // Global keyboard shortcuts.
    window.addEventListener('keydown', (e) => {
      if (e.code === 'Space') {
        e.preventDefault();
        this.radio.setKeyboardThrottle(0.75);
        this.dynamics.resetHandLaunch();
        this.world.clearTrails();
      } else if (e.code === 'KeyX') {
        this.radio.setKeyboardThrottle(0.45);
        this.dynamics.resetCruise();
        this.world.clearTrails();
      } else if (e.code === 'KeyP') {
        this.togglePause();
      } else if (e.code === 'KeyC') {
        const modes: CameraMode[] = ['chase', 'fpv', 'los', 'orbit'];
        const next = modes[(modes.indexOf(this.world.getCameraMode()) + 1) % modes.length];
        this.setCameraMode(next);
      }
    });
  }

  private togglePause(): void {
    this.isPaused = !this.isPaused;
    const btn = this.el('btn-pause');
    if (btn) btn.textContent = this.isPaused ? 'Resume (P)' : 'Pause (P)';
  }

  private setCameraMode(mode: CameraMode): void {
    this.world.setCameraMode(mode);
    document.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((btn) => {
      btn.classList.toggle('active', btn.getAttribute('data-cam') === mode);
    });
  }

  private syncWingUiFromConfig(): void {
    const setSlider = (id: string, valId: string, num: number, suffix: string, digits = 0) => {
      const sl = this.el<HTMLInputElement>(id);
      const lbl = this.el(valId);
      if (sl) sl.value = String(num);
      if (lbl) lbl.textContent = `${num.toFixed(digits)} ${suffix}`;
    };

    setSlider('sl-span', 'val-span', this.currentConfig.spanMm, 'mm', 0);
    setSlider('sl-ar', 'val-ar', this.currentConfig.aspectRatio, '', 1);
    const sweepVal = this.currentConfig.sweepKinkYMm
      ? this.currentConfig.outboardSweepDeg
      : this.currentConfig.inboardSweepDeg;
    setSlider('sl-sweep', 'val-sweep', sweepVal, 'deg', 1);
    setSlider('sl-dihedral', 'val-dihedral', this.currentConfig.dihedralDeg, 'deg', 1);
    setSlider('sl-ballast', 'val-ballast', this.currentConfig.noseBallastG, 'g', 0);

    const desc = this.el('wing-desc');
    if (desc) desc.textContent = this.currentConfig.description;
  }

  private syncRadioDrawerUi(): void {
    const map = this.radio.getMapping();
    const presetSel = this.el<HTMLSelectElement>('radio-preset-select');
    if (presetSel) {
      presetSel.value = map.presetId in { 'edgetx-aetr': 1, 'edgetx-taer': 1, 'gamepad-mode2': 1 }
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
    const expoSl = this.el<HTMLInputElement>('sl-expo');
    const dzSl = this.el<HTMLInputElement>('sl-deadzone');
    if (expoSl) expoSl.value = String(map.expo);
    if (dzSl) dzSl.value = String(map.deadzone);
    const expoLbl = this.el('val-expo');
    const dzLbl = this.el('val-deadzone');
    if (expoLbl) expoLbl.textContent = `${Math.round(map.expo * 100)}%`;
    if (dzLbl) dzLbl.textContent = `${Math.round(map.deadzone * 100)}%`;
  }

  private updateAeroSummaryUi(): void {
    const a = this.aero;
    const set = (id: string, txt: string) => {
      const node = this.el(id);
      if (node) node.textContent = txt;
    };
    set('spec-auw', `${(a.totalMassKg * 1000).toFixed(0)} g`);
    set('spec-area', `${a.wingAreaM2.toFixed(3)} m2`);
    set('spec-stall', `${a.stallSpeedMps.toFixed(1)} m/s`);
    set('spec-cg', `${a.cgPctMac.toFixed(1)}% MAC`);

    const smPct = a.staticMargin * 100;
    const badge = this.el('stability-badge');
    if (badge) {
      badge.textContent = `SM ${smPct >= 0 ? '+' : ''}${smPct.toFixed(1)}%`;
      badge.className = 'sm-badge';
      if (smPct < 3) {
        badge.classList.add('sm-danger');
      } else if (smPct < 8) {
        badge.classList.add('sm-warn');
      } else {
        badge.classList.add('sm-ok');
      }
    }
  }

  private updateHud(s: FlightState, radio: RadioStatus): void {
    const set = (id: string, txt: string) => {
      const node = this.el(id);
      if (node) node.textContent = txt;
    };

    set('hud-ias', `${s.airspeedMps.toFixed(1)} m/s`);
    set('hud-alt', `${Math.max(0, s.position.y).toFixed(1)} m`);
    set('hud-thr', `${Math.round(radio.controls.throttle * 100)}%`);
    set('hud-aoa', `${s.alphaDeg.toFixed(1)} deg`);
    set('hud-ld', `${s.liftToDrag.toFixed(1)}`);
    set('hud-pwr', `${s.powerWatts.toFixed(0)} W`);

    // Radio connection pill.
    const pill = this.el('radio-pill');
    if (pill) {
      if (radio.connected) {
        pill.textContent = `HID: ${radio.deviceId?.slice(0, 22) ?? 'Radio Connected'}`;
        pill.className = 'radio-pill connected';
      } else {
        pill.textContent = 'Keyboard Mode (Plug USB Radio)';
        pill.className = 'radio-pill';
      }
    }

    // Live raw axis bars inside RadioMaster drawer.
    for (let i = 0; i < 6; i += 1) {
      const bar = this.el(`raw-bar-${i}`);
      const valNode = this.el(`raw-val-${i}`);
      const v = radio.rawAxes[i] ?? 0;
      if (bar) {
        const pct = Math.max(0, Math.min(100, (v + 1) * 50));
        bar.style.width = `${pct.toFixed(1)}%`;
      }
      if (valNode) {
        valNode.textContent = radio.connected ? v.toFixed(2) : '--';
      }
    }

    // Artificial horizon & warnings.
    const horizon = this.el('horizon-inner');
    if (horizon) {
      const pitchPx = Math.max(-28, Math.min(28, s.pitchDeg * 1.1));
      horizon.style.transform = `translateY(${pitchPx.toFixed(1)}px) rotate(${(-s.rollDeg).toFixed(1)}deg)`;
    }

    const warnBanner = this.el('flight-warning');
    if (warnBanner) {
      if (s.isStalling) {
        warnBanner.textContent = 'STALL WARNING - LOWER NOSE / ADD THROTTLE';
        warnBanner.style.display = 'block';
      } else if (this.aero.staticMargin < 0.02) {
        warnBanner.textContent = 'TAIL-HEAVY CG (<2% SM) - ADD NOSE BALLAST OR SWITCH TO CRANKED WING';
        warnBanner.style.display = 'block';
      } else {
        warnBanner.style.display = 'none';
      }
    }
  }

  private tick(nowMs: number): void {
    requestAnimationFrame((t) => this.tick(t));
    const dt = Math.min(0.05, Math.max(0.001, (nowMs - this.lastTimeMs) * 0.001));
    this.lastTimeMs = nowMs;

    const radioStatus = this.radio.poll(dt);
    const state = this.isPaused
      ? this.dynamics.getState()
      : this.dynamics.step(dt, radioStatus.controls);

    const losScale = this.world.stepLosOptics(state.position, dt);
    this.aircraft.setVisualScale(losScale);
    this.aircraft.updateVisuals(state, radioStatus.controls, dt, this.showVectors);
    this.aircraft.getWingtipWorldPositions(this.leftTipWorld, this.rightTipWorld);
    this.world.update(
      state.position,
      state.orientation,
      this.leftTipWorld,
      this.rightTipWorld,
      dt
    );
    this.updateHud(state, radioStatus);
  }
}
