/**
 * RadioMaster Pocket ELRS (EdgeTX USB-C HID) and keyboard input controller.
 *
 * Uses the browser Web Gamepad API to read 4-channel sticks (Aileron, Elevator,
 * Throttle, Rudder) with per-channel axis mapping, inversion, deadzone, expo,
 * 1-click stick detection, and persistent localStorage calibration.
 */

import type { FlightControls } from './flightDynamics';

export type ControlChannel = 'aileron' | 'elevator' | 'throttle' | 'rudder';

export interface AxisBinding {
  axis: number;
  invert: boolean;
}

export interface RadioMappingConfig {
  presetId: string;
  deadzone: number;
  expo: number;
  channels: Record<ControlChannel, AxisBinding>;
}

export interface RadioStatus {
  connected: boolean;
  deviceId: string | null;
  rawAxes: number[];
  source: 'gamepad' | 'keyboard';
  controls: FlightControls;
}

const STORAGE_KEY = 'daedalus_sim_radio_v1';

export const RADIO_PRESETS: Record<string, RadioMappingConfig> = {
  'edgetx-aetr': {
    presetId: 'edgetx-aetr',
    deadzone: 0.03,
    expo: 0.2,
    channels: {
      aileron: { axis: 0, invert: false },
      elevator: { axis: 1, invert: true },
      throttle: { axis: 2, invert: false },
      rudder: { axis: 3, invert: false },
    },
  },
  'edgetx-taer': {
    presetId: 'edgetx-taer',
    deadzone: 0.03,
    expo: 0.2,
    channels: {
      throttle: { axis: 0, invert: false },
      aileron: { axis: 1, invert: false },
      elevator: { axis: 2, invert: true },
      rudder: { axis: 3, invert: false },
    },
  },
  'gamepad-mode2': {
    presetId: 'gamepad-mode2',
    deadzone: 0.06,
    expo: 0.2,
    channels: {
      rudder: { axis: 0, invert: false },
      throttle: { axis: 1, invert: true },
      aileron: { axis: 2, invert: false },
      elevator: { axis: 3, invert: true },
    },
  },
};

function cloneConfig(cfg: RadioMappingConfig): RadioMappingConfig {
  return {
    presetId: cfg.presetId,
    deadzone: cfg.deadzone,
    expo: cfg.expo,
    channels: {
      aileron: { ...cfg.channels.aileron },
      elevator: { ...cfg.channels.elevator },
      throttle: { ...cfg.channels.throttle },
      rudder: { ...cfg.channels.rudder },
    },
  };
}

function applyDeadzoneAndExpo(raw: number, deadzone: number, expo: number): number {
  const absVal = Math.abs(raw);
  if (absVal <= deadzone) {
    return 0;
  }
  const norm = (absVal - deadzone) / Math.max(0.01, 1 - deadzone);
  const curved = (1 - expo) * norm + expo * norm * norm * norm;
  return Math.sign(raw) * Math.min(1, curved);
}

/**
 * Manages USB HID gamepad polling (RadioMaster Pocket) and keyboard fallback.
 */
export class RadioInputManager {
  private mapping: RadioMappingConfig;
  private keysDown = new Set<string>();
  private kbThrottle = 0.45;
  private kbAileron = 0;
  private kbElevator = 0;
  private kbRudder = 0;

  private detectingChannel: ControlChannel | null = null;
  private detectBaseline: number[] = [];
  private onDetectComplete: ((ch: ControlChannel, axis: number, invert: boolean) => void) | null = null;

  constructor() {
    this.mapping = this.loadMapping();
    this.bindKeyboardListeners();
  }

  private loadMapping(): RadioMappingConfig {
    try {
      const raw = localStorage.getItem(STORAGE_KEY);
      if (raw) {
        const parsed = JSON.parse(raw) as RadioMappingConfig;
        if (parsed?.channels?.aileron && parsed?.channels?.throttle) {
          return cloneConfig(parsed);
        }
      }
    } catch {
      // Ignore storage errors in restricted contexts.
    }
    return cloneConfig(RADIO_PRESETS['edgetx-aetr']);
  }

  public saveMapping(): void {
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(this.mapping));
    } catch {
      // Ignore storage errors.
    }
  }

  public getMapping(): RadioMappingConfig {
    return this.mapping;
  }

  public applyPreset(presetId: string): void {
    const preset = RADIO_PRESETS[presetId];
    if (!preset) return;
    this.mapping = cloneConfig(preset);
    this.saveMapping();
  }

  public setChannelBinding(ch: ControlChannel, axis: number, invert: boolean): void {
    this.mapping.presetId = 'custom';
    this.mapping.channels[ch] = { axis, invert };
    this.saveMapping();
  }

  public setDeadzoneExpo(deadzone: number, expo: number): void {
    this.mapping.deadzone = Math.max(0, Math.min(0.25, deadzone));
    this.mapping.expo = Math.max(0, Math.min(0.75, expo));
    this.saveMapping();
  }

  public setKeyboardThrottle(val: number): void {
    this.kbThrottle = Math.max(0, Math.min(1, val));
  }

  /**
   * Starts 1-click stick detection for a target flight channel.
   */
  public startDetect(
    ch: ControlChannel,
    callback: (ch: ControlChannel, axis: number, invert: boolean) => void
  ): boolean {
    const pad = this.selectPreferredGamepad();
    if (!pad) return false;
    this.detectingChannel = ch;
    this.detectBaseline = Array.from(pad.axes);
    this.onDetectComplete = callback;
    return true;
  }

  public cancelDetect(): void {
    this.detectingChannel = null;
    this.onDetectComplete = null;
  }

  private bindKeyboardListeners(): void {
    window.addEventListener('keydown', (e) => {
      this.keysDown.add(e.code);
    });
    window.addEventListener('keyup', (e) => {
      this.keysDown.delete(e.code);
    });
    window.addEventListener('blur', () => {
      this.keysDown.clear();
    });
  }

  private selectPreferredGamepad(): Gamepad | null {
    if (typeof navigator === 'undefined' || !navigator.getGamepads) {
      return null;
    }
    const pads = Array.from(navigator.getGamepads()).filter((p): p is Gamepad => Boolean(p && p.connected));
    if (pads.length === 0) {
      return null;
    }
    const rcRegex = /edgetx|opentx|radiomaster|pocket|tx|joystick|frsky|jumper/i;
    return pads.find((p) => rcRegex.test(p.id)) ?? pads[0];
  }

  /**
   * Polls either the connected RadioMaster Pocket HID gamepad or keyboard fallback.
   */
  public poll(dt: number): RadioStatus {
    const pad = this.selectPreferredGamepad();
    if (pad) {
      const axes = Array.from(pad.axes);

      // Handle 1-click stick detection if active.
      if (this.detectingChannel !== null && this.onDetectComplete) {
        let bestIdx = -1;
        let bestDelta = 0.35;
        for (let i = 0; i < axes.length; i += 1) {
          const base = this.detectBaseline[i] ?? 0;
          const delta = Math.abs(axes[i] - base);
          if (delta > bestDelta) {
            bestDelta = delta;
            bestIdx = i;
          }
        }
        if (bestIdx >= 0) {
          const ch = this.detectingChannel;
          const cb = this.onDetectComplete;
          const movedNeg = axes[bestIdx] - (this.detectBaseline[bestIdx] ?? 0) < 0;
          const invert = ch === 'throttle' ? movedNeg && axes[bestIdx] < 0 : false;
          this.setChannelBinding(ch, bestIdx, invert);
          this.detectingChannel = null;
          this.onDetectComplete = null;
          cb(ch, bestIdx, invert);
        }
      }

      const readStick = (ch: ControlChannel): number => {
        const b = this.mapping.channels[ch];
        const raw = axes[b.axis] ?? 0;
        const signed = b.invert ? -raw : raw;
        return applyDeadzoneAndExpo(signed, this.mapping.deadzone, this.mapping.expo);
      };

      const thrBind = this.mapping.channels.throttle;
      const rawThr = axes[thrBind.axis] ?? -1;
      const signedThr = thrBind.invert ? -rawThr : rawThr;
      const throttle = Math.max(0, Math.min(1, (signedThr + 1) * 0.5));

      return {
        connected: true,
        deviceId: pad.id,
        rawAxes: axes,
        source: 'gamepad',
        controls: {
          aileron: readStick('aileron'),
          elevator: readStick('elevator'),
          throttle,
          rudder: readStick('rudder'),
        },
      };
    }

    // Smooth keyboard fallback when no USB radio/gamepad is plugged in.
    const rate = Math.min(1, dt * 8.5);
    const targetAil =
      (this.keysDown.has('KeyD') || this.keysDown.has('ArrowRight') ? 1 : 0) -
      (this.keysDown.has('KeyA') || this.keysDown.has('ArrowLeft') ? 1 : 0);
    const targetElev =
      (this.keysDown.has('KeyS') || this.keysDown.has('ArrowDown') ? 1 : 0) -
      (this.keysDown.has('KeyW') || this.keysDown.has('ArrowUp') ? 1 : 0);
    const targetRud =
      (this.keysDown.has('KeyE') ? 1 : 0) -
      (this.keysDown.has('KeyQ') ? 1 : 0);

    if (this.keysDown.has('ShiftLeft') || this.keysDown.has('ShiftRight') || this.keysDown.has('KeyR')) {
      this.kbThrottle = Math.min(1, this.kbThrottle + dt * 0.45);
    }
    if (this.keysDown.has('ControlLeft') || this.keysDown.has('ControlRight') || this.keysDown.has('KeyF')) {
      this.kbThrottle = Math.max(0, this.kbThrottle - dt * 0.45);
    }

    this.kbAileron += (targetAil - this.kbAileron) * rate;
    this.kbElevator += (targetElev - this.kbElevator) * rate;
    this.kbRudder += (targetRud - this.kbRudder) * rate;

    return {
      connected: false,
      deviceId: null,
      rawAxes: [],
      source: 'keyboard',
      controls: {
        aileron: this.kbAileron,
        elevator: this.kbElevator,
        throttle: this.kbThrottle,
        rudder: this.kbRudder,
      },
    };
  }
}
