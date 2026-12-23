/**
 * Interactive Mission Profile Explorer controller for the front page.
 * Reuses Studio sizing and SVG planform rendering without duplicating physics.
 */

import { renderPlanformSvg } from '../../studio/preflightViews';
import {
  evaluatePreFlight,
  MISSION_PRESETS,
  sizeMissionWing,
  solveBatteryRecommendations,
  type MissionInputs,
} from '../../studio/studioSizing';

const STUDIO_STORAGE_KEY = 'daedalus_studio_v1';

/**
 * Wires the MissionCompareCard preset buttons, sliders, SVG planform, and Studio handoff.
 */
export function initMissionCompare(rootEl: HTMLElement): void {
  const presetBtns = rootEl.querySelectorAll<HTMLButtonElement>('[data-mc-preset]');
  const slPayload = rootEl.querySelector<HTMLInputElement>('#mc-sl-payload');
  const slCruise = rootEl.querySelector<HTMLInputElement>('#mc-sl-cruise');
  const valPayload = rootEl.querySelector<HTMLElement>('#mc-val-payload');
  const valCruise = rootEl.querySelector<HTMLElement>('#mc-val-cruise');
  const svgPlanform = rootEl.querySelector<SVGSVGElement>('#mc-svg-planform');
  const openStudioBtn = rootEl.querySelector<HTMLButtonElement>('#mc-open-studio');

  let activePresetKey: 'compact' | 'baseline' | 'endurance' = 'baseline';
  let currentMission: MissionInputs = { ...MISSION_PRESETS.baseline };

  const setStat = (id: string, value: string) => {
    const el = rootEl.querySelector<HTMLElement>(`#mc-stat-${id}`);
    if (el) el.textContent = value;
  };

  const render = () => {
    const designed = sizeMissionWing({ ...currentMission });
    const rec = solveBatteryRecommendations(designed, 0);
    const pf = evaluatePreFlight(designed, rec.maidenSlideMm, 0);

    if (valPayload) valPayload.textContent = `${currentMission.payloadMassG} g`;
    if (valCruise) {
      const mph = Math.round(currentMission.cruiseSpeedMps * 2.23694);
      valCruise.textContent = `${currentMission.cruiseSpeedMps.toFixed(1)} m/s (${mph} mph)`;
    }

    if (svgPlanform) {
      renderPlanformSvg(svgPlanform, designed, pf);
    }

    setStat('span', `${designed.spanMm} mm`);
    setStat('chords', `${designed.rootChordMm.toFixed(1)} / ${designed.tipChordMm.toFixed(1)} mm`);
    setStat('sweep', `+${designed.outboardSweepDeg.toFixed(1)} deg`);
    setStat('sm', `${pf.verdict} (+${pf.staticMarginPct.toFixed(1)}%)`);
    setStat('stall', `${pf.trimmedStallMps.toFixed(1)} m/s (${Math.round(pf.trimmedStallMps * 2.23694)} mph)`);
    setStat('endur', `${pf.enduranceMin.toFixed(1)} min`);
    setStat(
      'strap',
      rec.requiredNoseBallastG > 0
        ? `Nose 0 + ${rec.requiredNoseBallastG} g ballast`
        : `+${rec.maidenSlideMm.toFixed(1)} mm aft of stop`
    );

    const allPass =
      designed.checks.stallPass &&
      designed.checks.spanPass &&
      designed.checks.massPass &&
      designed.checks.durationPass &&
      designed.checks.payloadPass;
    setStat('verdict', allPass ? 'Ready to Fly' : 'Check Limits');
  };

  const selectPreset = (key: 'compact' | 'baseline' | 'endurance') => {
    activePresetKey = key;
    currentMission = { ...MISSION_PRESETS[key] };
    if (slPayload) slPayload.value = String(currentMission.payloadMassG);
    if (slCruise) slCruise.value = String(currentMission.cruiseSpeedMps);
    presetBtns.forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.mcPreset === key);
    });
    window.dispatchEvent(new CustomEvent('daedalus:preview-preset', { detail: { presetKey: key } }));
    render();
  };

  presetBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const key = btn.dataset.mcPreset as 'compact' | 'baseline' | 'endurance';
      if (key && MISSION_PRESETS[key]) {
        selectPreset(key);
      }
    });
  });

  slPayload?.addEventListener('input', () => {
    currentMission.payloadMassG = parseFloat(slPayload.value);
    render();
  });

  slCruise?.addEventListener('input', () => {
    currentMission.cruiseSpeedMps = parseFloat(slCruise.value);
    render();
  });

  openStudioBtn?.addEventListener('click', () => {
    try {
      const designed = sizeMissionWing({ ...currentMission });
      const rec = solveBatteryRecommendations(designed, 0);
      const theme = document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
      localStorage.setItem(
        STUDIO_STORAGE_KEY,
        JSON.stringify({
          mission: currentMission,
          batterySlideMm: rec.maidenSlideMm,
          noseBallastG: 0,
          theme,
        })
      );
    } catch {
      // Ignore storage failures and navigate directly.
    }
    window.location.href = '/daedalus-thread/studio/';
  });

  selectPreset(activePresetKey);
}
