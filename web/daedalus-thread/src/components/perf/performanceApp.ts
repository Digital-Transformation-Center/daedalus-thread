/**
 * Interactive UI controller for the Daedalus Thread Flight Performance &
 * Battery-Strap Checker (/daedalus-thread/performance/).
 */

import {
  evaluateBatterySlide,
  solveSlideForTargetMac,
  type CalibrationParams,
  type PerfPoint,
  type WingSpec,
} from './performanceEngine';

interface ManifestWingEntry {
  wing: WingSpec;
  strap_recommendations: {
    maiden_25_mac: { battery_slide_mm: number; required_nose_ballast_g: number };
    optimal_cruise: { battery_slide_mm: number };
    aft_limit: { battery_slide_mm: number };
  };
}

interface PerformanceManifest {
  calibration: CalibrationParams;
  wings: ManifestWingEntry[];
}

const SVG_NS = 'http://www.w3.org/2000/svg';

function svgEl(tag: string, attrs: Record<string, string | number>): SVGElement {
  const el = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) {
    el.setAttribute(k, String(v));
  }
  return el;
}

/** Bootstraps the Flight Performance Checker page. */
export class PerformanceApp {
  private manifest: PerformanceManifest | null = null;
  private activeWing: WingSpec | null = null;
  private cal: CalibrationParams | null = null;
  private batterySlideMm = 3.0;
  private noseBallastG = 0.0;

  constructor() {
    this.init();
  }

  private el<T extends HTMLElement>(id: string): T | null {
    return document.getElementById(id) as T | null;
  }

  private async init(): Promise<void> {
    try {
      const resp = await fetch('/daedalus-thread/data/flight_performance.json');
      if (!resp.ok) {
        throw new Error(`HTTP ${resp.status}`);
      }
      this.manifest = (await resp.json()) as PerformanceManifest;
      this.cal = { ...this.manifest.calibration };

      const sel = this.el<HTMLSelectElement>('perf-wing-select');
      if (sel) {
        sel.innerHTML = '';
        for (const entry of this.manifest.wings) {
          const opt = document.createElement('option');
          opt.value = entry.wing.wing_id;
          opt.textContent = entry.wing.label;
          sel.appendChild(opt);
        }
        sel.addEventListener('change', () => {
          this.selectWing(sel.value);
        });
      }

      this.bindControls();
      if (this.manifest.wings.length > 0) {
        this.selectWing(this.manifest.wings[0].wing.wing_id);
      }
    } catch (err) {
      const msg = this.el('perf-status-note');
      if (msg) {
        msg.textContent = `Could not load flight_performance.json (${String(err)}). Run: python -m middleware.flight_performance --all --export-web`;
      }
    }
  }

  private selectWing(wingId: string): void {
    if (!this.manifest) return;
    const found = this.manifest.wings.find((w) => w.wing.wing_id === wingId);
    if (!found) return;
    this.activeWing = { ...found.wing };
    const rec = found.strap_recommendations.maiden_25_mac;
    this.batterySlideMm = rec.battery_slide_mm;
    this.noseBallastG = 0;

    const slSlide = this.el<HTMLInputElement>('sl-batt-slide');
    const slBallast = this.el<HTMLInputElement>('sl-perf-ballast');
    if (slSlide) slSlide.value = String(this.batterySlideMm);
    if (slBallast) slBallast.value = '0';
    this.updateAll();
  }

  private bindControls(): void {
    const bind = (id: string, cb: (v: number) => void) => {
      const input = this.el<HTMLInputElement>(id);
      if (!input) return;
      input.addEventListener('input', () => cb(parseFloat(input.value)));
    };

    bind('sl-batt-slide', (v) => {
      this.batterySlideMm = v;
      this.updateAll();
    });
    bind('sl-perf-ballast', (v) => {
      this.noseBallastG = v;
      this.updateAll();
    });
    bind('sl-bench-auw', (v) => {
      if (this.cal) {
        this.cal.benchmark_auw_g = v;
        this.updateAll();
      }
    });

    this.el('btn-snap-maiden')?.addEventListener('click', () => {
      if (!this.activeWing || !this.cal) return;
      const res = solveSlideForTargetMac(this.activeWing, this.cal, 25.0);
      this.batterySlideMm = res.slideMm;
      const sl = this.el<HTMLInputElement>('sl-batt-slide');
      if (sl) sl.value = String(this.batterySlideMm);
      this.updateAll();
    });

    this.el('btn-snap-optimal')?.addEventListener('click', () => {
      if (!this.activeWing || !this.cal) return;
      let bestSlide = 0;
      let bestEndur = -1;
      for (let s = 0; s <= 140; s += 2) {
        const pt = evaluateBatterySlide(this.activeWing, this.cal, s, this.noseBallastG);
        if (pt.static_margin_pct >= 12.0 && pt.cg_pct_mac <= 28.5 && pt.endurance_min > bestEndur) {
          bestEndur = pt.endurance_min;
          bestSlide = s;
        }
      }
      this.batterySlideMm = bestSlide;
      const sl = this.el<HTMLInputElement>('sl-batt-slide');
      if (sl) sl.value = String(this.batterySlideMm);
      this.updateAll();
    });

    this.el('btn-snap-nose')?.addEventListener('click', () => {
      this.batterySlideMm = 0;
      const sl = this.el<HTMLInputElement>('sl-batt-slide');
      if (sl) sl.value = '0';
      this.updateAll();
    });
  }

  private updateAll(): void {
    if (!this.activeWing || !this.cal) return;
    const w = this.activeWing;
    const cal = this.cal;
    const pt = evaluateBatterySlide(w, cal, this.batterySlideMm, this.noseBallastG);
    const sweep: PerfPoint[] = [];
    for (let s = 0; s <= cal.cabin_rail_max_slide_mm; s += 5) {
      sweep.push(evaluateBatterySlide(w, cal, s, this.noseBallastG));
    }

    const set = (id: string, txt: string) => {
      const node = this.el(id);
      if (node) node.textContent = txt;
    };

    set('val-batt-slide', `+${this.batterySlideMm.toFixed(1)} mm`);
    set('val-perf-ballast', `${this.noseBallastG.toFixed(0)} g`);
    set('val-bench-auw', `${cal.benchmark_auw_g.toFixed(0)} g`);

    set('sc-auw', `${pt.auw_g.toFixed(0)} g`);
    set('sc-loading', `${pt.wing_loading_g_dm2.toFixed(1)} g/dm2`);
    set('sc-cg', `${pt.cg_pct_mac.toFixed(1)}% MAC`);
    set('sc-sm', `${pt.static_margin_pct >= 0 ? '+' : ''}${pt.static_margin_pct.toFixed(1)}%`);
    set('sc-stall', `${pt.trimmed_stall_speed_mps.toFixed(2)} m/s`);
    set('sc-cruise', `${pt.best_cruise_speed_mps.toFixed(1)} m/s`);
    set('sc-ld', `${pt.trimmed_ld.toFixed(2)}`);
    set('sc-endur', `${pt.endurance_min.toFixed(1)} min (${pt.range_km.toFixed(0)} km)`);
    set('sc-climb', `${pt.max_climb_mps.toFixed(1)} m/s (T/W ${pt.static_twr.toFixed(2)})`);
    set('sc-trim', `${pt.elevator_trim_deg >= 0 ? '+' : ''}${pt.elevator_trim_deg.toFixed(1)} deg (${pt.tail_lift_n.toFixed(2)} N)`);
    set('sc-finger', `${pt.fingertip_check_mm.toFixed(1)} mm ${pt.fingertip_ref_label}`);

    const badge = this.el('perf-verdict-badge');
    if (badge) {
      badge.textContent = pt.stability_verdict;
      badge.className = 'sm-badge';
      if (pt.static_margin_pct < 3 || pt.cg_pct_mac < 18) badge.classList.add('sm-danger');
      else if (pt.static_margin_pct < 8) badge.classList.add('sm-warn');
      else badge.classList.add('sm-ok');
    }

    const maidenSol = solveSlideForTargetMac(w, cal, 25.0);
    const note = this.el('perf-status-note');
    if (note) {
      if (maidenSol.requiredBallastG > 0 && this.noseBallastG < maidenSol.requiredBallastG) {
        note.textContent = `This wing is tail-heavy even with the battery at 0 mm. Strap at 0 mm and add ~${maidenSol.requiredBallastG} g nose ballast (or switch to a cranked wing).`;
      } else {
        note.textContent = `Strap the 184 g Ovonic 4S pack's front edge +${this.batterySlideMm.toFixed(1)} mm aft of the nose stop, then verify level balance at ${pt.fingertip_check_mm.toFixed(1)} mm ${pt.fingertip_ref_label}.`;
      }
    }

    this.renderSideProfileSvg(w, cal, pt, sweep);
    this.renderPlanformSvg(w, pt);
    this.renderPerfCurvesSvg(sweep, pt);
  }

  private renderSideProfileSvg(
    w: WingSpec,
    cal: CalibrationParams,
    pt: PerfPoint,
    sweep: PerfPoint[]
  ): void {
    const svg = this.el<SVGSVGElement>('svg-side-profile');
    if (!svg) return;
    svg.innerHTML = '';

    // Map fuselage X relative to spar rod (mm): nose tip ~ -250 mm, tail ~ +410 mm.
    const mapX = (xFromRodMm: number) => 270 + xFromRodMm * 0.92;
    const baseY = 92;

    // Fuselage pod + boom + tail silhouette.
    const podPath = [
      `M ${mapX(-252)} ${baseY + 8}`,
      `Q ${mapX(-258)} ${baseY - 12} ${mapX(-225)} ${baseY - 22}`,
      `L ${mapX(-105)} ${baseY - 30}`,
      `L ${mapX(10)} ${baseY - 26}`,
      `L ${mapX(40)} ${baseY - 8}`,
      `L ${mapX(365)} ${baseY - 4}`,
      `L ${mapX(365)} ${baseY + 4}`,
      `L ${mapX(30)} ${baseY + 18}`,
      `L ${mapX(-225)} ${baseY + 18}`,
      'Z',
    ].join(' ');
    svg.appendChild(svgEl('path', { d: podPath, fill: '#1e293b', stroke: '#475569', 'stroke-width': 1.4 }));

    // Vertical tail fin & horizontal stabilizer.
    svg.appendChild(
      svgEl('polygon', {
        points: `${mapX(315)},${baseY - 4} ${mapX(350)},${baseY - 64} ${mapX(375)},${baseY - 64} ${mapX(370)},${baseY - 4}`,
        fill: '#334155',
        stroke: '#64748b',
        'stroke-width': 1.2,
      })
    );

    // Wing root airfoil cross-section at X_root_LE = -spar_x_from_le_mm.
    const xRootLeRod = -w.spar_x_from_le_mm;
    const xRootTeRod = xRootLeRod + w.root_chord_mm;
    svg.appendChild(
      svgEl('rect', {
        x: mapX(xRootLeRod),
        y: baseY - 14,
        width: (xRootTeRod - xRootLeRod) * 0.92,
        height: 18,
        rx: 7,
        fill: '#2563eb',
        'fill-opacity': 0.35,
        stroke: '#60a5fa',
        'stroke-width': 1.4,
      })
    );

    // Cabin floor rail & safe/caution/unstable strap zones (0..140 mm from nose stop).
    const noseStopFrontRod = cal.battery_nose_center_from_rod_mm - cal.battery_length_mm * 0.5; // -239.5 mm
    const railY = baseY + 12;
    for (const sPt of sweep) {
      const xPx = mapX(noseStopFrontRod + sPt.battery_slide_mm);
      const col = sPt.static_margin_pct >= 12 ? '#22c55e' : sPt.static_margin_pct >= 8 ? '#f59e0b' : '#ef4444';
      svg.appendChild(
        svgEl('rect', {
          x: xPx,
          y: railY - 3,
          width: 4.8,
          height: 5,
          fill: col,
          'fill-opacity': 0.55,
        })
      );
    }

    // Ruler ticks (0, 40, 80, 120 mm from nose stop).
    for (const tMm of [0, 40, 80, 120]) {
      const tx = mapX(noseStopFrontRod + tMm);
      svg.appendChild(svgEl('line', { x1: tx, y1: railY + 3, x2: tx, y2: railY + 9, stroke: '#94a3b8', 'stroke-width': 1 }));
      const lbl = svgEl('text', { x: tx, y: railY + 20, 'text-anchor': 'middle', fill: '#94a3b8', 'font-size': 11 });
      lbl.textContent = `${tMm}`;
      svg.appendChild(lbl);
    }

    // Active Ovonic 4S 1550 mAh battery pack (73 mm long).
    const battFrontRod = noseStopFrontRod + this.batterySlideMm;
    const battPx = mapX(battFrontRod);
    const battW = cal.battery_length_mm * 0.92;
    svg.appendChild(
      svgEl('rect', {
        x: battPx,
        y: baseY - 12,
        width: battW,
        height: 22,
        rx: 3,
        fill: '#0ea5e9',
        'fill-opacity': 0.45,
        stroke: '#38bdf8',
        'stroke-width': 1.8,
      })
    );
    const battLbl = svgEl('text', {
      x: battPx + battW * 0.5,
      y: baseY + 3,
      'text-anchor': 'middle',
      fill: '#e0f2fe',
      'font-size': 11,
      'font-weight': 700,
    });
    battLbl.textContent = '4S 1550';
    svg.appendChild(battLbl);

    // Strap front edge callout arrow.
    const strapLbl = svgEl('text', {
      x: battPx,
      y: baseY - 38,
      'text-anchor': 'middle',
      fill: '#38bdf8',
      'font-size': 12,
      'font-weight': 700,
    });
    strapLbl.textContent = `+${this.batterySlideMm.toFixed(0)} mm`;
    svg.appendChild(strapLbl);
    svg.appendChild(
      svgEl('line', {
        x1: battPx,
        y1: baseY - 34,
        x2: battPx,
        y2: baseY - 13,
        stroke: '#38bdf8',
        'stroke-width': 1.4,
        'stroke-dasharray': '2 2',
      })
    );

    // 45 mm carbon spar, live CG, and Neutral Point markers.
    svg.appendChild(svgEl('circle', { cx: mapX(0), cy: baseY - 5, r: 3.5, fill: '#f8fafc' }));
    const xCgRod = pt.x_cg_root_le_mm - w.spar_x_from_le_mm;
    const xNpRootLe = w.x_le_mac_mm + (pt.neutral_point_pct_mac / 100) * w.mac_mm;
    const xNpRod = xNpRootLe - w.spar_x_from_le_mm;

    svg.appendChild(svgEl('circle', { cx: mapX(xNpRod), cy: baseY - 16, r: 4.5, fill: '#38bdf8' }));
    svg.appendChild(
      svgEl('circle', {
        cx: mapX(xCgRod),
        cy: baseY - 16,
        r: 5.5,
        fill: pt.static_margin_pct >= 8 ? '#22c55e' : '#ef4444',
        stroke: '#f8fafc',
        'stroke-width': 1.4,
      })
    );

    const legend = svgEl('text', { x: 14, y: 18, fill: '#94a3b8', 'font-size': 12 });
    legend.textContent = 'HeeWing T1-S Side Profile | White = 45 mm Spar | Green/Red = CG | Blue = Neutral Point';
    svg.appendChild(legend);
  }

  private renderPlanformSvg(w: WingSpec, pt: PerfPoint): void {
    const svg = this.el<SVGSVGElement>('svg-planform');
    if (!svg) return;
    svg.innerHTML = '';

    const cx = 290;
    const rootLeY = 26;
    const halfSpan = w.span_mm * 0.5;
    const scale = Math.min(0.46, 220 / (halfSpan + 28));
    const halfFuse = 28 * scale;

    const mapW = (side: number, yMm: number, xMm: number) => [
      cx + side * (halfFuse + yMm * scale),
      rootLeY + xMm * scale,
    ];

    const inTan = Math.tan((w.inboard_sweep_deg * Math.PI) / 180);
    const outTan = Math.tan((w.outboard_sweep_deg * Math.PI) / 180);
    const leAt = (y: number) =>
      w.sweep_kink_y_mm && y > w.sweep_kink_y_mm
        ? w.sweep_kink_y_mm * inTan + (y - w.sweep_kink_y_mm) * outTan
        : y * inTan;

    for (const side of [-1, 1]) {
      const pts: number[][] = [mapW(side, 0, 0)];
      if (w.sweep_kink_y_mm) {
        pts.push(mapW(side, w.sweep_kink_y_mm, leAt(w.sweep_kink_y_mm)));
      }
      pts.push(mapW(side, halfSpan, leAt(halfSpan)));
      pts.push(mapW(side, halfSpan, leAt(halfSpan) + w.tip_chord_mm));
      if (w.sweep_kink_y_mm) {
        const cKink = w.root_chord_mm + (w.sweep_kink_y_mm / halfSpan) * (w.tip_chord_mm - w.root_chord_mm);
        pts.push(mapW(side, w.sweep_kink_y_mm, leAt(w.sweep_kink_y_mm) + cKink));
      }
      pts.push(mapW(side, 0, w.root_chord_mm));

      svg.appendChild(
        svgEl('polygon', {
          points: pts.map((p) => `${p[0].toFixed(1)},${p[1].toFixed(1)}`).join(' '),
          fill: '#1e293b',
          stroke: '#60a5fa',
          'stroke-width': 1.4,
        })
      );
    }

    // Green 22-28% MAC safe band & live CG line.
    const x22 = w.x_le_mac_mm + 0.22 * w.mac_mm;
    const x28 = w.x_le_mac_mm + 0.28 * w.mac_mm;
    const leftX = mapW(-1, halfSpan, 0)[0];
    const rightX = mapW(1, halfSpan, 0)[0];
    svg.appendChild(
      svgEl('rect', {
        x: leftX,
        y: rootLeY + x22 * scale,
        width: rightX - leftX,
        height: Math.max(2, (x28 - x22) * scale),
        fill: '#22c55e',
        'fill-opacity': 0.25,
      })
    );

    const cgY = rootLeY + pt.x_cg_root_le_mm * scale;
    const cgCol = pt.static_margin_pct >= 8 ? '#22c55e' : pt.static_margin_pct >= 3 ? '#f59e0b' : '#ef4444';
    svg.appendChild(svgEl('line', { x1: leftX - 8, y1: cgY, x2: rightX + 8, y2: cgY, stroke: cgCol, 'stroke-width': 2 }));

    const macLbl = svgEl('text', { x: 12, y: 18, fill: '#94a3b8', 'font-size': 12 });
    macLbl.textContent = `Planform: ${w.span_mm} mm | MAC ${w.mac_mm.toFixed(1)} mm | Green = 22-28% MAC`;
    svg.appendChild(macLbl);
  }

  private renderPerfCurvesSvg(sweep: PerfPoint[], active: PerfPoint): void {
    const svg = this.el<SVGSVGElement>('svg-perf-curves');
    if (!svg || sweep.length < 2) return;
    svg.innerHTML = '';

    const padL = 42;
    const padR = 44;
    const padT = 22;
    const padB = 26;
    const w = 540 - padL - padR;
    const h = 165 - padT - padB;

    const maxSlide = sweep[sweep.length - 1].battery_slide_mm;
    const mapX = (s: number) => padL + (s / maxSlide) * w;
    const mapSmY = (sm: number) => padT + h - ((Math.max(-2, Math.min(24, sm)) + 2) / 26) * h;

    const endurs = sweep.map((p) => p.endurance_min);
    const minE = Math.floor(Math.min(...endurs) - 1);
    const maxE = Math.ceil(Math.max(...endurs) + 1);
    const mapEndurY = (e: number) => padT + h - ((e - minE) / Math.max(1, maxE - minE)) * h;

    // Safe Static Margin >= 10% shaded top zone.
    const y10 = mapSmY(10);
    svg.appendChild(svgEl('rect', { x: padL, y: padT, width: w, height: Math.max(0, y10 - padT), fill: '#22c55e', 'fill-opacity': 0.12 }));

    // Grid & axes.
    svg.appendChild(svgEl('rect', { x: padL, y: padT, width: w, height: h, fill: 'none', stroke: '#334155', 'stroke-width': 1 }));

    const smPath = sweep
      .map((p, i) => `${i === 0 ? 'M' : 'L'} ${mapX(p.battery_slide_mm).toFixed(1)} ${mapSmY(p.static_margin_pct).toFixed(1)}`)
      .join(' ');
    svg.appendChild(svgEl('path', { d: smPath, fill: 'none', stroke: '#38bdf8', 'stroke-width': 2.2 }));

    const endurPath = sweep
      .map((p, i) => `${i === 0 ? 'M' : 'L'} ${mapX(p.battery_slide_mm).toFixed(1)} ${mapEndurY(p.endurance_min).toFixed(1)}`)
      .join(' ');
    svg.appendChild(svgEl('path', { d: endurPath, fill: 'none', stroke: '#22c55e', 'stroke-width': 2.2 }));

    // Active battery cursor.
    const cx = mapX(active.battery_slide_mm);
    svg.appendChild(svgEl('line', { x1: cx, y1: padT, x2: cx, y2: padT + h, stroke: '#f59e0b', 'stroke-width': 1.5, 'stroke-dasharray': '3 2' }));
    svg.appendChild(svgEl('circle', { cx, cy: mapSmY(active.static_margin_pct), r: 4, fill: '#38bdf8' }));
    svg.appendChild(svgEl('circle', { cx, cy: mapEndurY(active.endurance_min), r: 4, fill: '#22c55e' }));

    const title = svgEl('text', { x: padL, y: 14, fill: '#94a3b8', 'font-size': 12 });
    title.textContent = 'Blue = Static Margin (%) | Green = Endurance (min) vs. Battery Slide (mm)';
    svg.appendChild(title);

    for (const tick of [0, 35, 70, 105, 140]) {
      const tx = mapX(tick);
      const t = svgEl('text', { x: tx, y: padT + h + 16, 'text-anchor': 'middle', fill: '#94a3b8', 'font-size': 11 });
      t.textContent = `${tick}mm`;
      svg.appendChild(t);
    }
  }
}
