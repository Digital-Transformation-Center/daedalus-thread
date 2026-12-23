/**
 * Monochrome Apple-style technical SVG renderers for Step 2 (Pre-Flight Balance).
 * Uses semantic CSS custom properties so Light and Dark themes stay sharp.
 */

import {
  evaluatePreFlight,
  INTERNAL_T1S_CAL,
  type DesignedWing,
  type PreFlightState,
} from './studioSizing';

const SVG_NS = 'http://www.w3.org/2000/svg';

function svgEl(tag: string, attrs: Record<string, string | number>): SVGElement {
  const el = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) {
    el.setAttribute(k, String(v));
  }
  return el;
}

function statusColor(smPct: number): string {
  if (smPct >= 8) return 'var(--ok)';
  if (smPct >= 3) return 'var(--warn)';
  return 'var(--danger)';
}

/**
 * Renders the HeeWing T1-S side-profile battery strap diagram.
 */
export function renderSideProfileSvg(
  svg: SVGSVGElement,
  wing: DesignedWing,
  pf: PreFlightState
): void {
  svg.innerHTML = '';
  const cal = INTERNAL_T1S_CAL;
  const mapX = (xFromRodMm: number) => 270 + xFromRodMm * 0.92;
  const baseY = 88;

  // Fuselage pod + carbon boom + tail silhouette.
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

  svg.appendChild(
    svgEl('path', {
      d: podPath,
      fill: 'var(--surface-2)',
      stroke: 'var(--muted)',
      'stroke-width': 1.25,
    })
  );

  // Vertical tail fin.
  svg.appendChild(
    svgEl('polygon', {
      points: `${mapX(315)},${baseY - 4} ${mapX(350)},${baseY - 62} ${mapX(375)},${baseY - 62} ${mapX(370)},${baseY - 4}`,
      fill: 'var(--surface-2)',
      stroke: 'var(--muted)',
      'stroke-width': 1.2,
    })
  );

  // Wing root airfoil cross-section.
  const xRootLeRod = -wing.sparXFromLeMm;
  const xRootTeRod = xRootLeRod + wing.rootChordMm;
  svg.appendChild(
    svgEl('rect', {
      x: mapX(xRootLeRod),
      y: baseY - 13,
      width: (xRootTeRod - xRootLeRod) * 0.92,
      height: 17,
      rx: 7,
      fill: 'var(--fg)',
      'fill-opacity': 0.08,
      stroke: 'var(--fg)',
      'stroke-width': 1.3,
    })
  );

  // Cabin floor rail with safe/caution/unstable strap zones.
  const noseStopFrontRod = cal.batteryNoseCenterFromRodMm - cal.batteryLengthMm * 0.5;
  const railY = baseY + 12;
  for (let s = 0; s <= cal.cabinRailMaxSlideMm; s += 5) {
    const pt = evaluatePreFlight(wing, s, pf.noseBallastG);
    const xPx = mapX(noseStopFrontRod + s);
    const col = pt.staticMarginPct >= 12 ? 'var(--ok)' : pt.staticMarginPct >= 8 ? 'var(--warn)' : 'var(--danger)';
    svg.appendChild(
      svgEl('rect', {
        x: xPx,
        y: railY - 3,
        width: 4.8,
        height: 4.5,
        fill: col,
        'fill-opacity': 0.65,
      })
    );
  }

  for (const tMm of [0, 40, 80, 120]) {
    const tx = mapX(noseStopFrontRod + tMm);
    svg.appendChild(
      svgEl('line', { x1: tx, y1: railY + 3, x2: tx, y2: railY + 8, stroke: 'var(--muted)', 'stroke-width': 1 })
    );
    const lbl = svgEl('text', { x: tx, y: railY + 19, 'text-anchor': 'middle', fill: 'var(--muted)', 'font-size': 11 });
    lbl.textContent = `${tMm}`;
    svg.appendChild(lbl);
  }

  // Active 4S 1550 mAh battery pack (73 mm).
  const battFrontRod = noseStopFrontRod + pf.batterySlideMm;
  const battPx = mapX(battFrontRod);
  const battW = cal.batteryLengthMm * 0.92;
  svg.appendChild(
    svgEl('rect', {
      x: battPx,
      y: baseY - 12,
      width: battW,
      height: 22,
      rx: 4,
      fill: 'var(--fg)',
      'fill-opacity': 0.88,
    })
  );
  const battLbl = svgEl('text', {
    x: battPx + battW * 0.5,
    y: baseY + 3,
    'text-anchor': 'middle',
    fill: 'var(--bg)',
    'font-size': 10.5,
    'font-weight': 700,
  });
  battLbl.textContent = '4S 1550';
  svg.appendChild(battLbl);

  // Front-edge strap offset callout.
  const strapLbl = svgEl('text', {
    x: battPx,
    y: baseY - 38,
    'text-anchor': 'middle',
    fill: 'var(--fg)',
    'font-size': 11.5,
    'font-weight': 700,
  });
  strapLbl.textContent = `+${pf.batterySlideMm.toFixed(1)} mm`;
  svg.appendChild(strapLbl);
  svg.appendChild(
    svgEl('line', {
      x1: battPx,
      y1: baseY - 34,
      x2: battPx,
      y2: baseY - 13,
      stroke: 'var(--fg)',
      'stroke-width': 1.2,
      'stroke-dasharray': '2 2',
    })
  );

  // 45 mm spar dot, CG, and Neutral Point markers.
  svg.appendChild(svgEl('circle', { cx: mapX(0), cy: baseY - 4, r: 3.2, fill: 'var(--muted)' }));
  const xCgRod = pf.xCgRootLeMm - wing.sparXFromLeMm;
  const xNpRootLe = wing.xLeMacMm + (pf.neutralPointPctMac / 100) * wing.macMm;
  const xNpRod = xNpRootLe - wing.sparXFromLeMm;

  svg.appendChild(svgEl('circle', { cx: mapX(xNpRod), cy: baseY - 16, r: 4, fill: 'var(--muted)' }));
  svg.appendChild(
    svgEl('circle', {
      cx: mapX(xCgRod),
      cy: baseY - 16,
      r: 5,
      fill: statusColor(pf.staticMarginPct),
      stroke: 'var(--bg)',
      'stroke-width': 1.4,
    })
  );

  const legend = svgEl('text', { x: 12, y: 16, fill: 'var(--muted)', 'font-size': 11.5 });
  legend.textContent = 'Side Profile (mm aft of nose stop) · Dot = CG · Grey = Neutral Point';
  svg.appendChild(legend);
}

/**
 * Renders the top-down designed wing planform with MAC safe band and live CG line.
 */
export function renderPlanformSvg(
  svg: SVGSVGElement,
  wing: DesignedWing,
  pf: PreFlightState
): void {
  svg.innerHTML = '';
  const cx = 290;
  const rootLeY = 26;
  const halfSpan = wing.spanMm * 0.5;
  const scale = Math.min(0.46, 220 / (halfSpan + 28));
  const halfFuse = 28 * scale;

  const mapW = (side: number, yMm: number, xMm: number) => [
    cx + side * (halfFuse + yMm * scale),
    rootLeY + xMm * scale,
  ];

  const inTan = Math.tan((wing.inboardSweepDeg * Math.PI) / 180);
  const outTan = Math.tan((wing.outboardSweepDeg * Math.PI) / 180);
  const leAt = (y: number) =>
    wing.sweepKinkYMm !== null && y > wing.sweepKinkYMm
      ? wing.sweepKinkYMm * inTan + (y - wing.sweepKinkYMm) * outTan
      : y * inTan;

  for (const side of [-1, 1]) {
    const pts: number[][] = [mapW(side, 0, 0)];
    if (wing.sweepKinkYMm !== null) {
      pts.push(mapW(side, wing.sweepKinkYMm, leAt(wing.sweepKinkYMm)));
    }
    pts.push(mapW(side, halfSpan, leAt(halfSpan)));
    pts.push(mapW(side, halfSpan, leAt(halfSpan) + wing.tipChordMm));
    if (wing.sweepKinkYMm !== null) {
      const cKink = wing.rootChordMm + (wing.sweepKinkYMm / halfSpan) * (wing.tipChordMm - wing.rootChordMm);
      pts.push(mapW(side, wing.sweepKinkYMm, leAt(wing.sweepKinkYMm) + cKink));
    }
    pts.push(mapW(side, 0, wing.rootChordMm));

    svg.appendChild(
      svgEl('polygon', {
        points: pts.map((p) => `${p[0].toFixed(1)},${p[1].toFixed(1)}`).join(' '),
        fill: 'var(--surface-2)',
        stroke: 'var(--fg)',
        'stroke-width': 1.3,
      })
    );
  }

  // Safe 22-28% MAC band & live CG line.
  const x22 = wing.xLeMacMm + 0.22 * wing.macMm;
  const x28 = wing.xLeMacMm + 0.28 * wing.macMm;
  const leftX = mapW(-1, halfSpan, 0)[0];
  const rightX = mapW(1, halfSpan, 0)[0];
  svg.appendChild(
    svgEl('rect', {
      x: leftX,
      y: rootLeY + x22 * scale,
      width: rightX - leftX,
      height: Math.max(2, (x28 - x22) * scale),
      fill: 'var(--ok)',
      'fill-opacity': 0.22,
    })
  );

  const cgY = rootLeY + pf.xCgRootLeMm * scale;
  svg.appendChild(
    svgEl('line', {
      x1: leftX - 8,
      y1: cgY,
      x2: rightX + 8,
      y2: cgY,
      stroke: statusColor(pf.staticMarginPct),
      'stroke-width': 2,
    })
  );

  const lbl = svgEl('text', { x: 12, y: 16, fill: 'var(--muted)', 'font-size': 11.5 });
  lbl.textContent = `Planform (${wing.spanMm} mm) · MAC ${wing.macMm.toFixed(1)} mm · Shaded = 22–28% MAC`;
  svg.appendChild(lbl);
}

/**
 * Renders Static Margin (%) and Trimmed Endurance (min) vs. Battery Slide (mm).
 */
export function renderPerfCurvesSvg(
  svg: SVGSVGElement,
  wing: DesignedWing,
  active: PreFlightState
): void {
  svg.innerHTML = '';
  const maxSlide = INTERNAL_T1S_CAL.cabinRailMaxSlideMm;
  const sweep: PreFlightState[] = [];
  for (let s = 0; s <= maxSlide; s += 5) {
    sweep.push(evaluatePreFlight(wing, s, active.noseBallastG));
  }

  const padL = 38;
  const padR = 38;
  const padT = 22;
  const padB = 26;
  const w = 540 - padL - padR;
  const h = 165 - padT - padB;

  const mapX = (s: number) => padL + (s / maxSlide) * w;
  const mapSmY = (sm: number) => padT + h - ((Math.max(-2, Math.min(24, sm)) + 2) / 26) * h;

  const endurs = sweep.map((p) => p.enduranceMin);
  const minE = Math.floor(Math.min(...endurs) - 1);
  const maxE = Math.ceil(Math.max(...endurs) + 1);
  const mapEndurY = (e: number) => padT + h - ((e - minE) / Math.max(1, maxE - minE)) * h;

  const y10 = mapSmY(10);
  svg.appendChild(
    svgEl('rect', {
      x: padL,
      y: padT,
      width: w,
      height: Math.max(0, y10 - padT),
      fill: 'var(--ok)',
      'fill-opacity': 0.1,
    })
  );

  svg.appendChild(
    svgEl('rect', {
      x: padL,
      y: padT,
      width: w,
      height: h,
      fill: 'none',
      stroke: 'var(--hairline)',
      'stroke-width': 1,
    })
  );

  const smPath = sweep
    .map((p, i) => `${i === 0 ? 'M' : 'L'} ${mapX(p.batterySlideMm).toFixed(1)} ${mapSmY(p.staticMarginPct).toFixed(1)}`)
    .join(' ');
  svg.appendChild(svgEl('path', { d: smPath, fill: 'none', stroke: 'var(--fg)', 'stroke-width': 2 }));

  const endurPath = sweep
    .map((p, i) => `${i === 0 ? 'M' : 'L'} ${mapX(p.batterySlideMm).toFixed(1)} ${mapEndurY(p.enduranceMin).toFixed(1)}`)
    .join(' ');
  svg.appendChild(
    svgEl('path', { d: endurPath, fill: 'none', stroke: 'var(--muted)', 'stroke-width': 1.8, 'stroke-dasharray': '4 3' })
  );

  const cx = mapX(active.batterySlideMm);
  svg.appendChild(
    svgEl('line', { x1: cx, y1: padT, x2: cx, y2: padT + h, stroke: 'var(--fg)', 'stroke-width': 1.2, 'stroke-dasharray': '2 2' })
  );
  svg.appendChild(svgEl('circle', { cx, cy: mapSmY(active.staticMarginPct), r: 4, fill: 'var(--fg)' }));
  svg.appendChild(svgEl('circle', { cx, cy: mapEndurY(active.enduranceMin), r: 4, fill: 'var(--muted)' }));

  const title = svgEl('text', { x: padL, y: 14, fill: 'var(--muted)', 'font-size': 11.5 });
  title.textContent = 'Solid = Static Margin (%) · Dashed = Endurance (min) vs. Battery Slide';
  svg.appendChild(title);

  for (const tick of [0, 35, 70, 105, 140]) {
    const tx = mapX(tick);
    const t = svgEl('text', { x: tx, y: padT + h + 16, 'text-anchor': 'middle', fill: 'var(--muted)', 'font-size': 11 });
    t.textContent = `${tick} mm`;
    svg.appendChild(t);
  }
}
