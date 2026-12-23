/**
 * Procedural lofting helpers for a realistic HeeWing T1-S Ranger airframe,
 * airfoil empennage, motor nacelles, and twisted 3830 2-blade propellers.
 *
 * Body coordinate convention: +X right wing, +Y up, -Z nose forward.
 */

import * as THREE from 'three';

export interface SuperellipseStation {
  z: number;
  rx: number;
  ryTop: number;
  ryBot: number;
  cy: number;
  expTop: number;
  expBot: number;
}

export interface AirfoilStation {
  spanPos: number;
  leZ: number;
  yOffset: number;
  chord: number;
  thicknessScale?: number;
}

/**
 * Generates a closed cosine-spaced NACA 4-digit airfoil loop (upper TE -> LE -> lower TE).
 */
export function sampleNaca4Loop(
  m: number,
  p: number,
  t: number,
  samplesPerSurface = 22
): Array<[number, number]> {
  const upper: Array<[number, number]> = [];
  const lower: Array<[number, number]> = [];

  for (let i = 0; i <= samplesPerSurface; i += 1) {
    const beta = (Math.PI * i) / samplesPerSurface;
    const x = 0.5 * (1 - Math.cos(beta));
    const yt =
      5 *
      t *
      (0.2969 * Math.sqrt(x) -
        0.126 * x -
        0.3516 * x * x +
        0.2843 * x * x * x -
        0.1036 * x * x * x * x);

    let yc = 0;
    let dyc = 0;
    if (m > 0 && p > 0 && p < 1) {
      yc =
        x < p
          ? (m / (p * p)) * (2 * p * x - x * x)
          : (m / ((1 - p) * (1 - p))) * (1 - 2 * p + 2 * p * x - x * x);
      dyc =
        x < p
          ? ((2 * m) / (p * p)) * (p - x)
          : ((2 * m) / ((1 - p) * (1 - p))) * (p - x);
    }

    const theta = Math.atan(dyc);
    upper.push([x - yt * Math.sin(theta), yc + yt * Math.cos(theta)]);
    lower.push([x + yt * Math.sin(theta), yc - yt * Math.cos(theta)]);
  }

  const loop: Array<[number, number]> = [];
  for (let i = upper.length - 1; i >= 0; i -= 1) {
    loop.push(upper[i]);
  }
  for (let i = 1; i < lower.length; i += 1) {
    loop.push(lower[i]);
  }
  return loop;
}

/**
 * Generates a closed chordwise slice of a NACA 4-digit airfoil in [uStart, uEnd].
 * Useful for separating fixed stabilizers from hinged control surfaces.
 */
export function sampleNaca4PartialLoop(
  m: number,
  p: number,
  t: number,
  uStart: number,
  uEnd: number,
  samplesPerSurface = 12
): Array<[number, number]> {
  const upper: Array<[number, number]> = [];
  const lower: Array<[number, number]> = [];

  for (let i = 0; i <= samplesPerSurface; i += 1) {
    const frac = i / samplesPerSurface;
    const x = uStart + (uEnd - uStart) * (0.5 * (1 - Math.cos(Math.PI * frac)));
    const yt =
      5 *
      t *
      (0.2969 * Math.sqrt(Math.max(0, x)) -
        0.126 * x -
        0.3516 * x * x +
        0.2843 * x * x * x -
        0.1036 * x * x * x * x);

    let yc = 0;
    let dyc = 0;
    if (m > 0 && p > 0 && p < 1) {
      yc =
        x < p
          ? (m / (p * p)) * (2 * p * x - x * x)
          : (m / ((1 - p) * (1 - p))) * (1 - 2 * p + 2 * p * x - x * x);
      dyc =
        x < p
          ? ((2 * m) / (p * p)) * (p - x)
          : ((2 * m) / ((1 - p) * (1 - p))) * (p - x);
    }

    const theta = Math.atan(dyc);
    upper.push([x - yt * Math.sin(theta), yc + yt * Math.cos(theta)]);
    lower.push([x + yt * Math.sin(theta), yc - yt * Math.cos(theta)]);
  }

  const loop: Array<[number, number]> = [];
  for (let i = upper.length - 1; i >= 0; i -= 1) {
    loop.push(upper[i]);
  }
  for (let i = 1; i < lower.length; i += 1) {
    loop.push(lower[i]);
  }
  return loop;
}

function signedPow(val: number, exp: number): number {
  const absVal = Math.abs(val);
  if (absVal < 1e-8) return 0;
  return (val >= 0 ? 1 : -1) * Math.pow(absVal, exp);
}

/**
 * Evaluates a point (x, y) on an asymmetric superellipse at angle theta.
 */
export function evalSuperellipsePoint(
  st: SuperellipseStation,
  theta: number
): [number, number] {
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  const exp = s >= 0 ? st.expTop : st.expBot;
  const ry = s >= 0 ? st.ryTop : st.ryBot;
  const p = 2 / Math.max(1.2, exp);
  const x = st.rx * signedPow(c, p);
  const y = st.cy + ry * signedPow(s, p);
  return [x, y];
}

/**
 * Lofts a closed C1-smooth superellipse body ordered from nose (-Z) to tail (+Z).
 */
export function buildSuperellipseLoft(
  stations: SuperellipseStation[],
  radialSegs = 32,
  capNose = true,
  capTail = true
): THREE.BufferGeometry {
  const positions: number[] = [];
  const indices: number[] = [];

  for (let s = 0; s < stations.length; s += 1) {
    const st = stations[s];
    for (let k = 0; k < radialSegs; k += 1) {
      const theta = (k / radialSegs) * Math.PI * 2;
      const [x, y] = evalSuperellipsePoint(st, theta);
      positions.push(x, y, st.z);
    }
  }

  for (let s = 0; s < stations.length - 1; s += 1) {
    const baseA = s * radialSegs;
    const baseB = (s + 1) * radialSegs;
    for (let k = 0; k < radialSegs; k += 1) {
      const kNext = (k + 1) % radialSegs;
      const a0 = baseA + k;
      const a1 = baseA + kNext;
      const b0 = baseB + k;
      const b1 = baseB + kNext;
      indices.push(a0, a1, b0, a1, b1, b0);
    }
  }

  if (capNose && stations.length > 0) {
    const first = stations[0];
    const noseIdx = positions.length / 3;
    positions.push(0, first.cy, first.z - 0.0015);
    for (let k = 0; k < radialSegs; k += 1) {
      const kNext = (k + 1) % radialSegs;
      indices.push(noseIdx, kNext, k);
    }
  }

  if (capTail && stations.length > 0) {
    const last = stations[stations.length - 1];
    const lastBase = (stations.length - 1) * radialSegs;
    const tailIdx = positions.length / 3;
    positions.push(0, last.cy, last.z + 0.001);
    for (let k = 0; k < radialSegs; k += 1) {
      const kNext = (k + 1) % radialSegs;
      indices.push(tailIdx, lastBase + k, lastBase + kNext);
    }
  }

  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geom.setIndex(indices);
  geom.computeVertexNormals();
  return geom;
}

/**
 * Builds a flush contoured dorsal canopy fairing conforming to a fuselage sampler.
 */
export function buildFlushCanopyLoft(
  sampleStation: (z: number) => SuperellipseStation,
  zStart: number,
  zEnd: number,
  lengthSegs = 22,
  arcSegs = 16,
  maxRaiseM = 0.0038
): THREE.BufferGeometry {
  const positions: number[] = [];
  const indices: number[] = [];
  const thetaMin = Math.PI * 0.24;
  const thetaMax = Math.PI * 0.76;

  for (let i = 0; i <= lengthSegs; i += 1) {
    const u = i / lengthSegs;
    const z = zStart + u * (zEnd - zStart);
    const st = sampleStation(z);
    // Smoothly rise from flush (-0.6 mm tucked inside) to proud dorsal hatch.
    const longEnv = Math.pow(Math.sin(u * Math.PI), 0.55);

    for (let j = 0; j <= arcSegs; j += 1) {
      const v = j / arcSegs;
      const theta = thetaMin + v * (thetaMax - thetaMin);
      const [px, py] = evalSuperellipsePoint(st, theta);
      const latEnv = Math.sin(v * Math.PI);
      const raise = -0.0008 + (maxRaiseM + 0.0008) * longEnv * latEnv;
      const nx = Math.cos(theta);
      const ny = Math.sin(theta);
      positions.push(px + nx * raise * 0.45, py + ny * raise, z);
    }
  }

  const stride = arcSegs + 1;
  for (let i = 0; i < lengthSegs; i += 1) {
    const baseA = i * stride;
    const baseB = (i + 1) * stride;
    for (let j = 0; j < arcSegs; j += 1) {
      const a0 = baseA + j;
      const a1 = baseA + j + 1;
      const b0 = baseB + j;
      const b1 = baseB + j + 1;
      indices.push(a0, a1, b0, a1, b1, b0);
    }
  }

  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geom.setIndex(indices);
  geom.computeVertexNormals();
  return geom;
}

/**
 * Lofts a horizontal airfoil surface (wing or horizontal tail) along +X or -X.
 */
export function buildLoftedAirfoilSurface(
  stations: AirfoilStation[],
  profileLoop: Array<[number, number]>,
  sideSign: 1 | -1,
  pivotZ = 0
): THREE.BufferGeometry {
  const nProf = profileLoop.length;
  const positions: number[] = [];
  const indices: number[] = [];

  for (let s = 0; s < stations.length; s += 1) {
    const st = stations[s];
    const tScale = st.thicknessScale ?? 1.0;
    const xWorld = sideSign * st.spanPos;

    for (let k = 0; k < nProf; k += 1) {
      const [u, yAir] = profileLoop[k];
      const zBody = st.leZ + u * st.chord - pivotZ;
      positions.push(xWorld, st.yOffset + yAir * st.chord * tScale, zBody);
    }
  }

  for (let s = 0; s < stations.length - 1; s += 1) {
    const baseA = s * nProf;
    const baseB = (s + 1) * nProf;
    for (let k = 0; k < nProf; k += 1) {
      const nextK = (k + 1) % nProf;
      const a0 = baseA + k;
      const a1 = baseA + nextK;
      const b0 = baseB + k;
      const b1 = baseB + nextK;
      if (sideSign > 0) {
        indices.push(a0, b0, a1, a1, b0, b1);
      } else {
        indices.push(a0, a1, b0, a1, b1, b0);
      }
    }
  }

  const capStation = (stationIdx: number, outwardFlip: boolean) => {
    const base = stationIdx * nProf;
    let cx = 0;
    let cy = 0;
    let cz = 0;
    const capRimStart = positions.length / 3;
    for (let k = 0; k < nProf; k += 1) {
      const vx = positions[(base + k) * 3];
      const vy = positions[(base + k) * 3 + 1];
      const vz = positions[(base + k) * 3 + 2];
      cx += vx;
      cy += vy;
      cz += vz;
      // Duplicate rim vertices so flat end caps keep crisp normals separate from the skin loft.
      positions.push(vx, vy, vz);
    }
    const centerIdx = positions.length / 3;
    positions.push(cx / nProf, cy / nProf, cz / nProf);
    for (let k = 0; k < nProf; k += 1) {
      const nextK = (k + 1) % nProf;
      if (outwardFlip) {
        indices.push(centerIdx, capRimStart + nextK, capRimStart + k);
      } else {
        indices.push(centerIdx, capRimStart + k, capRimStart + nextK);
      }
    }
  };

  capStation(0, sideSign < 0);
  capStation(stations.length - 1, sideSign > 0);

  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geom.setIndex(indices);
  geom.computeVertexNormals();
  return geom;
}

/**
 * Lofts a vertical airfoil fin along +Y (or -Y) with thickness along X.
 */
export function buildLoftedVerticalFin(
  stations: AirfoilStation[],
  profileLoop: Array<[number, number]>
): THREE.BufferGeometry {
  const nProf = profileLoop.length;
  const positions: number[] = [];
  const indices: number[] = [];

  for (let s = 0; s < stations.length; s += 1) {
    const st = stations[s];
    const tScale = st.thicknessScale ?? 1.0;

    for (let k = 0; k < nProf; k += 1) {
      const [u, xAir] = profileLoop[k];
      const zBody = st.leZ + u * st.chord;
      positions.push(xAir * st.chord * tScale, st.spanPos, zBody);
    }
  }

  for (let s = 0; s < stations.length - 1; s += 1) {
    const baseA = s * nProf;
    const baseB = (s + 1) * nProf;
    for (let k = 0; k < nProf; k += 1) {
      const nextK = (k + 1) % nProf;
      const a0 = baseA + k;
      const a1 = baseA + nextK;
      const b0 = baseB + k;
      const b1 = baseB + nextK;
      indices.push(a0, a1, b0, a1, b1, b0);
    }
  }

  const capStation = (stationIdx: number, outwardFlip: boolean) => {
    const base = stationIdx * nProf;
    let cx = 0;
    let cy = 0;
    let cz = 0;
    for (let k = 0; k < nProf; k += 1) {
      cx += positions[(base + k) * 3];
      cy += positions[(base + k) * 3 + 1];
      cz += positions[(base + k) * 3 + 2];
    }
    const centerIdx = positions.length / 3;
    positions.push(cx / nProf, cy / nProf, cz / nProf);
    for (let k = 0; k < nProf; k += 1) {
      const nextK = (k + 1) % nProf;
      if (outwardFlip) {
        indices.push(centerIdx, base + nextK, base + k);
      } else {
        indices.push(centerIdx, base + k, base + nextK);
      }
    }
  };

  capStation(0, true);
  capStation(stations.length - 1, false);

  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geom.setIndex(indices);
  geom.computeVertexNormals();
  return geom;
}

/**
 * Builds a streamlined leading-edge motor clamshell nacelle.
 * Origin z = 0 sits at the front motor firewall; extends aft along +Z into the wing.
 */
export function buildMotorNacelleGeometry(
  lengthM = 0.068,
  frontRadiusM = 0.0112
): THREE.BufferGeometry {
  const nStations = 14;
  const stations: SuperellipseStation[] = [];

  for (let i = 0; i < nStations; i += 1) {
    const u = i / (nStations - 1);
    const z = u * lengthM;
    // Slight bulge at 25% length then smooth taper into wing skin.
    const bulge = 1 + 0.22 * Math.sin(Math.min(1, u * 1.4) * Math.PI);
    const aftTaper = u < 0.35 ? 1.0 : 1.0 - 0.62 * Math.pow((u - 0.35) / 0.65, 1.45);
    const rx = frontRadiusM * bulge * (0.85 + 0.22 * aftTaper);
    const ry = frontRadiusM * bulge * aftTaper;
    const exp = 2.0 + 0.6 * (1 - u);
    stations.push({
      z,
      rx,
      ryTop: ry,
      ryBot: ry * 0.96,
      cy: 0.001 * (1 - u),
      expTop: exp,
      expBot: exp,
    });
  }

  return buildSuperellipseLoft(stations, 22, true, true);
}

/**
 * Builds a single 3D twisted, cambered airfoil 3830 propeller blade extending along +X.
 * Call twice (rotated 180 deg around Z) for a 2-blade propeller.
 */
export function buildPropellerBladeGeometry(
  radiusM = 0.04825,
  pitchM = 0.0762,
  isClockwise = true
): THREE.BufferGeometry {
  const bladeProfile = sampleNaca4Loop(0.035, 0.35, 0.085, 10);
  const nProf = bladeProfile.length;
  const nRad = 18;
  const rStart = 0.0045;
  const dir = isClockwise ? 1 : -1;

  const positions: number[] = [];
  const indices: number[] = [];

  for (let s = 0; s < nRad; s += 1) {
    const frac = s / (nRad - 1); // 0 at hub -> 1 at tip
    const r = rStart + frac * (radiusM - rStart);

    // 3830 chord envelope: compact root shank -> wide mid paddle -> elliptical rounded tip.
    const rootBlend = Math.min(1, frac / 0.22);
    const tipEllipse = Math.sqrt(Math.max(0.015, 1 - Math.pow(Math.max(0, (frac - 0.32) / 0.68), 2.1)));
    const chord = 0.0048 + 0.0086 * Math.sin(rootBlend * Math.PI * 0.5) * tipEllipse;
    const thicknessScale = 1.65 - 0.8 * Math.pow(frac, 0.6);

    // Geometric pitch twist (radians) from ~44 deg root to ~15 deg tip.
    const rEff = Math.max(0.011, r);
    const theta = Math.atan(pitchM / (2 * Math.PI * rEff));

    // Subtle scimitar sweep along blade span.
    const sweepOffset = -0.0022 * Math.sin(frac * Math.PI);

    for (let k = 0; k < nProf; k += 1) {
      const [u, yAir] = bladeProfile[k];
      const cLocal = (u - 0.36) * chord + sweepOffset;
      const yScaled = yAir * chord * thicknessScale;
      const yPos = dir * (-cLocal * Math.cos(theta) - yScaled * Math.sin(theta));
      const zPos = cLocal * Math.sin(theta) - yScaled * Math.cos(theta);
      positions.push(r, yPos, zPos);
    }
  }

  for (let s = 0; s < nRad - 1; s += 1) {
    const baseA = s * nProf;
    const baseB = (s + 1) * nProf;
    for (let k = 0; k < nProf; k += 1) {
      const nextK = (k + 1) % nProf;
      const a0 = baseA + k;
      const a1 = baseA + nextK;
      const b0 = baseB + k;
      const b1 = baseB + nextK;
      if (isClockwise) {
        indices.push(a0, a1, b0, a1, b1, b0);
      } else {
        indices.push(a0, b0, a1, a1, b0, b1);
      }
    }
  }

  // Cap blade tip cleanly.
  const tipBase = (nRad - 1) * nProf;
  let cx = 0;
  let cy = 0;
  let cz = 0;
  for (let k = 0; k < nProf; k += 1) {
    cx += positions[(tipBase + k) * 3];
    cy += positions[(tipBase + k) * 3 + 1];
    cz += positions[(tipBase + k) * 3 + 2];
  }
  const tipIdx = positions.length / 3;
  positions.push(cx / nProf + 0.0008, cy / nProf, cz / nProf);
  for (let k = 0; k < nProf; k += 1) {
    const nextK = (k + 1) % nProf;
    if (isClockwise) {
      indices.push(tipIdx, tipBase + k, tipBase + nextK);
    } else {
      indices.push(tipIdx, tipBase + nextK, tipBase + k);
    }
  }

  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geom.setIndex(indices);
  geom.computeVertexNormals();
  return geom;
}

/**
 * Builds a smooth ogive prop spinner cone pointing forward along -Z.
 */
export function buildOgiveSpinnerGeometry(
  baseRadiusM = 0.0062,
  lengthM = 0.011
): THREE.BufferGeometry {
  const nStations = 10;
  const stations: SuperellipseStation[] = [];
  for (let i = 0; i < nStations; i += 1) {
    const u = i / (nStations - 1); // 0 = tip (-Z), 1 = base (0)
    const z = -lengthM * (1 - u);
    const r = baseRadiusM * Math.pow(Math.sin(u * Math.PI * 0.5), 0.78);
    stations.push({
      z,
      rx: Math.max(0.0004, r),
      ryTop: Math.max(0.0004, r),
      ryBot: Math.max(0.0004, r),
      cy: 0,
      expTop: 2.0,
      expBot: 2.0,
    });
  }
  return buildSuperellipseLoft(stations, 18, true, true);
}
