/**
 * Non-linear Line-of-Sight (LOS) camera optics and visual acuity scaling.
 *
 * Models human foveal attention and visual acuity on a desktop display:
 *   - Up close, retains wide peripheral FOV and true 1:1 aircraft scale for
 *     natural hand-launch, low-pass, and landing depth perception.
 *   - At medium-to-long range, smoothly compresses FOV along a non-linear
 *     Hill saturation curve and applies a subtle acuity scale boost so wing
 *     attitude and silhouette remain readable while still shrinking with range.
 */

export interface LosOpticsConfig {
  /** Base wide-angle vertical FOV in degrees when the aircraft is close. */
  baseFovDeg: number;
  /** Asymptotic minimum telephoto vertical FOV in degrees at long range. */
  minFovDeg: number;
  /** Distance in meters where FOV compression begins. */
  fovNearDistM: number;
  /** Distance beyond fovNearDistM where half of max optical zoom is reached. */
  fovHalfDistM: number;
  /** Non-linear exponent (> 1 gives a smooth zero-slope ramp-in). */
  fovExponent: number;
  /** Asymptotic maximum visual acuity scale multiplier at long range. */
  maxVisualScale: number;
  /** Distance in meters where subtle visual acuity scaling begins. */
  scaleNearDistM: number;
  /** Distance beyond scaleNearDistM where half of max acuity boost is reached. */
  scaleHalfDistM: number;
  /** Non-linear exponent for acuity scale ramp-in. */
  scaleExponent: number;
  /** Exponential damping rate (1/s) for smooth FOV and scale transitions. */
  smoothingRate: number;
}

export interface LosOpticsTarget {
  /** Target camera vertical FOV in degrees. */
  fovDeg: number;
  /** Target visual scale multiplier for the aircraft mesh (>= 1). */
  visualScale: number;
  /** Effective optical zoom factor relative to baseFovDeg. */
  opticalZoom: number;
}

export interface LosOpticsState {
  /** Current smoothed camera vertical FOV in degrees. */
  fovDeg: number;
  /** Current smoothed aircraft visual scale multiplier. */
  visualScale: number;
  /** Current smoothed optical zoom factor. */
  opticalZoom: number;
}

export const DEFAULT_LOS_OPTICS_CONFIG: LosOpticsConfig = {
  baseFovDeg: 58,
  minFovDeg: 14,
  fovNearDistM: 12,
  fovHalfDistM: 85,
  fovExponent: 1.25,
  maxVisualScale: 2.15,
  scaleNearDistM: 18,
  scaleHalfDistM: 140,
  scaleExponent: 1.15,
  smoothingRate: 6.5,
};

const DEG_TO_RAD = Math.PI / 180;
const RAD_TO_DEG = 180 / Math.PI;

/**
 * Evaluates a smooth, non-linear Hill saturation curve in [0, 1).
 * Returns 0 at or below nearDistM and rises with zero initial slope when exp > 1.
 *
 * @param distanceM Slant distance from pilot camera to aircraft in meters.
 * @param nearDistM Threshold distance where the curve begins rising.
 * @param halfDistM Distance beyond nearDistM where output equals 0.5.
 * @param exponent Curve steepness exponent.
 * @returns Normalized saturation factor in [0, 1).
 */
function hillResponse(
  distanceM: number,
  nearDistM: number,
  halfDistM: number,
  exponent: number
): number {
  const excess = Math.max(0, distanceM - nearDistM);
  if (excess <= 0 || halfDistM <= 0) {
    return 0;
  }
  const ratio = Math.pow(excess / halfDistM, exponent);
  return ratio / (1 + ratio);
}

/**
 * Computes target non-linear LOS FOV and visual acuity scale for a given slant distance.
 *
 * @param distanceM Slant distance from pilot to aircraft in meters.
 * @param zoomBias Optional user wheel zoom multiplier (default 1.0).
 * @param config Tuning parameters for the LOS optics curves.
 * @returns Target vertical FOV, aircraft visual scale, and optical zoom factor.
 */
export function evaluateLosOptics(
  distanceM: number,
  zoomBias = 1.0,
  config: LosOpticsConfig = DEFAULT_LOS_OPTICS_CONFIG
): LosOpticsTarget {
  const clampedDist = Math.max(0, distanceM);
  const clampedBias = Math.max(0.65, Math.min(1.8, zoomBias));

  const baseHalfTan = Math.tan(0.5 * config.baseFovDeg * DEG_TO_RAD);
  const minHalfTan = Math.tan(0.5 * config.minFovDeg * DEG_TO_RAD);
  const maxOpticalZoom = baseHalfTan / minHalfTan;

  // Non-linear optical magnification compresses FOV softly with distance while
  // preserving depth perception (apparent size still decreases with range).
  const fovFactor = hillResponse(
    clampedDist,
    config.fovNearDistM,
    config.fovHalfDistM,
    config.fovExponent
  );
  const rawZoom = 1 + (maxOpticalZoom - 1) * fovFactor;
  const opticalZoom = Math.max(1, Math.min(maxOpticalZoom * 1.35, rawZoom * clampedBias));
  const fovDeg = 2 * Math.atan(baseHalfTan / opticalZoom) * RAD_TO_DEG;

  // Subtle acuity scaling compensates for monitor pixel density at long range
  // without needing an overly narrow telescope FOV that hides the horizon.
  const scaleFactor = hillResponse(
    clampedDist,
    config.scaleNearDistM,
    config.scaleHalfDistM,
    config.scaleExponent
  );
  const visualScale = 1 + (config.maxVisualScale - 1) * scaleFactor;

  return {
    fovDeg,
    visualScale,
    opticalZoom,
  };
}

/**
 * Exponentially damps the current LOS optics state toward the evaluated target.
 *
 * @param current Current smoothed state (mutated in place and returned).
 * @param target Target LOS optics values for this frame.
 * @param dt Frame delta time in seconds.
 * @param smoothingRate Exponential damping rate in 1/s.
 * @returns Updated smoothed state.
 */
export function dampLosOpticsState(
  current: LosOpticsState,
  target: LosOpticsTarget,
  dt: number,
  smoothingRate = DEFAULT_LOS_OPTICS_CONFIG.smoothingRate
): LosOpticsState {
  const alpha = 1 - Math.exp(-Math.max(0, dt) * smoothingRate);
  current.fovDeg += (target.fovDeg - current.fovDeg) * alpha;
  current.visualScale += (target.visualScale - current.visualScale) * alpha;
  current.opticalZoom += (target.opticalZoom - current.opticalZoom) * alpha;
  return current;
}
