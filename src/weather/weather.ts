import type { WeatherConfig } from '../config/types.ts';

/**
 * Horne's equation for smooth/bald-tyre dynamic hydroplaning onset speed:
 *   v(km/h) = 6.35 * sqrt(p(kPa))   (~94.2 km/h at 220 kPa)
 */
export function horneAquaplaningSpeedKmh(pressureKPa: number): number {
  if (pressureKPa <= 0) return 0;
  return 6.35 * Math.sqrt(pressureKPa);
}

export interface AquaplaningInput {
  speedMs: number;
  waterDepthM: number;
  pressureKPa: number;
  treadDepthMm: number;
  newTreadDepthMm: number;
  tyreWidthM: number;
  normalForceN: number;
  nominalLoadFz0N: number;
  macrotextureDrainage: number; // 0..1 (from surfaces.json)
}

export interface AquaplaningResult {
  hydroSpeedKmh: number;
  aquaplaningFactor: number; // 0..1 (1 = fully aquaplaned, 0 = none)
  muMultiplier: number;       // (0..1], multiplies surface mu
  waterDragN: number;         // hydrodynamic displacement drag opposing motion (N)
}

/**
 * Compute progressive aquaplaning grip fade and water displacement drag.
 * Depends on Horne pressure speed, tread depth vs water depth, tyre width,
 * vertical load Fz, and road macrotexture drainage.
 * Returns { aquaplaningFactor: 0, muMultiplier: 1, waterDragN: 0 } on dry road (waterDepthM <= 0).
 */
export function evaluateAquaplaning(
  input: AquaplaningInput,
  cfg: WeatherConfig,
): AquaplaningResult {
  const depthM = Math.max(0, input.waterDepthM);
  if (depthM <= 1e-6) {
    return {
      hydroSpeedKmh: horneAquaplaningSpeedKmh(input.pressureKPa),
      aquaplaningFactor: 0,
      muMultiplier: 1,
      waterDragN: 0,
    };
  }

  const baseKmh = horneAquaplaningSpeedKmh(input.pressureKPa);
  const depthMm = depthM * 1000;
  const treadRatio = Math.max(0, Math.min(1, input.treadDepthMm / Math.max(1e-3, cfg.newTreadDepthMm)));

  // Effective excess water film above what tread + surface macrotexture can evacuate
  const treadCapacityMm = input.treadDepthMm * 0.65 + input.macrotextureDrainage * 1.5;
  const excessDepthMm = Math.max(0, depthMm - treadCapacityMm);

  // Tread bonus raises onset speed when tread can still channel water; disappears when bald/flooded
  const treadBonus = 1 + 0.35 * treadRatio * Math.max(0, 1 - depthMm / 12.0);
  // Wider tyres displace more water (lower onset speed slightly vs reference 0.215 m width)
  const widthFactor = Math.sqrt(0.215 / Math.max(0.1, input.tyreWidthM));
  // Higher vertical load presses water out (raises onset speed slightly)
  const loadFactor = Math.pow(Math.max(0.25, input.normalForceN / Math.max(1, input.nominalLoadFz0N)), 0.18);
  // Deeper water lowers onset speed toward Horne's smooth-tyre floor
  const depthFactor = 1 / (1 + 0.08 * excessDepthMm);

  const hydroSpeedKmh = baseKmh * treadBonus * widthFactor * loadFactor * depthFactor;
  const speedKmh = Math.abs(input.speedMs) * 3.6;

  // Progressive fade window: onset at 0.85 * v_hydro, full aquaplaning at 1.35 * v_hydro
  // Also scale severity by how much water actually exceeds tread + macrotexture evacuation capacity
  const filmSeverity = Math.max(0, Math.min(1, (depthMm - treadCapacityMm * 0.5) / 5.0));
  let aquaplaningFactor = 0;
  if (filmSeverity > 0 && hydroSpeedKmh > 1e-3) {
    const u = Math.max(0, Math.min(1, (speedKmh - 0.85 * hydroSpeedKmh) / (0.5 * hydroSpeedKmh)));
    // Smoothstep S-curve
    const smooth = u * u * (3 - 2 * u);
    aquaplaningFactor = smooth * filmSeverity;
  }

  const muMultiplier = 1 - aquaplaningFactor * (1 - cfg.minAquaplaningMuFraction);

  // Hydrodynamic water displacement drag: ~rho_w * width * depth * v^2 (calibrated via cfg.hydroDragCoeff)
  const waterDragN = cfg.hydroDragCoeff * input.tyreWidthM * depthM * input.speedMs * input.speedMs;

  return { hydroSpeedKmh, aquaplaningFactor, muMultiplier, waterDragN };
}
