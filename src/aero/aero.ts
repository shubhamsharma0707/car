import type { AeroConfig } from '../config/types.ts';
import { lengthVec3, vec3, type Vec3 } from '../math/vec3_quat.ts';

/** Air density rho = p / (R * T) (ideal gas law, Section 9). */
export function airDensityKgM3(aero: AeroConfig): number {
  return aero.pressurePa / (aero.gasConstantJkgK * aero.temperatureK);
}

/**
 * Still-air aerodynamic drag force (Step 3 subset of Section 9; wind/lift/slipstream come in Step 4):
 *   F_drag = -0.5 * rho * Cd * A * |v| * v
 */
export function computeStillAirDrag(velocityWorld: Vec3, aero: AeroConfig): Vec3 {
  const speed = lengthVec3(velocityWorld);
  if (speed <= 1e-6) return vec3(0, 0, 0);
  const rho = airDensityKgM3(aero);
  const k = -0.5 * rho * aero.cd * aero.frontalAreaM2 * speed;
  return {
    x: k * velocityWorld.x,
    y: k * velocityWorld.y,
    z: k * velocityWorld.z,
  };
}
