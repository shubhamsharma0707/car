import type { AeroConfig } from '../config/types.ts';
import {
  crossVec3,
  dotVec3,
  lengthVec3,
  rotateVecByQuat,
  rotateVecByQuatInv,
  vec3,
  type Quat,
  type Vec3,
} from '../math/vec3_quat.ts';

/** Air density rho = p / (R * T) (ideal gas law, Section 9). */
export function airDensityKgM3(aero: AeroConfig): number {
  return aero.pressurePa / (aero.gasConstantJkgK * aero.temperatureK);
}

/**
 * Evaluate deterministic world wind vector at timeS (steady wind + smooth cosine gust pulse).
 * Optional exposureMultiplier models bridge exposure (>1) or building shelter (<1).
 */
export function sampleWindWorldMs(
  timeS: number,
  aero: AeroConfig,
  exposureMultiplier = 1.0,
  overrideWindWorldMs?: Vec3,
): Vec3 {
  if (overrideWindWorldMs) {
    return vec3(
      overrideWindWorldMs.x * exposureMultiplier,
      overrideWindWorldMs.y * exposureMultiplier,
      overrideWindWorldMs.z * exposureMultiplier,
    );
  }

  let wx = aero.steadyWindWorldMs?.x ?? 0;
  let wy = aero.steadyWindWorldMs?.y ?? 0;
  let wz = aero.steadyWindWorldMs?.z ?? 0;

  const gust = aero.gust;
  if (gust?.enabled && gust.durationS > 0) {
    let dt = timeS - gust.startTimeS;
    if (dt >= 0) {
      const period = gust.repeatPeriodS ?? 0;
      if (period > gust.durationS) {
        dt = dt % period;
      }
      if (dt >= 0 && dt <= gust.durationS) {
        // Smooth raised-cosine gust pulse (0 -> 1 -> 0)
        const u = dt / gust.durationS;
        const env = 0.5 * (1 - Math.cos(2 * Math.PI * u));
        wx += gust.peakVectorWorldMs.x * env;
        wy += gust.peakVectorWorldMs.y * env;
        wz += gust.peakVectorWorldMs.z * env;
      }
    }
  }

  return vec3(wx * exposureMultiplier, wy * exposureMultiplier, wz * exposureMultiplier);
}

/**
 * Still-air aerodynamic drag force (exact Step 3 baseline equation):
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

export interface AeroForcesResult {
  forceWorld: Vec3;
  torqueWorld: Vec3;
  windWorldMs: Vec3;
  sideForceBodyN: number;
  yawMomentBodyNm: number;
  frontLiftN: number;
  rearLiftN: number;
}

/**
 * Full Step 4 aerodynamics (drag on relative air velocity v_rel = v_car - v_wind,
 * crosswind side force & yaw moment applied at centre of pressure, optional axle lift/downforce).
 * When wind = (0,0,0) and clFront = clRear = 0, reduces bit-for-bit to computeStillAirDrag.
 */
export function computeAeroForces(
  velocityWorld: Vec3,
  orientation: Quat,
  aero: AeroConfig,
  timeS: number,
  wheelbaseM: number,
  exposureMultiplier = 1.0,
  overrideWindWorldMs?: Vec3,
): AeroForcesResult {
  const wind = sampleWindWorldMs(timeS, aero, exposureMultiplier, overrideWindWorldMs);
  const hasWind = wind.x !== 0 || wind.y !== 0 || wind.z !== 0;
  const clF = aero.clFront ?? 0;
  const clR = aero.clRear ?? 0;

  if (!hasWind && clF === 0 && clR === 0) {
    return {
      forceWorld: computeStillAirDrag(velocityWorld, aero),
      torqueWorld: vec3(0, 0, 0),
      windWorldMs: wind,
      sideForceBodyN: 0,
      yawMomentBodyNm: 0,
      frontLiftN: 0,
      rearLiftN: 0,
    };
  }

  const rho = airDensityKgM3(aero);
  const vRelWorld = vec3(
    velocityWorld.x - wind.x,
    velocityWorld.y - wind.y,
    velocityWorld.z - wind.z,
  );
  const vRelSpeed = lengthVec3(vRelWorld);
  const qDyn = 0.5 * rho * vRelSpeed * vRelSpeed;

  // Longitudinal drag opposing relative air velocity
  const dragK = vRelSpeed > 1e-6 ? -0.5 * rho * aero.cd * aero.frontalAreaM2 * vRelSpeed : 0;
  const dragWorld = vec3(dragK * vRelWorld.x, dragK * vRelWorld.y, dragK * vRelWorld.z);

  // Body-frame relative wind for crosswind side force & axle lift
  const vRelBody = rotateVecByQuatInv(orientation, vRelWorld);
  const sideArea = aero.sideAreaM2 ?? 0;
  const cyCoeff = aero.sideForceCoeff ?? 0;

  // If air moves rightward relative to car (vRelBody.x < 0, wind blowing from left +x -> right -x),
  // side force pushes car RIGHT (-x)! Therefore sign opposes vRelBody.x!
  const vSide = vRelBody.x;
  const sideForceBodyN =
    sideArea > 0 && cyCoeff > 0
      ? -0.5 * rho * cyCoeff * sideArea * Math.abs(vSide) * vSide
      : 0;

  // Optional axle lift (+ = lift, - = downforce) from forward airspeed
  const vFwd = vRelBody.z;
  const qFwd = 0.5 * rho * vFwd * vFwd;
  const frontLiftN = qFwd * aero.frontalAreaM2 * clF;
  const rearLiftN = qFwd * aero.frontalAreaM2 * clR;

  const sideForceWorld = rotateVecByQuat(orientation, vec3(sideForceBodyN, 0, 0));
  const liftWorld = rotateVecByQuat(orientation, vec3(0, frontLiftN + rearLiftN, 0));

  // Side force & drag act at centre of pressure (creates real crosswind yaw & roll moment!)
  const copBody = aero.centreOfPressureBodyM ?? vec3(0, 0.2, 0.35);
  const tauSideBody = crossVec3(copBody, vec3(sideForceBodyN, 0, 0));
  // Axle lift pitch moment: +front lift pitches nose UP (-x torque), +rear lift pitches nose DOWN (+x)
  const halfL = 0.5 * wheelbaseM;
  const tauLiftX = -halfL * frontLiftN + halfL * rearLiftN;
  const tauBody = vec3(tauSideBody.x + tauLiftX, tauSideBody.y, tauSideBody.z);
  const torqueWorld = rotateVecByQuat(orientation, tauBody);

  void qDyn;
  void dotVec3;

  return {
    forceWorld: vec3(
      dragWorld.x + sideForceWorld.x + liftWorld.x,
      dragWorld.y + sideForceWorld.y + liftWorld.y,
      dragWorld.z + sideForceWorld.z + liftWorld.z,
    ),
    torqueWorld,
    windWorldMs: wind,
    sideForceBodyN,
    yawMomentBodyNm: tauSideBody.y,
    frontLiftN,
    rearLiftN,
  };
}
