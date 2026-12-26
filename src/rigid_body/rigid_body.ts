import type { CarConfig, SimulationConfig } from '../config/types.ts';
import type { ChassisContactSummary, GroundProvider, RigidBodyState } from '../core/types.ts';
import {
  addScaledVec3,
  crossVec3,
  dotVec3,
  integrateQuatBodyOmega,
  quatIdentity,
  rotateVecByQuat,
  rotateVecByQuatInv,
  scaleVec3,
  subVec3,
  vec3,
  type Vec3,
} from '../math/vec3_quat.ts';

export interface ForceAccumulator {
  forceWorld: Vec3;
  torqueWorld: Vec3;
}

export function createForceAccumulator(): ForceAccumulator {
  return {
    forceWorld: vec3(0, 0, 0),
    torqueWorld: vec3(0, 0, 0),
  };
}

export function resetForceAccumulator(acc: ForceAccumulator): void {
  acc.forceWorld.x = 0;
  acc.forceWorld.y = 0;
  acc.forceWorld.z = 0;
  acc.torqueWorld.x = 0;
  acc.torqueWorld.y = 0;
  acc.torqueWorld.z = 0;
}

export function applyForceAtWorldPoint(
  body: RigidBodyState,
  acc: ForceAccumulator,
  forceWorld: Vec3,
  worldPoint: Vec3,
): void {
  acc.forceWorld.x += forceWorld.x;
  acc.forceWorld.y += forceWorld.y;
  acc.forceWorld.z += forceWorld.z;
  const r = subVec3(worldPoint, body.position);
  const t = crossVec3(r, forceWorld);
  acc.torqueWorld.x += t.x;
  acc.torqueWorld.y += t.y;
  acc.torqueWorld.z += t.z;
}

export function pointVelocityWorld(body: RigidBodyState, worldPoint: Vec3): Vec3 {
  const omegaWorld = rotateVecByQuat(body.orientation, body.angularVelocityBody);
  const r = subVec3(worldPoint, body.position);
  const vRot = crossVec3(omegaWorld, r);
  return {
    x: body.velocity.x + vRot.x,
    y: body.velocity.y + vRot.y,
    z: body.velocity.z + vRot.z,
  };
}

export function pointAccelerationWorld(body: RigidBodyState, worldPoint: Vec3): Vec3 {
  const r = subVec3(worldPoint, body.position);
  const omegaWorld = rotateVecByQuat(body.orientation, body.angularVelocityBody);
  const alphaWorld = rotateVecByQuat(body.orientation, body.angularAccelerationBody);
  const tangential = crossVec3(alphaWorld, r);
  const centripetal = crossVec3(omegaWorld, crossVec3(omegaWorld, r));
  return {
    x: body.accelerationWorld.x + tangential.x + centripetal.x,
    y: body.accelerationWorld.y + tangential.y + centripetal.y,
    z: body.accelerationWorld.z + tangential.z + centripetal.z,
  };
}

export function createInitialRigidBodyState(position: Vec3): RigidBodyState {
  return {
    position: { ...position },
    velocity: vec3(0, 0, 0),
    orientation: quatIdentity(),
    angularVelocityBody: vec3(0, 0, 0),
    accelerationWorld: vec3(0, 0, 0),
    angularAccelerationBody: vec3(0, 0, 0),
    lastForceWorld: vec3(0, 0, 0),
    lastTorqueWorld: vec3(0, 0, 0),
  };
}

/**
 * Minimal chassis collision contact points for Step 1 (4 roof corners + 4 floorpan
 * corners between the axles + 4 raised front/rear bumper corners defined by
 * data-driven approach and departure angles in CarConfig).
 * Full convex collision & Rapier integration happen in Step 6.
 */
export function buildChassisCornersBody(car: CarConfig): Vec3[] {
  const hx = car.geometry.chassisHalfExtentsM.x;
  const hy = car.geometry.chassisHalfExtentsM.y;
  const hz = car.geometry.chassisHalfExtentsM.z;
  const oy = car.geometry.chassisBoxOffsetY;
  const yTop = oy + hy;
  const yBot = oy - hy;
  const degToRad = Math.PI / 180;

  const floorHalfZ = Math.min(hz, car.geometry.floorpanHalfLengthM ?? hz);
  const frontOverhang = Math.max(0, hz - floorHalfZ);
  const rearOverhang = Math.max(0, hz - floorHalfZ);
  const frontLift = frontOverhang * Math.tan((car.geometry.approachAngleDeg ?? 0) * degToRad);
  const rearLift = rearOverhang * Math.tan((car.geometry.departureAngleDeg ?? 0) * degToRad);

  const corners: Vec3[] = [];
  for (const sx of [-1, 1]) {
    // Roof corners
    corners.push(vec3(sx * hx, yTop, hz));
    corners.push(vec3(sx * hx, yTop, -hz));
    // Floorpan corners between the axles
    corners.push(vec3(sx * hx, yBot, floorHalfZ));
    if (floorHalfZ > 1e-6) {
      corners.push(vec3(sx * hx, yBot, -floorHalfZ));
    }
    // Raised front & rear bumper corners (if overhang exists)
    if (frontOverhang > 1e-6) {
      corners.push(vec3(sx * hx, Math.min(yTop, yBot + frontLift), hz));
    }
    if (rearOverhang > 1e-6) {
      corners.push(vec3(sx * hx, Math.min(yTop, yBot + rearLift), -hz));
    }
  }
  return corners;
}

export function applyChassisGroundContacts(
  body: RigidBodyState,
  acc: ForceAccumulator,
  ground: GroundProvider,
  cornersBody: readonly Vec3[],
  sim: SimulationConfig,
): ChassisContactSummary {
  let activeContacts = 0;
  let maxPenetrationM = 0;
  let totalNormalForceN = 0;

  for (const cornerBody of cornersBody) {
    const worldPt = addScaledVec3(
      body.position,
      rotateVecByQuat(body.orientation, cornerBody),
      1,
    );
    const groundY = ground.heightAt(worldPt.x, worldPt.z);
    const pen = groundY - worldPt.y;
    if (pen <= 0) continue;

    // Sample surface normal using a short ray from just above ground
    const hit = ground.raycast(vec3(worldPt.x, groundY + 0.05, worldPt.z), vec3(0, -1, 0), 0.2);
    const normal = hit.hit ? hit.normal : vec3(0, 1, 0);
    const vCorner = pointVelocityWorld(body, worldPt);
    const vn = dotVec3(vCorner, normal);

    // Hunt-Crossley unilateral contact: F = max(0, k * pen * (1 - alpha * vn)).
    // Force starts strictly from 0 at pen = 0 regardless of impact speed (no Kelvin-Voigt jump).
    const hcFactor = Math.max(0, 1 - sim.chassisContactHuntCrossleyAlpha * vn);
    const fn = Math.max(0, sim.chassisContactStiffnessNm * pen * hcFactor);
    if (fn > 0) {
      applyForceAtWorldPoint(body, acc, scaleVec3(normal, fn), worldPt);
      activeContacts++;
      if (pen > maxPenetrationM) maxPenetrationM = pen;
      totalNormalForceN += fn;
    }
  }

  return { activeContacts, maxPenetrationM, totalNormalForceN };
}

/**
 * Symplectic (semi-implicit) Euler rigid-body integration matching Section 3 step 8:
 *   v += M^-1 * F * dt  (m_sprung along body strut-up axis u; m_total in the chassis l-f plane,
 *                        because unsprung wheel masses slide along u but move rigidly with the
 *                        body perpendicular to u!)
 *   ω updated with RK4 on Euler's equation I^-1 * (τ - ω × Iω) for near-exact gyroscopic conservation
 *   p += v * dt
 *   q = integrate(q, ω, dt)
 */
export function integrateRigidBody(
  body: RigidBodyState,
  acc: ForceAccumulator,
  car: CarConfig,
  dt: number,
): void {
  const mSprung = car.mass.sprungMassKg;
  const mTotal = car.mass.totalMassKg;

  // Anisotropic translational mass: independent unsprung masses along body +y (strut axis),
  // rigidly coupled with chassis in body x-z plane.
  const fBody = rotateVecByQuatInv(body.orientation, acc.forceWorld);
  const aBody = vec3(fBody.x / mTotal, fBody.y / mSprung, fBody.z / mTotal);
  const aWorld = rotateVecByQuat(body.orientation, aBody);

  body.accelerationWorld.x = aWorld.x;
  body.accelerationWorld.y = aWorld.y;
  body.accelerationWorld.z = aWorld.z;

  body.velocity.x += aWorld.x * dt;
  body.velocity.y += aWorld.y * dt;
  body.velocity.z += aWorld.z * dt;

  // Rotational Euler equation in body frame (diagonal inertia tensor) with RK4 step
  const ix = car.mass.inertiaPitchIxxKgM2;
  const iy = car.mass.inertiaYawIyyKgM2;
  const iz = car.mass.inertiaRollIzzKgM2;
  const tauBody = rotateVecByQuatInv(body.orientation, acc.torqueWorld);

  const angularAccel = (w: Vec3): Vec3 => ({
    x: (tauBody.x - (iz - iy) * w.y * w.z) / ix,
    y: (tauBody.y - (ix - iz) * w.z * w.x) / iy,
    z: (tauBody.z - (iy - ix) * w.x * w.y) / iz,
  });

  const w0 = body.angularVelocityBody;
  const k1 = angularAccel(w0);
  const k2 = angularAccel({
    x: w0.x + 0.5 * dt * k1.x,
    y: w0.y + 0.5 * dt * k1.y,
    z: w0.z + 0.5 * dt * k1.z,
  });
  const k3 = angularAccel({
    x: w0.x + 0.5 * dt * k2.x,
    y: w0.y + 0.5 * dt * k2.y,
    z: w0.z + 0.5 * dt * k2.z,
  });
  const k4 = angularAccel({
    x: w0.x + dt * k3.x,
    y: w0.y + dt * k3.y,
    z: w0.z + dt * k3.z,
  });

  const alphaAvg = {
    x: (k1.x + 2 * k2.x + 2 * k3.x + k4.x) / 6,
    y: (k1.y + 2 * k2.y + 2 * k3.y + k4.y) / 6,
    z: (k1.z + 2 * k2.z + 2 * k3.z + k4.z) / 6,
  };

  body.angularAccelerationBody.x = alphaAvg.x;
  body.angularAccelerationBody.y = alphaAvg.y;
  body.angularAccelerationBody.z = alphaAvg.z;

  body.angularVelocityBody.x += alphaAvg.x * dt;
  body.angularVelocityBody.y += alphaAvg.y * dt;
  body.angularVelocityBody.z += alphaAvg.z * dt;

  // Position & orientation update using updated velocities
  body.position.x += body.velocity.x * dt;
  body.position.y += body.velocity.y * dt;
  body.position.z += body.velocity.z * dt;
  body.orientation = integrateQuatBodyOmega(body.orientation, body.angularVelocityBody, dt);

  body.lastForceWorld.x = acc.forceWorld.x;
  body.lastForceWorld.y = acc.forceWorld.y;
  body.lastForceWorld.z = acc.forceWorld.z;
  body.lastTorqueWorld.x = acc.torqueWorld.x;
  body.lastTorqueWorld.y = acc.torqueWorld.y;
  body.lastTorqueWorld.z = acc.torqueWorld.z;
}

export function rotationalKineticEnergyJ(body: RigidBodyState, car: CarConfig): number {
  const w = body.angularVelocityBody;
  return (
    0.5 *
    (car.mass.inertiaPitchIxxKgM2 * w.x * w.x +
      car.mass.inertiaYawIyyKgM2 * w.y * w.y +
      car.mass.inertiaRollIzzKgM2 * w.z * w.z)
  );
}
