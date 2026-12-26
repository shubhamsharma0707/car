import type { CarConfig } from '../config/types.ts';
import {
  WHEEL_IDS,
  type RigidBodyState,
  type WheelGeometry,
  type WheelId,
  type WheelState,
} from '../core/types.ts';
import {
  addScaledVec3,
  crossVec3,
  integrateQuatBodyOmega,
  rotateVecByQuat,
  rotateVecByQuatInv,
  vec3,
  type Vec3,
} from '../math/vec3_quat.ts';
import type { ForceAccumulator } from '../rigid_body/rigid_body.ts';
import type { EquilibriumInfo } from '../suspension/suspension.ts';

export interface SprungInertiaDiag {
  ixx: number;
  iyy: number;
  izz: number;
}

/**
 * Compute sprung-body inertia tensor so that when combined with the 4
 * unsprung wheel masses' perpendicular constraint contributions at rest,
 * the assembled vehicle matches Section 2's target inertia (Ixx/Iyy/Izz).
 */
export function computeSprungInertiaDiag(
  car: CarConfig,
  wheelGeoms: Record<WheelId, WheelGeometry>,
  eq: EquilibriumInfo,
): SprungInertiaDiag {
  const mU = car.mass.unsprungMassPerWheelKg;
  let dIxx = 0;
  let dIyy = 0;
  let dIzz = 0;

  for (const id of WHEEL_IDS) {
    const g = wheelGeoms[id];
    const restLen = g.axle === 'front' ? eq.restStrutLengthFrontM : eq.restStrutLengthRearM;
    const rx = g.mountBody.x;
    const ry = g.mountBody.y - restLen;
    const rz = g.mountBody.z;
    // Perpendicular constraint inertia contribution (P_perp = diag(1, 0, 1))
    dIxx += mU * ry * ry;
    dIyy += mU * (rx * rx + rz * rz);
    dIzz += mU * ry * ry;
  }

  return {
    ixx: Math.max(50, car.mass.inertiaPitchIxxKgM2 - dIxx),
    iyy: Math.max(50, car.mass.inertiaYawIyyKgM2 - dIyy),
    izz: Math.max(50, car.mass.inertiaRollIzzKgM2 - dIzz),
  };
}

export interface CoupledWheelInput {
  id: WheelId;
  rBody: Vec3;             // Hub offset from sprung CoM in body frame: (x, yMount - s, z)
  strutVelocityMs: number; // ds/dt (positive = extending downward along -y_body)
  strutForceN: number;     // Net axial strut force pushing body +y / wheel -y
  extForceWorld: Vec3;     // External force on wheel (tyre normal + m_u * g)
}

export interface CoupledSolution {
  accelBody: Vec3;
  accelWorld: Vec3;
  alphaBody: Vec3;
  d2StrutLen: Record<WheelId, number>;
}

/**
 * Solve 6x6 symmetric positive-definite linear system A * x = b
 * via Gaussian elimination with partial pivoting.
 */
function solve6x6(A: Float64Array, b: Float64Array): Float64Array {
  const n = 6;
  const M = new Float64Array(n * n);
  const rhs = new Float64Array(n);
  M.set(A);
  rhs.set(b);

  for (let col = 0; col < n; col++) {
    // Partial pivot
    let pivotRow = col;
    let pivotAbs = Math.abs(M[col * n + col]!);
    for (let row = col + 1; row < n; row++) {
      const val = Math.abs(M[row * n + col]!);
      if (val > pivotAbs) {
        pivotAbs = val;
        pivotRow = row;
      }
    }
    if (pivotRow !== col) {
      for (let j = col; j < n; j++) {
        const tmp = M[col * n + j]!;
        M[col * n + j] = M[pivotRow * n + j]!;
        M[pivotRow * n + j] = tmp;
      }
      const tmpR = rhs[col]!;
      rhs[col] = rhs[pivotRow]!;
      rhs[pivotRow] = tmpR;
    }

    const diag = M[col * n + col]!;
    if (Math.abs(diag) < 1e-12) {
      throw new Error('Singular 6x6 coupled vehicle mass matrix');
    }

    for (let row = col + 1; row < n; row++) {
      const factor = M[row * n + col]! / diag;
      if (factor === 0) continue;
      M[row * n + col] = 0;
      for (let j = col + 1; j < n; j++) {
        M[row * n + j] = M[row * n + j]! - factor * M[col * n + j]!;
      }
      rhs[row] = rhs[row]! - factor * rhs[col]!;
    }
  }

  const x = new Float64Array(n);
  for (let row = n - 1; row >= 0; row--) {
    let sum = rhs[row]!;
    for (let j = row + 1; j < n; j++) {
      sum -= M[row * n + j]! * x[j]!;
    }
    x[row] = sum / M[row * n + row]!;
  }
  return x;
}

/**
 * Exact coupled Newton-Euler solve for 1 rigid sprung chassis (m_s, I_s)
 * plus 4 unsprung wheel point masses (m_u) sliding along body-fixed strut rails.
 *
 * Includes exact perpendicular constraint reactions (Lagrange multipliers lambda_i),
 * dynamic wheel-position inertia shift, centripetal acceleration omega x (omega x r),
 * and Coriolis acceleration 2 * omega x r_dot.
 *
 * Internal strut & rail forces cancel identically, conserving BOTH total linear
 * momentum P and total angular momentum L about the system CoM.
 */
export function solveCoupledAccelerations(
  body: RigidBodyState,
  sprungAcc: ForceAccumulator,
  wheelInputs: readonly CoupledWheelInput[],
  car: CarConfig,
  sprungInertia: SprungInertiaDiag,
): CoupledSolution {
  const mS = car.mass.sprungMassKg;
  const mU = car.mass.unsprungMassPerWheelKg;
  const w = body.angularVelocityBody;

  const A = new Float64Array(36);
  const rhs = new Float64Array(6);

  // Diagonal sprung body mass & inertia
  A[0 * 6 + 0] = mS;
  A[1 * 6 + 1] = mS;
  A[2 * 6 + 2] = mS;
  A[3 * 6 + 3] = sprungInertia.ixx;
  A[4 * 6 + 4] = sprungInertia.iyy;
  A[5 * 6 + 5] = sprungInertia.izz;

  // External force & torque on sprung body in body frame
  const fExtSB = rotateVecByQuatInv(body.orientation, sprungAcc.forceWorld);
  const tExtSB = rotateVecByQuatInv(body.orientation, sprungAcc.torqueWorld);
  const Iw = vec3(sprungInertia.ixx * w.x, sprungInertia.iyy * w.y, sprungInertia.izz * w.z);
  const gyro = crossVec3(w, Iw);

  rhs[0] = fExtSB.x;
  rhs[1] = fExtSB.y;
  rhs[2] = fExtSB.z;
  rhs[3] = tExtSB.x - gyro.x;
  rhs[4] = tExtSB.y - gyro.y;
  rhs[5] = tExtSB.z - gyro.z;

  // Per-wheel velocity-dependent bias b_b = w x (w x r_b) - 2 * s_dot * (w x e_y)
  const wCrossEy = vec3(-w.z, 0, w.x);
  const biases: Vec3[] = [];
  const extForcesB: Vec3[] = [];

  for (const wi of wheelInputs) {
    const r = wi.rBody;
    const rx = r.x;
    const ry = r.y;
    const rz = r.z;

    // Perpendicular constraint mass contribution P_perp = diag(1, 0, 1)
    A[0 * 6 + 0]! += mU;
    A[2 * 6 + 2]! += mU;

    // Off-diagonal coupling C^T and C
    A[0 * 6 + 4]! += mU * rz;
    A[0 * 6 + 5]! += -mU * ry;
    A[2 * 6 + 3]! += mU * ry;
    A[2 * 6 + 4]! += -mU * rx;

    A[4 * 6 + 0]! += mU * rz;
    A[5 * 6 + 0]! += -mU * ry;
    A[3 * 6 + 2]! += mU * ry;
    A[4 * 6 + 2]! += -mU * rx;

    // Dynamic inertia shift from wheel perpendicular constraint
    A[3 * 6 + 3]! += mU * ry * ry;
    A[3 * 6 + 4]! += -mU * rx * ry;
    A[4 * 6 + 3]! += -mU * rx * ry;
    A[4 * 6 + 4]! += mU * (rx * rx + rz * rz);
    A[4 * 6 + 5]! += -mU * ry * rz;
    A[5 * 6 + 4]! += -mU * ry * rz;
    A[5 * 6 + 5]! += mU * ry * ry;

    const centrip = crossVec3(w, crossVec3(w, r));
    const sDot = wi.strutVelocityMs;
    const b = vec3(
      centrip.x - 2 * sDot * wCrossEy.x,
      centrip.y - 2 * sDot * wCrossEy.y,
      centrip.z - 2 * sDot * wCrossEy.z,
    );
    biases.push(b);

    const fExtB = rotateVecByQuatInv(body.orientation, wi.extForceWorld);
    extForcesB.push(fExtB);

    // Net known force applied by wheel to chassis: (F_ext_perp - m_u * b_perp, F_strut)
    const fx = fExtB.x - mU * b.x;
    const fy = wi.strutForceN;
    const fz = fExtB.z - mU * b.z;

    rhs[0]! += fx;
    rhs[1]! += fy;
    rhs[2]! += fz;
    rhs[3]! += ry * fz - rz * fy;
    rhs[4]! += rz * fx - rx * fz;
    rhs[5]! += rx * fy - ry * fx;
  }

  const x = solve6x6(A, rhs);
  const accelBody = vec3(x[0]!, x[1]!, x[2]!);
  const alphaBody = vec3(x[3]!, x[4]!, x[5]!);
  const accelWorld = rotateVecByQuat(body.orientation, accelBody);

  const d2StrutLen: Record<WheelId, number> = { FL: 0, FR: 0, RL: 0, RR: 0 };
  for (let i = 0; i < wheelInputs.length; i++) {
    const wi = wheelInputs[i]!;
    const r = wi.rBody;
    const b = biases[i]!;
    const fExtB = extForcesB[i]!;
    // a_i_y = accelBody.y + (alphaBody x r).y + b.y - s_ddot = (fExtB.y - strutForceN) / mU
    const aRailY = accelBody.y + (alphaBody.z * r.x - alphaBody.x * r.z) + b.y;
    d2StrutLen[wi.id] = aRailY - (fExtB.y - wi.strutForceN) / mU;
  }

  return { accelBody, accelWorld, alphaBody, d2StrutLen };
}

/**
 * Advance rigid body + 4 unsprung wheel states from solved accelerations.
 */
export function advanceCoupledState(
  body: RigidBodyState,
  wheels: Record<WheelId, WheelState>,
  sol: CoupledSolution,
  car: CarConfig,
  dt: number,
  sprungAcc: ForceAccumulator,
): void {
  body.accelerationWorld.x = sol.accelWorld.x;
  body.accelerationWorld.y = sol.accelWorld.y;
  body.accelerationWorld.z = sol.accelWorld.z;
  body.angularAccelerationBody.x = sol.alphaBody.x;
  body.angularAccelerationBody.y = sol.alphaBody.y;
  body.angularAccelerationBody.z = sol.alphaBody.z;

  // Semi-implicit velocity updates
  body.velocity.x += sol.accelWorld.x * dt;
  body.velocity.y += sol.accelWorld.y * dt;
  body.velocity.z += sol.accelWorld.z * dt;

  body.angularVelocityBody.x += sol.alphaBody.x * dt;
  body.angularVelocityBody.y += sol.alphaBody.y * dt;
  body.angularVelocityBody.z += sol.alphaBody.z * dt;

  // Position & orientation updates
  body.position.x += body.velocity.x * dt;
  body.position.y += body.velocity.y * dt;
  body.position.z += body.velocity.z * dt;
  body.orientation = integrateQuatBodyOmega(body.orientation, body.angularVelocityBody, dt);

  body.lastForceWorld.x = sprungAcc.forceWorld.x;
  body.lastForceWorld.y = sprungAcc.forceWorld.y;
  body.lastForceWorld.z = sprungAcc.forceWorld.z;
  body.lastTorqueWorld.x = sprungAcc.torqueWorld.x;
  body.lastTorqueWorld.y = sprungAcc.torqueWorld.y;
  body.lastTorqueWorld.z = sprungAcc.torqueWorld.z;

  const minHard = car.suspension.minLengthM - 0.02;
  const maxHard = car.suspension.maxLengthM + 0.05;
  const upAxis = rotateVecByQuat(body.orientation, vec3(0, 1, 0));

  for (const id of WHEEL_IDS) {
    const w = wheels[id];
    let vStrut = w.strutVelocityMs + sol.d2StrutLen[id] * dt;
    let len = w.strutLengthM + vStrut * dt;

    if (len < minHard) {
      len = minHard;
      if (vStrut < 0) vStrut = 0;
    } else if (len > maxHard) {
      len = maxHard;
      if (vStrut > 0) vStrut = 0;
    }

    w.strutLengthM = len;
    w.strutVelocityMs = vStrut;
    w.compressionM = car.suspension.freeLengthM - len;
    w.compressionRateMs = -vStrut;
    // Keep contact normal/hubWorld consistent until next tick (telemetry uses updated hub)
    void upAxis;
  }
}

/**
 * Recompute each wheel's current world hub position from the latest chassis pose
 * and strutLength (ensures telemetry momentum & energy use exact synchronous state).
 */
export function syncWheelHubsWorld(
  body: RigidBodyState,
  wheels: Record<WheelId, WheelState>,
  wheelGeoms: Record<WheelId, WheelGeometry>,
): void {
  const upAxis = rotateVecByQuat(body.orientation, vec3(0, 1, 0));
  for (const id of WHEEL_IDS) {
    const w = wheels[id];
    const g = wheelGeoms[id];
    const mountWorld = addScaledVec3(body.position, rotateVecByQuat(body.orientation, g.mountBody), 1);
    w.hubWorld = addScaledVec3(mountWorld, upAxis, -w.strutLengthM);
  }
}
