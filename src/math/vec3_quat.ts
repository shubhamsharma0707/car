/**
 * Right-handed 3D vector and unit quaternion math.
 * Matches CAR_PHYSICS_BRAIN.md Section 1 & three.js conventions:
 *   x = left (+x), y = up (+y), z = forward (+z), quaternion = (x, y, z, w).
 * Pure, allocation-minimal, deterministic functions.
 */

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Quat {
  x: number;
  y: number;
  z: number;
  w: number;
}

export function vec3(x = 0, y = 0, z = 0): Vec3 {
  return { x, y, z };
}

export function cloneVec3(v: Vec3): Vec3 {
  return { x: v.x, y: v.y, z: v.z };
}

export function addVec3(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

export function subVec3(a: Vec3, b: Vec3): Vec3 {
  return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

export function scaleVec3(v: Vec3, s: number): Vec3 {
  return { x: v.x * s, y: v.y * s, z: v.z * s };
}

export function addScaledVec3(a: Vec3, b: Vec3, s: number): Vec3 {
  return { x: a.x + b.x * s, y: a.y + b.y * s, z: a.z + b.z * s };
}

export function dotVec3(a: Vec3, b: Vec3): number {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

export function crossVec3(a: Vec3, b: Vec3): Vec3 {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

export function lengthSqVec3(v: Vec3): number {
  return v.x * v.x + v.y * v.y + v.z * v.z;
}

export function lengthVec3(v: Vec3): number {
  return Math.sqrt(lengthSqVec3(v));
}

export function normalizeVec3(v: Vec3): Vec3 {
  const len = lengthVec3(v);
  if (len <= 1e-12) return { x: 0, y: 0, z: 0 };
  const inv = 1 / len;
  return { x: v.x * inv, y: v.y * inv, z: v.z * inv };
}

export function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.z);
}

export function quatIdentity(): Quat {
  return { x: 0, y: 0, z: 0, w: 1 };
}

export function cloneQuat(q: Quat): Quat {
  return { x: q.x, y: q.y, z: q.z, w: q.w };
}

export function normalizeQuat(q: Quat): Quat {
  const len = Math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (len <= 1e-12) return quatIdentity();
  const inv = 1 / len;
  return { x: q.x * inv, y: q.y * inv, z: q.z * inv, w: q.w * inv };
}

export function conjugateQuat(q: Quat): Quat {
  return { x: -q.x, y: -q.y, z: -q.z, w: q.w };
}

export function multiplyQuat(a: Quat, b: Quat): Quat {
  return {
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
  };
}

/** Rotate vector v from body frame into world frame using unit quaternion q. */
export function rotateVecByQuat(q: Quat, v: Vec3): Vec3 {
  const tx = 2 * (q.y * v.z - q.z * v.y);
  const ty = 2 * (q.z * v.x - q.x * v.z);
  const tz = 2 * (q.x * v.y - q.y * v.x);
  return {
    x: v.x + q.w * tx + (q.y * tz - q.z * ty),
    y: v.y + q.w * ty + (q.z * tx - q.x * tz),
    z: v.z + q.w * tz + (q.x * ty - q.y * tx),
  };
}

/** Rotate vector v from world frame into body frame using unit quaternion q. */
export function rotateVecByQuatInv(q: Quat, v: Vec3): Vec3 {
  return rotateVecByQuat(conjugateQuat(q), v);
}

/** Create a unit quaternion from an axis (unit length) and angle (radians). */
export function quatFromAxisAngle(axis: Vec3, angleRad: number): Quat {
  const half = 0.5 * angleRad;
  const s = Math.sin(half);
  const n = normalizeVec3(axis);
  return normalizeQuat({
    x: n.x * s,
    y: n.y * s,
    z: n.z * s,
    w: Math.cos(half),
  });
}

/** Integrate unit quaternion by body-frame angular velocity omegaBody over dt. */
export function integrateQuatBodyOmega(q: Quat, omegaBody: Vec3, dt: number): Quat {
  const speed = lengthVec3(omegaBody);
  if (speed <= 1e-12) return q;
  const halfAngle = 0.5 * speed * dt;
  const s = Math.sin(halfAngle) / speed;
  const dq: Quat = {
    x: omegaBody.x * s,
    y: omegaBody.y * s,
    z: omegaBody.z * s,
    w: Math.cos(halfAngle),
  };
  return normalizeQuat(multiplyQuat(q, dq));
}

export function isFiniteQuat(q: Quat): boolean {
  return (
    Number.isFinite(q.x) &&
    Number.isFinite(q.y) &&
    Number.isFinite(q.z) &&
    Number.isFinite(q.w)
  );
}

export interface EulerAnglesRad {
  pitch: number; // rotation around +x (left): +pitch = nose down
  yaw: number;   // rotation around +y (up): +yaw = turn left
  roll: number;  // rotation around +z (forward): +roll = left side up
}

/**
 * Extract intrinsic Y-X-Z Euler angles (yaw -> pitch -> roll) from unit quaternion.
 * Matches three.js YXZ order for vehicle heading/pitch/roll:
 *   x = left, y = up, z = forward.
 */
export function quatToEulerYXZ(q: Quat): EulerAnglesRad {
  // Rotation matrix R from quaternion q
  const xx = q.x * q.x;
  const yy = q.y * q.y;
  const zz = q.z * q.z;
  const xy = q.x * q.y;
  const xz = q.x * q.z;
  const yz = q.y * q.z;
  const wx = q.w * q.x;
  const wy = q.w * q.y;
  const wz = q.w * q.z;

  const m12 = 2 * (yz - wx);
  const sinPitch = Math.max(-1, Math.min(1, -m12));
  const pitch = Math.asin(sinPitch);

  if (Math.abs(sinPitch) < 0.9999999) {
    const m02 = 2 * (xz + wy);
    const m22 = 1 - 2 * (xx + yy);
    const m10 = 2 * (xy + wz);
    const m11 = 1 - 2 * (xx + zz);
    return {
      pitch,
      yaw: Math.atan2(m02, m22),
      roll: Math.atan2(m10, m11),
    };
  }

  // Gimbal lock fallback
  const m20 = 2 * (xz - wy);
  const m00 = 1 - 2 * (yy + zz);
  return {
    pitch,
    yaw: Math.atan2(-m20, m00),
    roll: 0,
  };
}

export const DEG_TO_RAD = Math.PI / 180;
export const RAD_TO_DEG = 180 / Math.PI;
