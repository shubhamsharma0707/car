import type { Quat, Vec3 } from '../math/vec3_quat.ts';

export type WheelId = 'FL' | 'FR' | 'RL' | 'RR';
export const WHEEL_IDS: readonly WheelId[] = ['FL', 'FR', 'RL', 'RR'] as const;

/**
 * Driver inputs (pedals and steering).
 * In Step 1, inputs are accepted and stored, but produce NO direct motion and
 * NO tyre forces (tyres = Step 2, powertrain/brakes = Step 3).
 */
export interface DriverInput {
  throttle: number;  // 0..1
  brake: number;     // 0..1
  handbrake: number; // 0..1
  clutch: number;    // 0..1 (1 = fully disengaged)
  steer: number;     // -1 (right) .. +1 (left)
}

export function neutralInput(): DriverInput {
  return { throttle: 0, brake: 0, handbrake: 0, clutch: 0, steer: 0 };
}

export interface GroundHit {
  hit: boolean;
  point: Vec3;
  normal: Vec3;
  distance: number;
  surfaceId: string;
}

export interface WheelDiscContact {
  grounded: boolean;
  penetrationM: number;
  contactPoint: Vec3;
  contactNormal: Vec3;
  surfaceId: string;
  activeRayCount: number;
}

export interface GroundProvider {
  raycast(origin: Vec3, direction: Vec3, maxDistance: number): GroundHit;
  /** Optional direct vertical height query for analytical diagnostics/energy. */
  heightAt(x: number, z: number): number;
  /**
   * Optional exact wheel-disc contact query (e.g. crisp step/kerb box geometry).
   * When provided, called for the lower hemisphere of the wheel disc in addition
   * to the ray sweep so vertical faces and sharp edges produce exact normals.
   */
  discContact?(
    hubWorld: Vec3,
    leftAxis: Vec3,
    upAxis: Vec3,
    forwardAxis: Vec3,
    radiusM: number,
    halfWidthM: number,
  ): WheelDiscContact | null;
}

export interface RigidBodyState {
  position: Vec3;
  velocity: Vec3;
  orientation: Quat;
  angularVelocityBody: Vec3;
  // Derived last-step accelerations (for telemetry and coupled unsprung kinematics)
  accelerationWorld: Vec3;
  angularAccelerationBody: Vec3;
  lastForceWorld: Vec3;
  lastTorqueWorld: Vec3;
}

export interface WheelGeometry {
  id: WheelId;
  axle: 'front' | 'rear';
  side: 'left' | 'right';
  mountBody: Vec3; // Upper strut mount in body frame relative to sprung CoM
  sprungCornerMassKg: number;
}

export interface WheelState {
  id: WheelId;
  strutLengthM: number;       // Distance from mount to hub along -u_body
  strutVelocityMs: number;    // d(strutLength)/dt (negative = bump/compressing)
  compressionM: number;       // freeLength - strutLength (positive = compressed)
  compressionRateMs: number;  // -strutVelocityMs (positive = bump)
  tyreDeflectionM: number;    // Positive when tyre circle penetrates ground
  grounded: boolean;
  activeRayCount: number;
  surfaceId: string;
  contactPoint: Vec3;
  contactNormal: Vec3;
  hubWorld: Vec3;
  // Forces (N)
  springForceN: number;
  damperForceN: number;
  bumpStopForceN: number;
  droopStopForceN: number;
  arbForceN: number;
  strutForceN: number;        // Net force pushed by strut onto body along +u_body
  normalForceN: number;       // Fz >= 0 at ground contact along contactNormal
  // Suspension alignment vs travel (radians)
  camberRad: number;
  toeRad: number;
  casterRad: number;
  // Step 2 tyre & steering state
  steerAngleRad: number;
  omegaRadS: number;
  slipRatio: number;
  slipAngleRad: number;
  slipRatioLag: number;
  slipAngleLagRad: number;
  fxN: number;
  fyN: number;
  aligningTorqueNm: number;
  overturningMomentNm: number;
  camberThrustN: number;
  rollingResistanceN: number;
  pneumaticTrailM: number;
  combinedSlipScale: number;
  muEff: number;
  waterDepthM: number;
  aquaplaningFactor: number;
}

export interface ChassisContactSummary {
  activeContacts: number;
  maxPenetrationM: number;
  totalNormalForceN: number;
}

export interface EnergyBreakdown {
  kineticLinearJ: number;
  kineticRotationalJ: number;
  potentialSprungJ: number;
  potentialUnsprungJ: number;
  potentialSpringJ: number;
  potentialTyreJ: number;
  totalMechanicalEnergyJ: number;
}

export interface SystemMomentum {
  totalComWorld: Vec3;
  linearMomentum: Vec3;       // kg·m/s
  angularMomentumAboutCom: Vec3; // kg·m²/s
}

export interface TelemetryFrame {
  timeS: number;
  step: number;
  position: Vec3;
  velocity: Vec3;
  speedMs: number;
  speedKmh: number;
  orientation: Quat;
  angularVelocityBody: Vec3;
  pitchRad: number;
  rollRad: number;
  yawRad: number;
  pitchDeg: number;
  rollDeg: number;
  yawDeg: number;
  accelWorld: Vec3;
  accelBody: Vec3;
  gForceBody: Vec3; // proper acceleration (a_world - g_world)/g rotated into body frame
  wheels: Record<WheelId, {
    grounded: boolean;
    activeRayCount: number;
    surfaceId: string;
    strutLengthM: number;
    compressionM: number;
    compressionRateMs: number;
    tyreDeflectionM: number;
    normalForceN: number;
    springForceN: number;
    damperForceN: number;
    bumpStopForceN: number;
    droopStopForceN: number;
    arbForceN: number;
    strutForceN: number;
    camberRad: number;
    toeRad: number;
    casterRad: number;
    steerAngleRad: number;
    omegaRadS: number;
    slipRatio: number;
    slipAngleRad: number;
    slipRatioLag: number;
    slipAngleLagRad: number;
    fxN: number;
    fyN: number;
    aligningTorqueNm: number;
    camberThrustN: number;
    pneumaticTrailM: number;
    combinedSlipScale: number;
    muEff: number;
    waterDepthM: number;
    aquaplaningFactor: number;
    contactPoint: Vec3;
    contactNormal: Vec3;
  }>;
  chassisContacts: ChassisContactSummary;
  totalNormalForceN: number;
  totalComHeightM: number;
  frontWeightRatio: number;
  leftWeightRatio: number;
  energy: EnergyBreakdown;
  momentum: SystemMomentum;
  hasNaN: boolean;
}
