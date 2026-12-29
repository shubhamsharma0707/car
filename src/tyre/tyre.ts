import type { CarConfig, MagicFormulaCoeffs, TyreConfig } from '../config/types.ts';
import { DEG_TO_RAD } from '../math/vec3_quat.ts';

/**
 * Pacejka Magic Formula (normalized to D = 1):
 *   y(x) = sin(C * atan(B*x - E*(B*x - atan(B*x))))
 */
export function magicFormulaNormalized(x: number, coeffs: MagicFormulaCoeffs): number {
  const bx = coeffs.B * x;
  return Math.sin(coeffs.C * Math.atan(bx - coeffs.E * (bx - Math.atan(bx))));
}

/**
 * Load-sensitive peak friction coefficient:
 *   mu_eff = mu_base * (1 - k * (Fz - Fz0))
 * Clamped to [minMuFraction * mu_base, 1.5 * mu_base] so extreme loads remain physical.
 */
export function effectiveMu(fzN: number, tyre: TyreConfig, surfaceMu = tyre.basePeakMu): number {
  if (fzN <= 0) return 0;
  const raw = surfaceMu * (1 - tyre.loadSensitivityPerN * (fzN - tyre.nominalLoadFz0N));
  return Math.max(surfaceMu * tyre.minMuFraction, Math.min(surfaceMu * 1.5, raw));
}

/**
 * Compute front left/right road-wheel steer angles (rad) with Ackermann geometry:
 *   cot(delta_outer) - cot(delta_inner) = track / wheelbase
 * Positive steerRefRad = turning LEFT (+y yaw).
 */
export function computeAckermannSteerAngles(
  steerRefRad: number,
  car: CarConfig,
): { leftRad: number; rightRad: number } {
  const maxRad = (car.steering?.maxRoadWheelSteerDeg ?? 35) * DEG_TO_RAD;
  const clamped = Math.max(-maxRad, Math.min(maxRad, steerRefRad));
  if (Math.abs(clamped) < 1e-6 || !(car.steering?.ackermannEnabled ?? true)) {
    return { leftRad: clamped, rightRad: clamped };
  }

  const L = car.geometry.wheelbaseM;
  const T = car.geometry.trackFrontM;
  const rTurn = L / Math.tan(Math.abs(clamped));
  const inner = Math.atan(L / Math.max(0.25, rTurn - 0.5 * T));
  const outer = Math.atan(L / (rTurn + 0.5 * T));

  if (clamped > 0) {
    // Turning left: FL is inner, FR is outer
    return { leftRad: inner, rightRad: outer };
  }
  // Turning right: FR is inner, FL is outer
  return { leftRad: -outer, rightRad: -inner };
}

/**
 * Exact exponential update for first-order relaxation length lag:
 *   d(x_lag)/dt = (|vx| / sigma) * (x - x_lag)
 * Unconditionally stable for any speed and dt.
 */
export function updateRelaxationLag(
  prevLag: number,
  target: number,
  absVxMs: number,
  sigmaM: number,
  minSpeedMs: number,
  dt: number,
): number {
  const vEff = Math.max(absVxMs, minSpeedMs);
  const alpha = 1 - Math.exp((-vEff / sigmaM) * dt);
  return prevLag + (target - prevLag) * alpha;
}

export interface TyreEvalInput {
  grounded: boolean;
  normalForceN: number;    // Fz >= 0
  vxMs: number;            // Contact patch forward speed along wheel heading
  vyMs: number;            // Contact patch lateral speed along wheel left axis
  wheelOmegaRadS: number;  // Wheel angular speed (+ = forward roll)
  wheelRadiusM: number;
  camberRad: number;       // Wheel camber (negative = top leans toward car center)
  side: 'left' | 'right';
  surfaceMu: number;
  surfaceRollingResistanceCrr?: number;
  surfaceSpeedGripDecayPerMs?: number;
  surfaceLargeSlipGripBonus?: number;
  surfacePloughingDragCoeff?: number;
  prevSlipRatioLag: number;
  prevSlipAngleLag: number;
  dt: number;
}

export interface TyreEvalResult {
  slipRatio: number;
  slipAngleRad: number;
  slipRatioLag: number;
  slipAngleLagRad: number;
  muEff: number;
  fxPureN: number;
  fyPureN: number;
  fxN: number;                  // Longitudinal force pushing tyre along +t_fwd
  fyN: number;                  // Lateral force pushing tyre along +t_left (opposes vy)
  rollingResistanceN: number;   // Signed force along t_fwd opposing rolling motion
  aligningTorqueNm: number;     // Mz = -trail * Fy about contact normal
  overturningMomentNm: number;  // Mx about t_fwd
  camberThrustN: number;        // Lateral force from camber
  pneumaticTrailM: number;
  combinedScale: number;        // Friction ellipse scaling factor in (0, 1]
  dFxDomega: number;            // Linearized slope for semi-implicit wheel spin solve
}

/**
 * Compute Step 2 tyre forces and moments for one wheel.
 * Strictly follows CAR_PHYSICS_BRAIN.md Section 0 rule 3 & Section 4:
 *   - No ground contact => zero force, zero torque, lag decays to 0.
 *   - Magic Formula longitudinal & lateral with load-sensitive mu.
 *   - Combined slip via friction ellipse.
 *   - Relaxation length lag on both kappa and alpha.
 *   - Aligning torque Mz = -trail * Fy with trail shrinking near limit.
 *   - Camber thrust, overturning moment, speed-dependent rolling resistance.
 */
export function evaluateTyreForces(input: TyreEvalInput, cfg: TyreConfig): TyreEvalResult {
  if (!input.grounded || input.normalForceN <= 0) {
    // Decay relaxation states smoothly to 0 in air; zero forces & torques!
    const decay = Math.exp(-dtDecayRate(input.dt));
    return {
      slipRatio: 0,
      slipAngleRad: 0,
      slipRatioLag: input.prevSlipRatioLag * decay,
      slipAngleLagRad: input.prevSlipAngleLag * decay,
      muEff: 0,
      fxPureN: 0,
      fyPureN: 0,
      fxN: 0,
      fyN: 0,
      rollingResistanceN: 0,
      aligningTorqueNm: 0,
      overturningMomentNm: 0,
      camberThrustN: 0,
      pneumaticTrailM: 0,
      combinedScale: 1,
      dFxDomega: 0,
    };
  }

  const fz = input.normalForceN;
  const denom = Math.max(Math.abs(input.vxMs), cfg.slipDenominatorFloorMs);
  const wheelSpeedMs = input.wheelOmegaRadS * input.wheelRadiusM;

  // Raw slips (Section 4)
  const rawKappa = (wheelSpeedMs - input.vxMs) / denom;
  const rawAlpha = Math.atan2(input.vyMs, denom);

  // Relaxation length lag (always stable exponential step)
  const kappaLag = updateRelaxationLag(
    input.prevSlipRatioLag,
    rawKappa,
    Math.abs(input.vxMs),
    cfg.relaxationLengthLongM,
    cfg.minRelaxationSpeedMs,
    input.dt,
  );
  const alphaLag = updateRelaxationLag(
    input.prevSlipAngleLag,
    rawAlpha,
    Math.abs(input.vxMs),
    cfg.relaxationLengthLatM,
    cfg.minRelaxationSpeedMs,
    input.dt,
  );

  // Surface speed-sensitivity (e.g. wet asphalt falls with speed) & large-slip bonus (gravel/snow)
  let adjSurfaceMu = input.surfaceMu;
  const speedDecay = input.surfaceSpeedGripDecayPerMs ?? 0;
  if (speedDecay > 0) {
    adjSurfaceMu *= Math.max(0.35, 1 - speedDecay * Math.abs(input.vxMs));
  }
  const largeSlipBonus = input.surfaceLargeSlipGripBonus ?? 0;
  if (largeSlipBonus > 0) {
    const slipMag = Math.hypot(kappaLag, Math.tan(alphaLag));
    adjSurfaceMu *= 1 + largeSlipBonus * Math.min(1, slipMag / 0.35);
  }

  // Load-sensitive peak mu
  const muEff = effectiveMu(fz, cfg, adjSurfaceMu);
  const dMax = muEff * fz;

  // Pure Magic Formula forces (lateral opposes vy)
  const fxPureN = dMax * magicFormulaNormalized(kappaLag, cfg.longitudinal);
  const fyPureMF = -dMax * magicFormulaNormalized(alphaLag, cfg.lateral);

  // Camber thrust: negative camber pushes wheel inward toward car centerline
  // Left wheel (+x): inward is -x (negative fy). Right wheel (-x): inward is +x (positive fy).
  const sideSign = input.side === 'left' ? 1 : -1;
  const camberThrustN = sideSign * cfg.camberThrustGainPerRad * input.camberRad * fz;
  const fyPureN = fyPureMF + camberThrustN;

  // Combined slip via friction ellipse (braking/drive + cornering share grip)
  let fxN = fxPureN;
  let fyN = fyPureN;
  let combinedScale = 1;
  const utilization = dMax > 1e-6 ? Math.hypot(fxPureN / dMax, fyPureN / dMax) : 0;
  if (utilization > 1) {
    combinedScale = 1 / utilization;
    fxN *= combinedScale;
    fyN *= combinedScale;
  }

  // Pneumatic trail shrinks smoothly as |alpha_lag| approaches the limit
  const trailRatio = Math.max(
    cfg.aligningTorque.trailMinFraction,
    1 - Math.abs(alphaLag) / Math.max(1e-4, cfg.aligningTorque.trailDecaySlipRad),
  );
  const pneumaticTrailM = cfg.aligningTorque.pneumaticTrailAtZeroM * trailRatio;
  // Mz = -trail * Fy (self-centering steering torque!)
  const aligningTorqueNm = -pneumaticTrailM * fyN;

  // Overturning moment from lateral force & camber
  const overturningMomentNm = fz * cfg.overturningMomentGainM * (sideSign * input.camberRad);

  // Rolling resistance rises with speed; smooth tanh transition near zero speed prevents chatter
  const baseCrr = input.surfaceRollingResistanceCrr ?? cfg.rollingResistance.crr0;
  const ploughCoeff = input.surfacePloughingDragCoeff ?? 0;
  const ploughExtra = ploughCoeff > 0 ? ploughCoeff * Math.min(1, Math.hypot(kappaLag, Math.tan(alphaLag))) : 0;
  const crr = baseCrr + ploughExtra + cfg.rollingResistance.crrSpeedSqCoeff * input.vxMs * input.vxMs;
  const rrSign = Math.tanh(input.vxMs / 0.25);
  const rollingResistanceN = -crr * fz * rrSign;

  // Local dFx/domega estimate for semi-implicit wheel spin stability
  const dKappa = 1e-3;
  const fxPlus = dMax * magicFormulaNormalized(kappaLag + dKappa, cfg.longitudinal);
  const fxMinus = dMax * magicFormulaNormalized(kappaLag - dKappa, cfg.longitudinal);
  const dFxDKappa = Math.max(0, (fxPlus - fxMinus) / (2 * dKappa)) * combinedScale;
  const dFxDomega = (dFxDKappa * input.wheelRadiusM) / denom;

  return {
    slipRatio: rawKappa,
    slipAngleRad: rawAlpha,
    slipRatioLag: kappaLag,
    slipAngleLagRad: alphaLag,
    muEff,
    fxPureN,
    fyPureN,
    fxN,
    fyN,
    rollingResistanceN,
    aligningTorqueNm,
    overturningMomentNm,
    camberThrustN,
    pneumaticTrailM,
    combinedScale,
    dFxDomega,
  };
}

function dtDecayRate(dt: number): number {
  return Math.min(1, 20 * dt);
}

/**
 * Semi-implicit wheel angular velocity update (Section 3 Stability).
 * Positive fxN pushes car forward and resists wheel spin (-fxN * R).
 * Rolling resistance acts as a wheel torque so it produces exact longitudinal
 * drag (-crr * Fz) through Fx without double-counting on the chassis.
 */
export function integrateWheelSpinSemiImplicit(
  omegaRadS: number,
  driveOrBrakeTorqueNm: number,
  fxN: number,
  rollingResistanceN: number,
  dFxDomega: number,
  wheelRadiusM: number,
  wheelInertiaKgM2: number,
  dt: number,
): number {
  const netTorque = driveOrBrakeTorqueNm - fxN * wheelRadiusM + rollingResistanceN * wheelRadiusM;
  const denom = wheelInertiaKgM2 + Math.max(0, dFxDomega) * wheelRadiusM * dt;
  return omegaRadS + (netTorque * dt) / denom;
}
