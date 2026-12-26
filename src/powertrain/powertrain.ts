import type { PowertrainConfig } from '../config/types.ts';
import type { WheelId } from '../core/types.ts';

const RAD_S_TO_RPM = 60 / (2 * Math.PI);
const RPM_TO_RAD_S = (2 * Math.PI) / 60;

export interface PowertrainState {
  engineRpm: number;
  engineOmegaRadS: number;
  stalled: boolean;
  /** Gear index: -1 = reverse, 0 = neutral, 1..N = forward gears. */
  gear: number;
  shifting: boolean;
  shiftTimerS: number;
  pendingGear: number;
  clutchEngagement: number; // 0 = disengaged, 1 = fully engaged
  engineTorqueNm: number;
  clutchTorqueNm: number;
  revLimiterActive: boolean;
  tcCutFraction: number;
}

export function createInitialPowertrainState(cfg: PowertrainConfig, startGear = 1): PowertrainState {
  const rpm = cfg.engine.idleRpm;
  return {
    engineRpm: rpm,
    engineOmegaRadS: rpm * RPM_TO_RAD_S,
    stalled: false,
    gear: startGear,
    shifting: false,
    shiftTimerS: 0,
    pendingGear: startGear,
    clutchEngagement: cfg.gearbox.mode === 'auto' ? 0 : 1,
    engineTorqueNm: 0,
    clutchTorqueNm: 0,
    revLimiterActive: false,
    tcCutFraction: 0,
  };
}

export function sampleTorqueCurve(rpm: number, cfg: PowertrainConfig): number {
  const pts = cfg.engine.torqueCurve;
  if (pts.length === 0) return 0;
  if (rpm <= pts[0]![0]) return pts[0]![1] * cfg.engine.peakTorqueNm;
  for (let i = 1; i < pts.length; i++) {
    const [r0, f0] = pts[i - 1]!;
    const [r1, f1] = pts[i]!;
    if (rpm <= r1) {
      const t = r1 > r0 ? (rpm - r0) / (r1 - r0) : 0;
      return (f0 + (f1 - f0) * t) * cfg.engine.peakTorqueNm;
    }
  }
  return pts[pts.length - 1]![1] * cfg.engine.peakTorqueNm;
}

export function getGearRatio(gear: number, cfg: PowertrainConfig): number {
  if (gear === 0) return 0;
  if (gear === -1) return -cfg.gearbox.reverseRatio;
  const idx = gear - 1;
  if (idx < 0 || idx >= cfg.gearbox.forwardRatios.length) return 0;
  return cfg.gearbox.forwardRatios[idx]!;
}

export function requestShift(state: PowertrainState, targetGear: number, cfg: PowertrainConfig): void {
  const maxGear = cfg.gearbox.forwardRatios.length;
  const clamped = Math.max(-1, Math.min(maxGear, targetGear));
  if (clamped === state.gear || (state.shifting && clamped === state.pendingGear)) return;
  if (clamped === 0) {
    state.gear = 0;
    state.shifting = false;
    state.shiftTimerS = 0;
    state.pendingGear = 0;
    return;
  }
  state.shifting = true;
  state.shiftTimerS = cfg.gearbox.shiftTimeS;
  state.pendingGear = clamped;
}

export interface PowertrainStepInput {
  throttle: number; // 0..1
  clutchPedal: number; // 0 = engaged, 1 = pressed/disengaged
  tcTorqueScale: number; // 0..1 from Traction Control (1 = no cut)
  wheelOmegas: Record<WheelId, number>;
  dt: number;
}

export interface PowertrainStepOutput {
  wheelDriveTorquesNm: Record<WheelId, number>;
}

/**
 * Split axle torque between left and right wheels according to differential type.
 */
function splitDifferential(
  axleTorqueNm: number,
  omegaLeft: number,
  omegaRight: number,
  cfg: PowertrainConfig['differential'],
): { left: number; right: number } {
  const dOmega = omegaLeft - omegaRight;
  if (cfg.type === 'open') {
    const half = 0.5 * axleTorqueNm;
    return { left: half, right: half };
  }
  if (cfg.type === 'lsd') {
    const lock = Math.max(
      -cfg.lsdMaxLockTorqueNm,
      Math.min(cfg.lsdMaxLockTorqueNm, cfg.lsdLockTorqueNmPerRadS * dOmega),
    );
    return {
      left: 0.5 * axleTorqueNm - lock,
      right: 0.5 * axleTorqueNm + lock,
    };
  }
  // locked
  const lock = cfg.lockedGainNmPerRadS * dOmega;
  return {
    left: 0.5 * axleTorqueNm - lock,
    right: 0.5 * axleTorqueNm + lock,
  };
}

/**
 * Step engine, clutch, gearbox, differential, and layout torque split.
 * Semi-implicit engine omega stability; supports stall, idle control, rev limiter,
 * engine braking, shift time with torque interruption, open/LSD/locked diffs, RWD/FWD/AWD.
 */
export function stepPowertrain(
  state: PowertrainState,
  input: PowertrainStepInput,
  cfg: PowertrainConfig,
): PowertrainStepOutput {
  const out: Record<WheelId, number> = { FL: 0, FR: 0, RL: 0, RR: 0 };
  const dt = input.dt;
  const eng = cfg.engine;
  const gb = cfg.gearbox;

  // Automatic shift logic (only when in forward gear and not already shifting)
  if (gb.mode === 'auto' && !state.shifting && state.gear >= 1) {
    const maxGear = gb.forwardRatios.length;
    if (state.engineRpm >= gb.autoUpshiftRpm && state.gear < maxGear && input.throttle > 0.1) {
      requestShift(state, state.gear + 1, cfg);
    } else if (state.engineRpm <= gb.autoDownshiftRpm && state.gear > 1) {
      requestShift(state, state.gear - 1, cfg);
    }
  }

  // Handle shift timer (torque interruption during shift)
  if (state.shifting) {
    state.shiftTimerS -= dt;
    if (state.shiftTimerS <= 0) {
      state.gear = state.pendingGear;
      state.shifting = false;
      state.shiftTimerS = 0;
    }
  }

  const ratio = state.shifting ? 0 : getGearRatio(state.gear, cfg);
  const totalRatio = ratio * gb.finalDrive;

  // Compute driven axle output shaft angular velocity from connected wheels
  let drivenWheelOmega = 0;
  if (cfg.layout === 'RWD') {
    drivenWheelOmega = 0.5 * (input.wheelOmegas.RL + input.wheelOmegas.RR);
  } else if (cfg.layout === 'FWD') {
    drivenWheelOmega = 0.5 * (input.wheelOmegas.FL + input.wheelOmegas.FR);
  } else {
    const f = cfg.awdFrontTorqueSplit;
    drivenWheelOmega =
      f * 0.5 * (input.wheelOmegas.FL + input.wheelOmegas.FR) +
      (1 - f) * 0.5 * (input.wheelOmegas.RL + input.wheelOmegas.RR);
  }

  const inputShaftOmega = drivenWheelOmega * totalRatio;

  // Target clutch engagement: disengaged while shifting, pedal pressed, or anti-stall crawl near idle
  let targetClutch = state.shifting ? 0 : Math.max(0, Math.min(1, 1 - input.clutchPedal));
  // Smooth automatic launch clutch engagement when in auto mode from standstill
  if (gb.mode === 'auto' && !state.shifting && state.gear !== 0) {
    const speedFactor = Math.abs(drivenWheelOmega) / 14.0; // fully locked ~15 km/h
    const throttleSlip = input.throttle > 0.05 ? Math.min(1, 0.25 + 0.75 * speedFactor) : Math.min(1, speedFactor);
    targetClutch = Math.min(targetClutch, throttleSlip);
    if (input.throttle <= 0.05 && Math.abs(drivenWheelOmega) < 8.0) {
      targetClutch = 0; // auto neutral creep hold when off throttle at standstill
    }
  }

  const maxClutchDelta = cfg.clutch.engageRatePerS * dt;
  const clutchErr = targetClutch - state.clutchEngagement;
  state.clutchEngagement += Math.max(-maxClutchDelta, Math.min(maxClutchDelta, clutchErr));

  // Engine combustion torque with TC cut and rev limiter
  const rpm = Math.max(0, state.engineOmegaRadS * RAD_S_TO_RPM);
  state.engineRpm = rpm;

  if (state.stalled && input.clutchPedal > 0.8) {
    state.stalled = false;
    state.engineOmegaRadS = eng.idleRpm * RPM_TO_RAD_S;
  }

  let throttleEff = Math.max(0, Math.min(1, input.throttle)) * Math.max(0, Math.min(1, input.tcTorqueScale));
  state.tcCutFraction = 1 - Math.max(0, Math.min(1, input.tcTorqueScale));

  // Soft/hard rev limiter
  let limiterScale = 1;
  if (rpm >= eng.redlineRpm) {
    limiterScale = 0;
    state.revLimiterActive = true;
  } else if (rpm > eng.redlineRpm - eng.revLimiterBandRpm) {
    limiterScale = (eng.redlineRpm - rpm) / eng.revLimiterBandRpm;
    state.revLimiterActive = true;
  } else {
    state.revLimiterActive = false;
  }
  throttleEff *= limiterScale;

  let engineTorqueNm = 0;
  if (!state.stalled) {
    const wotTorque = sampleTorqueCurve(rpm, cfg);
    const engineBrake = -eng.engineBrakeTorqueAtRedlineNm * (rpm / eng.redlineRpm);
    engineTorqueNm = throttleEff * wotTorque + (1 - throttleEff) * engineBrake;

    // Idle speed controller prevents stalling when clutch is open or coasting near idle
    if (rpm < eng.idleRpm && !state.revLimiterActive) {
      const idleBoost = Math.min(eng.maxIdleTorqueNm, (eng.idleRpm - rpm) * eng.idleControllerGainNmPerRpm);
      engineTorqueNm += idleBoost;
    }
  }
  state.engineTorqueNm = engineTorqueNm;

  // Clutch torque opposing (engineOmega - inputShaftOmega), semi-implicit for stability
  let clutchTorqueNm = 0;
  if (Math.abs(totalRatio) > 1e-6 && state.clutchEngagement > 1e-4) {
    const cap = cfg.clutch.maxTorqueCapacityNm * state.clutchEngagement;
    const dOmega = state.engineOmegaRadS - inputShaftOmega;
    const kLock = cap / 20.0; // smooth viscous lock band of 20 rad/s (~190 rpm)
    const rawClutch = Math.max(-cap, Math.min(cap, dOmega * kLock));
    // Clamp clutch step to prevent engine omega sign flip / ringing
    const maxNoFlip = Math.abs(dOmega) * (eng.inertiaKgM2 / dt);
    clutchTorqueNm = Math.sign(rawClutch) * Math.min(Math.abs(rawClutch), maxNoFlip);
  }
  state.clutchTorqueNm = clutchTorqueNm;

  // Integrate engine speed
  const netEngineTorque = engineTorqueNm - clutchTorqueNm;
  let nextOmega = state.engineOmegaRadS + (netEngineTorque / eng.inertiaKgM2) * dt;
  const maxOmega = (eng.redlineRpm + 250) * RPM_TO_RAD_S;
  if (nextOmega > maxOmega) nextOmega = maxOmega;
  if (nextOmega < 0) nextOmega = 0;
  state.engineOmegaRadS = nextOmega;
  state.engineRpm = nextOmega * RAD_S_TO_RPM;

  // Check stall condition (only when clutch actually engages hard below stall rpm)
  if (!state.stalled && state.engineRpm < eng.stallRpm && state.clutchEngagement > 0.7 && Math.abs(totalRatio) > 1e-6) {
    state.stalled = true;
    state.engineOmegaRadS = 0;
    state.engineRpm = 0;
  }

  // Output axle torque with drivetrain efficiency
  if (Math.abs(totalRatio) > 1e-6) {
    const eff = clutchTorqueNm >= 0 ? gb.efficiency : 1 / gb.efficiency;
    const totalAxleTorque = clutchTorqueNm * totalRatio * eff;

    if (cfg.layout === 'RWD') {
      const split = splitDifferential(totalAxleTorque, input.wheelOmegas.RL, input.wheelOmegas.RR, cfg.differential);
      out.RL = split.left;
      out.RR = split.right;
    } else if (cfg.layout === 'FWD') {
      const split = splitDifferential(totalAxleTorque, input.wheelOmegas.FL, input.wheelOmegas.FR, cfg.differential);
      out.FL = split.left;
      out.FR = split.right;
    } else {
      const f = cfg.awdFrontTorqueSplit;
      const frontSplit = splitDifferential(totalAxleTorque * f, input.wheelOmegas.FL, input.wheelOmegas.FR, cfg.differential);
      const rearSplit = splitDifferential(totalAxleTorque * (1 - f), input.wheelOmegas.RL, input.wheelOmegas.RR, cfg.differential);
      out.FL = frontSplit.left;
      out.FR = frontSplit.right;
      out.RL = rearSplit.left;
      out.RR = rearSplit.right;
    }
  }

  return { wheelDriveTorquesNm: out };
}
