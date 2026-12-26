import type { BrakesConfig, CarConfig } from '../config/types.ts';
import { WHEEL_IDS, type WheelId } from '../core/types.ts';

export interface DriverAidsState {
  absEnabled: boolean;
  tcEnabled: boolean;
  escEnabled: boolean;
}

export interface BrakesState {
  discTempC: Record<WheelId, number>;
  absPressure: Record<WheelId, number>; // 0..1 per-wheel modulator
  absActive: Record<WheelId, boolean>;
  escBrakeTorqueNm: Record<WheelId, number>;
  escActive: boolean;
  tcTorqueScale: number; // 0..1 engine torque multiplier
  tcActive: boolean;
  aids: DriverAidsState;
}

export function createInitialBrakesState(cfg: BrakesConfig): BrakesState {
  const t0 = cfg.disc.ambientTempC;
  return {
    discTempC: { FL: t0, FR: t0, RL: t0, RR: t0 },
    absPressure: { FL: 1, FR: 1, RL: 1, RR: 1 },
    absActive: { FL: false, FR: false, RL: false, RR: false },
    escBrakeTorqueNm: { FL: 0, FR: 0, RL: 0, RR: 0 },
    escActive: false,
    tcTorqueScale: 1,
    tcActive: false,
    aids: {
      absEnabled: cfg.abs.enabled,
      tcEnabled: cfg.tc.enabled,
      escEnabled: cfg.esc.enabled,
    },
  };
}

export function brakeFadeFactor(tempC: number, cfg: BrakesConfig['disc']): number {
  if (tempC <= cfg.fadeStartTempC) return 1;
  if (tempC >= cfg.fadeFullTempC) return cfg.minFadeFactor;
  const u = (tempC - cfg.fadeStartTempC) / (cfg.fadeFullTempC - cfg.fadeStartTempC);
  return 1 - u * (1 - cfg.minFadeFactor);
}

export interface BrakesStepInput {
  brakePedal: number;     // 0..1
  handbrake: number;      // 0..1
  steerAngleRad: number;  // reference front road-wheel steer angle (+ = left)
  vehicleSpeedMs: number;
  yawRateRadS: number;    // + = turning left
  meanMu: number;
  gravityMs2: number;
  wheelSlipRatios: Record<WheelId, number>;
  wheelOmegas: Record<WheelId, number>;
  drivenWheels: readonly WheelId[];
  dt: number;
}

export interface BrakesStepOutput {
  /** Non-negative braking torque magnitude per wheel (Nm), applied opposing omega. */
  brakeTorqueMagNm: Record<WheelId, number>;
  tcTorqueScale: number;
}

/**
 * Compute per-wheel brake torques (with front/rear bias, rear handbrake, disc temperature
 * fade), ABS modulation, Traction Control torque cut, and ESC single-wheel yaw control.
 */
export function stepBrakesAndAids(
  state: BrakesState,
  input: BrakesStepInput,
  car: CarConfig,
  cfg: BrakesConfig,
): BrakesStepOutput {
  const dt = input.dt;
  const frontMax = 0.5 * cfg.maxTotalBrakeTorqueNm * cfg.frontBias;
  const rearMax = 0.5 * cfg.maxTotalBrakeTorqueNm * (1 - cfg.frontBias);
  const hbRear = 0.5 * cfg.handbrakeRearTorqueNm * Math.max(0, Math.min(1, input.handbrake));

  const out: Record<WheelId, number> = { FL: 0, FR: 0, RL: 0, RR: 0 };
  const escAdd: Record<WheelId, number> = { FL: 0, FR: 0, RL: 0, RR: 0 };

  // ESC: target yaw rate r = v * delta / (L + K * v^2), capped by mu * g / v
  state.escActive = false;
  if (state.aids.escEnabled && input.vehicleSpeedMs >= cfg.esc.minSpeedMs) {
    const v = input.vehicleSpeedMs;
    const L = car.geometry.wheelbaseM;
    const rKin = (v * Math.tan(input.steerAngleRad)) / (L + cfg.esc.understeerGradientK * v * v);
    const rMax = (input.meanMu * input.gravityMs2) / v;
    const rTarget = Math.max(-rMax, Math.min(rMax, rKin));
    const yawErr = rTarget - input.yawRateRadS; // + = need more left yaw; - = need more right yaw

    if (Math.abs(yawErr) > cfg.esc.yawErrorDeadbandRadS) {
      const mag = Math.min(
        frontMax * cfg.esc.maxBrakeFraction,
        (Math.abs(yawErr) - cfg.esc.yawErrorDeadbandRadS) * cfg.esc.yawGainNmPerRadS,
      );
      if (mag > 1) {
        state.escActive = true;
        if (yawErr > 0) {
          // Need more LEFT yaw: brake left rear (understeer) or left front if spinning right
          if (input.yawRateRadS < 0) {
            escAdd.FL = mag;
          } else {
            escAdd.RL = mag;
          }
        } else {
          // Need more RIGHT yaw
          if (input.yawRateRadS > 0) {
            escAdd.FR = mag;
          } else {
            escAdd.RR = mag;
          }
        }
      }
    }
  }
  state.escBrakeTorqueNm = escAdd;

  // Per-wheel service brake + handbrake + ESC + ABS + disc thermal fade
  for (const id of WHEEL_IDS) {
    const isFront = id === 'FL' || id === 'FR';
    const baseMax = isFront ? frontMax : rearMax;
    const pedalTorque = baseMax * Math.max(0, Math.min(1, input.brakePedal));

    // ABS modulates service brake pressure per wheel (does not release handbrake)
    let absP = state.absPressure[id];
    if (
      state.aids.absEnabled &&
      input.brakePedal > 0.05 &&
      input.vehicleSpeedMs >= cfg.abs.minSpeedMs
    ) {
      const kappa = input.wheelSlipRatios[id];
      if (kappa < cfg.abs.releaseSlipRatio) {
        absP = Math.max(0.05, absP - cfg.abs.releaseRatePerS * dt);
        state.absActive[id] = true;
      } else if (kappa > cfg.abs.targetSlipRatio) {
        absP = Math.min(1, absP + cfg.abs.reapplyRatePerS * dt);
        if (absP >= 0.99) state.absActive[id] = false;
      }
    } else {
      absP = 1;
      state.absActive[id] = false;
    }
    state.absPressure[id] = absP;

    const fade = brakeFadeFactor(state.discTempC[id], cfg.disc);
    const totalMag = (pedalTorque * absP + (isFront ? 0 : hbRear) + escAdd[id]) * fade;
    out[id] = totalMag;

    // Disc temperature update: m*c*dT/dt = P_brake - h(v)*(T - T_air)
    const pBrakeW = Math.abs(totalMag * input.wheelOmegas[id]);
    const hCool = cfg.disc.coolingBaseWK + cfg.disc.coolingSpeedCoeffWKPerMs * input.vehicleSpeedMs;
    const dT =
      (pBrakeW - hCool * (state.discTempC[id] - cfg.disc.ambientTempC)) /
      (cfg.disc.massKgPerDisc * cfg.disc.specificHeatJkgK);
    state.discTempC[id] = Math.max(cfg.disc.ambientTempC, state.discTempC[id] + dT * dt);
  }

  // Traction Control: cut engine torque when driven wheels exceed target slip ratio
  let tcScale = 1;
  state.tcActive = false;
  if (state.aids.tcEnabled && input.vehicleSpeedMs >= cfg.tc.minSpeedMs) {
    let maxDrivenKappa = 0;
    for (const id of input.drivenWheels) {
      if (input.wheelSlipRatios[id] > maxDrivenKappa) maxDrivenKappa = input.wheelSlipRatios[id];
    }
    if (maxDrivenKappa > cfg.tc.targetSlipRatio) {
      const excess = maxDrivenKappa - cfg.tc.targetSlipRatio;
      tcScale = Math.max(0.05, 1 - cfg.tc.gain * excess);
      state.tcActive = true;
    }
  }
  state.tcTorqueScale = tcScale;

  return { brakeTorqueMagNm: out, tcTorqueScale: tcScale };
}
