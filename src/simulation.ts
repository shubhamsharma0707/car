import { computeAeroForces } from './aero/aero.ts';
import {
  createInitialBrakesState,
  stepBrakesAndAids,
  type BrakesState,
} from './brakes/brakes.ts';
import type {
  AeroConfig,
  BrakesConfig,
  CarConfig,
  PowertrainConfig,
  SimulationConfig,
  SurfacesConfig,
  TyreConfig,
  WeatherConfig,
} from './config/types.ts';
import { evaluateAquaplaning } from './weather/weather.ts';
import { SurfaceZoneGround } from './surface/ground.ts';
import {
  advanceCoupledState,
  computeSprungInertiaDiag,
  solveCoupledAccelerations,
  syncWheelHubsWorld,
  type SprungInertiaDiag,
} from './core/coupled_solver.ts';
import {
  neutralInput,
  WHEEL_IDS,
  type ChassisContactSummary,
  type DriverInput,
  type GroundProvider,
  type RigidBodyState,
  type TelemetryFrame,
  type WheelGeometry,
  type WheelId,
  type WheelState,
} from './core/types.ts';
import {
  addScaledVec3,
  cloneQuat,
  cloneVec3,
  crossVec3,
  DEG_TO_RAD,
  dotVec3,
  lengthVec3,
  normalizeQuat,
  normalizeVec3,
  quatIdentity,
  rotateVecByQuat,
  scaleVec3,
  subVec3,
  vec3,
  type Quat,
  type Vec3,
} from './math/vec3_quat.ts';
import {
  createInitialPowertrainState,
  requestShift,
  stepPowertrain,
  type PowertrainState,
} from './powertrain/powertrain.ts';
import {
  applyChassisGroundContacts,
  applyForceAtWorldPoint,
  buildChassisCornersBody,
  createForceAccumulator,
  createInitialRigidBodyState,
  pointVelocityWorld,
  resetForceAccumulator,
  type ForceAccumulator,
} from './rigid_body/rigid_body.ts';
import {
  buildWheelGeometries,
  computeEquilibriumInfo,
  createInitialWheelStates,
  evaluateSuspensionForces,
  type EquilibriumInfo,
} from './suspension/suspension.ts';
import { captureTelemetryFrame, TelemetryRecorder } from './telemetry/telemetry.ts';
import {
  computeAckermannSteerAngles,
  evaluateTyreForces,
  integrateWheelSpinSemiImplicit,
} from './tyre/tyre.ts';

export interface SpawnOptions {
  position?: Vec3;
  orientation?: Quat;
  velocity?: Vec3;
  angularVelocityBody?: Vec3;
  startDroop?: boolean;
  /** Optional override for initial wheel angular velocities (default matches forward road speed). */
  initialWheelOmegaRadS?: number;
  /** Optional initial gear (-1=R, 0=N, 1..5). Defaults to 1. */
  initialGear?: number;
}

export interface ExternalForceSpec {
  forceWorld: Vec3;
  worldPoint?: Vec3;
}

export interface InterpolatedRenderState {
  position: Vec3;
  orientation: Quat;
}

export interface Step3Subsystems {
  aero?: AeroConfig;
  powertrain?: PowertrainConfig;
  brakes?: BrakesConfig;
  weather?: WeatherConfig;
}

function slerpApprox(a: Quat, b: Quat, alpha: number): Quat {
  let dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  const bx = dot < 0 ? -b.x : b.x;
  const by = dot < 0 ? -b.y : b.y;
  const bz = dot < 0 ? -b.z : b.z;
  const bw = dot < 0 ? -b.w : b.w;
  dot = Math.abs(dot);

  if (dot > 0.9995) {
    return normalizeQuat({
      x: a.x + (bx - a.x) * alpha,
      y: a.y + (by - a.y) * alpha,
      z: a.z + (bz - a.z) * alpha,
      w: a.w + (bw - a.w) * alpha,
    });
  }

  const theta = Math.acos(Math.min(1, dot));
  const sinTheta = Math.sin(theta);
  const wa = Math.sin((1 - alpha) * theta) / sinTheta;
  const wb = Math.sin(alpha * theta) / sinTheta;
  return normalizeQuat({
    x: wa * a.x + wb * bx,
    y: wa * a.y + wb * by,
    z: wa * a.z + wb * bz,
    w: wa * a.w + wb * bw,
  });
}

/**
 * Deterministic fixed-step simulation engine (Steps 1–3):
 *   Step 1: rigid body, coupled 6x6 solver, suspension, telemetry.
 *   Step 2: tyres with combined slip, relaxation length, aligning torque, Ackermann steering.
 *   Step 3: powertrain, brakes, handbrake, ABS, TC, ESC, still-air aero drag, static-friction hold.
 *
 * Test wheel torque has been removed from normal simulation — all wheel drive/brake torques
 * come exclusively from the powertrain and braking modules via DriverInput.
 */
export class Step1Simulation {
  readonly car: CarConfig;
  readonly sim: SimulationConfig;
  readonly tyreConfig: TyreConfig | undefined;
  readonly surfacesConfig: SurfacesConfig | undefined;
  readonly aeroConfig: AeroConfig | undefined;
  readonly powertrainConfig: PowertrainConfig | undefined;
  readonly brakesConfig: BrakesConfig | undefined;
  readonly weatherConfig: WeatherConfig | undefined;
  readonly dt: number;
  readonly eq: EquilibriumInfo;
  readonly wheelGeoms: Record<WheelId, WheelGeometry>;
  readonly sprungInertia: SprungInertiaDiag;
  readonly chassisCornersBody: readonly Vec3[];

  ground: GroundProvider;
  body: RigidBodyState;
  wheels: Record<WheelId, WheelState>;
  input: DriverInput = neutralInput();
  recorder: TelemetryRecorder;

  powertrainState: PowertrainState | undefined;
  brakesState: BrakesState | undefined;

  timeS = 0;
  stepCount = 0;
  steerActuator = 0; // Rate-limited normalized steer angle [-1..+1]
  staticHoldActive = false;
  windExposure = 1.0;
  windOverrideWorldMs: Vec3 | undefined;
  lastWindWorldMs: Vec3 = vec3(0, 0, 0);

  private accumulatorS = 0;
  private readonly telemetryIntervalSteps: number;
  private readonly acc: ForceAccumulator = createForceAccumulator();
  private lastChassisContacts: ChassisContactSummary = {
    activeContacts: 0,
    maxPenetrationM: 0,
    totalNormalForceN: 0,
  };
  private prevPosition: Vec3;
  private prevOrientation: Quat;
  private externalForces: ExternalForceSpec[] = [];

  constructor(
    car: CarConfig,
    sim: SimulationConfig,
    ground: GroundProvider,
    recorder = new TelemetryRecorder(),
    tyreConfig?: TyreConfig,
    surfacesConfig?: SurfacesConfig,
    step3?: Step3Subsystems,
  ) {
    if (sim.fixedHz < 500) {
      throw new Error(`fixedHz must be >= 500 Hz (got ${sim.fixedHz})`);
    }
    this.car = car;
    this.sim = sim;
    this.tyreConfig = tyreConfig;
    this.surfacesConfig = surfacesConfig;
    this.aeroConfig = step3?.aero;
    this.powertrainConfig = step3?.powertrain;
    this.brakesConfig = step3?.brakes;
    this.weatherConfig = step3?.weather;
    this.dt = 1 / sim.fixedHz;
    this.ground = ground;
    this.recorder = recorder;
    this.eq = computeEquilibriumInfo(car, sim.gravityMs2);
    this.wheelGeoms = buildWheelGeometries(car);
    this.sprungInertia = computeSprungInertiaDiag(car, this.wheelGeoms, this.eq);
    this.chassisCornersBody = buildChassisCornersBody(car);
    this.telemetryIntervalSteps = Math.max(1, Math.round(sim.fixedHz / sim.telemetryHz));

    if (this.powertrainConfig) {
      this.powertrainState = createInitialPowertrainState(this.powertrainConfig, 1);
    }
    if (this.brakesConfig) {
      const prevAids = this.brakesState?.aids;
      this.brakesState = createInitialBrakesState(this.brakesConfig);
      if (prevAids) {
        this.brakesState.aids = { ...prevAids };
      }
    }

    this.body = createInitialRigidBodyState(vec3(0, this.eq.restSprungComHeightM, 0));
    this.wheels = createInitialWheelStates(car, this.eq, false);
    this.prevPosition = cloneVec3(this.body.position);
    this.prevOrientation = cloneQuat(this.body.orientation);
  }

  spawn(opts: SpawnOptions = {}): void {
    const pos = opts.position ?? vec3(0, this.eq.restSprungComHeightM, 0);
    this.body = createInitialRigidBodyState(pos);
    this.body.orientation = opts.orientation ? normalizeQuat(opts.orientation) : quatIdentity();
    this.body.velocity = opts.velocity ? cloneVec3(opts.velocity) : vec3(0, 0, 0);
    this.body.angularVelocityBody = opts.angularVelocityBody
      ? cloneVec3(opts.angularVelocityBody)
      : vec3(0, 0, 0);
    this.wheels = createInitialWheelStates(this.car, this.eq, opts.startDroop ?? false);

    // Initialize wheel angular velocity to match road speed cleanly
    const fwdAxis = rotateVecByQuat(this.body.orientation, vec3(0, 0, 1));
    const vFwd = dotVec3(this.body.velocity, fwdAxis);
    const omegaInit = opts.initialWheelOmegaRadS ?? vFwd / this.car.geometry.wheelRadiusM;
    for (const id of WHEEL_IDS) {
      this.wheels[id].omegaRadS = omegaInit;
    }

    if (this.powertrainConfig) {
      const startGear = opts.initialGear ?? 1;
      this.powertrainState = createInitialPowertrainState(this.powertrainConfig, startGear);
      // Match engine rpm & clutch to initial rolling speed when moving
      if (Math.abs(vFwd) > 2 && startGear >= 1) {
        const ratio =
          (this.powertrainConfig.gearbox.forwardRatios[startGear - 1] ?? 1) *
          this.powertrainConfig.gearbox.finalDrive;
        const estOmega = Math.max(
          (this.powertrainConfig.engine.idleRpm * Math.PI) / 30,
          Math.abs(omegaInit * ratio),
        );
        this.powertrainState.engineOmegaRadS = estOmega;
        this.powertrainState.engineRpm = (estOmega * 30) / Math.PI;
        this.powertrainState.clutchEngagement = 1;
      }
    }
    if (this.brakesConfig) {
      const prevAids = this.brakesState?.aids;
      this.brakesState = createInitialBrakesState(this.brakesConfig);
      if (prevAids) {
        this.brakesState.aids = { ...prevAids };
      }
    }

    this.timeS = 0;
    this.stepCount = 0;
    this.steerActuator = 0;
    this.staticHoldActive = false;
    this.accumulatorS = 0;
    this.externalForces = [];
    this.prevPosition = cloneVec3(this.body.position);
    this.prevOrientation = cloneQuat(this.body.orientation);
  }

  setInput(input: Partial<DriverInput>): void {
    this.input = {
      throttle: Math.max(0, Math.min(1, input.throttle ?? this.input.throttle)),
      brake: Math.max(0, Math.min(1, input.brake ?? this.input.brake)),
      handbrake: Math.max(0, Math.min(1, input.handbrake ?? this.input.handbrake)),
      clutch: Math.max(0, Math.min(1, input.clutch ?? this.input.clutch)),
      steer: Math.max(-1, Math.min(1, input.steer ?? this.input.steer)),
    };
  }

  shiftGear(targetGear: number): void {
    if (this.powertrainConfig && this.powertrainState) {
      requestShift(this.powertrainState, targetGear, this.powertrainConfig);
    }
  }

  setDriverAids(aids: Partial<{ abs: boolean; tc: boolean; esc: boolean }>): void {
    if (!this.brakesState) return;
    if (aids.abs !== undefined) this.brakesState.aids.absEnabled = aids.abs;
    if (aids.tc !== undefined) this.brakesState.aids.tcEnabled = aids.tc;
    if (aids.esc !== undefined) this.brakesState.aids.escEnabled = aids.esc;
  }

  /** Queue a test/external world-space force to apply on the next physics step only. */
  queueExternalForce(forceWorld: Vec3, worldPoint?: Vec3): void {
    if (worldPoint) {
      this.externalForces.push({ forceWorld, worldPoint });
    } else {
      this.externalForces.push({ forceWorld });
    }
  }

  /** Queue a test/external world-space impulse (applied as F = J / dt on next step). */
  queueExternalImpulse(impulseWorld: Vec3, worldPoint?: Vec3): void {
    this.queueExternalForce(scaleVec3(impulseWorld, 1 / this.dt), worldPoint);
  }

  private drivenWheelIds(): readonly WheelId[] {
    const layout = this.powertrainConfig?.layout ?? 'RWD';
    if (layout === 'RWD') return ['RL', 'RR'];
    if (layout === 'FWD') return ['FL', 'FR'];
    return WHEEL_IDS;
  }

  stepFixed(recordNow = false): void {
    this.prevPosition = cloneVec3(this.body.position);
    this.prevOrientation = cloneQuat(this.body.orientation);

    resetForceAccumulator(this.acc);

    // Gravity on sprung body at its CoM
    this.acc.forceWorld.y -= this.car.mass.sprungMassKg * this.sim.gravityMs2;

    // Step 3/4: aerodynamic drag, wind/gusts, side force & yaw moment at centre of pressure, lift
    if (this.aeroConfig) {
      const aeroRes = computeAeroForces(
        this.body.velocity,
        this.body.orientation,
        this.aeroConfig,
        this.timeS,
        this.car.geometry.wheelbaseM,
        this.windExposure,
        this.windOverrideWorldMs,
      );
      this.acc.forceWorld.x += aeroRes.forceWorld.x;
      this.acc.forceWorld.y += aeroRes.forceWorld.y;
      this.acc.forceWorld.z += aeroRes.forceWorld.z;
      this.acc.torqueWorld.x += aeroRes.torqueWorld.x;
      this.acc.torqueWorld.y += aeroRes.torqueWorld.y;
      this.acc.torqueWorld.z += aeroRes.torqueWorld.z;
      this.lastWindWorldMs = aeroRes.windWorldMs;
    }

    // Rate-limited steering actuator (Section 3 step 1)
    const maxSteerDeg = this.car.steering?.maxRoadWheelSteerDeg ?? 35;
    const steerRateDegPerS = this.car.steering?.steerRateDegPerS ?? 120;
    const maxDeltaNorm = (steerRateDegPerS / maxSteerDeg) * this.dt;
    const steerErr = this.input.steer - this.steerActuator;
    if (Math.abs(steerErr) <= maxDeltaNorm) {
      this.steerActuator = this.input.steer;
    } else {
      this.steerActuator += Math.sign(steerErr) * maxDeltaNorm;
    }

    const refSteerRad = this.steerActuator * maxSteerDeg * DEG_TO_RAD;
    const ackermann = computeAckermannSteerAngles(refSteerRad, this.car);
    this.wheels.FL.steerAngleRad = ackermann.leftRad;
    this.wheels.FR.steerAngleRad = ackermann.rightRad;
    this.wheels.RL.steerAngleRad = 0;
    this.wheels.RR.steerAngleRad = 0;

    // Suspension, multi-ray/exact-disc contacts, vertical tyre springs, bump/droop stops, ARB
    const wheelInputs = evaluateSuspensionForces(
      this.body,
      this.wheels,
      this.wheelGeoms,
      this.eq,
      this.car,
      this.sim,
      this.ground,
      this.dt,
    );

    // Step 2 & Step 3: tyres, brakes, driver aids, powertrain, static-friction hold
    if (this.tyreConfig) {
      const carLeft = rotateVecByQuat(this.body.orientation, vec3(1, 0, 0));
      const carFwd = rotateVecByQuat(this.body.orientation, vec3(0, 0, 1));
      const tyreCfg = this.tyreConfig;
      const wheelR = this.car.geometry.wheelRadiusM;
      const wheelI = this.car.geometry.wheelInertiaKgM2;
      const vehSpeed = lengthVec3(this.body.velocity);

      // Compute brakes & driver aids (ABS / TC / ESC) using current wheel slips/omegas
      const wheelOmegas: Record<WheelId, number> = {
        FL: this.wheels.FL.omegaRadS,
        FR: this.wheels.FR.omegaRadS,
        RL: this.wheels.RL.omegaRadS,
        RR: this.wheels.RR.omegaRadS,
      };
      const wheelSlips: Record<WheelId, number> = {
        FL: this.wheels.FL.slipRatio,
        FR: this.wheels.FR.slipRatio,
        RL: this.wheels.RL.slipRatio,
        RR: this.wheels.RR.slipRatio,
      };

      let meanMu = tyreCfg.basePeakMu;
      let muCount = 0;
      let muSum = 0;
      for (const id of WHEEL_IDS) {
        if (this.wheels[id].grounded && this.wheels[id].muEff > 0) {
          muSum += this.wheels[id].muEff;
          muCount++;
        }
      }
      if (muCount > 0) meanMu = muSum / muCount;

      const brakeOut =
        this.brakesConfig && this.brakesState
          ? stepBrakesAndAids(
              this.brakesState,
              {
                brakePedal: this.input.brake,
                handbrake: this.input.handbrake,
                steerAngleRad: refSteerRad,
                vehicleSpeedMs: vehSpeed,
                yawRateRadS: this.body.angularVelocityBody.y,
                meanMu,
                gravityMs2: this.sim.gravityMs2,
                wheelSlipRatios: wheelSlips,
                wheelOmegas,
                drivenWheels: this.drivenWheelIds(),
                dt: this.dt,
              },
              this.car,
              this.brakesConfig,
            )
          : { brakeTorqueMagNm: { FL: 0, FR: 0, RL: 0, RR: 0 }, tcTorqueScale: 1 };

      // Compute powertrain drive torques (engine -> clutch -> gearbox -> diff -> wheels)
      const ptOut =
        this.powertrainConfig && this.powertrainState
          ? stepPowertrain(
              this.powertrainState,
              {
                throttle: this.input.throttle,
                clutchPedal: this.input.clutch,
                tcTorqueScale: brakeOut.tcTorqueScale,
                wheelOmegas,
                dt: this.dt,
              },
              this.powertrainConfig,
            )
          : { wheelDriveTorquesNm: { FL: 0, FR: 0, RL: 0, RR: 0 } };

      // Static-friction slope/park hold (Section 3 Stability):
      // Active only when grounded wheels have brake/handbrake holding torque, speed is near zero,
      // and throttle is not overcoming the brakes.
      let totalBrakingCapN = 0;
      let totalGroundFz = 0;
      let sumMuFz = 0;
      let avgNormal = vec3(0, 0, 0);
      for (const id of WHEEL_IDS) {
        const w = this.wheels[id];
        if (!w.grounded || w.normalForceN <= 0) continue;
        totalGroundFz += w.normalForceN;
        const sMu = this.surfacesConfig?.surfaces[w.surfaceId]?.peakMu ?? tyreCfg.basePeakMu;
        sumMuFz += sMu * w.normalForceN;
        const bMag = brakeOut.brakeTorqueMagNm[id];
        totalBrakingCapN += Math.min(sMu * w.normalForceN, bMag / wheelR);
        avgNormal = addScaledVec3(avgNormal, w.contactNormal, w.normalForceN);
      }

      const enterV = this.brakesConfig?.staticHoldEnterSpeedMs ?? 0.15;
      const exitV = this.brakesConfig?.staticHoldExitSpeedMs ?? 0.35;
      const canEnter =
        totalGroundFz > 0 &&
        totalBrakingCapN > 50 &&
        this.input.throttle < 0.05 &&
        vehSpeed < (this.staticHoldActive ? exitV : enterV);

      let holding = false;
      if (canEnter) {
        const nPlane = normalizeVec3(avgNormal);
        const gravTotal = vec3(0, -this.car.mass.totalMassKg * this.sim.gravityMs2, 0);
        const gravNormal = dotVec3(gravTotal, nPlane);
        const gravTang = addScaledVec3(gravTotal, nPlane, -gravNormal);
        const neededForce = lengthVec3(gravTang);
        const holdLimit = Math.min(sumMuFz, totalBrakingCapN);

        if (neededForce <= holdLimit) {
          holding = true;
          // Apply exact opposing tangential holding force + gentle velocity kill (no creep, no jitter)
          const vTang = addScaledVec3(this.body.velocity, nPlane, -dotVec3(this.body.velocity, nPlane));
          const dampK = this.car.mass.totalMassKg / this.dt * 0.25;
          const holdForce = vec3(
            -gravTang.x - vTang.x * dampK,
            -gravTang.y - vTang.y * dampK,
            -gravTang.z - vTang.z * dampK,
          );
          // Clamp total holding force to physical friction/brake capacity
          const hfMag = lengthVec3(holdForce);
          const scale = hfMag > holdLimit && hfMag > 1e-9 ? holdLimit / hfMag : 1;
          this.acc.forceWorld.x += holdForce.x * scale;
          this.acc.forceWorld.y += holdForce.y * scale;
          this.acc.forceWorld.z += holdForce.z * scale;
        }
      }
      this.staticHoldActive = holding;

      for (const wi of wheelInputs) {
        const w = this.wheels[wi.id];
        const g = this.wheelGeoms[wi.id];
        const toeYaw = g.side === 'left' ? -w.toeRad : w.toeRad;
        const yawAngle = w.steerAngleRad + toeYaw;
        const cy = Math.cos(yawAngle);
        const sy = Math.sin(yawAngle);

        const wFwdRaw = addScaledVec3(scaleVec3(carFwd, cy), carLeft, sy);
        const n = w.contactNormal;
        const tFwd = normalizeVec3(addScaledVec3(wFwdRaw, n, -dotVec3(wFwdRaw, n)));
        const tLeft = normalizeVec3(crossVec3(n, tFwd));

        const vPatch = pointVelocityWorld(this.body, w.contactPoint);
        const vx = dotVec3(vPatch, tFwd);
        const vy = dotVec3(vPatch, tLeft);

        const surfaceEntry = this.surfacesConfig?.surfaces[w.surfaceId];
        const baseSurfaceMu = surfaceEntry?.peakMu ?? tyreCfg.basePeakMu;

        // Per-wheel water depth: zone override > global weather > surface default film
        let waterDepthM = surfaceEntry?.defaultWaterDepthM ?? 0;
        if (this.weatherConfig && this.weatherConfig.waterDepthM > waterDepthM) {
          waterDepthM = this.weatherConfig.waterDepthM;
        }
        if (this.ground instanceof SurfaceZoneGround) {
          const zoneWater = this.ground.waterDepthAt(w.contactPoint.x, w.contactPoint.z);
          if (zoneWater !== undefined) waterDepthM = zoneWater;
        }
        w.waterDepthM = waterDepthM;

        let surfaceMu = baseSurfaceMu;
        let waterDragN = 0;
        w.aquaplaningFactor = 0;
        if (this.weatherConfig && waterDepthM > 1e-6 && w.grounded && w.normalForceN > 0) {
          const aq = evaluateAquaplaning(
            {
              speedMs: Math.hypot(vx, vy),
              waterDepthM,
              pressureKPa: this.weatherConfig.tyrePressureKPa,
              treadDepthMm: this.weatherConfig.treadDepthMm,
              newTreadDepthMm: this.weatherConfig.newTreadDepthMm,
              tyreWidthM: this.car.geometry.wheelWidthM,
              normalForceN: w.normalForceN,
              nominalLoadFz0N: tyreCfg.nominalLoadFz0N,
              macrotextureDrainage: surfaceEntry?.waterDrainageMacrotexture ?? 0.5,
            },
            this.weatherConfig,
          );
          surfaceMu = baseSurfaceMu * aq.muMultiplier;
          w.aquaplaningFactor = aq.aquaplaningFactor;
          waterDragN = aq.waterDragN;
        }

        if (holding && w.grounded && w.normalForceN > 0) {
          w.omegaRadS = 0;
          w.slipRatio = 0;
          w.slipAngleRad = 0;
          w.slipRatioLag = 0;
          w.slipAngleLagRad = 0;
          w.fxN = 0;
          w.fyN = 0;
          w.aligningTorqueNm = 0;
          w.overturningMomentNm = 0;
          w.rollingResistanceN = 0;
          w.pneumaticTrailM = tyreCfg.aligningTorque.pneumaticTrailAtZeroM;
          w.combinedSlipScale = 1;
          w.muEff = surfaceMu;
          continue;
        }

        const res = evaluateTyreForces(
          {
            grounded: w.grounded,
            normalForceN: w.normalForceN,
            vxMs: vx,
            vyMs: vy,
            wheelOmegaRadS: w.omegaRadS,
            wheelRadiusM: wheelR,
            camberRad: w.camberRad,
            side: g.side,
            surfaceMu,
            surfaceRollingResistanceCrr:
              surfaceEntry?.rollingResistanceCrr ?? tyreCfg.rollingResistance.crr0,
            surfaceSpeedGripDecayPerMs: surfaceEntry?.speedGripDecayPerMs ?? 0,
            surfaceLargeSlipGripBonus: surfaceEntry?.largeSlipGripBonus ?? 0,
            surfacePloughingDragCoeff: surfaceEntry?.ploughingDragCoeff ?? 0,
            prevSlipRatioLag: w.slipRatioLag,
            prevSlipAngleLag: w.slipAngleLagRad,
            dt: this.dt,
          },
          tyreCfg,
        );

        w.slipRatio = res.slipRatio;
        w.slipAngleRad = res.slipAngleRad;
        w.slipRatioLag = res.slipRatioLag;
        w.slipAngleLagRad = res.slipAngleLagRad;
        w.fxN = res.fxN;
        w.fyN = res.fyN;
        w.aligningTorqueNm = res.aligningTorqueNm;
        w.overturningMomentNm = res.overturningMomentNm;
        w.camberThrustN = res.camberThrustN;
        w.rollingResistanceN = res.rollingResistanceN;
        w.pneumaticTrailM = res.pneumaticTrailM;
        w.combinedSlipScale = res.combinedScale;
        w.muEff = res.muEff;

        // Wheel spin integration: drive torque (semi-implicit) + unilateral brake torque (cannot reverse wheel!)
        const driveTorque = ptOut.wheelDriveTorquesNm[wi.id];
        const brakeMag = brakeOut.brakeTorqueMagNm[wi.id];

        if (w.grounded && w.normalForceN > 0) {
          let nextOmega = integrateWheelSpinSemiImplicit(
            w.omegaRadS,
            driveTorque,
            res.fxN,
            res.rollingResistanceN,
            res.dFxDomega,
            wheelR,
            wheelI,
            this.dt,
          );
          if (brakeMag > 0) {
            const dOmegaBrake = (brakeMag / wheelI) * this.dt;
            if (Math.abs(nextOmega) <= dOmegaBrake) {
              nextOmega = 0; // Locked cleanly at 0 without reversing
            } else {
              nextOmega -= Math.sign(nextOmega) * dOmegaBrake;
            }
          }
          w.omegaRadS = nextOmega;
        } else {
          let nextOmega = w.omegaRadS + (driveTorque * this.dt) / wheelI;
          if (brakeMag > 0) {
            const dOmegaBrake = (brakeMag / wheelI) * this.dt;
            if (Math.abs(nextOmega) <= dOmegaBrake) nextOmega = 0;
            else nextOmega -= Math.sign(nextOmega) * dOmegaBrake;
          }
          w.omegaRadS = nextOmega;
        }

        if (w.grounded && w.normalForceN > 0) {
          const rrDrag = waterDragN > 0 ? -waterDragN * Math.tanh(vx / 0.5) : 0;
          const fTyreWorld = addScaledVec3(scaleVec3(tFwd, res.fxN + rrDrag), tLeft, res.fyN);
          wi.extForceWorld.x += fTyreWorld.x;
          wi.extForceWorld.y += fTyreWorld.y;
          wi.extForceWorld.z += fTyreWorld.z;

          const rOff = subVec3(w.contactPoint, w.hubWorld);
          const tOff = crossVec3(rOff, fTyreWorld);
          this.acc.torqueWorld.x +=
            tOff.x + n.x * res.aligningTorqueNm + tFwd.x * res.overturningMomentNm;
          this.acc.torqueWorld.y +=
            tOff.y + n.y * res.aligningTorqueNm + tFwd.y * res.overturningMomentNm;
          this.acc.torqueWorld.z +=
            tOff.z + n.z * res.aligningTorqueNm + tFwd.z * res.overturningMomentNm;
        }
      }
    }

    // Minimal chassis corner contacts (Hunt-Crossley unilateral contact; Step 6 replaces with Rapier)
    this.lastChassisContacts = applyChassisGroundContacts(
      this.body,
      this.acc,
      this.ground,
      this.chassisCornersBody,
      this.sim,
    );

    // Queued external forces (used by physical excitation tests: wind/push/drop/impact)
    for (const ext of this.externalForces) {
      if (ext.worldPoint) {
        applyForceAtWorldPoint(this.body, this.acc, ext.forceWorld, ext.worldPoint);
      } else {
        this.acc.forceWorld.x += ext.forceWorld.x;
        this.acc.forceWorld.y += ext.forceWorld.y;
        this.acc.forceWorld.z += ext.forceWorld.z;
      }
    }
    this.externalForces.length = 0;

    // Exact 6x6 coupled Newton-Euler solve
    const sol = solveCoupledAccelerations(
      this.body,
      this.acc,
      wheelInputs,
      this.car,
      this.sprungInertia,
    );
    advanceCoupledState(this.body, this.wheels, sol, this.car, this.dt, this.acc);
    syncWheelHubsWorld(this.body, this.wheels, this.wheelGeoms);

    this.stepCount++;
    this.timeS = this.stepCount * this.dt;

    if (recordNow || this.stepCount % this.telemetryIntervalSteps === 0) {
      this.recorder.record(this.captureTelemetry());
    }
  }

  advanceFrame(frameDtS: number): { stepsTaken: number; alpha: number } {
    const clamped = Math.max(0, Math.min(this.sim.maxFrameDtS, frameDtS));
    this.accumulatorS += clamped;
    let stepsTaken = 0;
    while (this.accumulatorS >= this.dt) {
      this.stepFixed(false);
      this.accumulatorS -= this.dt;
      stepsTaken++;
    }
    return { stepsTaken, alpha: this.accumulatorS / this.dt };
  }

  runForSeconds(durationS: number, recordEveryTelemetryTick = true): void {
    const steps = Math.round(durationS * this.sim.fixedHz);
    if (recordEveryTelemetryTick && this.recorder.frames.length === 0) {
      syncWheelHubsWorld(this.body, this.wheels, this.wheelGeoms);
      evaluateSuspensionForces(
        this.body,
        this.wheels,
        this.wheelGeoms,
        this.eq,
        this.car,
        this.sim,
        this.ground,
        this.dt,
      );
      this.recorder.record(this.captureTelemetry());
    }
    for (let i = 0; i < steps; i++) {
      this.stepFixed(false);
    }
  }

  getInterpolatedState(alpha: number): InterpolatedRenderState {
    const a = Math.max(0, Math.min(1, alpha));
    return {
      position: {
        x: this.prevPosition.x + (this.body.position.x - this.prevPosition.x) * a,
        y: this.prevPosition.y + (this.body.position.y - this.prevPosition.y) * a,
        z: this.prevPosition.z + (this.body.position.z - this.prevPosition.z) * a,
      },
      orientation: slerpApprox(this.prevOrientation, this.body.orientation, a),
    };
  }

  captureTelemetry(): TelemetryFrame {
    syncWheelHubsWorld(this.body, this.wheels, this.wheelGeoms);
    return captureTelemetryFrame(
      this.timeS,
      this.stepCount,
      this.body,
      this.wheels,
      this.lastChassisContacts,
      this.car,
      this.sim,
      this.sprungInertia,
    );
  }
}
