import { readFile } from 'node:fs/promises';
import type { Vec3 } from '../math/vec3_quat.ts';

export interface SimulationConfig {
  fixedHz: number;
  maxFrameDtS: number;
  gravityMs2: number;
  telemetryHz: number;
  chassisContactStiffnessNm: number;
  chassisContactHuntCrossleyAlpha: number;
  chassisContactFriction: number;
}

export interface AeroConfig {
  pressurePa: number;
  temperatureK: number;
  gasConstantJkgK: number;
  cd: number;
  frontalAreaM2: number;
  /** Optional Step 4 crosswind / lift / yaw moment fields (default 0 / disabled => identical to Step 3 still air). */
  sideAreaM2?: number;
  sideForceCoeff?: number;
  clFront?: number;
  clRear?: number;
  centreOfPressureBodyM?: Vec3;
  steadyWindWorldMs?: Vec3;
  gust?: {
    enabled: boolean;
    peakVectorWorldMs: Vec3;
    startTimeS: number;
    durationS: number;
    repeatPeriodS?: number;
  };
}

export interface PowertrainConfig {
  layout: 'RWD' | 'FWD' | 'AWD';
  awdFrontTorqueSplit: number;
  engine: {
    idleRpm: number;
    redlineRpm: number;
    stallRpm: number;
    inertiaKgM2: number;
    peakTorqueNm: number;
    peakTorqueRpm: number;
    /** Normalized torque curve breakpoints [rpm, fraction of peakTorqueNm]. */
    torqueCurve: Array<[number, number]>;
    engineBrakeTorqueAtRedlineNm: number;
    idleControllerGainNmPerRpm: number;
    maxIdleTorqueNm: number;
    revLimiterBandRpm: number;
  };
  clutch: {
    maxTorqueCapacityNm: number;
    engageRatePerS: number;
  };
  gearbox: {
    mode: 'auto' | 'manual';
    forwardRatios: number[];
    reverseRatio: number;
    finalDrive: number;
    efficiency: number;
    shiftTimeS: number;
    autoUpshiftRpm: number;
    autoDownshiftRpm: number;
  };
  differential: {
    type: 'open' | 'lsd' | 'locked';
    lsdLockTorqueNmPerRadS: number;
    lsdMaxLockTorqueNm: number;
    lockedGainNmPerRadS: number;
  };
}

export interface BrakesConfig {
  maxTotalBrakeTorqueNm: number;
  frontBias: number;
  handbrakeRearTorqueNm: number;
  staticHoldEnterSpeedMs: number;
  staticHoldExitSpeedMs: number;
  disc: {
    massKgPerDisc: number;
    specificHeatJkgK: number;
    ambientTempC: number;
    coolingBaseWK: number;
    coolingSpeedCoeffWKPerMs: number;
    fadeStartTempC: number;
    fadeFullTempC: number;
    minFadeFactor: number;
  };
  abs: {
    enabled: boolean;
    targetSlipRatio: number;
    releaseSlipRatio: number;
    minSpeedMs: number;
    releaseRatePerS: number;
    reapplyRatePerS: number;
  };
  tc: {
    enabled: boolean;
    targetSlipRatio: number;
    minSpeedMs: number;
    gain: number;
  };
  esc: {
    enabled: boolean;
    understeerGradientK: number;
    yawErrorDeadbandRadS: number;
    yawGainNmPerRadS: number;
    maxBrakeFraction: number;
    minSpeedMs: number;
  };
}

export interface AxleAlignmentConfig {
  staticCamberDeg: number;
  camberGainDegPerM: number;
  staticToeDeg: number;
  bumpToeDegPerM: number;
  staticCasterDeg: number;
  casterGainDegPerM: number;
}

export interface MagicFormulaCoeffs {
  B: number;
  C: number;
  E: number;
}

export interface TyreConfig {
  id: string;
  notes?: string;
  nominalLoadFz0N: number;
  basePeakMu: number;
  loadSensitivityPerN: number;
  minMuFraction: number;
  slipDenominatorFloorMs: number;
  longitudinal: MagicFormulaCoeffs;
  lateral: MagicFormulaCoeffs;
  relaxationLengthLongM: number;
  relaxationLengthLatM: number;
  minRelaxationSpeedMs: number;
  aligningTorque: {
    pneumaticTrailAtZeroM: number;
    trailDecaySlipRad: number;
    trailMinFraction: number;
  };
  camberThrustGainPerRad: number;
  overturningMomentGainM: number;
  rollingResistance: {
    crr0: number;
    crrSpeedSqCoeff: number;
  };
}

export interface SteeringConfig {
  maxRoadWheelSteerDeg: number;
  steerRateDegPerS: number;
  rackRatio: number;
  ackermannEnabled: boolean;
}

export interface CarConfig {
  id: string;
  notes?: string;
  mass: {
    totalMassKg: number;
    unsprungMassPerWheelKg: number;
    sprungMassKg: number;
    inertiaPitchIxxKgM2: number;
    inertiaYawIyyKgM2: number;
    inertiaRollIzzKgM2: number;
    targetTotalComHeightM: number;
  };
  geometry: {
    wheelbaseM: number;
    trackFrontM: number;
    trackRearM: number;
    frontWeightSplit: number;
    wheelRadiusM: number;
    wheelWidthM: number;
    wheelInertiaKgM2: number;
    chassisHalfExtentsM: Vec3;
    chassisBoxOffsetY: number;
    floorpanHalfLengthM?: number;
    approachAngleDeg?: number;
    departureAngleDeg?: number;
  };
  suspension: {
    mountHeightAboveSprungComM: number;
    freeLengthM: number;
    minLengthM: number;
    maxLengthM: number;
    springRateNm: number;
    bumpDampingNsM: number;
    reboundDampingNsM: number;
    bumpStopStartCompressionM: number;
    bumpStopRateNm: number;
    bumpStopQuadraticRateNm2: number;
    bumpStopDampingNsM: number;
    droopStopRateNm: number;
    droopStopDampingNsM: number;
    frontArbRateNm: number;
    rearArbRateNm: number;
    contactRaysPerWheel: number;
    contactHalfArcDeg: number;
    includeAnalyticalTangentRay: boolean;
    verticalTyreSpringNm: number;
    verticalTyreDampingNsM: number;
    tyreSidewallHeightM: number;
    rimSpringNm: number;
    rimDampingNsM: number;
  };
  steering?: SteeringConfig;
  alignment: {
    front: AxleAlignmentConfig;
    rear: AxleAlignmentConfig;
  };
}

export interface SurfaceEntryConfig {
  id: string;
  label?: string;
  peakMu: number;
  rollingResistanceCrr: number;
  waterDrainageMacrotexture?: number;
  speedGripDecayPerMs?: number;
  largeSlipGripBonus?: number;
  ploughingDragCoeff?: number;
  defaultWaterDepthM?: number;
  notes?: string;
}

export interface WeatherConfig {
  ambientTempC: number;
  roadTempC: number;
  waterDepthM: number;
  tyrePressureKPa: number;
  treadDepthMm: number;
  newTreadDepthMm: number;
  minAquaplaningMuFraction: number;
  hydroDragCoeff: number;
}

export interface SurfacesConfig {
  defaultSurfaceId: string;
  surfaces: Record<string, SurfaceEntryConfig>;
}

export function validateCarConfig(cfg: CarConfig): void {
  const expectedTotal = cfg.mass.sprungMassKg + 4 * cfg.mass.unsprungMassPerWheelKg;
  if (Math.abs(expectedTotal - cfg.mass.totalMassKg) > 1e-6) {
    throw new Error(
      `CarConfig mass mismatch: sprung(${cfg.mass.sprungMassKg}) + 4*unsprung(${cfg.mass.unsprungMassPerWheelKg}) != total(${cfg.mass.totalMassKg})`,
    );
  }
  if (cfg.suspension.minLengthM >= cfg.suspension.freeLengthM) {
    throw new Error('CarConfig invalid suspension: minLengthM must be < freeLengthM');
  }
  if (cfg.suspension.maxLengthM < cfg.suspension.freeLengthM) {
    throw new Error('CarConfig invalid suspension: maxLengthM must be >= freeLengthM');
  }
  if (cfg.suspension.contactRaysPerWheel < 1) {
    throw new Error('CarConfig invalid suspension: contactRaysPerWheel must be >= 1');
  }
  if (cfg.geometry.frontWeightSplit <= 0 || cfg.geometry.frontWeightSplit >= 1) {
    throw new Error('CarConfig invalid geometry: frontWeightSplit must be in (0, 1)');
  }
}

export function validateSimulationConfig(cfg: SimulationConfig): void {
  if (cfg.fixedHz < 500) {
    throw new Error(`SimulationConfig fixedHz must be >= 500 Hz (got ${cfg.fixedHz})`);
  }
  if (cfg.gravityMs2 <= 0) {
    throw new Error('SimulationConfig gravityMs2 must be > 0');
  }
}

export async function loadJsonConfig<T>(path: string): Promise<T> {
  const raw = await readFile(path, 'utf8');
  return JSON.parse(raw) as T;
}

export function validateTyreConfig(cfg: TyreConfig): void {
  if (cfg.nominalLoadFz0N <= 0) throw new Error('TyreConfig nominalLoadFz0N must be > 0');
  if (cfg.basePeakMu <= 0) throw new Error('TyreConfig basePeakMu must be > 0');
  if (cfg.slipDenominatorFloorMs <= 0) throw new Error('TyreConfig slipDenominatorFloorMs must be > 0');
  if (cfg.relaxationLengthLongM <= 0 || cfg.relaxationLengthLatM <= 0) {
    throw new Error('TyreConfig relaxation lengths must be > 0');
  }
}

export async function loadStep1Configs(configDir: string): Promise<{
  simulation: SimulationConfig;
  car: CarConfig;
  surfaces: SurfacesConfig;
}> {
  const [simulation, car, surfaces] = await Promise.all([
    loadJsonConfig<SimulationConfig>(`${configDir}/simulation.json`),
    loadJsonConfig<CarConfig>(`${configDir}/reference_car.json`),
    loadJsonConfig<SurfacesConfig>(`${configDir}/surfaces.json`),
  ]);
  validateSimulationConfig(simulation);
  validateCarConfig(car);
  return { simulation, car, surfaces };
}

export function validateAeroConfig(cfg: AeroConfig): void {
  if (cfg.pressurePa <= 0 || cfg.temperatureK <= 0 || cfg.gasConstantJkgK <= 0) {
    throw new Error('AeroConfig pressure, temperature, and gas constant must be > 0');
  }
  if (cfg.cd < 0 || cfg.frontalAreaM2 <= 0) {
    throw new Error('AeroConfig cd must be >= 0 and frontalAreaM2 > 0');
  }
}

export function validatePowertrainConfig(cfg: PowertrainConfig): void {
  if (cfg.engine.inertiaKgM2 <= 0 || cfg.engine.peakTorqueNm <= 0 || cfg.engine.redlineRpm <= 0) {
    throw new Error('PowertrainConfig invalid engine values');
  }
  if (cfg.gearbox.forwardRatios.length === 0 || cfg.gearbox.finalDrive <= 0) {
    throw new Error('PowertrainConfig invalid gearbox ratios');
  }
  if (cfg.gearbox.efficiency <= 0 || cfg.gearbox.efficiency > 1) {
    throw new Error('PowertrainConfig efficiency must be in (0, 1]');
  }
}

export function validateBrakesConfig(cfg: BrakesConfig): void {
  if (cfg.maxTotalBrakeTorqueNm <= 0) throw new Error('BrakesConfig maxTotalBrakeTorqueNm must be > 0');
  if (cfg.frontBias <= 0 || cfg.frontBias >= 1) throw new Error('BrakesConfig frontBias must be in (0, 1)');
}

export async function loadStep2Configs(configDir: string): Promise<{
  simulation: SimulationConfig;
  car: CarConfig;
  surfaces: SurfacesConfig;
  tyre: TyreConfig;
}> {
  const [base, tyre] = await Promise.all([
    loadStep1Configs(configDir),
    loadJsonConfig<TyreConfig>(`${configDir}/tyres.json`),
  ]);
  validateTyreConfig(tyre);
  return { ...base, tyre };
}

export async function loadStep3Configs(configDir: string): Promise<{
  simulation: SimulationConfig;
  car: CarConfig;
  surfaces: SurfacesConfig;
  tyre: TyreConfig;
  aero: AeroConfig;
  powertrain: PowertrainConfig;
  brakes: BrakesConfig;
}> {
  const [base, aero, powertrain, brakes] = await Promise.all([
    loadStep2Configs(configDir),
    loadJsonConfig<AeroConfig>(`${configDir}/aero.json`),
    loadJsonConfig<PowertrainConfig>(`${configDir}/powertrain.json`),
    loadJsonConfig<BrakesConfig>(`${configDir}/brakes.json`),
  ]);
  validateAeroConfig(aero);
  validatePowertrainConfig(powertrain);
  validateBrakesConfig(brakes);
  return { ...base, aero, powertrain, brakes };
}

export async function loadStep4Configs(configDir: string): Promise<{
  simulation: SimulationConfig;
  car: CarConfig;
  surfaces: SurfacesConfig;
  tyre: TyreConfig;
  aero: AeroConfig;
  powertrain: PowertrainConfig;
  brakes: BrakesConfig;
  weather: WeatherConfig;
}> {
  const [base, weather] = await Promise.all([
    loadStep3Configs(configDir),
    loadJsonConfig<WeatherConfig>(`${configDir}/weather.json`),
  ]);
  return { ...base, weather };
}
