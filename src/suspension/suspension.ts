import type { CoupledWheelInput } from '../core/coupled_solver.ts';
import type { AxleAlignmentConfig, CarConfig, SimulationConfig } from '../config/types.ts';
import {
  WHEEL_IDS,
  type GroundProvider,
  type RigidBodyState,
  type WheelDiscContact,
  type WheelGeometry,
  type WheelId,
  type WheelState,
} from '../core/types.ts';
import {
  addScaledVec3,
  DEG_TO_RAD,
  dotVec3,
  normalizeVec3,
  rotateVecByQuat,
  scaleVec3,
  subVec3,
  vec3,
  type Vec3,
} from '../math/vec3_quat.ts';
import { pointVelocityWorld } from '../rigid_body/rigid_body.ts';

export interface EquilibriumInfo {
  restCompressionFrontM: number;
  restCompressionRearM: number;
  restStrutLengthFrontM: number;
  restStrutLengthRearM: number;
  restTyreDeflectionFrontM: number;
  restTyreDeflectionRearM: number;
  restSprungComHeightM: number;
  restTotalComHeightM: number;
  staticLoadFrontWheelN: number;
  staticLoadRearWheelN: number;
}

export function buildWheelGeometries(car: CarConfig): Record<WheelId, WheelGeometry> {
  const L = car.geometry.wheelbaseM;
  const fSplit = car.geometry.frontWeightSplit;
  const zFront = L * (1 - fSplit);
  const zRear = -L * fSplit;
  const xFront = 0.5 * car.geometry.trackFrontM;
  const xRear = 0.5 * car.geometry.trackRearM;
  const yMount = car.suspension.mountHeightAboveSprungComM;

  const frontCornerSprungMass = 0.5 * car.mass.sprungMassKg * fSplit;
  const rearCornerSprungMass = 0.5 * car.mass.sprungMassKg * (1 - fSplit);

  return {
    FL: {
      id: 'FL',
      axle: 'front',
      side: 'left',
      mountBody: vec3(xFront, yMount, zFront),
      sprungCornerMassKg: frontCornerSprungMass,
    },
    FR: {
      id: 'FR',
      axle: 'front',
      side: 'right',
      mountBody: vec3(-xFront, yMount, zFront),
      sprungCornerMassKg: frontCornerSprungMass,
    },
    RL: {
      id: 'RL',
      axle: 'rear',
      side: 'left',
      mountBody: vec3(xRear, yMount, zRear),
      sprungCornerMassKg: rearCornerSprungMass,
    },
    RR: {
      id: 'RR',
      axle: 'rear',
      side: 'right',
      mountBody: vec3(-xRear, yMount, zRear),
      sprungCornerMassKg: rearCornerSprungMass,
    },
  };
}

export function computeEquilibriumInfo(
  car: CarConfig,
  gravityMs2: number,
): EquilibriumInfo {
  const fSplit = car.geometry.frontWeightSplit;
  const mUnsprung = car.mass.unsprungMassPerWheelKg;
  const mSprungFront = 0.5 * car.mass.sprungMassKg * fSplit;
  const mSprungRear = 0.5 * car.mass.sprungMassKg * (1 - fSplit);

  const staticLoadFrontWheelN = (mSprungFront + mUnsprung) * gravityMs2;
  const staticLoadRearWheelN = (mSprungRear + mUnsprung) * gravityMs2;

  const kS = car.suspension.springRateNm;
  const kT = car.suspension.verticalTyreSpringNm;

  const restCompressionFrontM = (mSprungFront * gravityMs2) / kS;
  const restCompressionRearM = (mSprungRear * gravityMs2) / kS;

  const restStrutLengthFrontM = Math.max(
    car.suspension.minLengthM,
    Math.min(car.suspension.maxLengthM, car.suspension.freeLengthM - restCompressionFrontM),
  );
  const restStrutLengthRearM = Math.max(
    car.suspension.minLengthM,
    Math.min(car.suspension.maxLengthM, car.suspension.freeLengthM - restCompressionRearM),
  );

  const restTyreDeflectionFrontM = staticLoadFrontWheelN / kT;
  const restTyreDeflectionRearM = staticLoadRearWheelN / kT;

  const hubYFront = car.geometry.wheelRadiusM - restTyreDeflectionFrontM;
  const hubYRear = car.geometry.wheelRadiusM - restTyreDeflectionRearM;
  const sprungYFront = hubYFront + restStrutLengthFrontM - car.suspension.mountHeightAboveSprungComM;
  const sprungYRear = hubYRear + restStrutLengthRearM - car.suspension.mountHeightAboveSprungComM;
  const restSprungComHeightM = fSplit * sprungYFront + (1 - fSplit) * sprungYRear;
  const avgHubY = fSplit * hubYFront + (1 - fSplit) * hubYRear;
  const restTotalComHeightM =
    (car.mass.sprungMassKg * restSprungComHeightM + 4 * mUnsprung * avgHubY) /
    car.mass.totalMassKg;

  return {
    restCompressionFrontM,
    restCompressionRearM,
    restStrutLengthFrontM,
    restStrutLengthRearM,
    restTyreDeflectionFrontM,
    restTyreDeflectionRearM,
    restSprungComHeightM,
    restTotalComHeightM,
    staticLoadFrontWheelN,
    staticLoadRearWheelN,
  };
}

export function createInitialWheelStates(
  car: CarConfig,
  eq: EquilibriumInfo,
  startDroop = false,
): Record<WheelId, WheelState> {
  const make = (id: WheelId, axle: 'front' | 'rear'): WheelState => {
    const restLen = axle === 'front' ? eq.restStrutLengthFrontM : eq.restStrutLengthRearM;
    const strutLengthM = startDroop ? car.suspension.freeLengthM : restLen;
    const compressionM = car.suspension.freeLengthM - strutLengthM;
    const alignCfg = axle === 'front' ? car.alignment.front : car.alignment.rear;
    return {
      id,
      strutLengthM,
      strutVelocityMs: 0,
      compressionM,
      compressionRateMs: 0,
      tyreDeflectionM: 0,
      grounded: false,
      activeRayCount: 0,
      surfaceId: '',
      contactPoint: vec3(0, 0, 0),
      contactNormal: vec3(0, 1, 0),
      hubWorld: vec3(0, 0, 0),
      springForceN: 0,
      damperForceN: 0,
      bumpStopForceN: 0,
      droopStopForceN: 0,
      arbForceN: 0,
      strutForceN: 0,
      normalForceN: 0,
      camberRad: alignCfg.staticCamberDeg * DEG_TO_RAD,
      toeRad: alignCfg.staticToeDeg * DEG_TO_RAD,
      casterRad: alignCfg.staticCasterDeg * DEG_TO_RAD,
      steerAngleRad: 0,
      omegaRadS: 0,
      slipRatio: 0,
      slipAngleRad: 0,
      slipRatioLag: 0,
      slipAngleLagRad: 0,
      fxN: 0,
      fyN: 0,
      aligningTorqueNm: 0,
      overturningMomentNm: 0,
      camberThrustN: 0,
      rollingResistanceN: 0,
      pneumaticTrailM: 0,
      combinedSlipScale: 1,
      muEff: 0,
      waterDepthM: 0,
      aquaplaningFactor: 0,
    };
  };

  return {
    FL: make('FL', 'front'),
    FR: make('FR', 'front'),
    RL: make('RL', 'rear'),
    RR: make('RR', 'rear'),
  };
}

/**
 * Query wheel contact against GroundProvider.
 * Uses exact analytical wheel-disc contact when the surface implements it
 * (e.g. SteppedKerbGround crisp vertical faces and corners); otherwise uses
 * the multi-ray lower-arc sweep plus analytical tangent ray.
 * Backface-culled / lower-hemisphere filtered so overturned wheels have no contact.
 */
function queryWheelGroundContact(
  hubWorld: Vec3,
  leftAxis: Vec3,
  upAxis: Vec3,
  forwardAxis: Vec3,
  car: CarConfig,
  ground: GroundProvider,
): WheelDiscContact {
  const R = car.geometry.wheelRadiusM;
  if (ground.discContact) {
    const exact = ground.discContact(
      hubWorld,
      leftAxis,
      upAxis,
      forwardAxis,
      R,
      0.5 * car.geometry.wheelWidthM,
    );
    if (exact) return exact;
  }

  const nRays = car.suspension.contactRaysPerWheel;
  const halfArcRad = car.suspension.contactHalfArcDeg * DEG_TO_RAD;
  const downAxis = scaleVec3(upAxis, -1);
  const maxRayDist = 2.0 * R + 0.05;

  const angles: number[] = [];
  if (nRays === 1) {
    angles.push(0);
  } else {
    for (let i = 0; i < nRays; i++) {
      const t = i / (nRays - 1);
      angles.push(-halfArcRad + t * 2 * halfArcRad);
    }
  }

  // Add analytical tangent ray so flat slopes have zero discrete-chord error
  if (car.suspension.includeAnalyticalTangentRay) {
    const centerOrigin = addScaledVec3(hubWorld, upAxis, R);
    const centerHit = ground.raycast(centerOrigin, downAxis, maxRayDist);
    if (centerHit.hit && dotVec3(centerHit.normal, upAxis) > 0.05) {
      const fn = dotVec3(forwardAxis, centerHit.normal);
      const un = dotVec3(upAxis, centerHit.normal);
      const tanAngle = Math.atan2(-fn, un);
      const clampedAngle = Math.max(-halfArcRad, Math.min(halfArcRad, tanAngle));
      angles.push(clampedAngle);
    }
  }

  let activeRayCount = 0;
  let maxPen = 0;
  let sumWeight = 0;
  let sumPtX = 0;
  let sumPtY = 0;
  let sumPtZ = 0;
  let sumNX = 0;
  let sumNY = 0;
  let sumNZ = 0;
  let bestSurfaceId = '';

  for (const theta of angles) {
    const s = R * Math.sin(theta);
    const hc = R * Math.cos(theta);
    const rayOrigin = addScaledVec3(addScaledVec3(hubWorld, forwardAxis, s), upAxis, R);
    const hit = ground.raycast(rayOrigin, downAxis, maxRayDist);
    if (!hit.hit) continue;

    // Backface check: ground normal must oppose wheel strut down direction
    if (dotVec3(hit.normal, upAxis) <= 0.05) continue;

    // Lowest point of the wheel circle at angle theta
    const circlePt = addScaledVec3(addScaledVec3(hubWorld, forwardAxis, s), upAxis, -hc);
    const pen = dotVec3(subVec3(hit.point, circlePt), hit.normal);
    if (pen <= 0) continue;

    activeRayCount++;
    sumWeight += pen;
    sumPtX += hit.point.x * pen;
    sumPtY += hit.point.y * pen;
    sumPtZ += hit.point.z * pen;
    sumNX += hit.normal.x * pen;
    sumNY += hit.normal.y * pen;
    sumNZ += hit.normal.z * pen;

    if (pen > maxPen) {
      maxPen = pen;
      bestSurfaceId = hit.surfaceId;
    }
  }

  if (activeRayCount === 0 || sumWeight <= 1e-12) {
    return {
      grounded: false,
      penetrationM: 0,
      contactPoint: vec3(0, 0, 0),
      contactNormal: vec3(0, 1, 0),
      surfaceId: '',
      activeRayCount: 0,
    };
  }

  const invW = 1 / sumWeight;
  return {
    grounded: true,
    penetrationM: maxPen,
    contactPoint: vec3(sumPtX * invW, sumPtY * invW, sumPtZ * invW),
    contactNormal: normalizeVec3(vec3(sumNX, sumNY, sumNZ)),
    surfaceId: bestSurfaceId,
    activeRayCount,
  };
}

function updateAlignment(
  wheel: WheelState,
  compressionM: number,
  restCompressionM: number,
  alignCfg: AxleAlignmentConfig,
): void {
  const travelFromRest = compressionM - restCompressionM;
  wheel.camberRad = (alignCfg.staticCamberDeg + alignCfg.camberGainDegPerM * travelFromRest) * DEG_TO_RAD;
  wheel.toeRad = (alignCfg.staticToeDeg + alignCfg.bumpToeDegPerM * travelFromRest) * DEG_TO_RAD;
  wheel.casterRad = (alignCfg.staticCasterDeg + alignCfg.casterGainDegPerM * travelFromRest) * DEG_TO_RAD;
}

/**
 * Evaluate multi-ray / exact-disc contacts, vertical tyre forces, springs, dampers,
 * bump/droop stops, anti-roll bars, and alignment curves.
 * Returns per-wheel CoupledWheelInput records for the exact 6x6 Newton-Euler solver.
 * Does NOT apply wheel forces directly to the sprung ForceAccumulator because
 * the coupled solver handles exact axial + perpendicular constraint reactions.
 */
export function evaluateSuspensionForces(
  body: RigidBodyState,
  wheels: Record<WheelId, WheelState>,
  wheelGeoms: Record<WheelId, WheelGeometry>,
  eq: EquilibriumInfo,
  car: CarConfig,
  sim: SimulationConfig,
  ground: GroundProvider,
  dt: number,
): CoupledWheelInput[] {
  const sus = car.suspension;
  const mUnsprung = car.mass.unsprungMassPerWheelKg;
  const gravityWorld = vec3(0, -sim.gravityMs2, 0);

  const leftAxis = rotateVecByQuat(body.orientation, vec3(1, 0, 0));
  const upAxis = rotateVecByQuat(body.orientation, vec3(0, 1, 0));
  const forwardAxis = rotateVecByQuat(body.orientation, vec3(0, 0, 1));

  // Precompute compressions so anti-roll bars couple left and right wheels
  const comp: Record<WheelId, number> = {
    FL: sus.freeLengthM - wheels.FL.strutLengthM,
    FR: sus.freeLengthM - wheels.FR.strutLengthM,
    RL: sus.freeLengthM - wheels.RL.strutLengthM,
    RR: sus.freeLengthM - wheels.RR.strutLengthM,
  };

  // Positive ARB force pushes left side up / right side down when left compresses more
  const arbFront = sus.frontArbRateNm * (comp.FL - comp.FR);
  const arbRear = sus.rearArbRateNm * (comp.RL - comp.RR);
  const arbByWheel: Record<WheelId, number> = {
    FL: arbFront,
    FR: -arbFront,
    RL: arbRear,
    RR: -arbRear,
  };

  const inputs: CoupledWheelInput[] = [];

  for (const id of WHEEL_IDS) {
    const wheel = wheels[id];
    const geom = wheelGeoms[id];
    const mountWorld = addScaledVec3(
      body.position,
      rotateVecByQuat(body.orientation, geom.mountBody),
      1,
    );
    const hubWorld = addScaledVec3(mountWorld, upAxis, -wheel.strutLengthM);
    wheel.hubWorld = hubWorld;

    const compression = comp[id];
    const compressionRate = -wheel.strutVelocityMs;
    wheel.compressionM = compression;
    wheel.compressionRateMs = compressionRate;

    const alignCfg = geom.axle === 'front' ? car.alignment.front : car.alignment.rear;
    const restComp = geom.axle === 'front' ? eq.restCompressionFrontM : eq.restCompressionRearM;
    updateAlignment(wheel, compression, restComp, alignCfg);

    // Exact disc contact (for rigid step/kerb) or multi-ray wheel sweep
    const contact = queryWheelGroundContact(hubWorld, leftAxis, upAxis, forwardAxis, car, ground);
    wheel.grounded = contact.grounded;
    wheel.activeRayCount = contact.activeRayCount;
    wheel.tyreDeflectionM = contact.penetrationM;
    wheel.contactPoint = contact.contactPoint;
    wheel.contactNormal = contact.contactNormal;
    wheel.surfaceId = contact.surfaceId;

    // Vertical tyre spring + rim bottom-out (strictly non-negative normal force)
    let normalForceN = 0;
    if (contact.grounded) {
      const vHubBody = pointVelocityWorld(body, hubWorld);
      // hubWorld = mountWorld - upAxis * strutLengthM => d(hubWorld)/dt = vMount - upAxis * strutVelocityMs
      const vHubWorld = addScaledVec3(vHubBody, upAxis, -wheel.strutVelocityMs);
      const vn = dotVec3(vHubWorld, contact.contactNormal);

      let fTyre = sus.verticalTyreSpringNm * contact.penetrationM - sus.verticalTyreDampingNsM * vn;
      const rimPen = contact.penetrationM - sus.tyreSidewallHeightM;
      if (rimPen > 0) {
        fTyre += sus.rimSpringNm * rimPen - sus.rimDampingNsM * vn;
      }
      normalForceN = Math.max(0, fTyre);
    }
    wheel.normalForceN = normalForceN;

    // Coil spring: pushes only in compression (never pulls in tension)
    const springForceN = Math.max(0, sus.springRateNm * compression);

    // Progressive bump stop
    let bumpStopForceN = 0;
    let extraDampingNsM = 0;
    const bumpPen = compression - sus.bumpStopStartCompressionM;
    if (bumpPen > 0) {
      bumpStopForceN =
        sus.bumpStopRateNm * bumpPen + sus.bumpStopQuadraticRateNm2 * bumpPen * bumpPen;
      if (compressionRate > 0) {
        extraDampingNsM += sus.bumpStopDampingNsM;
      }
    }

    // Droop limit stop (prevents wheel from extending past maxLengthM)
    let droopStopForceN = 0;
    const droopPen = wheel.strutLengthM - sus.maxLengthM;
    if (droopPen > 0) {
      droopStopForceN = -(sus.droopStopRateNm * droopPen);
      if (compressionRate < 0) {
        extraDampingNsM += sus.droopStopDampingNsM;
      }
    }

    // Separate bump / rebound damping with semi-implicit effective coefficient
    const rawDamping = compressionRate >= 0 ? sus.bumpDampingNsM : sus.reboundDampingNsM;
    const totalRawDamping = rawDamping + extraDampingNsM;
    const invMEff = 1 / mUnsprung + 1 / geom.sprungCornerMassKg;
    const cEff = totalRawDamping / (1 + totalRawDamping * invMEff * dt);
    const damperForceN = cEff * compressionRate;

    const arbForceN = arbByWheel[id];
    const strutForceN = springForceN + bumpStopForceN + droopStopForceN + damperForceN + arbForceN;

    wheel.springForceN = springForceN;
    wheel.damperForceN = damperForceN;
    wheel.bumpStopForceN = bumpStopForceN;
    wheel.droopStopForceN = droopStopForceN;
    wheel.arbForceN = arbForceN;
    wheel.strutForceN = strutForceN;

    // External force acting directly on the unsprung wheel mass (tyre normal + wheel weight)
    const wheelWeightWorld = scaleVec3(gravityWorld, mUnsprung);
    const tyreNormalWorld = scaleVec3(contact.contactNormal, normalForceN);
    const extForceWorld = vec3(
      wheelWeightWorld.x + tyreNormalWorld.x,
      wheelWeightWorld.y + tyreNormalWorld.y,
      wheelWeightWorld.z + tyreNormalWorld.z,
    );

    inputs.push({
      id,
      rBody: vec3(geom.mountBody.x, geom.mountBody.y - wheel.strutLengthM, geom.mountBody.z),
      strutVelocityMs: wheel.strutVelocityMs,
      strutForceN,
      extForceWorld,
    });
  }

  return inputs;
}

export function suspensionPotentialEnergyJ(
  wheels: Record<WheelId, WheelState>,
  car: CarConfig,
): { springJ: number; tyreJ: number } {
  const sus = car.suspension;
  let springJ = 0;
  let tyreJ = 0;

  for (const id of WHEEL_IDS) {
    const w = wheels[id];
    const x = Math.max(0, w.compressionM);
    springJ += 0.5 * sus.springRateNm * x * x;

    const bs = x - sus.bumpStopStartCompressionM;
    if (bs > 0) {
      springJ += 0.5 * sus.bumpStopRateNm * bs * bs + (sus.bumpStopQuadraticRateNm2 * bs * bs * bs) / 3;
    }

    const ds = w.strutLengthM - sus.maxLengthM;
    if (ds > 0) {
      springJ += 0.5 * sus.droopStopRateNm * ds * ds;
    }

    if (w.grounded && w.tyreDeflectionM > 0) {
      const p = w.tyreDeflectionM;
      tyreJ += 0.5 * sus.verticalTyreSpringNm * p * p;
      const rim = p - sus.tyreSidewallHeightM;
      if (rim > 0) {
        tyreJ += 0.5 * sus.rimSpringNm * rim * rim;
      }
    }
  }

  // Anti-roll bar elastic energy
  const dFront = wheels.FL.compressionM - wheels.FR.compressionM;
  const dRear = wheels.RL.compressionM - wheels.RR.compressionM;
  springJ += 0.5 * sus.frontArbRateNm * dFront * dFront;
  springJ += 0.5 * sus.rearArbRateNm * dRear * dRear;

  return { springJ, tyreJ };
}
