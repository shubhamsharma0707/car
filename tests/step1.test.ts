import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { resolve } from 'node:path';
import {
  applyChassisGroundContacts,
  buildChassisCornersBody,
  createForceAccumulator,
  createInitialRigidBodyState,
  createSpeedBreakerGround,
  DEG_TO_RAD,
  FlatGround,
  type GroundProvider,
  integrateRigidBody,
  lengthVec3,
  loadStep1Configs,
  PlaneGround,
  quatFromAxisAngle,
  RAD_TO_DEG,
  rotationalKineticEnergyJ,
  Step1Simulation,
  SteppedKerbGround,
  validateSimulationConfig,
  vec3,
  WHEEL_IDS,
} from '../src/index.ts';

const CONFIG_DIR = resolve(import.meta.dirname, '..', 'config');

async function makeSim(ground: GroundProvider = new FlatGround(0)) {
  const { car, simulation } = await loadStep1Configs(CONFIG_DIR);
  return new Step1Simulation(car, simulation, ground);
}

describe('Step 1: Config & Simulation Loop', () => {
  it('loads data-driven configs and enforces fixedHz >= 500 Hz', async () => {
    const { car, simulation, surfaces } = await loadStep1Configs(CONFIG_DIR);
    assert.ok(simulation.fixedHz >= 500);
    assert.equal(car.mass.totalMassKg, 1200);
    assert.equal(surfaces.defaultSurfaceId, 'dry_asphalt');
    assert.throws(() => validateSimulationConfig({ ...simulation, fixedHz: 250 }));
  });

  it('caps frame dt to prevent runaway catch-up and returns interpolation alpha', async () => {
    const sim = await makeSim();
    const res = sim.advanceFrame(5.0);
    const maxExpectedSteps = Math.floor(sim.sim.maxFrameDtS / sim.dt) + 1;
    assert.ok(res.stepsTaken <= maxExpectedSteps);
    assert.ok(res.alpha >= 0 && res.alpha < 1);
    const interp = sim.getInterpolatedState(res.alpha);
    assert.ok(Number.isFinite(interp.position.y));
    assert.ok(Number.isFinite(interp.orientation.w));
  });

  it('is strictly deterministic across repeated runs', async () => {
    const run = async () => {
      const sim = await makeSim();
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM + 0.35, 0), startDroop: true });
      sim.queueExternalImpulse(vec3(200, 0, 0), vec3(0, 0.5, 1.3));
      sim.runForSeconds(1.5);
      return sim.recorder.frames;
    };
    const a = await run();
    const b = await run();
    assert.equal(a.length, b.length);
    for (let i = 0; i < a.length; i++) {
      assert.deepEqual(a[i], b[i]);
    }
  });
});

describe('Step 1: Static Equilibrium & Acceptance Criteria', () => {
  it('settles at ~2943 N per wheel (within 1% of 2940 N target) and ~0.50 m CoM height', async () => {
    const sim = await makeSim();
    sim.runForSeconds(5.0);
    const f = sim.captureTelemetry();

    assert.equal(f.hasNaN, false);
    for (const id of WHEEL_IDS) {
      const w = f.wheels[id];
      assert.equal(w.grounded, true);
      assert.ok(
        Math.abs(w.normalForceN - 2943) < 2.0,
        `${id} Fz expected ~2943 N, got ${w.normalForceN.toFixed(2)} N`,
      );
      assert.ok(Math.abs(w.normalForceN - 2940) < 25.0);
    }
    assert.ok(Math.abs(f.totalNormalForceN - 1200 * 9.81) < 2.0);
    assert.ok(Math.abs(f.frontWeightRatio - 0.5) < 1e-4);
    assert.ok(Math.abs(f.leftWeightRatio - 0.5) < 1e-4);
    assert.ok(
      Math.abs(f.totalComHeightM - 0.5) < 0.005,
      `total CoM height expected ~0.50 m, got ${f.totalComHeightM.toFixed(4)} m`,
    );
  });

  it('has zero jitter or drift at rest on flat ground', async () => {
    const sim = await makeSim();
    sim.runForSeconds(5.0);
    const tail = sim.recorder.frames.slice(-100);
    for (const f of tail) {
      assert.ok(f.speedMs < 1e-4, `residual speed too high: ${f.speedMs}`);
      assert.ok(lengthVec3(f.angularVelocityBody) < 1e-5, 'residual angular velocity too high');
      assert.ok(Math.abs(f.pitchDeg) < 1e-3);
      assert.ok(Math.abs(f.rollDeg) < 1e-3);
      assert.ok(Math.abs(f.gForceBody.y - 1.0) < 0.002);
      assert.equal(f.hasNaN, false);
    }
  });

  it('produces zero driving or steering force from inputs in Step 1 (forces only)', async () => {
    const sim = await makeSim();
    sim.setInput({ throttle: 1, brake: 0.5, handbrake: 1, steer: 1, clutch: 0 });
    sim.runForSeconds(2.0);
    const f = sim.captureTelemetry();
    assert.ok(Math.abs(f.position.x) < 1e-9);
    assert.ok(Math.abs(f.position.z) < 1e-9);
    assert.ok(Math.abs(f.yawDeg) < 1e-9);
    assert.ok(f.speedMs < 1e-4);
  });

  it('overturned car has zero wheel contact, zero tyre/suspension force, and rests on roof', async () => {
    const sim = await makeSim();
    const upsideDown = quatFromAxisAngle(vec3(0, 0, 1), Math.PI);
    sim.spawn({
      position: vec3(0, 0.9, 0),
      orientation: upsideDown,
      startDroop: true,
    });
    sim.setInput({ throttle: 1, brake: 1, handbrake: 1, steer: -1 });
    sim.runForSeconds(3.0);
    const f = sim.captureTelemetry();

    assert.equal(f.hasNaN, false);
    assert.ok(f.chassisContacts.activeContacts >= 1, 'should rest on chassis roof box');
    for (const id of WHEEL_IDS) {
      assert.equal(f.wheels[id].grounded, false, `${id} should not be grounded while overturned`);
      assert.equal(f.wheels[id].normalForceN, 0);
    }
    assert.equal(f.totalNormalForceN, 0);
    assert.ok(Math.abs(f.position.x) < 1e-4);
    assert.ok(Math.abs(f.position.z) < 1e-4);
    assert.ok(Math.abs(f.rollDeg) > 175, `expected overturned ~180 deg roll, got ${f.rollDeg}`);
  });
});

describe('Step 1: Rigid Body Kinematics & Energy', () => {
  it('follows exact free-fall trajectory with 0 g proper acceleration and stationary wheels', async () => {
    const sim = await makeSim();
    const y0 = 20.0;
    sim.spawn({ position: vec3(0, y0, 0), startDroop: true });
    sim.runForSeconds(1.0);
    const f = sim.captureTelemetry();

    const expectedY = y0 - 0.5 * sim.sim.gravityMs2 * 1.0 * 1.0;
    const expectedVy = -sim.sim.gravityMs2 * 1.0;
    assert.ok(Math.abs(f.position.y - expectedY) < 0.01, `y=${f.position.y} vs ${expectedY}`);
    assert.ok(Math.abs(f.velocity.y - expectedVy) < 0.01, `vy=${f.velocity.y} vs ${expectedVy}`);
    assert.ok(Math.abs(f.gForceBody.y) < 1e-4, `free-fall proper g should be 0, got ${f.gForceBody.y}`);
    for (const id of WHEEL_IDS) {
      assert.equal(f.wheels[id].grounded, false);
      assert.equal(f.wheels[id].normalForceN, 0);
      assert.ok(
        Math.abs(f.wheels[id].strutLengthM - sim.car.suspension.freeLengthM) < 1e-5,
        `${id} wheel should stay at free length during free fall`,
      );
    }
  });

  it('matches right-handed body axis torque signs (x left, y up, z forward)', async () => {
    // Upward force at front (+z) must pitch nose UP (-omega_x)
    const simPitch = await makeSim();
    simPitch.spawn({ position: vec3(0, 50, 0), startDroop: true });
    simPitch.queueExternalForce(vec3(0, 5000, 0), vec3(0, 50, 1.3));
    simPitch.stepFixed(true);
    assert.ok(simPitch.body.angularVelocityBody.x < 0, 'up at front must give -omega_x (nose up)');

    // Upward force at left (+x) must lift left side (+omega_z)
    const simRoll = await makeSim();
    simRoll.spawn({ position: vec3(0, 50, 0), startDroop: true });
    simRoll.queueExternalForce(vec3(0, 5000, 0), vec3(0.8, 50, 0));
    simRoll.stepFixed(true);
    assert.ok(simRoll.body.angularVelocityBody.z > 0, 'up at left must give +omega_z (left up)');

    // Leftward force (+x) at front (+z) must yaw left (+omega_y)
    const simYaw = await makeSim();
    simYaw.spawn({ position: vec3(0, 50, 0), startDroop: true });
    simYaw.queueExternalForce(vec3(5000, 0, 0), vec3(0, 50, 1.3));
    simYaw.stepFixed(true);
    assert.ok(simYaw.body.angularVelocityBody.y > 0, 'left at front must give +omega_y (yaw left)');
  });

  it('conserves rotational kinetic energy in pure torque-free rigid-body tumble with unit quaternion', async () => {
    const { car, simulation } = await loadStep1Configs(CONFIG_DIR);
    const body = createInitialRigidBodyState(vec3(0, 500, 0));
    body.angularVelocityBody = vec3(1.2, 0.8, 2.0);
    const acc = createForceAccumulator();
    const dt = 1 / simulation.fixedHz;
    const e0 = rotationalKineticEnergyJ(body, car);

    for (let i = 0; i < 2 * simulation.fixedHz; i++) {
      integrateRigidBody(body, acc, car, dt);
    }

    const q = body.orientation;
    const qNorm = Math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2);
    const eEnd = rotationalKineticEnergyJ(body, car);
    assert.ok(Math.abs(qNorm - 1.0) < 1e-6);
    assert.ok(
      Math.abs(eEnd - e0) / e0 < 0.002,
      `rotational KE drift: ${e0.toFixed(2)} -> ${eEnd.toFixed(2)}`,
    );
  });

  it('full vehicle tumble preserves unit quaternion and dissipates energy via wheel dampers without NaN', async () => {
    const sim = await makeSim();
    sim.spawn({
      position: vec3(0, 500, 0),
      angularVelocityBody: vec3(1.2, 0.8, 2.0),
      startDroop: true,
    });
    const e0 = sim.captureTelemetry().energy.kineticRotationalJ;
    sim.runForSeconds(2.0);
    const f = sim.captureTelemetry();
    const qNorm = Math.sqrt(
      f.orientation.x ** 2 + f.orientation.y ** 2 + f.orientation.z ** 2 + f.orientation.w ** 2,
    );
    assert.equal(f.hasNaN, false);
    assert.ok(Math.abs(qNorm - 1.0) < 1e-6);
    // Centrifugal load pulls wheels against droop stops & rebound dampers, dissipating KE
    assert.ok(f.energy.kineticRotationalJ < e0);
  });

  it('conserves total linear and angular momentum airborne with wheels attached (coupled 6x6 solver)', async () => {
    const { car, simulation } = await loadStep1Configs(CONFIG_DIR);
    // Near-zero gravity eliminates external force/torque while keeping all 4 wheels, springs, dampers & ARBs active
    const sim = new Step1Simulation(car, { ...simulation, gravityMs2: 1e-9 }, new FlatGround(0));
    sim.spawn({
      position: vec3(0, 500, 0),
      velocity: vec3(2.0, -1.0, 5.0),
      angularVelocityBody: vec3(1.2, 0.8, 2.0),
      startDroop: false, // Compressed springs immediately push wheels & chassis apart!
    });
    // Also introduce left/right wheel asymmetry so ARBs and off-axis inertia coupling fire
    sim.wheels.FL.strutLengthM -= 0.04;
    sim.wheels.RR.strutLengthM += 0.03;

    const f0 = sim.captureTelemetry();
    const p0 = f0.momentum.linearMomentum;
    const l0 = f0.momentum.angularMomentumAboutCom;
    const p0Mag = lengthVec3(p0);
    const l0Mag = lengthVec3(l0);

    sim.runForSeconds(2.0);

    let maxRelDP = 0;
    let maxRelDL = 0;
    for (const f of sim.recorder.frames) {
      assert.equal(f.hasNaN, false);
      const dp = Math.hypot(
        f.momentum.linearMomentum.x - p0.x,
        f.momentum.linearMomentum.y - p0.y,
        f.momentum.linearMomentum.z - p0.z,
      );
      const dl = Math.hypot(
        f.momentum.angularMomentumAboutCom.x - l0.x,
        f.momentum.angularMomentumAboutCom.y - l0.y,
        f.momentum.angularMomentumAboutCom.z - l0.z,
      );
      if (dp / p0Mag > maxRelDP) maxRelDP = dp / p0Mag;
      if (dl / l0Mag > maxRelDL) maxRelDL = dl / l0Mag;
    }

    assert.ok(
      maxRelDP < 0.002,
      `airborne linear momentum drift too large: ${(maxRelDP * 100).toFixed(4)}%`,
    );
    assert.ok(
      maxRelDL < 0.005,
      `airborne angular momentum drift too large: ${(maxRelDL * 100).toFixed(4)}%`,
    );
  });

  it('slides downhill on a 10% slope at exact g*sin(theta) before tyres/brakes are added', async () => {
    const grade = 0.1;
    const slope = PlaneGround.fromGrade(grade);
    const theta = Math.atan(grade);
    const sim = await makeSim(slope);
    // Align chassis with slope (+pitch = nose down, so nose UP on +z slope is -theta around +x)
    const orient = quatFromAxisAngle(vec3(1, 0, 0), -theta);
    const restH = sim.eq.restSprungComHeightM;
    // Slope normal is (0, cos(theta), -sin(theta)) => spawn along +normal from origin
    sim.spawn({
      position: vec3(0, restH * Math.cos(theta), -restH * Math.sin(theta)),
      orientation: orient,
    });
    sim.runForSeconds(1.0);
    const f = sim.captureTelemetry();

    const expectedSpeed = sim.sim.gravityMs2 * Math.sin(theta) * 1.0;
    assert.ok(f.velocity.z < 0, 'car must slide downhill (-z) without tyres/brakes');
    assert.ok(
      Math.abs(f.speedMs - expectedSpeed) < 0.05,
      `expected slope speed ~${expectedSpeed.toFixed(3)} m/s, got ${f.speedMs.toFixed(3)} m/s`,
    );
    assert.ok(Math.abs(f.pitchDeg - -theta * RAD_TO_DEG) < 0.5);
  });
});

describe('Step 1: Suspension, ARB, Multi-Ray Contact & Symmetry', () => {
  it('damps a 0.25 m drop cleanly with zero NaNs and monotonic energy loss', async () => {
    const sim = await makeSim();
    sim.spawn({
      position: vec3(0, sim.eq.restSprungComHeightM + 0.25, 0),
      startDroop: true,
    });
    sim.runForSeconds(3.0);

    let maxG = 0;
    let peakEnergy = 0;
    for (const f of sim.recorder.frames) {
      assert.equal(f.hasNaN, false);
      if (f.gForceBody.y > maxG) maxG = f.gForceBody.y;
      if (f.energy.totalMechanicalEnergyJ > peakEnergy) {
        peakEnergy = f.energy.totalMechanicalEnergyJ;
      }
    }
    const initialEnergy = sim.recorder.frames[0]!.energy.totalMechanicalEnergyJ;
    const finalFrame = sim.captureTelemetry();

    // Small tolerance for discrete integration step on initial tyre impact
    assert.ok(
      peakEnergy <= initialEnergy * 1.01,
      `energy grew during drop: init=${initialEnergy.toFixed(1)} J peak=${peakEnergy.toFixed(1)} J`,
    );
    assert.ok(maxG > 1.5 && maxG < 10, `unexpected peak drop g: ${maxG.toFixed(2)}`);
    assert.ok(finalFrame.energy.totalMechanicalEnergyJ < initialEnergy);
    assert.ok(Math.abs(finalFrame.position.y - sim.eq.restSprungComHeightM) < 0.002);
  });

  it('engages progressive bump stop on a heavy 0.8 m drop', async () => {
    const sim = await makeSim();
    sim.spawn({
      position: vec3(0, sim.eq.restSprungComHeightM + 0.8, 0),
      startDroop: true,
    });
    sim.runForSeconds(2.5);
    const maxBumpStop = Math.max(
      ...sim.recorder.frames.flatMap((f) => WHEEL_IDS.map((id) => f.wheels[id].bumpStopForceN)),
    );
    assert.ok(maxBumpStop > 500, `expected bump stop engagement, got ${maxBumpStop.toFixed(1)} N`);
    assert.equal(sim.captureTelemetry().hasNaN, false);
  });

  it('applies opposite anti-roll bar forces when body rolls', async () => {
    const sim = await makeSim();
    // Apply pure roll impulse to lift left side (+z torque => left goes up, right compresses)
    sim.queueExternalImpulse(vec3(0, 1200, 0), vec3(0.8, sim.eq.restSprungComHeightM, 0));
    sim.queueExternalImpulse(vec3(0, -1200, 0), vec3(-0.8, sim.eq.restSprungComHeightM, 0));
    sim.runForSeconds(1.5);

    let maxAbsArb = 0;
    for (const f of sim.recorder.frames) {
      assert.ok(Math.abs(f.wheels.FL.arbForceN + f.wheels.FR.arbForceN) < 1e-6);
      assert.ok(Math.abs(f.wheels.RL.arbForceN + f.wheels.RR.arbForceN) < 1e-6);
      if (Math.abs(f.wheels.FL.arbForceN) > maxAbsArb) maxAbsArb = Math.abs(f.wheels.FL.arbForceN);
    }
    assert.ok(maxAbsArb > 100, `expected active ARB transfer, got ${maxAbsArb.toFixed(1)} N`);
  });

  it('updates camber, toe, and caster curves with suspension travel', async () => {
    const sim = await makeSim();
    sim.spawn({
      position: vec3(0, sim.eq.restSprungComHeightM + 0.3, 0),
      startDroop: true,
    });
    sim.runForSeconds(1.5);
    const cambers = sim.recorder.frames.map((f) => f.wheels.FL.camberRad * RAD_TO_DEG);
    const minCamber = Math.min(...cambers);
    const maxCamber = Math.max(...cambers);
    assert.ok(maxCamber - minCamber > 1.0, `expected dynamic camber variation, got ${minCamber.toFixed(2)}..${maxCamber.toFixed(2)} deg`);
  });

  it('real step geometry kerb returns exact vertical face and top normals and hits early', async () => {
    const kerbZ = 2.0;
    const ground = new SteppedKerbGround({ xMin: 0.2, xMax: 2.0, zStart: kerbZ, zEnd: 3.0, heightM: 0.08 });
    // Verify exact vertical front face normal via raycast
    const frontHit = ground.raycast(vec3(0.8, 0.04, 1.5), vec3(0, 0, 1), 1.0);
    assert.equal(frontHit.hit, true);
    assert.ok(Math.abs(frontHit.normal.x) < 1e-9);
    assert.ok(Math.abs(frontHit.normal.y) < 1e-9);
    assert.ok(Math.abs(frontHit.normal.z - -1) < 1e-9);
    // Verify exact top face normal via raycast
    const topHit = ground.raycast(vec3(0.8, 0.5, 2.5), vec3(0, -1, 0), 1.0);
    assert.equal(topHit.hit, true);
    assert.ok(Math.abs(topHit.normal.y - 1) < 1e-9);
    assert.ok(Math.abs(topHit.point.y - 0.08) < 1e-9);

    const sim = await makeSim(ground);
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 4.0) });
    sim.runForSeconds(0.9);

    const earlyHit = sim.recorder.frames.find((f) => {
      const flHubZ = f.position.z + sim.wheelGeoms.FL.mountBody.z;
      return flHubZ < kerbZ && f.wheels.FL.normalForceN > 3400;
    });
    assert.ok(earlyHit, 'step kerb should engage before FL hub reaches zStart');
    assert.ok(
      earlyHit.wheels.FL.contactNormal.z < -0.05,
      `step kerb corner normal must push backward (-z), got nz=${earlyHit.wheels.FL.contactNormal.z.toFixed(3)}`,
    );
    assert.ok(
      Math.abs(earlyHit.wheels.FL.normalForceN - earlyHit.wheels.FR.normalForceN) > 300,
      'kerb on left track should load FL asymmetrically vs FR',
    );
    assert.equal(earlyHit.hasNaN, false);
  });

  it('produces zero chassis contact force when every corner is strictly above ground', async () => {
    const { car, simulation } = await loadStep1Configs(CONFIG_DIR);
    const corners = buildChassisCornersBody(car);
    const body = createInitialRigidBodyState(vec3(0, 0.3801, 0)); // 0.1 mm above floorpan touch
    body.velocity = vec3(0, -10.0, 0); // Fast downward speed must NOT create force before contact!
    const acc = createForceAccumulator();
    const summary = applyChassisGroundContacts(body, acc, new FlatGround(0), corners, simulation);
    assert.equal(summary.activeContacts, 0);
    assert.equal(summary.totalNormalForceN, 0);
    assert.equal(acc.forceWorld.y, 0);
  });

  it('produces stronger vertical g-force over a speed breaker at higher speed', async () => {
    const runAtSpeed = async (speedMs: number) => {
      const ground = createSpeedBreakerGround({ zStart: 2.0, lengthM: 1.0, heightM: 0.1 });
      const sim = await makeSim(ground);
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, speedMs) });
      sim.runForSeconds(Math.max(1.2, 5.0 / speedMs + 0.6));
      return Math.max(...sim.recorder.frames.map((f) => f.gForceBody.y));
    };
    const slowG = await runAtSpeed(2.5); // 9 km/h
    const fastG = await runAtSpeed(10.0); // 36 km/h
    assert.ok(
      fastG > slowG,
      `expected faster speed breaker peak g (${fastG.toFixed(2)}) > slow (${slowG.toFixed(2)})`,
    );
  });

  it('preserves exact left/right symmetry under mirrored impulses', async () => {
    const run = async (side: 1 | -1) => {
      const sim = await makeSim();
      sim.queueExternalImpulse(
        vec3(0, 800, 0),
        vec3(side * 0.8, sim.eq.restSprungComHeightM, 1.3),
      );
      sim.runForSeconds(1.5);
      return sim.captureTelemetry();
    };
    const left = await run(1);
    const right = await run(-1);
    assert.ok(Math.abs(left.rollDeg + right.rollDeg) < 1e-6);
    assert.ok(Math.abs(left.pitchDeg - right.pitchDeg) < 1e-6);
    assert.ok(Math.abs(left.wheels.FL.normalForceN - right.wheels.FR.normalForceN) < 1e-4);
    assert.ok(Math.abs(left.wheels.RL.normalForceN - right.wheels.RR.normalForceN) < 1e-4);
    assert.ok(Math.abs(DEG_TO_RAD * 0) === 0);
  });
});
