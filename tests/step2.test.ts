import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { resolve } from 'node:path';
import {
  computeAckermannSteerAngles,
  DEG_TO_RAD,
  effectiveMu,
  evaluateTyreForces,
  FlatGround,
  loadStep2Configs,
  loadStep3Configs,
  magicFormulaNormalized,
  quatFromAxisAngle,
  Step1Simulation,
  updateRelaxationLag,
  vec3,
  WHEEL_IDS,
} from '../src/index.ts';

const CONFIG_DIR = resolve(import.meta.dirname, '..', 'config');

async function makeTyreSim(ground = new FlatGround(0)) {
  const { car, simulation, surfaces, tyre } = await loadStep2Configs(CONFIG_DIR);
  return new Step1Simulation(car, simulation, ground, undefined, tyre, surfaces);
}

async function makeFullSim(ground = new FlatGround(0)) {
  const { car, simulation, surfaces, tyre, aero, powertrain, brakes } =
    await loadStep3Configs(CONFIG_DIR);
  return new Step1Simulation(car, simulation, ground, undefined, tyre, surfaces, {
    aero,
    powertrain,
    brakes,
  });
}

describe('Step 2: Tyre Model Unit Laws', () => {
  it('Magic Formula is odd-symmetric and peaks near ~1.0', async () => {
    const { tyre } = await loadStep2Configs(CONFIG_DIR);
    let maxLong = 0;
    let maxLat = 0;
    for (let i = 0; i <= 200; i++) {
      const x = i * 0.005;
      const fl = magicFormulaNormalized(x, tyre.longitudinal);
      const fy = magicFormulaNormalized(x, tyre.lateral);
      assert.ok(Math.abs(fl + magicFormulaNormalized(-x, tyre.longitudinal)) < 1e-12);
      assert.ok(Math.abs(fy + magicFormulaNormalized(-x, tyre.lateral)) < 1e-12);
      if (fl > maxLong) maxLong = fl;
      if (fy > maxLat) maxLat = fy;
    }
    assert.ok(Math.abs(maxLong - 1.0) < 0.01, `long peak=${maxLong}`);
    assert.ok(Math.abs(maxLat - 1.0) < 0.01, `lat peak=${maxLat}`);
  });

  it('effective mu drops with increasing vertical load Fz (load sensitivity)', async () => {
    const { tyre } = await loadStep2Configs(CONFIG_DIR);
    const muLow = effectiveMu(1500, tyre);
    const muNom = effectiveMu(2943, tyre);
    const muHigh = effectiveMu(6000, tyre);
    assert.ok(muLow > muNom && muNom > muHigh);
    assert.ok(Math.abs(muNom - tyre.basePeakMu) < 1e-9);
    assert.ok(effectiveMu(100000, tyre) >= tyre.basePeakMu * tyre.minMuFraction);
  });

  it('combined slip shares grip via friction ellipse and never exceeds mu_eff * Fz', async () => {
    const { tyre } = await loadStep2Configs(CONFIG_DIR);
    const fz = 3000;
    const base = {
      grounded: true,
      normalForceN: fz,
      vxMs: 20,
      vyMs: 0,
      wheelOmegaRadS: 20 / 0.33,
      wheelRadiusM: 0.33,
      camberRad: 0,
      side: 'left' as const,
      surfaceMu: tyre.basePeakMu,
      prevSlipRatioLag: 0,
      prevSlipAngleLag: 0,
      dt: 0.001,
    };

    const pureLat = evaluateTyreForces(
      { ...base, prevSlipAngleLag: -0.1, vyMs: -20 * Math.tan(0.1) },
      tyre,
    );
    const combined = evaluateTyreForces(
      {
        ...base,
        prevSlipAngleLag: -0.1,
        vyMs: -20 * Math.tan(0.1),
        prevSlipRatioLag: -0.1,
        wheelOmegaRadS: (20 * 0.9) / 0.33,
      },
      tyre,
    );

    const limit = combined.muEff * fz;
    assert.ok(Math.hypot(combined.fxN, combined.fyN) <= limit + 1e-6);
    assert.ok(combined.combinedScale < 1.0, 'ellipse must scale combined peak slip');
    assert.ok(
      Math.abs(combined.fyN) < Math.abs(pureLat.fyN),
      'braking must reduce available cornering force',
    );
  });

  it('relaxation length lags slip smoothly with speed-dependent response', async () => {
    const { tyre } = await loadStep2Configs(CONFIG_DIR);
    const slowLag = updateRelaxationLag(0, 0.1, 5, tyre.relaxationLengthLatM, tyre.minRelaxationSpeedMs, 0.02);
    const fastLag = updateRelaxationLag(0, 0.1, 25, tyre.relaxationLengthLatM, tyre.minRelaxationSpeedMs, 0.02);
    assert.ok(slowLag > 0 && slowLag < 0.1);
    assert.ok(fastLag > slowLag && fastLag < 0.1);
    // Analytical check: tau = sigma / v = 0.40 / 20 = 0.02 s => 1 - e^-1 ≈ 0.6321
    const oneTau = updateRelaxationLag(0, 1.0, 20, 0.4, 0.5, 0.02);
    assert.ok(Math.abs(oneTau - (1 - Math.exp(-1))) < 1e-9);
  });

  it('aligning torque opposes lateral slip and pneumatic trail shrinks near limit', async () => {
    const { tyre } = await loadStep2Configs(CONFIG_DIR);
    const common = {
      grounded: true,
      normalForceN: 2943,
      vxMs: 20,
      wheelOmegaRadS: 20 / 0.33,
      wheelRadiusM: 0.33,
      camberRad: 0,
      side: 'left' as const,
      surfaceMu: tyre.basePeakMu,
      prevSlipRatioLag: 0,
      dt: 0.001,
    };
    const lowSlip = evaluateTyreForces(
      { ...common, vyMs: -0.6, prevSlipAngleLag: -0.03 },
      tyre,
    );
    const highSlip = evaluateTyreForces(
      { ...common, vyMs: -4.0, prevSlipAngleLag: -0.2 },
      tyre,
    );
    // Turning left: vy < 0 => Fy > 0 (pushes left) => Mz < 0 (self-centers right!)
    assert.ok(lowSlip.fyN > 0);
    assert.ok(lowSlip.aligningTorqueNm < 0);
    assert.ok(highSlip.pneumaticTrailM < lowSlip.pneumaticTrailM);
  });

  it('Ackermann satisfies cot(outer) - cot(inner) = track / wheelbase', async () => {
    const { car } = await loadStep2Configs(CONFIG_DIR);
    const expected = car.geometry.trackFrontM / car.geometry.wheelbaseM;

    const left = computeAckermannSteerAngles(15 * DEG_TO_RAD, car);
    assert.ok(left.leftRad > left.rightRad && left.rightRad > 0);
    const diffLeft = 1 / Math.tan(left.rightRad) - 1 / Math.tan(left.leftRad);
    assert.ok(Math.abs(diffLeft - expected) < 1e-9);

    const right = computeAckermannSteerAngles(-15 * DEG_TO_RAD, car);
    assert.ok(Math.abs(right.leftRad + left.rightRad) < 1e-12);
    assert.ok(Math.abs(right.rightRad + left.leftRad) < 1e-12);
  });

  it('airborne wheel produces zero tyre force and zero aligning torque (Rule 3)', async () => {
    const { tyre } = await loadStep2Configs(CONFIG_DIR);
    const res = evaluateTyreForces(
      {
        grounded: false,
        normalForceN: 0,
        vxMs: 25,
        vyMs: 5,
        wheelOmegaRadS: 200,
        wheelRadiusM: 0.33,
        camberRad: -0.05,
        side: 'left',
        surfaceMu: tyre.basePeakMu,
        prevSlipRatioLag: 0.2,
        prevSlipAngleLag: 0.1,
        dt: 0.001,
      },
      tyre,
    );
    assert.equal(res.fxN, 0);
    assert.equal(res.fyN, 0);
    assert.equal(res.aligningTorqueNm, 0);
    assert.equal(res.rollingResistanceN, 0);
  });
});

describe('Step 2: Full Vehicle Tyre Integration', () => {
  it('coast from 100 km/h slows smoothly with rolling resistance and no energy gain', async () => {
    const sim = await makeTyreSim();
    const v0 = 100 / 3.6;
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, v0) });
    const e0 = sim.captureTelemetry().energy.totalMechanicalEnergyJ;
    sim.runForSeconds(5.0);
    const fEnd = sim.captureTelemetry();

    assert.equal(fEnd.hasNaN, false);
    assert.ok(fEnd.speedKmh < 100 && fEnd.speedKmh > 90, `unexpected coast speed: ${fEnd.speedKmh.toFixed(2)} km/h`);
    assert.ok(fEnd.energy.totalMechanicalEnergyJ < e0);
    // Check monotonic speed drop after initial settle
    for (let i = 10; i < sim.recorder.frames.length; i++) {
      assert.ok(
        sim.recorder.frames[i]!.speedMs <= sim.recorder.frames[i - 1]!.speedMs + 1e-4,
        'coasting car must not speed up',
      );
    }
  });

  it('parked car with camber thrust stays symmetric with zero lateral drift or jitter', async () => {
    const sim = await makeTyreSim();
    sim.runForSeconds(3.0);
    const f = sim.captureTelemetry();
    assert.equal(f.hasNaN, false);
    assert.ok(Math.abs(f.wheels.FL.camberThrustN + f.wheels.FR.camberThrustN) < 1e-6);
    assert.ok(Math.abs(f.position.x) < 1e-5);
    assert.ok(Math.abs(f.velocity.x) < 1e-5);
  });

  it('step steer turns purely from tyre forces, develops outward body roll, and hits realistic g', async () => {
    const sim = await makeTyreSim();
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 18) });
    sim.runForSeconds(0.2);
    sim.setInput({ steer: 0.25 }); // ~8.75° road wheel left
    sim.runForSeconds(2.0);

    const fEnd = sim.captureTelemetry();
    const maxLatG = Math.max(...sim.recorder.frames.map((f) => Math.abs(f.gForceBody.x)));
    const maxRoll = Math.max(...sim.recorder.frames.map((f) => Math.abs(f.rollDeg)));

    assert.equal(fEnd.hasNaN, false);
    assert.ok(fEnd.yawDeg > 20, `expected left turn (+yaw), got ${fEnd.yawDeg.toFixed(2)} deg`);
    assert.ok(fEnd.position.x > 3, `expected leftward displacement (+x), got ${fEnd.position.x.toFixed(2)} m`);
    assert.ok(maxLatG > 0.5 && maxLatG < 1.2, `expected plausible lateral g, got ${maxLatG.toFixed(2)} g`);
    assert.ok(maxRoll > 1.0, `expected outward body roll during cornering, got ${maxRoll.toFixed(2)} deg`);
    // Left turn must transfer weight to RIGHT outer wheels (FR/RR > FL/RL)
    const peakRollFrame = sim.recorder.frames.reduce((best, f) =>
      Math.abs(f.rollDeg) > Math.abs(best.rollDeg) ? f : best,
    );
    assert.ok(peakRollFrame.rollDeg > 0, 'left turn must roll right (+rollDeg, left side up)');
    assert.ok(peakRollFrame.leftWeightRatio < 0.45, 'left turn must load right (outer) tyres more');
  });

  it('RWD drive torque squats rear (nose up) and braking torque dives front (nose down)', async () => {
    const simDrive = await makeFullSim();
    simDrive.spawn({ position: vec3(0, simDrive.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 10) });
    simDrive.setInput({ throttle: 1 });
    simDrive.runForSeconds(0.5);
    const fDrive = simDrive.captureTelemetry();
    assert.ok(fDrive.speedMs > 10.5, 'RWD throttle must accelerate car forward');
    assert.ok(fDrive.pitchDeg < -0.2, `acceleration must pitch nose UP (-pitch), got ${fDrive.pitchDeg.toFixed(2)}`);

    const simBrake = await makeFullSim();
    simBrake.spawn({ position: vec3(0, simBrake.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 20) });
    simBrake.setInput({ brake: 0.7 });
    simBrake.runForSeconds(0.5);
    const fBrake = simBrake.captureTelemetry();
    assert.ok(fBrake.speedMs < 18.0, 'brake pedal must slow car');
    assert.ok(fBrake.pitchDeg > 0.3, `braking must pitch nose DOWN (+pitch), got ${fBrake.pitchDeg.toFixed(2)}`);
  });

  it('remains stable under extreme braking at low speed (semi-implicit wheel spin)', async () => {
    const sim = await makeFullSim();
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 2.0) });
    sim.setInput({ brake: 1 });
    sim.runForSeconds(0.5);
    const f = sim.captureTelemetry();
    assert.equal(f.hasNaN, false);
    for (const id of WHEEL_IDS) {
      assert.ok(Number.isFinite(f.wheels[id].omegaRadS));
    }
  });

  it('overturned car produces zero tyre force even with full steer and throttle (Rule 3)', async () => {
    const sim = await makeFullSim();
    sim.spawn({
      position: vec3(0, 0.9, 0),
      orientation: quatFromAxisAngle(vec3(0, 0, 1), Math.PI),
      startDroop: true,
    });
    sim.setInput({ steer: 1, throttle: 1, brake: 0 });
    sim.runForSeconds(2.0);
    const f = sim.captureTelemetry();
    assert.equal(f.hasNaN, false);
    for (const id of WHEEL_IDS) {
      assert.equal(f.wheels[id].grounded, false);
      assert.equal(f.wheels[id].fxN, 0);
      assert.equal(f.wheels[id].fyN, 0);
      assert.equal(f.wheels[id].aligningTorqueNm, 0);
    }
  });

  it('preserves exact left/right symmetry under mirrored step steer', async () => {
    const run = async (steer: number) => {
      const sim = await makeTyreSim();
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 15) });
      sim.setInput({ steer });
      sim.runForSeconds(1.5);
      return sim.captureTelemetry();
    };
    const left = await run(0.2);
    const right = await run(-0.2);
    assert.ok(Math.abs(left.yawDeg + right.yawDeg) < 1e-4);
    assert.ok(Math.abs(left.rollDeg + right.rollDeg) < 1e-4);
    assert.ok(Math.abs(left.position.x + right.position.x) < 1e-4);
    assert.ok(Math.abs(left.wheels.FL.fyN + right.wheels.FR.fyN) < 1e-2);
  });
});
