import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { resolve } from 'node:path';
import {
  airDensityKgM3,
  computeStillAirDrag,
  FlatGround,
  loadStep3Configs,
  PlaneGround,
  quatFromAxisAngle,
  RAD_TO_DEG,
  Step1Simulation,
  vec3,
  WHEEL_IDS,
} from '../src/index.ts';

const CONFIG_DIR = resolve(import.meta.dirname, '..', 'config');

async function makeFullSim(ground: FlatGround | PlaneGround = new FlatGround(0)) {
  const { car, simulation, surfaces, tyre, aero, powertrain, brakes } =
    await loadStep3Configs(CONFIG_DIR);
  return new Step1Simulation(car, simulation, ground, undefined, tyre, surfaces, {
    aero,
    powertrain,
    brakes,
  });
}

describe('Step 3: Aero, Powertrain, Brakes, Aids & Static Hold', () => {
  it('computes sea-level still-air density and drag accurately', async () => {
    const { aero } = await loadStep3Configs(CONFIG_DIR);
    const rho = airDensityKgM3(aero);
    assert.ok(Math.abs(rho - 1.225) < 0.005, `expected rho ~1.225, got ${rho.toFixed(4)}`);
    const fDrag = computeStillAirDrag(vec3(0, 0, 50), aero);
    const expected = -0.5 * rho * 0.32 * 2.2 * 50 * 50;
    assert.ok(Math.abs(fDrag.z - expected) < 0.1);
  });

  it('Hunt-Crossley contact produces zero force at pen = 0 regardless of impact speed', async () => {
    const sim = await makeFullSim();
    // Spawn barely above ground moving fast downward
    sim.spawn({ position: vec3(0, 0.3801, 0), velocity: vec3(0, -8.0, 0) });
    sim.stepFixed(true);
    // Floorpan bottom is at y = 0.3801 - 0.38 = 0.0001 m (strictly above ground)
    const f = sim.captureTelemetry();
    assert.equal(f.chassisContacts.activeContacts, 0);
    assert.equal(f.chassisContacts.totalNormalForceN, 0);
  });

  it('parked on a 10% slope with handbrake has zero creep (Section 14)', async () => {
    const grade = 0.1;
    const slope = PlaneGround.fromGrade(grade);
    const theta = Math.atan(grade);
    const sim = await makeFullSim(slope);
    const restH = sim.eq.restSprungComHeightM;
    sim.spawn({
      position: vec3(0, restH * Math.cos(theta), -restH * Math.sin(theta)),
      orientation: quatFromAxisAngle(vec3(1, 0, 0), -theta),
      initialGear: 0,
    });
    sim.setInput({ handbrake: 1 });
    sim.runForSeconds(5.0);
    const f = sim.captureTelemetry();
    assert.equal(f.hasNaN, false);
    assert.equal(sim.staticHoldActive, true);
    assert.ok(f.speedMs < 0.005, `expected zero creep on 10% slope, got v=${f.speedMs.toFixed(4)} m/s`);
    assert.ok(Math.abs(f.position.z - -restH * Math.sin(theta)) < 0.01, `car crept to z=${f.position.z.toFixed(4)}`);
  });

  it('ABS modulates brake pressure during panic stop and keeps wheels from locking solid', async () => {
    const sim = await makeFullSim();
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 100 / 3.6) });
    sim.setInput({ brake: 1 });
    sim.runForSeconds(2.5);
    const anyAbs = Object.values(sim.brakesState!.absActive).some(Boolean);
    const minAbsP = Math.min(...Object.values(sim.brakesState!.absPressure));
    assert.ok(anyAbs || minAbsP < 0.98, 'ABS must modulate brake pressure during hard 100->0 stop');
    assert.ok(sim.brakesState!.discTempC.FL > 25, 'brake discs must heat up during stopping');
  });

  it('all driver aids (ABS, TC, ESC) can be switched off cleanly', async () => {
    const sim = await makeFullSim();
    sim.setDriverAids({ abs: false, tc: false, esc: false });
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 20) });
    sim.setInput({ brake: 1 });
    sim.runForSeconds(1.0);
    assert.equal(sim.brakesState!.absActive.FL, false);
    assert.equal(sim.brakesState!.absPressure.FL, 1);
    assert.equal(sim.brakesState!.tcActive, false);
    assert.equal(sim.brakesState!.escActive, false);
  });

  it('overturned car has zero driving, steering, or tyre force (Section 14)', async () => {
    const sim = await makeFullSim();
    sim.spawn({
      position: vec3(0, 0.9, 0),
      orientation: quatFromAxisAngle(vec3(0, 0, 1), Math.PI),
      startDroop: true,
    });
    sim.setInput({ throttle: 1, steer: 1, brake: 0 });
    sim.runForSeconds(3.0);
    const f = sim.captureTelemetry();
    assert.equal(f.hasNaN, false);
    for (const id of WHEEL_IDS) {
      assert.equal(f.wheels[id].grounded, false);
      assert.equal(f.wheels[id].normalForceN, 0);
      assert.equal(f.wheels[id].fxN, 0);
      assert.equal(f.wheels[id].fyN, 0);
    }
    assert.ok(Math.abs(f.position.x) < 1e-4 && Math.abs(f.position.z) < 1e-4);
  });

  it('ABS ON vs OFF prevents wheel lockup and shortens 100-0 stopping distance', async () => {
    const { car, simulation, surfaces, tyre, aero, powertrain, brakes } =
      await loadStep3Configs(CONFIG_DIR);
    const run = (abs: boolean) => {
      const sim = new Step1Simulation(car, simulation, new FlatGround(0), undefined, tyre, surfaces, {
        aero, powertrain, brakes,
      });
      sim.setDriverAids({ abs, tc: false, esc: false });
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 100 / 3.6), initialGear: 0 });
      sim.setInput({ brake: 1 });
      let minKappa = 0;
      let lockedTicks = 0;
      let stopDist = 0;
      for (let i = 0; i < 10_000; i++) {
        sim.stepFixed(false);
        for (const id of WHEEL_IDS) {
          if (sim.wheels[id].slipRatio < minKappa) minKappa = sim.wheels[id].slipRatio;
          if (sim.wheels[id].omegaRadS <= 0.5 && sim.body.velocity.z > 3.0) lockedTicks++;
        }
        if (sim.body.velocity.z <= 0.1) { stopDist = sim.body.position.z; break; }
      }
      return { stopDist, minKappa, lockedTicks };
    };
    const on = run(true);
    const off = run(false);
    assert.equal(on.lockedTicks, 0, 'ABS ON should avoid sustained wheel lockup');
    assert.ok(off.lockedTicks > 1000, 'ABS OFF should lock wheels under full braking');
    assert.ok(on.stopDist < off.stopDist - 10, `expected ABS ON (${on.stopDist.toFixed(1)} m) << OFF (${off.stopDist.toFixed(1)} m)`);
  });

  it('TC ON vs OFF cuts engine torque on low grip and prevents runaway wheelspin', async () => {
    const { car, simulation, tyre, aero, powertrain, brakes } =
      await loadStep3Configs(CONFIG_DIR);
    const lowSurf = { defaultSurfaceId: 'wet_test', surfaces: { wet_test: { id: 'wet_test', peakMu: 0.35, rollingResistanceCrr: 0.012 } } };
    const run = (tc: boolean) => {
      const sim = new Step1Simulation(car, simulation, new FlatGround(0, 'wet_test'), undefined, tyre, lowSurf, {
        aero, powertrain, brakes,
      });
      sim.setDriverAids({ abs: false, tc, esc: false });
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 5.0), initialGear: 1 });
      sim.setInput({ throttle: 1 });
      let maxRearKappa = 0;
      let maxCut = 0;
      for (let i = 0; i < 2000; i++) {
        sim.stepFixed(false);
        maxRearKappa = Math.max(maxRearKappa, sim.wheels.RL.slipRatio, sim.wheels.RR.slipRatio);
        maxCut = Math.max(maxCut, sim.powertrainState!.tcCutFraction);
      }
      return { maxRearKappa, maxCut, endKmh: sim.body.velocity.z * 3.6 };
    };
    const on = run(true);
    const off = run(false);
    assert.ok(on.maxCut > 0.2, `TC ON must cut throttle torque, got maxCut=${on.maxCut}`);
    assert.ok(on.maxRearKappa < off.maxRearKappa * 0.2, `TC ON (${on.maxRearKappa.toFixed(2)}) must curb wheelspin vs OFF (${off.maxRearKappa.toFixed(2)})`);
    assert.ok(on.endKmh > off.endKmh, `TC ON (${on.endKmh.toFixed(1)} km/h) should accelerate better on low grip than OFF (${off.endKmh.toFixed(1)} km/h)`);
  });

  it('ESC ON vs OFF prevents spinout in sine-with-dwell on low grip and brakes correcting wheel', async () => {
    const { car, simulation, tyre, aero, powertrain, brakes } =
      await loadStep3Configs(CONFIG_DIR);
    const lowSurf = { defaultSurfaceId: 'esc_low', surfaces: { esc_low: { id: 'esc_low', peakMu: 0.45, rollingResistanceCrr: 0.012 } } };
    const swdSteer = (t: number) => {
      const f = 0.7;
      const T = 1 / f;
      const amp = 0.45;
      if (t < 0.2) return 0;
      const s = t - 0.2;
      if (s < 0.75 * T) return amp * Math.sin(2 * Math.PI * f * s);
      if (s < 0.75 * T + 0.5) return -amp;
      if (s < T + 0.5) return amp * Math.sin(2 * Math.PI * f * (s - 0.5));
      return 0;
    };
    const run = (esc: boolean) => {
      const sim = new Step1Simulation(car, simulation, new FlatGround(0, 'esc_low'), undefined, tyre, lowSurf, {
        aero, powertrain, brakes,
      });
      sim.setDriverAids({ abs: true, tc: false, esc });
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 20), initialGear: 3 });
      let maxYawRate = 0;
      let maxBetaDeg = 0;
      let endBetaDeg = 0;
      const brakedTicks: Record<string, number> = { FL: 0, FR: 0, RL: 0, RR: 0 };
      for (let i = 0; i < 4000; i++) {
        const t = i * sim.dt;
        sim.setInput({ steer: swdSteer(t), throttle: 0.1 });
        sim.stepFixed(false);
        const f = sim.captureTelemetry();
        const r = Math.abs(f.angularVelocityBody.y);
        const vHead = Math.atan2(f.velocity.x, f.velocity.z);
        let beta = (vHead - f.yawRad) * RAD_TO_DEG;
        while (beta > 180) beta -= 360;
        while (beta < -180) beta += 360;
        if (r > maxYawRate) maxYawRate = r;
        if (Math.abs(beta) > maxBetaDeg) maxBetaDeg = Math.abs(beta);
        endBetaDeg = beta;
        for (const id of WHEEL_IDS) {
          if (sim.brakesState!.escBrakeTorqueNm[id] > 1) brakedTicks[id]!++;
        }
      }
      return { maxYawRate, maxBetaDeg, endBetaDeg, brakedTicks };
    };
    const on = run(true);
    const off = run(false);
    assert.ok(on.brakedTicks.FL! > 0 && on.brakedTicks.FR! > 0, 'ESC ON must brake both FL and FR to counter opposite yaw errors');
    assert.equal(off.brakedTicks.FL! + off.brakedTicks.FR! + off.brakedTicks.RL! + off.brakedTicks.RR!, 0);
    assert.ok(on.maxBetaDeg < 15, `ESC ON should keep sideslip contained (<15°), got ${on.maxBetaDeg.toFixed(1)}°`);
    assert.ok(off.maxBetaDeg > 60, `ESC OFF should spin out (>60°), got ${off.maxBetaDeg.toFixed(1)}°`);
    assert.ok(Math.abs(on.endBetaDeg) < 1.0, `ESC ON should recover to straight line, got ${on.endBetaDeg.toFixed(2)}°`);
  });
});
