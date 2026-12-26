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
});
