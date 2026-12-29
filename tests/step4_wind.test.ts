import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { resolve } from 'node:path';
import {
  computeAeroForces,
  computeStillAirDrag,
  FlatGround,
  loadStep3Configs,
  quatIdentity,
  Step1Simulation,
  vec3,
} from '../src/index.ts';

const CONFIG_DIR = resolve(import.meta.dirname, '..', 'config');

describe('Step 4c: Wind, gusts, side force and yaw moment', () => {
  it('reduces identically to Step 3 still-air drag when wind and lift are zero', async () => {
    const { aero } = await loadStep3Configs(CONFIG_DIR);
    const v = vec3(0, 0, 35);
    const still = computeStillAirDrag(v, aero);
    const full = computeAeroForces(v, quatIdentity(), aero, 1.0, 2.6);
    assert.deepEqual(full.forceWorld, still);
    assert.deepEqual(full.torqueWorld, vec3(0, 0, 0));
    assert.equal(full.sideForceBodyN, 0);
    assert.equal(full.yawMomentBodyNm, 0);
  });

  it('headwind increases drag and tailwind decreases drag via relative air velocity', async () => {
    const { aero } = await loadStep3Configs(CONFIG_DIR);
    const vCar = vec3(0, 0, 28);
    const still = computeAeroForces(vCar, quatIdentity(), aero, 0, 2.6);
    const head = computeAeroForces(vCar, quatIdentity(), aero, 0, 2.6, 1.0, vec3(0, 0, -10));
    const tail = computeAeroForces(vCar, quatIdentity(), aero, 0, 2.6, 1.0, vec3(0, 0, 10));
    // More negative z = more drag opposing +z travel
    assert.ok(head.forceWorld.z < still.forceWorld.z);
    assert.ok(tail.forceWorld.z > still.forceWorld.z);
  });

  it('side gust at 100 km/h pushes car laterally and creates yaw moment at centre of pressure', async () => {
    const { car, simulation, surfaces, tyre, aero, powertrain, brakes } =
      await loadStep3Configs(CONFIG_DIR);
    const gustAero = {
      ...aero,
      gust: {
        enabled: true,
        // Crosswind blowing from left (+x) toward right (-x) at 20 m/s (72 km/h gust!)
        peakVectorWorldMs: vec3(-20, 0, 0),
        startTimeS: 0.3,
        durationS: 1.4,
      },
    };
    const sim = new Step1Simulation(car, simulation, new FlatGround(0), undefined, tyre, surfaces, {
      aero: gustAero, powertrain, brakes,
    });
    sim.setDriverAids({ abs: true, tc: false, esc: false });
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 100 / 3.6), initialGear: 4 });
    sim.setInput({ throttle: 0.25, steer: 0 });
    sim.runForSeconds(2.0);

    const f = sim.captureTelemetry();
    assert.equal(f.hasNaN, false);
    // Wind pushing from +x toward -x must displace the car right (-x)
    assert.ok(f.position.x < -0.15, `side gust must push car right (-x), got x=${f.position.x.toFixed(3)} m`);
    // With CoP ahead of CoM (z=+0.35), rightward force (-x) yields negative yaw torque (nose pushed right!)
    assert.ok(Math.abs(f.yawDeg) > 0.2, `crosswind at CoP must induce yaw, got ${f.yawDeg.toFixed(2)}°`);
  });

  it('shelter/bridge exposure scales wind vector cleanly', async () => {
    const { aero } = await loadStep3Configs(CONFIG_DIR);
    const sheltered = computeAeroForces(vec3(0, 0, 28), quatIdentity(), aero, 0, 2.6, 0.2, vec3(-15, 0, 0));
    const bridge = computeAeroForces(vec3(0, 0, 28), quatIdentity(), aero, 0, 2.6, 1.5, vec3(-15, 0, 0));
    assert.ok(Math.abs(bridge.sideForceBodyN) > Math.abs(sheltered.sideForceBodyN) * 10);
  });
});
