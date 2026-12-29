import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { resolve } from 'node:path';
import {
  evaluateTyreForces,
  FlatGround,
  loadStep3Configs,
  Step1Simulation,
  SurfaceZoneGround,
  vec3,
} from '../src/index.ts';

const CONFIG_DIR = resolve(import.meta.dirname, '..', 'config');

describe('Step 4a: Multi-surface sampling & split-grip', () => {
  it('loads all Section 10 surfaces from surfaces.json and preserves dry_asphalt baseline', async () => {
    const { surfaces } = await loadStep3Configs(CONFIG_DIR);
    for (const id of ['dry_asphalt', 'wet_asphalt', 'gravel', 'mud', 'loose_snow', 'ice']) {
      assert.ok(surfaces.surfaces[id], `missing surface ${id}`);
    }
    assert.equal(surfaces.surfaces.dry_asphalt!.peakMu, 0.95);
    assert.equal(surfaces.surfaces.dry_asphalt!.rollingResistanceCrr, 0.012);
    assert.ok(surfaces.surfaces.wet_asphalt!.peakMu < surfaces.surfaces.dry_asphalt!.peakMu);
    assert.ok(surfaces.surfaces.ice!.peakMu < surfaces.surfaces.loose_snow!.peakMu);
    assert.ok(surfaces.surfaces.mud!.rollingResistanceCrr > surfaces.surfaces.gravel!.rollingResistanceCrr);
  });

  it('each wheel samples its own surface: braking with left side on ice pulls right (no scripting)', async () => {
    const { car, simulation, surfaces, tyre, aero, powertrain, brakes } =
      await loadStep3Configs(CONFIG_DIR);

    // Split road: left side (x > 0) is ice, right side (x <= 0) is dry asphalt
    const splitRoad = new SurfaceZoneGround(new FlatGround(0, 'dry_asphalt'), [
      { xMin: 0.0, xMax: 10.0, zMin: -50, zMax: 500, surfaceId: 'ice' },
    ]);

    const sim = new Step1Simulation(car, simulation, splitRoad, undefined, tyre, surfaces, {
      aero, powertrain, brakes,
    });
    // Disable ESC so we observe the pure emergent split-mu pull
    sim.setDriverAids({ abs: true, tc: false, esc: false });
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 80 / 3.6), initialGear: 0 });
    sim.setInput({ brake: 0.85, steer: 0 });
    sim.runForSeconds(0.1);
    const fEarly = sim.captureTelemetry();
    assert.equal(fEarly.wheels.FL.surfaceId, 'ice');
    assert.equal(fEarly.wheels.RL.surfaceId, 'ice');
    assert.equal(fEarly.wheels.FR.surfaceId, 'dry_asphalt');
    assert.equal(fEarly.wheels.RR.surfaceId, 'dry_asphalt');
    assert.ok(fEarly.wheels.FL.muEff < 0.2, `FL should be on ice, mu=${fEarly.wheels.FL.muEff}`);
    assert.ok(fEarly.wheels.FR.muEff > 0.8, `FR should be on dry asphalt, mu=${fEarly.wheels.FR.muEff}`);

    sim.runForSeconds(1.1);
    const f = sim.captureTelemetry();
    assert.equal(f.hasNaN, false);
    // Higher braking on right (-x) wheels creates right yaw (-y) and pulls right (-x)
    assert.ok(f.yawDeg < -5.0, `split-mu braking (left on ice) must yaw right (< -5°), got ${f.yawDeg.toFixed(2)}°`);
    assert.ok(f.position.x < -0.1, `car must pull toward dry right side (-x), got x=${f.position.x.toFixed(3)} m`);
  });

  it('keeps gravel and ice distinct where their z ranges overlap', () => {
    const provingGround = new SurfaceZoneGround(new FlatGround(0, 'dry_asphalt'), [
      { xMin: -10, xMax: -2, zMin: 30, zMax: 60, surfaceId: 'gravel' },
      { xMin: 0, xMax: 10, zMin: 45, zMax: 78, surfaceId: 'ice' },
    ]);
    assert.equal(provingGround.surfaceIdAt(-3, 50, 'dry_asphalt'), 'gravel');
    assert.equal(provingGround.surfaceIdAt(3, 50, 'dry_asphalt'), 'ice');
    assert.equal(provingGround.surfaceIdAt(-1, 50, 'dry_asphalt'), 'dry_asphalt');
  });

  it('mud slows coasting much faster than dry asphalt via rolling resistance', async () => {
    const { car, simulation, surfaces, tyre, aero, powertrain, brakes } =
      await loadStep3Configs(CONFIG_DIR);
    const coast = (surfaceId: string) => {
      const sim = new Step1Simulation(car, simulation, new FlatGround(0, surfaceId), undefined, tyre, surfaces, {
        aero, powertrain, brakes,
      });
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 15), initialGear: 0 });
      sim.runForSeconds(3.0);
      return sim.body.velocity.z;
    };
    const vDry = coast('dry_asphalt');
    const vMud = coast('mud');
    assert.ok(vMud < vDry - 1.5, `mud (${vMud.toFixed(2)} m/s) should slow much more than dry (${vDry.toFixed(2)} m/s)`);
  });

  it('gravel grip builds with larger slip and wet asphalt grip falls with speed', async () => {
    const { surfaces, tyre } = await loadStep3Configs(CONFIG_DIR);
    const gravel = surfaces.surfaces.gravel!;
    const wet = surfaces.surfaces.wet_asphalt!;
    const base = {
      grounded: true,
      normalForceN: 2943,
      vyMs: 0,
      wheelRadiusM: 0.33,
      camberRad: 0,
      side: 'left' as const,
      prevSlipAngleLag: 0,
      dt: 0.001,
    };

    const gLow = evaluateTyreForces({
      ...base, vxMs: 15, wheelOmegaRadS: (15 * 1.08) / 0.33, prevSlipRatioLag: 0.08,
      surfaceMu: gravel.peakMu, surfaceLargeSlipGripBonus: gravel.largeSlipGripBonus ?? 0,
    }, tyre);
    const gHigh = evaluateTyreForces({
      ...base, vxMs: 15, wheelOmegaRadS: (15 * 1.35) / 0.33, prevSlipRatioLag: 0.35,
      surfaceMu: gravel.peakMu, surfaceLargeSlipGripBonus: gravel.largeSlipGripBonus ?? 0,
    }, tyre);
    assert.ok(gHigh.muEff > gLow.muEff, 'gravel eff mu should build at large slip');

    const wSlow = evaluateTyreForces({
      ...base, vxMs: 10, wheelOmegaRadS: (10 * 1.1) / 0.33, prevSlipRatioLag: 0.1,
      surfaceMu: wet.peakMu, surfaceSpeedGripDecayPerMs: wet.speedGripDecayPerMs ?? 0,
    }, tyre);
    const wFast = evaluateTyreForces({
      ...base, vxMs: 35, wheelOmegaRadS: (35 * 1.1) / 0.33, prevSlipRatioLag: 0.1,
      surfaceMu: wet.peakMu, surfaceSpeedGripDecayPerMs: wet.speedGripDecayPerMs ?? 0,
    }, tyre);
    assert.ok(wFast.muEff < wSlow.muEff, 'wet asphalt grip must fall with speed');
  });
});
