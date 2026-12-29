import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { resolve } from 'node:path';
import {
  evaluateAquaplaning,
  FlatGround,
  horneAquaplaningSpeedKmh,
  loadStep4Configs,
  Step1Simulation,
  SurfaceZoneGround,
  vec3,
} from '../src/index.ts';

const CONFIG_DIR = resolve(import.meta.dirname, '..', 'config');

describe('Step 4d: Water depth & progressive aquaplaning', () => {
  it('matches Horne equation (~94.2 km/h at 220 kPa for smooth/worn tyre)', () => {
    const v = horneAquaplaningSpeedKmh(220);
    assert.ok(Math.abs(v - 6.35 * Math.sqrt(220)) < 1e-9);
    assert.ok(v > 94.0 && v < 94.5, `expected ~94.2 km/h, got ${v.toFixed(2)}`);
  });

  it('produces zero aquaplaning and zero drag on dry road (waterDepthM = 0)', async () => {
    const { weather } = await loadStep4Configs(CONFIG_DIR);
    const aq = evaluateAquaplaning(
      {
        speedMs: 40,
        waterDepthM: 0,
        pressureKPa: 220,
        treadDepthMm: 1.6,
        newTreadDepthMm: 8.0,
        tyreWidthM: 0.215,
        normalForceN: 2943,
        nominalLoadFz0N: 2943,
        macrotextureDrainage: 0.8,
      },
      weather,
    );
    assert.equal(aq.aquaplaningFactor, 0);
    assert.equal(aq.muMultiplier, 1);
    assert.equal(aq.waterDragN, 0);
  });

  it('worn tyres aquaplane earlier and lose more grip than new tyres at the same speed & depth', async () => {
    const { weather } = await loadStep4Configs(CONFIG_DIR);
    const base = {
      speedMs: 110 / 3.6, // 110 km/h
      waterDepthM: 0.008, // 8 mm standing water
      pressureKPa: 220,
      newTreadDepthMm: 8.0,
      tyreWidthM: 0.215,
      normalForceN: 2943,
      nominalLoadFz0N: 2943,
      macrotextureDrainage: 0.5,
    };
    const fresh = evaluateAquaplaning({ ...base, treadDepthMm: 8.0 }, weather);
    const worn = evaluateAquaplaning({ ...base, treadDepthMm: 1.6 }, weather);
    assert.ok(worn.hydroSpeedKmh < fresh.hydroSpeedKmh, 'worn tyre must hydroplane at lower speed');
    assert.ok(worn.aquaplaningFactor > fresh.aquaplaningFactor, 'worn tyre must aquaplane harder');
    assert.ok(worn.muMultiplier < fresh.muMultiplier, 'worn tyre must lose more wet grip');
    assert.ok(worn.waterDragN > 0, 'standing water must produce hydrodynamic drag');
  });

  it('fades grip progressively with speed through standing water (vehicle test: new vs worn)', async () => {
    const { car, simulation, surfaces, tyre, aero, powertrain, brakes, weather } =
      await loadStep4Configs(CONFIG_DIR);
    const puddle = new SurfaceZoneGround(new FlatGround(0, 'dry_asphalt'), [
      { xMin: -20, xMax: 20, zMin: 2, zMax: 150, surfaceId: 'wet_asphalt', waterDepthM: 0.006 },
    ]);

    const brakeThroughPuddle = (treadDepthMm: number) => {
      const sim = new Step1Simulation(
        car,
        simulation,
        puddle,
        undefined,
        tyre,
        surfaces,
        { aero, powertrain, brakes, weather: { ...weather, treadDepthMm } },
      );
      sim.setDriverAids({ abs: true, tc: false, esc: false });
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 105 / 3.6), initialGear: 0 });
      sim.setInput({ brake: 1 });
      sim.runForSeconds(1.5);
      const frames = sim.recorder.frames;
      const peakAqua = Math.max(...frames.map((f) => f.wheels.FL.aquaplaningFactor));
      const minMu = Math.min(...frames.filter((f) => f.timeS > 0.2).map((f) => f.wheels.FL.muEff));
      return { peakAqua, minMu, endKmh: sim.body.velocity.z * 3.6 };
    };

    const fresh = brakeThroughPuddle(8.0);
    const worn = brakeThroughPuddle(1.2);
    assert.ok(worn.peakAqua > fresh.peakAqua, `worn (${worn.peakAqua.toFixed(2)}) must aquaplane more than new (${fresh.peakAqua.toFixed(2)})`);
    assert.ok(worn.minMu < fresh.minMu, `worn min mu (${worn.minMu.toFixed(3)}) must be below new (${fresh.minMu.toFixed(3)})`);
    assert.ok(worn.endKmh > fresh.endKmh, `worn tyre (${worn.endKmh.toFixed(1)} km/h) should take longer to slow than new (${fresh.endKmh.toFixed(1)} km/h)`);
  });
});
