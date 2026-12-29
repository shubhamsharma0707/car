import assert from 'node:assert/strict';
import { describe, it } from 'node:test';
import { resolve } from 'node:path';
import {
  Iso8608RoadGround,
  loadStep3Configs,
  Step1Simulation,
  vec3,
} from '../src/index.ts';

const CONFIG_DIR = resolve(import.meta.dirname, '..', 'config');

function rms(vals: readonly number[]): number {
  const mean = vals.reduce((s, v) => s + v, 0) / vals.length;
  return Math.sqrt(vals.reduce((s, v) => s + (v - mean) * (v - mean), 0) / vals.length);
}

function pearson(a: readonly number[], b: readonly number[]): number {
  const ma = a.reduce((s, v) => s + v, 0) / a.length;
  const mb = b.reduce((s, v) => s + v, 0) / b.length;
  let num = 0;
  let da = 0;
  let db = 0;
  for (let i = 0; i < a.length; i++) {
    const xa = a[i]! - ma;
    const xb = b[i]! - mb;
    num += xa * xb;
    da += xa * xa;
    db += xb * xb;
  }
  return num / Math.sqrt(da * db);
}

describe('Step 4b: ISO 8608 road roughness', () => {
  it('is strictly repeatable with the same fixed seed', () => {
    const a = new Iso8608RoadGround({ roadClass: 'C', seed: 12345 });
    const b = new Iso8608RoadGround({ roadClass: 'C', seed: 12345 });
    const c = new Iso8608RoadGround({ roadClass: 'C', seed: 99999 });
    for (let z = 0; z < 100; z += 0.5) {
      assert.equal(a.heightAt(0.8, z), b.heightAt(0.8, z));
      assert.equal(a.heightAt(-0.8, z), b.heightAt(-0.8, z));
    }
    assert.notEqual(a.heightAt(0.8, 12.5), c.heightAt(0.8, 12.5));
  });

  it('scales RMS amplitude strictly across ISO classes A < B < C < D', () => {
    const measure = (roadClass: 'A' | 'B' | 'C' | 'D') => {
      const road = new Iso8608RoadGround({ roadClass, seed: 42 });
      const hs: number[] = [];
      for (let i = 0; i < 400; i++) hs.push(road.heightAt(0.8, i * 0.25));
      return rms(hs);
    };
    const rA = measure('A');
    const rB = measure('B');
    const rC = measure('C');
    const rD = measure('D');
    assert.ok(rA < rB && rB < rC && rC < rD, `expected A<B<C<D, got ${rA}/${rB}/${rC}/${rD}`);
    // Class B has 4x PSD of class A => ~2x RMS!
    assert.ok(Math.abs(rB / rA - 2.0) < 0.01);
    assert.ok(Math.abs(rC / rB - 2.0) < 0.01);
  });

  it('correlates left and right tracks at long wavelengths but decorrelates at short wavelengths', () => {
    const longOnly = new Iso8608RoadGround({ roadClass: 'C', seed: 77, nMin: 0.02, nMax: 0.08 });
    const shortOnly = new Iso8608RoadGround({ roadClass: 'C', seed: 77, nMin: 0.5, nMax: 1.5 });
    const sampleCorr = (road: Iso8608RoadGround) => {
      const l: number[] = [];
      const r: number[] = [];
      for (let i = 0; i < 500; i++) {
        const z = i * 0.2;
        l.push(road.heightAt(0.8, z));
        r.push(road.heightAt(-0.8, z));
      }
      return pearson(l, r);
    };
    const cLong = sampleCorr(longOnly);
    const cShort = sampleCorr(shortOnly);
    assert.ok(cLong > 0.7, `expected high long-wavelength coherence, got ${cLong.toFixed(3)}`);
    assert.ok(cShort < 0.4, `expected low short-wavelength coherence, got ${cShort.toFixed(3)}`);
  });

  it('excites stronger vertical g and suspension activity at higher speed on ISO class C road', async () => {
    const { car, simulation, surfaces, tyre, aero, powertrain, brakes } =
      await loadStep3Configs(CONFIG_DIR);
    const road = new Iso8608RoadGround({ roadClass: 'C', seed: 2026, zStart: 4, zEnd: 90, blendLengthM: 2 });

    const run = (kmh: number) => {
      const sim = new Step1Simulation(car, simulation, road, undefined, tyre, surfaces, {
        aero, powertrain, brakes,
      });
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, kmh / 3.6), initialGear: 3 });
      // Traverse 40 m of rough road
      sim.runForSeconds(40 / (kmh / 3.6));
      const frames = sim.recorder.frames;
      assert.equal(frames.filter((f) => f.hasNaN).length, 0);
      const gyDev = frames.map((f) => Math.abs(f.gForceBody.y - 1.0));
      const maxRoll = Math.max(...frames.map((f) => Math.abs(f.rollDeg)));
      return { rmsG: rms(gyDev), peakGDev: Math.max(...gyDev), maxRoll };
    };

    const slow = run(30);
    const fast = run(90);
    assert.ok(fast.rmsG > slow.rmsG, `90 km/h rms g (${fast.rmsG.toFixed(3)}) should exceed 30 km/h (${slow.rmsG.toFixed(3)})`);
    assert.ok(fast.maxRoll > 0.05 && slow.maxRoll > 0.05, 'decorrelated tracks should excite chassis roll');
  });
});
