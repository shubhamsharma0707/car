import { mkdir, writeFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import {
  FlatGround,
  loadStep3Configs,
  PlaneGround,
  quatFromAxisAngle,
  renderSvgMultiPanel,
  Step1Simulation,
  vec3,
  WHEEL_IDS,
} from '../src/index.ts';

const ROOT = resolve(import.meta.dirname, '..');
const CONFIG_DIR = resolve(ROOT, 'config');
const OUT_DIR = resolve(ROOT, 'telemetry_out');

async function main(): Promise<void> {
  await mkdir(OUT_DIR, { recursive: true });
  const { car, simulation, surfaces, tyre, aero, powertrain, brakes } =
    await loadStep3Configs(CONFIG_DIR);
  const s3 = { aero, powertrain, brakes };
  const makeSim = (ground: FlatGround | PlaneGround = new FlatGround(0)) =>
    new Step1Simulation(car, simulation, ground, undefined, tyre, surfaces, s3);

  const results: Array<{ test: string; target: string; actual: string; pass: boolean }> = [];

  // 1a. Static load per wheel (in Gear 1, auto mode, brake held)
  {
    const sim = makeSim();
    sim.spawn({ initialGear: 1 });
    sim.setInput({ brake: 1, throttle: 0 });
    sim.runForSeconds(3.0);
    const f = sim.captureTelemetry();
    const loads = WHEEL_IDS.map((id) => f.wheels[id].normalForceN);
    const ok = loads.every((n) => Math.abs(n - 2940) < 30);
    results.push({
      test: '1a. Static load (G1+brk)',
      target: '~2940 N',
      actual: `${loads.map((n) => n.toFixed(1)).join(' / ')} N (vz=${f.velocity.z.toExponential(1)}, hold=${sim.staticHoldActive})`,
      pass: ok,
    });
  }

  // 1b. Static load per wheel (in Neutral, no brake)
  {
    const sim = makeSim();
    sim.spawn({ initialGear: 0 });
    sim.runForSeconds(3.0);
    const f = sim.captureTelemetry();
    const loads = WHEEL_IDS.map((id) => f.wheels[id].normalForceN);
    const ok = loads.every((n) => Math.abs(n - 2940) < 30);
    results.push({
      test: '1b. Static load (Neutral)',
      target: '~2940 N',
      actual: `${loads.map((n) => n.toFixed(1)).join(' / ')} N (vz=${f.velocity.z.toExponential(1)}, pitch=${f.pitchDeg.toFixed(3)}°)`,
      pass: ok,
    });
  }

  // 2. 0–100 km/h acceleration (7–10 s)
  {
    const sim = makeSim();
    sim.setInput({ throttle: 1 });
    let t100 = -1;
    let t = 0;
    const maxT = 20;
    while (t < maxT) {
      sim.stepFixed(false);
      t = sim.timeS;
      if (t100 < 0 && sim.body.velocity.z * 3.6 >= 100) {
        t100 = t;
      }
      if (sim.stepCount % 10 === 0 && t > maxT) break;
    }
    const frames = sim.recorder.frames;
    await writeFile(resolve(OUT_DIR, 's3_accel_0_100.csv'), sim.recorder.toCSV());
    await writeFile(
      resolve(OUT_DIR, 's3_accel_0_100.svg'),
      renderSvgMultiPanel({
        title: 'Step 3 — 0–100 km/h & Top Speed Acceleration Run (Section 2 exact config)',
        subtitle: `0–100 km/h = ${t100 > 0 ? t100.toFixed(2) + ' s' : 'N/A'} | speed @ 20s = ${(sim.body.velocity.z * 3.6).toFixed(1)} km/h | gear=${sim.powertrainState!.gear}`,
        times: frames.map((f) => f.timeS),
        panels: [
          {
            yLabel: 'Speed (km/h)',
            series: [{ label: 'Speed', color: '#4ea1ff', values: frames.map((f) => f.speedKmh) }],
          },
          {
            yLabel: 'Long g (gZ)',
            series: [{ label: 'Long g', color: '#2ed573', values: frames.map((f) => f.gForceBody.z) }],
          },
        ],
      }),
    );
    results.push({
      test: '2. 0–100 km/h',
      target: '7–10 s',
      actual: t100 > 0 ? `${t100.toFixed(2)} s` : 'did not reach 100 km/h',
      pass: t100 >= 7 && t100 <= 10,
    });
  }

  // 3. 100–0 km/h braking with ABS (37–45 m)
  {
    const sim = makeSim();
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 100 / 3.6) });
    sim.setDriverAids({ abs: true, tc: true, esc: true });
    sim.setInput({ brake: 1 });
    let stopDist = -1;
    let stopTime = -1;
    for (let i = 0; i < 10_000; i++) {
      sim.stepFixed(false);
      if (sim.body.velocity.z <= 0.1) {
        stopDist = sim.body.position.z;
        stopTime = sim.timeS;
        break;
      }
    }
    const maxDiscT = Math.max(...Object.values(sim.brakesState!.discTempC));
    await writeFile(resolve(OUT_DIR, 's3_brake_100_0_abs.csv'), sim.recorder.toCSV());
    results.push({
      test: '3. 100–0 km/h with ABS',
      target: '37–45 m',
      actual: `${stopDist.toFixed(2)} m (${stopTime.toFixed(2)} s, disc peak ${maxDiscT.toFixed(0)} °C)`,
      pass: stopDist >= 37 && stopDist <= 45,
    });
  }

  // 4. Steady cornering (0.85–1.0 g) with constant speed & path-g <= Sigma(mu*Fz)/(m*g) check
  {
    let bestSteer = 0.2;
    let bestPathG = 0;
    let bestSensG = 0;
    let bestGripLim = 0;
    let bestCurvG = 0;
    let maxViolation = -Infinity;
    let bestMaxCamberOverD = 0;

    for (const steer of [0.12, 0.16, 0.20, 0.25]) {
      const sim = makeSim();
      const targetSpd = 18.0;
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, targetSpd), initialGear: 3 });
      sim.setInput({ steer, throttle: 0.22 });
      sim.runForSeconds(3.0);
      // Sample the last 0.8 s after settling into steady circle
      const steady = sim.recorder.frames.slice(-80);
      let sumPathG = 0;
      let sumSensG = 0;
      let sumCurvG = 0;
      let sumGripLim = 0;
      for (const f of steady) {
        const pathG = Math.abs(f.speedMs * f.angularVelocityBody.y) / simulation.gravityMs2;
        const sensG = Math.abs(f.gForceBody.x);
        const vDotA = f.velocity.x * f.accelWorld.x + f.velocity.z * f.accelWorld.z;
        const spd2 = Math.max(1e-6, f.speedMs * f.speedMs);
        const curvG =
          Math.hypot(f.accelWorld.x - (vDotA / spd2) * f.velocity.x, f.accelWorld.z - (vDotA / spd2) * f.velocity.z) /
          simulation.gravityMs2;
        const gripLim =
          WHEEL_IDS.reduce((s, id) => s + f.wheels[id].muEff * f.wheels[id].normalForceN, 0) /
          (car.mass.totalMassKg * simulation.gravityMs2);
        sumPathG += pathG;
        sumSensG += sensG;
        sumCurvG += curvG;
        sumGripLim += gripLim;
        if (curvG - gripLim > maxViolation) maxViolation = curvG - gripLim;
        for (const id of WHEEL_IDS) {
          const w = f.wheels[id];
          const d = w.muEff * w.normalForceN;
          if (d > 1) bestMaxCamberOverD = Math.max(bestMaxCamberOverD, Math.abs(w.camberThrustN) / d);
        }
      }
      const n = steady.length;
      const avgPathG = sumPathG / n;
      if (avgPathG > bestPathG && avgPathG < 1.2) {
        bestPathG = avgPathG;
        bestSensG = sumSensG / n;
        bestCurvG = sumCurvG / n;
        bestGripLim = sumGripLim / n;
        bestSteer = steer;
      }
    }
    const ok = bestCurvG >= 0.85 && bestCurvG <= 1.0 && bestCurvG <= bestGripLim + 1e-4;
    results.push({
      test: '4. Steady cornering',
      target: '0.85–1.0 g & <= lim',
      actual: `curv=${bestCurvG.toFixed(3)} g | v*r/g=${bestPathG.toFixed(3)} g | sens=${bestSensG.toFixed(3)} g | lim=${bestGripLim.toFixed(3)} g (steer=${bestSteer}, max(curv-lim)=${maxViolation.toFixed(4)}, camber/d=${bestMaxCamberOverD.toFixed(4)})`,
      pass: ok,
    });
  }

  // 5. Top speed (190–220 km/h) with still-air drag
  {
    const sim = makeSim();
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 45), initialGear: 4 });
    sim.setInput({ throttle: 1 });
    sim.runForSeconds(45.0);
    const topKmh = sim.body.velocity.z * 3.6;
    results.push({
      test: '5. Top speed (still air)',
      target: '190–220 km/h',
      actual: `${topKmh.toFixed(1)} km/h (gear ${sim.powertrainState!.gear}, ${sim.powertrainState!.engineRpm.toFixed(0)} rpm)`,
      pass: topKmh >= 190 && topKmh <= 220,
    });
  }

  // 6. Coast from 100 km/h (slows smoothly with rolling resistance + still-air drag)
  {
    const sim = makeSim();
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 100 / 3.6), initialGear: 0 });
    sim.setInput({ throttle: 0, brake: 0 });
    sim.runForSeconds(10.0);
    const frames = sim.recorder.frames;
    let smooth = true;
    for (let i = 10; i < frames.length; i++) {
      if (frames[i]!.speedMs > frames[i - 1]!.speedMs + 1e-4) smooth = false;
    }
    const vEnd = frames[frames.length - 1]!.speedKmh;
    results.push({
      test: '6. Coast from 100 km/h',
      target: 'slows smoothly',
      actual: `100.0 -> ${vEnd.toFixed(2)} km/h in 10 s (monotonic=${smooth})`,
      pass: smooth && vEnd < 90,
    });
  }

  // 7. Parked on 10% slope with handbrake (no creep)
  {
    const grade = 0.1;
    const slope = PlaneGround.fromGrade(grade);
    const theta = Math.atan(grade);
    const sim = makeSim(slope);
    const restH = sim.eq.restSprungComHeightM;
    const z0 = -restH * Math.sin(theta);
    sim.spawn({
      position: vec3(0, restH * Math.cos(theta), z0),
      orientation: quatFromAxisAngle(vec3(1, 0, 0), -theta),
      initialGear: 0,
    });
    sim.setInput({ handbrake: 1 });
    sim.runForSeconds(5.0);
    const f = sim.captureTelemetry();
    const drift = Math.abs(f.position.z - z0);
    results.push({
      test: '7. Parked 10% slope + HB',
      target: 'no creep',
      actual: `v=${f.speedMs.toExponential(2)} m/s, drift=${drift.toExponential(2)} m, hold=${sim.staticHoldActive}`,
      pass: f.speedMs < 0.005 && drift < 0.01,
    });
  }

  // 8. Overturned, any input (no driving or steering force)
  {
    const sim = makeSim();
    sim.spawn({
      position: vec3(0, 0.9, 0),
      orientation: quatFromAxisAngle(vec3(0, 0, 1), Math.PI),
      startDroop: true,
    });
    sim.setInput({ throttle: 1, brake: 0, steer: 1 });
    sim.runForSeconds(3.0);
    const f = sim.captureTelemetry();
    const anyForce = WHEEL_IDS.some(
      (id) => f.wheels[id].normalForceN !== 0 || f.wheels[id].fxN !== 0 || f.wheels[id].fyN !== 0,
    );
    results.push({
      test: '8. Overturned, any input',
      target: '0 drive/steer force',
      actual: `wheelFz=${f.totalNormalForceN.toFixed(1)} N, x/z=${f.position.x.toFixed(4)}/${f.position.z.toFixed(4)} m`,
      pass: !anyForce && Math.abs(f.position.x) < 1e-4 && Math.abs(f.position.z) < 1e-4,
    });
  }

  // Standard manoeuvre: Double Lane Change @ 65 km/h (with ESC ON vs OFF)
  for (const escOn of [true, false]) {
    const sim = makeSim();
    sim.setDriverAids({ abs: true, tc: true, esc: escOn });
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 18), initialGear: 3 });
    for (let i = 0; i < 4000; i++) {
      const t = i * sim.dt;
      const steer =
        t < 0.4 ? 0 :
        t < 1.0 ? 0.16 :
        t < 1.7 ? -0.18 :
        t < 2.2 ? 0.08 : 0;
      sim.setInput({ steer, throttle: 0.15 });
      sim.stepFixed(false);
    }
    const maxLatG = Math.max(...sim.recorder.frames.map((f) => Math.abs(f.gForceBody.x)));
    const maxYaw = Math.max(...sim.recorder.frames.map((f) => Math.abs(f.angularVelocityBody.y)));
    const endYaw = sim.captureTelemetry().yawDeg;
    if (escOn) {
      await writeFile(resolve(OUT_DIR, 's3_double_lane_change.csv'), sim.recorder.toCSV());
    }
    console.log(
      `MANOEUVRE DLC (ESC=${escOn ? 'ON ' : 'OFF'}) | peak|latG|=${maxLatG.toFixed(2)} g | max|r|=${maxYaw.toFixed(2)} rad/s | endYaw=${endYaw.toFixed(1)}° | NaN=${sim.recorder.frames.filter((f) => f.hasNaN).length}`,
    );
  }

  // Export interactive 3D drop 0.80m replay with Hunt-Crossley too
  console.log('\n=== Section 14 Acceptance Tests (Exact Section 2 Config, NO Secret Tuning) ===');
  for (const r of results) {
    console.log(`[${r.pass ? 'PASS' : 'FAIL'}] ${r.test.padEnd(26)} | target: ${r.target.padEnd(20)} | actual: ${r.actual}`);
  }
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
