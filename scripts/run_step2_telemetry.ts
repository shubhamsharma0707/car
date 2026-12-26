import { mkdir, writeFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import {
  effectiveMu,
  evaluateTyreForces,
  FlatGround,
  loadStep2Configs,
  loadStep3Configs,
  renderSvgMultiPanel,
  renderSvgTimeSeries,
  Step1Simulation,
  vec3,
} from '../src/index.ts';

const ROOT = resolve(import.meta.dirname, '..');
const CONFIG_DIR = resolve(ROOT, 'config');
const OUT_DIR = resolve(ROOT, 'telemetry_out');

async function main(): Promise<void> {
  await mkdir(OUT_DIR, { recursive: true });
  const { car, simulation, surfaces, tyre } = await loadStep2Configs(CONFIG_DIR);
  const summary: string[] = [];

  // 1. Static Pacejka Magic Formula sweeps (longitudinal & lateral + load sensitivity)
  {
    const slips: number[] = [];
    const fx2943: number[] = [];
    const fy2943: number[] = [];
    const fy1500: number[] = [];
    const fy5500: number[] = [];
    const mz2943: number[] = [];

    for (let i = 0; i <= 100; i++) {
      const s = i * 0.004; // 0..0.40
      slips.push(s);
      const rLong = evaluateTyreForces(
        {
          grounded: true,
          normalForceN: 2943,
          vxMs: 20,
          vyMs: 0,
          wheelOmegaRadS: (20 * (1 + s)) / 0.33,
          wheelRadiusM: 0.33,
          camberRad: 0,
          side: 'left',
          surfaceMu: tyre.basePeakMu,
          prevSlipRatioLag: s,
          prevSlipAngleLag: 0,
          dt: 0.001,
        },
        tyre,
      );
      fx2943.push(rLong.fxN);

      const evalLat = (fz: number) =>
        evaluateTyreForces(
          {
            grounded: true,
            normalForceN: fz,
            vxMs: 20,
            vyMs: -20 * Math.tan(s),
            wheelOmegaRadS: 20 / 0.33,
            wheelRadiusM: 0.33,
            camberRad: 0,
            side: 'left',
            surfaceMu: tyre.basePeakMu,
            prevSlipRatioLag: 0,
            prevSlipAngleLag: -s,
            dt: 0.001,
          },
          tyre,
        );
      const lNom = evalLat(2943);
      fy2943.push(lNom.fyN);
      mz2943.push(lNom.aligningTorqueNm);
      fy1500.push(evalLat(1500).fyN);
      fy5500.push(evalLat(5500).fyN);
    }

    await writeFile(
      resolve(OUT_DIR, 's2_tyre_curves.svg'),
      renderSvgMultiPanel({
        title: 'Step 2 — Pacejka Magic Formula Curves & Aligning Torque (dry asphalt)',
        subtitle: `Fz0=2943 N, base mu=${tyre.basePeakMu}, load sens k=${tyre.loadSensitivityPerN}/N | mu(1.5kN)=${effectiveMu(1500, tyre).toFixed(3)}, mu(5.5kN)=${effectiveMu(5500, tyre).toFixed(3)}`,
        times: slips,
        panels: [
          {
            yLabel: 'Force (N) @ Fz=2943 N',
            series: [
              { label: 'Fx(kappa)', color: '#ff6b6b', values: fx2943 },
              { label: 'Fy(alpha)', color: '#4ea1ff', values: fy2943 },
            ],
          },
          {
            yLabel: 'Fy/Fz (eff. mu) vs alpha',
            series: [
              { label: '1500 N', color: '#2ed573', values: fy1500.map((v) => v / 1500) },
              { label: '2943 N', color: '#4ea1ff', values: fy2943.map((v) => v / 2943) },
              { label: '5500 N', color: '#ff9f43', values: fy5500.map((v) => v / 5500) },
            ],
          },
          {
            yLabel: 'Aligning Torque Mz (Nm)',
            series: [{ label: 'Mz(alpha)', color: '#c56cf0', values: mz2943 }],
          },
        ],
      }),
    );
    summary.push(
      `s2_tyre_curves      | peakFx=${Math.max(...fx2943).toFixed(0)} N | peakFy=${Math.max(...fy2943).toFixed(0)} N | peak|Mz|=${Math.max(...mz2943.map(Math.abs)).toFixed(1)} Nm | mu(1.5/2.9/5.5kN)=${effectiveMu(1500, tyre).toFixed(3)}/${effectiveMu(2943, tyre).toFixed(3)}/${effectiveMu(5500, tyre).toFixed(3)}`,
    );
  }

  // 2. Coast-down from 100 km/h (rolling resistance only, no aero yet)
  {
    const sim = new Step1Simulation(car, simulation, new FlatGround(0), undefined, tyre, surfaces);
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 100 / 3.6) });
    sim.runForSeconds(5.0);
    const frames = sim.recorder.frames;
    const fEnd = frames[frames.length - 1]!;
    await writeFile(resolve(OUT_DIR, 's2_coast_100kmh.csv'), sim.recorder.toCSV());
    summary.push(
      `s2_coast_100kmh     | 100.0 -> ${fEnd.speedKmh.toFixed(2)} km/h in 5.0 s | NaN=${frames.filter((f) => f.hasNaN).length}`,
    );
  }

  // 3. Step steer at 65 km/h (18 m/s), steer = 0.25 (~8.75 deg road wheel)
  {
    const sim = new Step1Simulation(car, simulation, new FlatGround(0), undefined, tyre, surfaces);
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 18) });
    sim.runForSeconds(0.2);
    sim.setInput({ steer: 0.25 });
    sim.runForSeconds(2.5);
    const frames = sim.recorder.frames;
    const maxLatG = Math.max(...frames.map((f) => Math.abs(f.gForceBody.x)));
    const maxRoll = Math.max(...frames.map((f) => Math.abs(f.rollDeg)));
    const maxMz = Math.max(...frames.map((f) => Math.abs(f.wheels.FR.aligningTorqueNm)));
    const fEnd = frames[frames.length - 1]!;
    await writeFile(resolve(OUT_DIR, 's2_step_steer.csv'), sim.recorder.toCSV());
    await writeFile(
      resolve(OUT_DIR, 's2_step_steer.svg'),
      renderSvgMultiPanel({
        title: 'Step 2 — Step Steer @ 65 km/h (steer=0.25, ~8.75° road wheel, dry asphalt)',
        subtitle: `peak |latG|=${maxLatG.toFixed(2)} g | maxRoll=${maxRoll.toFixed(2)}° | peak FR |Mz|=${maxMz.toFixed(1)} Nm | end yaw=${fEnd.yawDeg.toFixed(1)}°`,
        times: frames.map((f) => f.timeS),
        panels: [
          {
            yLabel: 'Lat g & Roll (deg)',
            series: [
              { label: 'Lat g (-gX)', color: '#4ea1ff', values: frames.map((f) => -f.gForceBody.x) },
              { label: 'Roll (deg)', color: '#ff9f43', values: frames.map((f) => f.rollDeg) },
            ],
          },
          {
            yLabel: 'Wheel Fy (N)',
            series: [
              { label: 'FL Fy', color: '#ff6b6b', values: frames.map((f) => f.wheels.FL.fyN) },
              { label: 'FR Fy', color: '#4ea1ff', values: frames.map((f) => f.wheels.FR.fyN) },
              { label: 'RL Fy', color: '#ff9f43', values: frames.map((f) => f.wheels.RL.fyN) },
              { label: 'RR Fy', color: '#2ed573', values: frames.map((f) => f.wheels.RR.fyN) },
            ],
          },
          {
            yLabel: 'Normal Load Fz (N)',
            series: [
              { label: 'FL Fz', color: '#ff6b6b', values: frames.map((f) => f.wheels.FL.normalForceN) },
              { label: 'FR Fz', color: '#4ea1ff', values: frames.map((f) => f.wheels.FR.normalForceN) },
              { label: 'RL Fz', color: '#ff9f43', values: frames.map((f) => f.wheels.RL.normalForceN) },
              { label: 'RR Fz', color: '#2ed573', values: frames.map((f) => f.wheels.RR.normalForceN) },
            ],
          },
        ],
      }),
    );
    summary.push(
      `s2_step_steer       | peak|latG|=${maxLatG.toFixed(2)} g | maxRoll=${maxRoll.toFixed(2)} deg | peakFR|Mz|=${maxMz.toFixed(1)} Nm | yaw=${fEnd.yawDeg.toFixed(1)} deg | NaN=${frames.filter((f) => f.hasNaN).length}`,
    );
  }

  // 4. Steady cornering max lateral g sweep (constant speed test @ 18 m/s, steer = 0.35 -> 0.55)
  {
    let bestLatG = 0;
    let bestSteer = 0;
    for (const steer of [0.2, 0.3, 0.4, 0.5]) {
      const sim = new Step1Simulation(car, simulation, new FlatGround(0), undefined, tyre, surfaces);
      sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 18) });
      sim.setInput({ steer });
      sim.runForSeconds(2.0);
      const steady = sim.recorder.frames.slice(100);
      const meanG = steady.reduce((s, f) => s + Math.abs(f.gForceBody.x), 0) / steady.length;
      if (meanG > bestLatG) {
        bestLatG = meanG;
        bestSteer = steer;
      }
    }
    summary.push(
      `s2_steady_cornering | best mean |latG|=${bestLatG.toFixed(2)} g (target 0.85-1.0 g @ sec 14) at steer=${bestSteer}`,
    );
  }

  // 5. Combined braking + turn (trail braking via real brake pedal)
  {
    const s3 = await loadStep3Configs(CONFIG_DIR);
    const sim = new Step1Simulation(car, simulation, new FlatGround(0), undefined, tyre, surfaces, {
      aero: s3.aero,
      powertrain: s3.powertrain,
      brakes: s3.brakes,
    });
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 22), initialGear: 3 });
    sim.setInput({ steer: 0.25 });
    sim.runForSeconds(0.5);
    sim.setInput({ steer: 0.25, brake: 0.45 });
    sim.runForSeconds(1.0);
    const frames = sim.recorder.frames;
    const minScale = Math.min(...frames.map((f) => Math.min(f.wheels.FL.combinedSlipScale, f.wheels.FR.combinedSlipScale)));
    const maxPitch = Math.max(...frames.map((f) => f.pitchDeg));
    await writeFile(
      resolve(OUT_DIR, 's2_combined_slip.svg'),
      renderSvgTimeSeries({
        title: 'Step 2 — Combined Braking + Turn (Trail Braking Friction Ellipse)',
        yLabel: 'Scale (0..1) / g',
        times: frames.map((f) => f.timeS),
        series: [
          { label: 'FR Ellipse Scale', color: '#ff6b6b', values: frames.map((f) => f.wheels.FR.combinedSlipScale) },
          { label: 'Lat g (-gX)', color: '#4ea1ff', values: frames.map((f) => -f.gForceBody.x) },
          { label: 'Long g (-gZ)', color: '#2ed573', values: frames.map((f) => -f.gForceBody.z) },
        ],
      }),
    );
    summary.push(
      `s2_combined_slip    | minEllipseScale=${minScale.toFixed(3)} | maxBrakeDive=${maxPitch.toFixed(2)} deg | endSpd=${frames[frames.length - 1]!.speedKmh.toFixed(1)} km/h | NaN=${frames.filter((f) => f.hasNaN).length}`,
    );
  }

  console.log('=== Step 2 Tyre Telemetry Summary ===');
  for (const row of summary) console.log(row);
  console.log(`\nArtifacts written to: ${OUT_DIR}`);
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
