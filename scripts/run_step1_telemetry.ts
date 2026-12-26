import { mkdir, writeFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import {
  createSpeedBreakerGround,
  FlatGround,
  lengthVec3,
  loadStep1Configs,
  PlaneGround,
  quatFromAxisAngle,
  RAD_TO_DEG,
  renderSvgMultiPanel,
  renderSvgTimeSeries,
  Step1Simulation,
  SteppedKerbGround,
  type TelemetryFrame,
  vec3,
  WHEEL_IDS,
} from '../src/index.ts';

const ROOT = resolve(import.meta.dirname, '..');
const CONFIG_DIR = resolve(ROOT, 'config');
const OUT_DIR = resolve(ROOT, 'telemetry_out');
const REPLAY_DIR = resolve(ROOT, 'viewer', 'replays');

interface ReplayGroundMeta {
  type: 'flat' | 'slope' | 'kerb' | 'bump' | 'airborne';
  grade?: number;
  xMin?: number;
  xMax?: number;
  zStart?: number;
  zEnd?: number;
  lengthM?: number;
  heightM?: number;
}

interface ReplayEntry {
  id: string;
  label: string;
  description: string;
  ground: ReplayGroundMeta;
  car: {
    wheelRadiusM: number;
    wheelWidthM: number;
    chassisHalfExtentsM: { x: number; y: number; z: number };
    chassisBoxOffsetY: number;
    mountHeightAboveSprungComM: number;
    freeLengthM: number;
    wheelMounts: Record<string, { x: number; y: number; z: number }>;
  };
  frames: unknown[];
}

function packReplayFrames(frames: readonly TelemetryFrame[], stride = 2) {
  const packed = [];
  for (let i = 0; i < frames.length; i += stride) {
    const f = frames[i]!;
    packed.push({
      t: Number(f.timeS.toFixed(4)),
      p: [f.position.x, f.position.y, f.position.z],
      q: [f.orientation.x, f.orientation.y, f.orientation.z, f.orientation.w],
      v: [f.velocity.x, f.velocity.y, f.velocity.z],
      spd: Number(f.speedKmh.toFixed(2)),
      pit: Number(f.pitchDeg.toFixed(2)),
      rol: Number(f.rollDeg.toFixed(2)),
      g: [Number(f.gForceBody.x.toFixed(3)), Number(f.gForceBody.y.toFixed(3)), Number(f.gForceBody.z.toFixed(3))],
      ch: [f.chassisContacts.activeContacts, Math.round(f.chassisContacts.totalNormalForceN)],
      e: Math.round(f.energy.totalMechanicalEnergyJ),
      w: WHEEL_IDS.map((id) => {
        const w = f.wheels[id];
        return {
          id,
          gr: w.grounded ? 1 : 0,
          len: Number(w.strutLengthM.toFixed(4)),
          cmp: Number((w.compressionM * 1000).toFixed(2)),
          fz: Math.round(w.normalForceN),
          spr: Math.round(w.springForceN),
          dmp: Math.round(w.damperForceN),
          bs: Math.round(w.bumpStopForceN),
          cp: [w.contactPoint.x, w.contactPoint.y, w.contactPoint.z],
          cn: [w.contactNormal.x, w.contactNormal.y, w.contactNormal.z],
        };
      }),
    });
  }
  return packed;
}

async function main(): Promise<void> {
  await mkdir(OUT_DIR, { recursive: true });
  await mkdir(REPLAY_DIR, { recursive: true });
  const { car, simulation } = await loadStep1Configs(CONFIG_DIR);

  const tmpSim = new Step1Simulation(car, simulation, new FlatGround(0));
  const carMeta: ReplayEntry['car'] = {
    wheelRadiusM: car.geometry.wheelRadiusM,
    wheelWidthM: car.geometry.wheelWidthM,
    chassisHalfExtentsM: car.geometry.chassisHalfExtentsM,
    chassisBoxOffsetY: car.geometry.chassisBoxOffsetY,
    mountHeightAboveSprungComM: car.suspension.mountHeightAboveSprungComM,
    freeLengthM: car.suspension.freeLengthM,
    wheelMounts: Object.fromEntries(
      WHEEL_IDS.map((id) => [id, tmpSim.wheelGeoms[id].mountBody]),
    ),
  };

  const replayManifest: Array<{ id: string; label: string; file: string; description: string }> = [];
  const saveReplay = async (
    id: string,
    label: string,
    description: string,
    ground: ReplayGroundMeta,
    frames: readonly TelemetryFrame[],
    stride = 1,
  ) => {
    const file = `${id}.json`;
    const entry: ReplayEntry = {
      id,
      label,
      description,
      ground,
      car: carMeta,
      frames: packReplayFrames(frames, stride),
    };
    await writeFile(resolve(REPLAY_DIR, file), JSON.stringify(entry));
    replayManifest.push({ id, label, file, description });
  };

  const summaryRows: string[] = [];
  const checkNaN = (frames: readonly TelemetryFrame[]): number =>
    frames.filter((f) => f.hasNaN).length;

  // 1. Static rest on flat ground (5 s)
  {
    const sim = new Step1Simulation(car, simulation, new FlatGround(0));
    sim.runForSeconds(5.0);
    const frames = sim.recorder.frames;
    const f = frames[frames.length - 1]!;
    await writeFile(resolve(OUT_DIR, '01_static_rest.csv'), sim.recorder.toCSV());
    await saveReplay(
      '01_static_rest',
      '01 Static Rest',
      'Equilibrium check on flat ground (5 s). Expected ~2943 N/wheel, zero jitter.',
      { type: 'flat' },
      frames,
      5,
    );
    summaryRows.push(
      `01_static_rest      | FL/FR/RL/RR Fz = ${WHEEL_IDS.map((id) => f.wheels[id].normalForceN.toFixed(1)).join('/')} N | CoM y=${f.totalComHeightM.toFixed(4)} m | speed=${f.speedMs.toExponential(2)} m/s | NaN=${checkNaN(frames)}`,
    );
  }

  // 2. Drop test: 0.25 m above equilibrium starting at full droop (3 s)
  {
    const sim = new Step1Simulation(car, simulation, new FlatGround(0));
    sim.spawn({
      position: vec3(0, sim.eq.restSprungComHeightM + 0.25, 0),
      startDroop: true,
    });
    sim.runForSeconds(3.0);
    const frames = sim.recorder.frames;
    const e0 = frames[0]!.energy.totalMechanicalEnergyJ;
    const ePeak = Math.max(...frames.map((f) => f.energy.totalMechanicalEnergyJ));
    const eEnd = frames[frames.length - 1]!.energy.totalMechanicalEnergyJ;
    const maxG = Math.max(...frames.map((f) => f.gForceBody.y));
    const minY = Math.min(...frames.map((f) => f.position.y));
    const maxComp = Math.max(...frames.map((f) => f.wheels.FL.compressionM));
    await writeFile(resolve(OUT_DIR, '02_drop_025m.csv'), sim.recorder.toCSV());
    await writeFile(
      resolve(OUT_DIR, '02_drop_025m.svg'),
      renderSvgTimeSeries({
        title: 'Step 1 — 0.25 m Drop Test (Chassis Height & Wheel Compression)',
        yLabel: 'Meters (m)',
        times: frames.map((f) => f.timeS),
        series: [
          { label: 'Sprung CoM y (m)', color: '#4ea1ff', values: frames.map((f) => f.position.y) },
          { label: 'FL Compression (m)', color: '#ff9f43', values: frames.map((f) => f.wheels.FL.compressionM) },
          { label: 'FL Tyre Defl (m)', color: '#2ed573', values: frames.map((f) => f.wheels.FL.tyreDeflectionM) },
        ],
      }),
    );
    await writeFile(
      resolve(OUT_DIR, '02_drop_025m_energy.svg'),
      renderSvgTimeSeries({
        title: 'Step 1 — 0.25 m Drop Test Mechanical Energy',
        yLabel: 'Energy (J)',
        times: frames.map((f) => f.timeS),
        series: [
          { label: 'Total Energy (J)', color: '#ff6b6b', values: frames.map((f) => f.energy.totalMechanicalEnergyJ) },
          { label: 'Potential Sprung (J)', color: '#4ea1ff', values: frames.map((f) => f.energy.potentialSprungJ) },
          { label: 'Kinetic Linear (J)', color: '#2ed573', values: frames.map((f) => f.energy.kineticLinearJ) },
        ],
      }),
    );
    await saveReplay(
      '02_drop_025m',
      '02 Drop 0.25 m',
      'Free fall from 0.25 m above equilibrium at full droop; monotonic energy loss on landing.',
      { type: 'flat' },
      frames,
      1,
    );
    summaryRows.push(
      `02_drop_025m        | minY=${minY.toFixed(4)} m | maxComp=${(maxComp * 1000).toFixed(1)} mm | peakG=${maxG.toFixed(2)} g | E: ${e0.toFixed(0)}->${eEnd.toFixed(0)} J (peak ${ePeak.toFixed(0)}) | NaN=${checkNaN(frames)}`,
    );
  }

  // 3. Heavy drop test: 0.80 m — full per-component force breakdown at peak
  {
    const sim = new Step1Simulation(car, simulation, new FlatGround(0));
    sim.spawn({
      position: vec3(0, sim.eq.restSprungComHeightM + 0.8, 0),
      startDroop: true,
    });
    sim.runForSeconds(2.5);
    const frames = sim.recorder.frames;

    const findPeak = (fn: (f: TelemetryFrame) => number): TelemetryFrame => {
      let best = frames[0]!;
      let bestVal = fn(best);
      for (const f of frames) {
        const v = fn(f);
        if (v > bestVal) {
          bestVal = v;
          best = f;
        }
      }
      return best;
    };

    const atPeakG = findPeak((f) => f.gForceBody.y);
    const atPeakBS = findPeak((f) => f.wheels.FL.bumpStopForceN);
    const atPeakFz = findPeak((f) => f.wheels.FL.normalForceN);
    const atPeakCh = findPeak((f) => f.chassisContacts.totalNormalForceN);

    const fmtBreakdown = (label: string, f: TelemetryFrame): string => {
      const w = f.wheels.FL;
      return (
        `  ${label.padEnd(14)} t=${f.timeS.toFixed(3)}s | gY=${f.gForceBody.y.toFixed(2)} g | y=${f.position.y.toFixed(4)} m | ` +
        `comp=${(w.compressionM * 1000).toFixed(1)} mm | rate=${w.compressionRateMs.toFixed(2)} m/s | ` +
        `spring=${w.springForceN.toFixed(0)} N | damper=${w.damperForceN.toFixed(0)} N | bumpStop=${w.bumpStopForceN.toFixed(0)} N | ` +
        `strut=${w.strutForceN.toFixed(0)} N | tyreFz=${w.normalForceN.toFixed(0)} N | chassisFloor=${f.chassisContacts.totalNormalForceN.toFixed(0)} N (${f.chassisContacts.activeContacts} pts)`
      );
    };

    await writeFile(resolve(OUT_DIR, '03_drop_080m_bumpstop.csv'), sim.recorder.toCSV());
    await writeFile(
      resolve(OUT_DIR, '03_drop_080m_forces.svg'),
      renderSvgMultiPanel({
        title: 'Step 1 — 0.80 m Heavy Drop Force Breakdown (FL corner + chassis floorpan)',
        subtitle: 'Shows spring, damper, bump stop, tyre normal Fz, and chassis box bottom contact force',
        times: frames.map((f) => f.timeS),
        panels: [
          {
            yLabel: 'Vertical g (g)',
            series: [{ label: 'gY', color: '#4ea1ff', values: frames.map((f) => f.gForceBody.y) }],
          },
          {
            yLabel: 'FL Force (kN)',
            series: [
              { label: 'Spring', color: '#2ed573', values: frames.map((f) => f.wheels.FL.springForceN / 1000) },
              { label: 'Damper', color: '#feca57', values: frames.map((f) => f.wheels.FL.damperForceN / 1000) },
              { label: 'Bump Stop', color: '#ff6b6b', values: frames.map((f) => f.wheels.FL.bumpStopForceN / 1000) },
              { label: 'Tyre Fz', color: '#4ea1ff', values: frames.map((f) => f.wheels.FL.normalForceN / 1000) },
              { label: 'Chassis (all)', color: '#c56cf0', values: frames.map((f) => f.chassisContacts.totalNormalForceN / 1000) },
            ],
          },
        ],
      }),
    );
    await saveReplay(
      '03_drop_080m',
      '03 Drop 0.80 m (Bump Stop)',
      'Heavy 0.80 m drop engaging progressive bump stop and briefly touching chassis floorpan box.',
      { type: 'flat' },
      frames,
      1,
    );

    summaryRows.push(
      `03_drop_080m        | peakG=${atPeakG.gForceBody.y.toFixed(2)} g | peakBS=${atPeakBS.wheels.FL.bumpStopForceN.toFixed(0)} N | peakFz=${atPeakFz.wheels.FL.normalForceN.toFixed(0)} N | peakChassis=${atPeakCh.chassisContacts.totalNormalForceN.toFixed(0)} N | NaN=${checkNaN(frames)}`,
    );
    summaryRows.push(fmtBreakdown('at peakG', atPeakG));
    summaryRows.push(fmtBreakdown('at peakBS', atPeakBS));
    summaryRows.push(fmtBreakdown('at peakFz', atPeakFz));
    summaryRows.push(fmtBreakdown('at peakCh', atPeakCh));
  }

  // 4. Roll impulse & ARB load transfer
  {
    const sim = new Step1Simulation(car, simulation, new FlatGround(0));
    sim.queueExternalImpulse(vec3(0, 1200, 0), vec3(0.8, sim.eq.restSprungComHeightM, 0));
    sim.queueExternalImpulse(vec3(0, -1200, 0), vec3(-0.8, sim.eq.restSprungComHeightM, 0));
    sim.runForSeconds(2.0);
    const frames = sim.recorder.frames;
    const maxRoll = Math.max(...frames.map((f) => Math.abs(f.rollDeg)));
    const maxArb = Math.max(...frames.map((f) => Math.abs(f.wheels.FL.arbForceN)));
    await writeFile(resolve(OUT_DIR, '04_roll_arb.csv'), sim.recorder.toCSV());
    await writeFile(
      resolve(OUT_DIR, '04_roll_arb.svg'),
      renderSvgTimeSeries({
        title: 'Step 1 — Roll Impulse & Anti-Roll Bar Response',
        yLabel: 'Roll (deg) / Force (kN)',
        times: frames.map((f) => f.timeS),
        series: [
          { label: 'Roll Angle (deg)', color: '#4ea1ff', values: frames.map((f) => f.rollDeg) },
          { label: 'FL Fz (kN)', color: '#ff9f43', values: frames.map((f) => f.wheels.FL.normalForceN / 1000) },
          { label: 'FR Fz (kN)', color: '#2ed573', values: frames.map((f) => f.wheels.FR.normalForceN / 1000) },
          { label: 'Front ARB FL (kN)', color: '#ff6b6b', values: frames.map((f) => f.wheels.FL.arbForceN / 1000) },
        ],
      }),
    );
    await saveReplay(
      '04_roll_arb',
      '04 Roll & ARB',
      'Pure roll impulse lifting left wheels airborne and transferring load via front/rear ARBs.',
      { type: 'flat' },
      frames,
      1,
    );
    summaryRows.push(
      `04_roll_arb         | maxRoll=${maxRoll.toFixed(2)} deg | maxFrontARB=${maxArb.toFixed(0)} N | finalRoll=${frames[frames.length - 1]!.rollDeg.toFixed(4)} deg | NaN=${checkNaN(frames)}`,
    );
  }

  // 5. Left-side kerb strike with REAL rigid step geometry (SteppedKerbGround)
  {
    const kerbOpts = { xMin: 0.2, xMax: 2.0, zStart: 2.0, zEnd: 3.0, heightM: 0.08 };
    const ground = new SteppedKerbGround(kerbOpts);
    const sim = new Step1Simulation(car, simulation, ground);
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, 4.0) });
    sim.runForSeconds(1.2);
    const frames = sim.recorder.frames;
    const peakFL = Math.max(...frames.map((f) => f.wheels.FL.normalForceN));
    const peakFR = Math.max(...frames.map((f) => f.wheels.FR.normalForceN));
    const maxRoll = Math.max(...frames.map((f) => Math.abs(f.rollDeg)));
    const minNz = Math.min(...frames.map((f) => f.wheels.FL.contactNormal.z));
    const finalVz = frames[frames.length - 1]!.velocity.z;
    await writeFile(resolve(OUT_DIR, '05_kerb_strike_left.csv'), sim.recorder.toCSV());
    await writeFile(
      resolve(OUT_DIR, '05_kerb_strike_left.svg'),
      renderSvgMultiPanel({
        title: 'Step 1 — Left Kerb Strike (Real Step Box: x=[0.2,2.0], z=[2.0,3.0], h=0.08 m, 14.4 km/h)',
        subtitle: 'Exact circle-vs-box contact: crisp vertical face normal (0,0,-1) & corner sweep',
        times: frames.map((f) => f.timeS),
        panels: [
          {
            yLabel: 'Normal Force (N)',
            series: [
              { label: 'FL Fz', color: '#ff6b6b', values: frames.map((f) => f.wheels.FL.normalForceN) },
              { label: 'FR Fz', color: '#4ea1ff', values: frames.map((f) => f.wheels.FR.normalForceN) },
              { label: 'RL Fz', color: '#ff9f43', values: frames.map((f) => f.wheels.RL.normalForceN) },
              { label: 'RR Fz', color: '#2ed573', values: frames.map((f) => f.wheels.RR.normalForceN) },
            ],
          },
          {
            yLabel: 'FL Normal Z & Speed',
            series: [
              { label: 'FL contactNormal.z', color: '#c56cf0', values: frames.map((f) => f.wheels.FL.contactNormal.z) },
              { label: 'Forward vz (m/s)', color: '#feca57', values: frames.map((f) => f.velocity.z) },
            ],
          },
        ],
      }),
    );
    await saveReplay(
      '05_kerb_strike_left',
      '05 Kerb Strike (Step Box)',
      'Real rigid step geometry: x=[0.2, 2.0] m, z=[2.0, 3.0] m, h=0.08 m at 14.4 km/h.',
      { type: 'kerb', ...kerbOpts },
      frames,
      1,
    );
    summaryRows.push(
      `05_kerb_strike_left | peakFL=${peakFL.toFixed(0)} N | peakFR=${peakFR.toFixed(0)} N | minFL_nz=${minNz.toFixed(3)} | vz: 4.000->${finalVz.toFixed(3)} m/s | maxRoll=${maxRoll.toFixed(2)} deg | NaN=${checkNaN(frames)}`,
    );
  }

  // 6. Speed breaker sweep: 5, 9, 20, 36 km/h
  // Dimensions: cosine profile, zStart = 4.0 m, length = 1.0 m (z = 4.0..5.0 m), height = 0.10 m (10 cm), full width.
  // Car spawns at z = 0 with a flat settled run-up (>= 2.7 m before front axle reaches bump).
  const bumpOpts = { zStart: 4.0, lengthM: 1.0, heightM: 0.1 };
  const bumpGround = createSpeedBreakerGround(bumpOpts);
  summaryRows.push(
    `speed_breaker_dims  | cosine profile | z=[${bumpOpts.zStart.toFixed(1)}, ${(bumpOpts.zStart + bumpOpts.lengthM).toFixed(1)}] m | length=${bumpOpts.lengthM.toFixed(2)} m | height=${bumpOpts.heightM.toFixed(2)} m (100 mm) | full width`,
  );

  for (const [tag, kmh] of [
    ['06a_bump_5kmh', 5],
    ['06b_bump_9kmh', 9],
    ['06c_bump_20kmh', 20],
    ['06d_bump_36kmh', 36],
  ] as const) {
    const speedMs = kmh / 3.6;
    const sim = new Step1Simulation(car, simulation, bumpGround);
    sim.spawn({ position: vec3(0, sim.eq.restSprungComHeightM, 0), velocity: vec3(0, 0, speedMs) });
    // Let car settle on flat road and traverse completely past rear axle clearing the bump + 1.2 s ring-down
    const totalT = (bumpOpts.zStart + bumpOpts.lengthM + 4.5) / speedMs + 1.0;
    sim.runForSeconds(totalT);
    const frames = sim.recorder.frames;

    // Measure peak strictly AFTER settled flat run-up (settle >= 0.15 s and before front axle hits bump at zStart - 0.33 - 1.30)
    const settleTimeS = Math.min(0.2, ((bumpOpts.zStart - 1.8) / speedMs) * 0.5);
    const bumpFrames = frames.filter((f) => f.timeS >= settleTimeS);

    let peakGFrame = bumpFrames[0]!;
    let peakSuspOnlyG = -Infinity;
    let peakChForce = 0;
    for (const f of bumpFrames) {
      if (f.gForceBody.y > peakGFrame.gForceBody.y) peakGFrame = f;
      if (f.chassisContacts.totalNormalForceN > peakChForce) peakChForce = f.chassisContacts.totalNormalForceN;
      if (f.chassisContacts.activeContacts === 0 && f.gForceBody.y > peakSuspOnlyG) {
        peakSuspOnlyG = f.gForceBody.y;
      }
    }
    const maxPitch = Math.max(...bumpFrames.map((f) => Math.abs(f.pitchDeg)));
    const flFrontHitTime =
      frames.find((f) => f.position.z + sim.wheelGeoms.FL.mountBody.z >= bumpOpts.zStart - car.geometry.wheelRadiusM)?.timeS ?? -1;

    await writeFile(resolve(OUT_DIR, `${tag}.csv`), sim.recorder.toCSV());
    await writeFile(
      resolve(OUT_DIR, `${tag}.svg`),
      renderSvgMultiPanel({
        title: `Step 1 — Speed Breaker @ ${kmh} km/h (${speedMs.toFixed(2)} m/s)`,
        subtitle: `Cosine bump: z=[4.0, 5.0] m, length=1.0 m, height=0.10 m | settled t>=${settleTimeS.toFixed(2)}s | peakG=${peakGFrame.gForceBody.y.toFixed(2)}g (susp-only=${peakSuspOnlyG.toFixed(2)}g) | maxChassis=${peakChForce.toFixed(0)}N`,
        times: frames.map((f) => f.timeS),
        panels: [
          {
            yLabel: 'Vertical g (g)',
            vLines: flFrontHitTime > 0 ? [{ timeS: flFrontHitTime, label: 'FL bump', color: '#8892a6' }] : [],
            series: [
              { label: 'gY (body)', color: '#4ea1ff', values: frames.map((f) => f.gForceBody.y) },
              { label: 'Chassis Fz (kN)', color: '#c56cf0', values: frames.map((f) => f.chassisContacts.totalNormalForceN / 1000) },
            ],
          },
          {
            yLabel: 'Wheel Fz (N)',
            series: [
              { label: 'FL', color: '#ff6b6b', values: frames.map((f) => f.wheels.FL.normalForceN) },
              { label: 'FR', color: '#4ea1ff', values: frames.map((f) => f.wheels.FR.normalForceN) },
              { label: 'RL', color: '#ff9f43', values: frames.map((f) => f.wheels.RL.normalForceN) },
              { label: 'RR', color: '#2ed573', values: frames.map((f) => f.wheels.RR.normalForceN) },
            ],
          },
          {
            yLabel: 'Susp Travel (mm)',
            series: [
              { label: 'FL', color: '#ff6b6b', values: frames.map((f) => f.wheels.FL.compressionM * 1000) },
              { label: 'FR', color: '#4ea1ff', values: frames.map((f) => f.wheels.FR.compressionM * 1000) },
              { label: 'RL', color: '#ff9f43', values: frames.map((f) => f.wheels.RL.compressionM * 1000) },
              { label: 'RR', color: '#2ed573', values: frames.map((f) => f.wheels.RR.compressionM * 1000) },
            ],
          },
        ],
      }),
    );
    await saveReplay(
      tag,
      `06 Speed Breaker ${kmh} km/h`,
      `Cosine bump z=[4.0, 5.0] m, L=1.0 m, H=0.10 m at ${kmh} km/h. Peak=${peakGFrame.gForceBody.y.toFixed(2)} g (susp-only ${peakSuspOnlyG.toFixed(2)} g).`,
      { type: 'bump', ...bumpOpts },
      frames,
      kmh <= 9 ? 4 : 2,
    );
    summaryRows.push(
      `${tag.padEnd(19)} | v=${kmh.toString().padStart(2)} km/h | peakG=${peakGFrame.gForceBody.y.toFixed(2)} g @ t=${peakGFrame.timeS.toFixed(2)}s (susp-only=${peakSuspOnlyG.toFixed(2)} g, chassis=${peakChForce.toFixed(0)} N) | maxPitch=${maxPitch.toFixed(2)} deg | NaN=${checkNaN(frames)}`,
    );
  }

  // 7. 10% slope (no tyres/brakes yet => expected downhill slide at g*sin(theta))
  {
    const grade = 0.1;
    const theta = Math.atan(grade);
    const sim = new Step1Simulation(car, simulation, PlaneGround.fromGrade(grade));
    const restH = sim.eq.restSprungComHeightM;
    sim.spawn({
      position: vec3(0, restH * Math.cos(theta), -restH * Math.sin(theta)),
      orientation: quatFromAxisAngle(vec3(1, 0, 0), -theta),
    });
    sim.runForSeconds(1.0);
    const frames = sim.recorder.frames;
    const f = frames[frames.length - 1]!;
    const expected = sim.sim.gravityMs2 * Math.sin(theta) * 1.0;
    await writeFile(resolve(OUT_DIR, '07_slope_10pct_notyres.csv'), sim.recorder.toCSV());
    await saveReplay(
      '07_slope_10pct',
      '07 Slope 10% (no tyres)',
      'Constant 10% grade without tyres/brakes; slides downhill at exact g·sin(θ).',
      { type: 'slope', grade },
      frames,
      1,
    );
    summaryRows.push(
      `07_slope_10pct      | v=${f.speedMs.toFixed(3)} m/s (theory ${expected.toFixed(3)}) | pitch=${f.pitchDeg.toFixed(2)} deg (slope ${(-theta * RAD_TO_DEG).toFixed(2)}) | NaN=${checkNaN(frames)}`,
    );
  }

  // 8. Overturned car with full driver inputs
  {
    const sim = new Step1Simulation(car, simulation, new FlatGround(0));
    sim.spawn({
      position: vec3(0, 0.9, 0),
      orientation: quatFromAxisAngle(vec3(0, 0, 1), Math.PI),
      startDroop: true,
    });
    sim.setInput({ throttle: 1, brake: 1, handbrake: 1, steer: 1 });
    sim.runForSeconds(3.0);
    const frames = sim.recorder.frames;
    const f = frames[frames.length - 1]!;
    await writeFile(resolve(OUT_DIR, '08_overturned.csv'), sim.recorder.toCSV());
    await saveReplay(
      '08_overturned',
      '08 Overturned',
      'Upside-down drop with full throttle/brake/steer; rests on roof with zero wheel contact.',
      { type: 'flat' },
      frames,
      2,
    );
    summaryRows.push(
      `08_overturned       | wheelFz=${f.totalNormalForceN.toFixed(1)} N | roofContacts=${f.chassisContacts.activeContacts} | x/z=${f.position.x.toFixed(4)}/${f.position.z.toFixed(4)} m | NaN=${checkNaN(frames)}`,
    );
  }

  // 9. Airborne zero-g tumble WITH wheels attached (linear & angular momentum check)
  {
    const sim = new Step1Simulation(car, { ...simulation, gravityMs2: 1e-9 }, new FlatGround(0));
    sim.spawn({
      position: vec3(0, 500, 0),
      velocity: vec3(2.0, -1.0, 5.0),
      angularVelocityBody: vec3(1.2, 0.8, 2.0),
      startDroop: false,
    });
    sim.wheels.FL.strutLengthM -= 0.04;
    sim.wheels.RR.strutLengthM += 0.03;
    const f0 = sim.captureTelemetry();
    const p0 = f0.momentum.linearMomentum;
    const l0 = f0.momentum.angularMomentumAboutCom;
    const p0Mag = lengthVec3(p0);
    const l0Mag = lengthVec3(l0);

    sim.runForSeconds(2.0);
    const frames = sim.recorder.frames;
    let maxDP = 0;
    let maxDL = 0;
    for (const f of frames) {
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
      if (dp > maxDP) maxDP = dp;
      if (dl > maxDL) maxDL = dl;
    }

    await writeFile(
      resolve(OUT_DIR, '09_airborne_momentum.svg'),
      renderSvgMultiPanel({
        title: 'Step 1 — Airborne Tumble with Wheels Attached (Coupled 6×6 Momentum Check)',
        subtitle: `max |ΔP|/${'|P0|'} = ${((100 * maxDP) / p0Mag).toFixed(4)}% | max |ΔL|/${'|L0|'} = ${((100 * maxDL) / l0Mag).toFixed(4)}% over 2.0 s`,
        times: frames.map((f) => f.timeS),
        panels: [
          {
            yLabel: 'Linear P (kg·m/s)',
            series: [
              { label: 'Px', color: '#ff6b6b', values: frames.map((f) => f.momentum.linearMomentum.x) },
              { label: 'Py', color: '#2ed573', values: frames.map((f) => f.momentum.linearMomentum.y) },
              { label: 'Pz', color: '#4ea1ff', values: frames.map((f) => f.momentum.linearMomentum.z) },
            ],
          },
          {
            yLabel: 'Angular L (kg·m²/s)',
            series: [
              { label: 'Lx', color: '#ff6b6b', values: frames.map((f) => f.momentum.angularMomentumAboutCom.x) },
              { label: 'Ly', color: '#2ed573', values: frames.map((f) => f.momentum.angularMomentumAboutCom.y) },
              { label: 'Lz', color: '#4ea1ff', values: frames.map((f) => f.momentum.angularMomentumAboutCom.z) },
            ],
          },
        ],
      }),
    );
    await saveReplay(
      '09_airborne_momentum',
      '09 Airborne Momentum',
      'Zero-g tumble with compressed asymmetric wheels; verifies linear & angular momentum conservation.',
      { type: 'airborne' },
      frames,
      1,
    );
    summaryRows.push(
      `09_airborne_mom     | max|dP|=${maxDP.toExponential(2)} (${((100 * maxDP) / p0Mag).toFixed(4)}%) | max|dL|=${maxDL.toExponential(2)} (${((100 * maxDL) / l0Mag).toFixed(4)}%) | NaN=${checkNaN(frames)}`,
    );
  }

  // Write viewer replay manifest
  await writeFile(resolve(REPLAY_DIR, 'manifest.json'), JSON.stringify(replayManifest, null, 2));

  // Benchmark single-threaded step throughput
  {
    const sim = new Step1Simulation(car, simulation, new FlatGround(0));
    const t0 = performance.now();
    const nSteps = 50_000;
    for (let i = 0; i < nSteps; i++) {
      sim.stepFixed(false);
    }
    const elapsedMs = performance.now() - t0;
    const usPerStep = (elapsedMs * 1000) / nSteps;
    summaryRows.push(
      `perf_benchmark      | ${nSteps} steps (${(nSteps / simulation.fixedHz).toFixed(0)} s sim) in ${elapsedMs.toFixed(1)} ms (${usPerStep.toFixed(2)} us/step, ${(1000 / usPerStep).toFixed(0)}x real-time @ ${simulation.fixedHz} Hz)`,
    );
  }

  console.log('=== Step 1 Telemetry Summary ===');
  for (const row of summaryRows) {
    console.log(row);
  }
  console.log(`\nTelemetry artifacts written to: ${OUT_DIR}`);
  console.log(`3D viewer replays written to: ${REPLAY_DIR}`);
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
