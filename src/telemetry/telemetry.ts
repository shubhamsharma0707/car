import type { CarConfig, SimulationConfig } from '../config/types.ts';
import type { SprungInertiaDiag } from '../core/coupled_solver.ts';
import {
  WHEEL_IDS,
  type ChassisContactSummary,
  type EnergyBreakdown,
  type RigidBodyState,
  type SystemMomentum,
  type TelemetryFrame,
  type WheelId,
  type WheelState,
} from '../core/types.ts';
import {
  addScaledVec3,
  crossVec3,
  isFiniteQuat,
  isFiniteVec3,
  lengthSqVec3,
  lengthVec3,
  quatToEulerYXZ,
  RAD_TO_DEG,
  rotateVecByQuat,
  rotateVecByQuatInv,
  subVec3,
  vec3,
} from '../math/vec3_quat.ts';
import { pointVelocityWorld } from '../rigid_body/rigid_body.ts';
import { suspensionPotentialEnergyJ } from '../suspension/suspension.ts';

function checkWheelFinite(w: WheelState): boolean {
  return (
    Number.isFinite(w.strutLengthM) &&
    Number.isFinite(w.strutVelocityMs) &&
    Number.isFinite(w.compressionM) &&
    Number.isFinite(w.tyreDeflectionM) &&
    Number.isFinite(w.normalForceN) &&
    Number.isFinite(w.springForceN) &&
    Number.isFinite(w.damperForceN) &&
    Number.isFinite(w.bumpStopForceN) &&
    Number.isFinite(w.droopStopForceN) &&
    Number.isFinite(w.arbForceN) &&
    Number.isFinite(w.strutForceN) &&
    Number.isFinite(w.camberRad) &&
    Number.isFinite(w.toeRad) &&
    Number.isFinite(w.casterRad) &&
    isFiniteVec3(w.contactPoint) &&
    isFiniteVec3(w.contactNormal) &&
    isFiniteVec3(w.hubWorld)
  );
}

export function computeSystemMomentum(
  body: RigidBodyState,
  wheels: Record<WheelId, WheelState>,
  car: CarConfig,
  sprungInertia: SprungInertiaDiag,
): SystemMomentum {
  const mS = car.mass.sprungMassKg;
  const mU = car.mass.unsprungMassPerWheelKg;
  const mTot = car.mass.totalMassKg;
  const upAxis = rotateVecByQuat(body.orientation, vec3(0, 1, 0));

  let px = mS * body.velocity.x;
  let py = mS * body.velocity.y;
  let pz = mS * body.velocity.z;
  let cx = mS * body.position.x;
  let cy = mS * body.position.y;
  let cz = mS * body.position.z;

  const wheelData: Array<{ hub: { x: number; y: number; z: number }; vHub: { x: number; y: number; z: number } }> = [];
  for (const id of WHEEL_IDS) {
    const w = wheels[id];
    const vHub = addScaledVec3(pointVelocityWorld(body, w.hubWorld), upAxis, -w.strutVelocityMs);
    px += mU * vHub.x;
    py += mU * vHub.y;
    pz += mU * vHub.z;
    cx += mU * w.hubWorld.x;
    cy += mU * w.hubWorld.y;
    cz += mU * w.hubWorld.z;
    wheelData.push({ hub: w.hubWorld, vHub });
  }

  const totalComWorld = vec3(cx / mTot, cy / mTot, cz / mTot);

  // Spin angular momentum of sprung body + orbital angular momenta about system CoM
  const wb = body.angularVelocityBody;
  const LspinWorld = rotateVecByQuat(
    body.orientation,
    vec3(sprungInertia.ixx * wb.x, sprungInertia.iyy * wb.y, sprungInertia.izz * wb.z),
  );
  const rS = subVec3(body.position, totalComWorld);
  const LorbS = crossVec3(rS, vec3(mS * body.velocity.x, mS * body.velocity.y, mS * body.velocity.z));

  let lx = LspinWorld.x + LorbS.x;
  let ly = LspinWorld.y + LorbS.y;
  let lz = LspinWorld.z + LorbS.z;

  for (const wd of wheelData) {
    const rW = subVec3(wd.hub, totalComWorld);
    const lW = crossVec3(rW, vec3(mU * wd.vHub.x, mU * wd.vHub.y, mU * wd.vHub.z));
    lx += lW.x;
    ly += lW.y;
    lz += lW.z;
  }

  return {
    totalComWorld,
    linearMomentum: vec3(px, py, pz),
    angularMomentumAboutCom: vec3(lx, ly, lz),
  };
}

export function computeEnergyBreakdown(
  body: RigidBodyState,
  wheels: Record<WheelId, WheelState>,
  car: CarConfig,
  sim: SimulationConfig,
  sprungInertia: SprungInertiaDiag,
): EnergyBreakdown {
  const g = sim.gravityMs2;
  const mSprung = car.mass.sprungMassKg;
  const mUnsprung = car.mass.unsprungMassPerWheelKg;
  const upAxis = rotateVecByQuat(body.orientation, vec3(0, 1, 0));
  const wBody = body.angularVelocityBody;

  let kineticLinearJ = 0.5 * mSprung * lengthSqVec3(body.velocity);
  const kineticRotationalJ =
    0.5 *
    (sprungInertia.ixx * wBody.x * wBody.x +
      sprungInertia.iyy * wBody.y * wBody.y +
      sprungInertia.izz * wBody.z * wBody.z);
  const potentialSprungJ = mSprung * g * body.position.y;
  let potentialUnsprungJ = 0;

  for (const id of WHEEL_IDS) {
    const w = wheels[id];
    // hubWorld = mountWorld - upAxis * strutLengthM => v_hub = v_hub_body - upAxis * strutVelocityMs
    const vHub = addScaledVec3(pointVelocityWorld(body, w.hubWorld), upAxis, -w.strutVelocityMs);
    kineticLinearJ += 0.5 * mUnsprung * lengthSqVec3(vHub);
    potentialUnsprungJ += mUnsprung * g * w.hubWorld.y;
  }

  const { springJ, tyreJ } = suspensionPotentialEnergyJ(wheels, car);
  const totalMechanicalEnergyJ =
    kineticLinearJ +
    kineticRotationalJ +
    potentialSprungJ +
    potentialUnsprungJ +
    springJ +
    tyreJ;

  return {
    kineticLinearJ,
    kineticRotationalJ,
    potentialSprungJ,
    potentialUnsprungJ,
    potentialSpringJ: springJ,
    potentialTyreJ: tyreJ,
    totalMechanicalEnergyJ,
  };
}

export function captureTelemetryFrame(
  timeS: number,
  step: number,
  body: RigidBodyState,
  wheels: Record<WheelId, WheelState>,
  chassisContacts: ChassisContactSummary,
  car: CarConfig,
  sim: SimulationConfig,
  sprungInertia: SprungInertiaDiag,
): TelemetryFrame {
  const speedMs = lengthVec3(body.velocity);
  const euler = quatToEulerYXZ(body.orientation);

  // Proper acceleration (what an onboard IMU/accelerometer reads): a_world - g_world
  const properAccelWorld = vec3(
    body.accelerationWorld.x,
    body.accelerationWorld.y + sim.gravityMs2,
    body.accelerationWorld.z,
  );
  const accelBody = rotateVecByQuatInv(body.orientation, body.accelerationWorld);
  const properAccelBody = rotateVecByQuatInv(body.orientation, properAccelWorld);
  const invG = 1 / sim.gravityMs2;
  const gForceBody = vec3(
    properAccelBody.x * invG,
    properAccelBody.y * invG,
    properAccelBody.z * invG,
  );

  const flFz = wheels.FL.normalForceN;
  const frFz = wheels.FR.normalForceN;
  const rlFz = wheels.RL.normalForceN;
  const rrFz = wheels.RR.normalForceN;
  const totalNormalForceN = flFz + frFz + rlFz + rrFz;
  const frontWeightRatio = totalNormalForceN > 1e-6 ? (flFz + frFz) / totalNormalForceN : 0;
  const leftWeightRatio = totalNormalForceN > 1e-6 ? (flFz + rlFz) / totalNormalForceN : 0;

  const mS = car.mass.sprungMassKg;
  const mU = car.mass.unsprungMassPerWheelKg;
  const sumWheelY =
    wheels.FL.hubWorld.y + wheels.FR.hubWorld.y + wheels.RL.hubWorld.y + wheels.RR.hubWorld.y;
  const totalComHeightM = (mS * body.position.y + mU * sumWheelY) / car.mass.totalMassKg;

  const energy = computeEnergyBreakdown(body, wheels, car, sim, sprungInertia);
  const momentum = computeSystemMomentum(body, wheels, car, sprungInertia);

  const hasNaN =
    !isFiniteVec3(body.position) ||
    !isFiniteVec3(body.velocity) ||
    !isFiniteQuat(body.orientation) ||
    !isFiniteVec3(body.angularVelocityBody) ||
    !isFiniteVec3(body.accelerationWorld) ||
    !Number.isFinite(energy.totalMechanicalEnergyJ) ||
    !isFiniteVec3(momentum.linearMomentum) ||
    !isFiniteVec3(momentum.angularMomentumAboutCom) ||
    WHEEL_IDS.some((id) => !checkWheelFinite(wheels[id]));

  const snapshotWheel = (id: WheelId) => {
    const w = wheels[id];
    return {
      grounded: w.grounded,
      activeRayCount: w.activeRayCount,
      surfaceId: w.surfaceId,
      strutLengthM: w.strutLengthM,
      compressionM: w.compressionM,
      compressionRateMs: w.compressionRateMs,
      tyreDeflectionM: w.tyreDeflectionM,
      normalForceN: w.normalForceN,
      springForceN: w.springForceN,
      damperForceN: w.damperForceN,
      bumpStopForceN: w.bumpStopForceN,
      droopStopForceN: w.droopStopForceN,
      arbForceN: w.arbForceN,
      strutForceN: w.strutForceN,
      camberRad: w.camberRad,
      toeRad: w.toeRad,
      casterRad: w.casterRad,
      steerAngleRad: w.steerAngleRad,
      omegaRadS: w.omegaRadS,
      slipRatio: w.slipRatio,
      slipAngleRad: w.slipAngleRad,
      slipRatioLag: w.slipRatioLag,
      slipAngleLagRad: w.slipAngleLagRad,
      fxN: w.fxN,
      fyN: w.fyN,
      aligningTorqueNm: w.aligningTorqueNm,
      camberThrustN: w.camberThrustN,
      pneumaticTrailM: w.pneumaticTrailM,
      combinedSlipScale: w.combinedSlipScale,
      muEff: w.muEff,
      waterDepthM: w.waterDepthM,
      aquaplaningFactor: w.aquaplaningFactor,
      contactPoint: { ...w.contactPoint },
      contactNormal: { ...w.contactNormal },
    };
  };

  return {
    timeS,
    step,
    position: { ...body.position },
    velocity: { ...body.velocity },
    speedMs,
    speedKmh: speedMs * 3.6,
    orientation: { ...body.orientation },
    angularVelocityBody: { ...body.angularVelocityBody },
    pitchRad: euler.pitch,
    rollRad: euler.roll,
    yawRad: euler.yaw,
    pitchDeg: euler.pitch * RAD_TO_DEG,
    rollDeg: euler.roll * RAD_TO_DEG,
    yawDeg: euler.yaw * RAD_TO_DEG,
    accelWorld: { ...body.accelerationWorld },
    accelBody,
    gForceBody,
    wheels: {
      FL: snapshotWheel('FL'),
      FR: snapshotWheel('FR'),
      RL: snapshotWheel('RL'),
      RR: snapshotWheel('RR'),
    },
    chassisContacts: { ...chassisContacts },
    totalNormalForceN,
    totalComHeightM,
    frontWeightRatio,
    leftWeightRatio,
    energy,
    momentum,
    hasNaN,
  };
}

export class TelemetryRecorder {
  readonly frames: TelemetryFrame[] = [];

  record(frame: TelemetryFrame): void {
    this.frames.push(frame);
  }

  clear(): void {
    this.frames.length = 0;
  }

  toJSON(): string {
    return JSON.stringify(this.frames, null, 2);
  }

  toCSV(): string {
    const header = [
      'time_s',
      'step',
      'pos_x',
      'pos_y',
      'pos_z',
      'vel_x',
      'vel_y',
      'vel_z',
      'speed_kmh',
      'pitch_deg',
      'roll_deg',
      'yaw_deg',
      'g_x',
      'g_y',
      'g_z',
      'total_fz_n',
      'front_weight_ratio',
      'left_weight_ratio',
      'total_com_y',
      'total_energy_j',
      'chassis_contacts',
      'chassis_force_n',
      ...WHEEL_IDS.flatMap((id) => {
        const k = id.toLowerCase();
        return [
          `${k}_grounded`,
          `${k}_rays`,
          `${k}_fz_n`,
          `${k}_comp_m`,
          `${k}_tyre_def_m`,
          `${k}_spring_n`,
          `${k}_damper_n`,
          `${k}_bumpstop_n`,
          `${k}_arb_n`,
          `${k}_camber_deg`,
        ];
      }),
    ].join(',');

    const fmt = (n: number): string => n.toFixed(6);
    const rows = this.frames.map((f) =>
      [
        f.timeS.toFixed(4),
        String(f.step),
        fmt(f.position.x),
        fmt(f.position.y),
        fmt(f.position.z),
        fmt(f.velocity.x),
        fmt(f.velocity.y),
        fmt(f.velocity.z),
        fmt(f.speedKmh),
        fmt(f.pitchDeg),
        fmt(f.rollDeg),
        fmt(f.yawDeg),
        fmt(f.gForceBody.x),
        fmt(f.gForceBody.y),
        fmt(f.gForceBody.z),
        fmt(f.totalNormalForceN),
        fmt(f.frontWeightRatio),
        fmt(f.leftWeightRatio),
        fmt(f.totalComHeightM),
        fmt(f.energy.totalMechanicalEnergyJ),
        String(f.chassisContacts.activeContacts),
        fmt(f.chassisContacts.totalNormalForceN),
        ...WHEEL_IDS.flatMap((id) => {
          const w = f.wheels[id];
          return [
            w.grounded ? '1' : '0',
            String(w.activeRayCount),
            fmt(w.normalForceN),
            fmt(w.compressionM),
            fmt(w.tyreDeflectionM),
            fmt(w.springForceN),
            fmt(w.damperForceN),
            fmt(w.bumpStopForceN),
            fmt(w.arbForceN),
            fmt(w.camberRad * RAD_TO_DEG),
          ];
        }),
      ].join(','),
    );

    return [header, ...rows].join('\n') + '\n';
  }
}

export interface SvgSeries {
  label: string;
  color: string;
  values: readonly number[];
}

/** Generate a clean, standalone SVG line chart from recorded telemetry series. */
export function renderSvgTimeSeries(opts: {
  title: string;
  yLabel: string;
  times: readonly number[];
  series: readonly SvgSeries[];
  width?: number;
  height?: number;
}): string {
  const width = opts.width ?? 820;
  const height = opts.height ?? 320;
  const padL = 70;
  const padR = 24;
  const padT = 38;
  const padB = 48;
  const plotW = width - padL - padR;
  const plotH = height - padT - padB;

  const tMin = opts.times[0] ?? 0;
  const tMax = opts.times[opts.times.length - 1] ?? 1;
  const tSpan = Math.max(1e-9, tMax - tMin);

  let yMin = Number.POSITIVE_INFINITY;
  let yMax = Number.NEGATIVE_INFINITY;
  for (const s of opts.series) {
    for (const v of s.values) {
      if (v < yMin) yMin = v;
      if (v > yMax) yMax = v;
    }
  }
  if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) {
    yMin = 0;
    yMax = 1;
  }
  if (Math.abs(yMax - yMin) < 1e-6) {
    yMin -= 1;
    yMax += 1;
  } else {
    const margin = 0.08 * (yMax - yMin);
    yMin -= margin;
    yMax += margin;
  }
  const ySpan = yMax - yMin;

  const sx = (t: number): number => padL + ((t - tMin) / tSpan) * plotW;
  const sy = (v: number): number => padT + (1 - (v - yMin) / ySpan) * plotH;

  const escapeXml = (str: string): string =>
    str
      .replaceAll('&', '&amp;')
      .replaceAll('<', '&lt;')
      .replaceAll('>', '&gt;')
      .replaceAll('"', '&quot;');

  const gridLines: string[] = [];
  const yTicks = 5;
  for (let i = 0; i <= yTicks; i++) {
    const frac = i / yTicks;
    const val = yMin + frac * ySpan;
    const y = sy(val).toFixed(1);
    gridLines.push(
      `<line x1="${padL}" y1="${y}" x2="${width - padR}" y2="${y}" stroke="#2d3340" stroke-width="1"/>`,
    );
    gridLines.push(
      `<text x="${padL - 8}" y="${(Number(y) + 4).toFixed(1)}" text-anchor="end" fill="#9aa4b2" font-size="11" font-family="ui-monospace, monospace">${val.toFixed(Math.abs(ySpan) < 2 ? 3 : 1)}</text>`,
    );
  }
  const xTicks = 5;
  for (let i = 0; i <= xTicks; i++) {
    const frac = i / xTicks;
    const t = tMin + frac * tSpan;
    const x = sx(t).toFixed(1);
    gridLines.push(
      `<line x1="${x}" y1="${padT}" x2="${x}" y2="${padT + plotH}" stroke="#232833" stroke-width="1"/>`,
    );
    gridLines.push(
      `<text x="${x}" y="${padT + plotH + 18}" text-anchor="middle" fill="#9aa4b2" font-size="11" font-family="ui-monospace, monospace">${t.toFixed(2)}s</text>`,
    );
  }

  const paths = opts.series.map((s) => {
    const pts = opts.times
      .map((t, i) => {
        const v = s.values[i] ?? 0;
        return `${i === 0 ? 'M' : 'L'}${sx(t).toFixed(2)},${sy(v).toFixed(2)}`;
      })
      .join(' ');
    return `<path d="${pts}" fill="none" stroke="${s.color}" stroke-width="2" stroke-linejoin="round"/>`;
  });

  const legendItems = opts.series
    .map((s, i) => {
      const lx = padL + i * 145;
      const ly = height - 10;
      return `<rect x="${lx}" y="${ly - 8}" width="12" height="3" fill="${s.color}"/><text x="${lx + 17}" y="${ly - 3}" fill="#d6dce6" font-size="11" font-family="ui-sans-serif, system-ui, sans-serif">${escapeXml(s.label)}</text>`;
    })
    .join('');

  return [
    `<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height}" viewBox="0 0 ${width} ${height}">`,
    `<rect width="${width}" height="${height}" fill="#141820" rx="6"/>`,
    `<text x="${padL}" y="23" fill="#f0f4fa" font-size="14" font-weight="600" font-family="ui-sans-serif, system-ui, sans-serif">${escapeXml(opts.title)}</text>`,
    `<text x="${width - padR}" y="23" text-anchor="end" fill="#9aa4b2" font-size="11" font-family="ui-monospace, monospace">${escapeXml(opts.yLabel)}</text>`,
    ...gridLines,
    `<rect x="${padL}" y="${padT}" width="${plotW}" height="${plotH}" fill="none" stroke="#444d5e" stroke-width="1"/>`,
    ...paths,
    legendItems,
    `</svg>`,
  ].join('\n');
}

export interface SvgPanelSpec {
  yLabel: string;
  series: readonly SvgSeries[];
  vLines?: readonly { timeS: number; label: string; color: string }[];
}

/** Generate a stacked multi-panel SVG sharing a single aligned time axis. */
export function renderSvgMultiPanel(opts: {
  title: string;
  subtitle?: string;
  times: readonly number[];
  panels: readonly SvgPanelSpec[];
  width?: number;
  panelHeight?: number;
}): string {
  const width = opts.width ?? 880;
  const panelHeight = opts.panelHeight ?? 190;
  const headerH = opts.subtitle ? 52 : 34;
  const gap = 36;
  const padL = 74;
  const padR = 24;
  const padB = 34;
  const height = headerH + opts.panels.length * panelHeight + (opts.panels.length - 1) * gap + padB;
  const plotW = width - padL - padR;

  const tMin = opts.times[0] ?? 0;
  const tMax = opts.times[opts.times.length - 1] ?? 1;
  const tSpan = Math.max(1e-9, tMax - tMin);
  const sx = (t: number): number => padL + ((t - tMin) / tSpan) * plotW;

  const escapeXml = (str: string): string =>
    str
      .replaceAll('&', '&amp;')
      .replaceAll('<', '&lt;')
      .replaceAll('>', '&gt;')
      .replaceAll('"', '&quot;');

  const body: string[] = [
    `<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height}" viewBox="0 0 ${width} ${height}">`,
    `<rect width="${width}" height="${height}" fill="#141820" rx="6"/>`,
    `<text x="${padL}" y="22" fill="#f0f4fa" font-size="14" font-weight="600" font-family="ui-sans-serif, system-ui, sans-serif">${escapeXml(opts.title)}</text>`,
  ];
  if (opts.subtitle) {
    body.push(
      `<text x="${padL}" y="39" fill="#9aa4b2" font-size="11" font-family="ui-monospace, monospace">${escapeXml(opts.subtitle)}</text>`,
    );
  }

  opts.panels.forEach((panel, pIdx) => {
    const top = headerH + pIdx * (panelHeight + gap);
    let yMin = Number.POSITIVE_INFINITY;
    let yMax = Number.NEGATIVE_INFINITY;
    for (const s of panel.series) {
      for (const v of s.values) {
        if (v < yMin) yMin = v;
        if (v > yMax) yMax = v;
      }
    }
    if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) {
      yMin = 0;
      yMax = 1;
    }
    if (Math.abs(yMax - yMin) < 1e-6) {
      yMin -= 1;
      yMax += 1;
    } else {
      const m = 0.08 * (yMax - yMin);
      yMin -= m;
      yMax += m;
    }
    const ySpan = yMax - yMin;
    const sy = (v: number): number => top + (1 - (v - yMin) / ySpan) * panelHeight;

    body.push(
      `<text x="${padL}" y="${top - 6}" fill="#cfd6e2" font-size="11" font-weight="600" font-family="ui-monospace, monospace">${escapeXml(panel.yLabel)}</text>`,
    );

    const yTicks = 4;
    for (let i = 0; i <= yTicks; i++) {
      const val = yMin + (i / yTicks) * ySpan;
      const y = sy(val).toFixed(1);
      body.push(
        `<line x1="${padL}" y1="${y}" x2="${width - padR}" y2="${y}" stroke="#2d3340" stroke-width="1"/>`,
        `<text x="${padL - 8}" y="${(Number(y) + 4).toFixed(1)}" text-anchor="end" fill="#9aa4b2" font-size="10" font-family="ui-monospace, monospace">${val.toFixed(Math.abs(ySpan) < 5 ? 2 : 0)}</text>`,
      );
    }

    const xTicks = 6;
    for (let i = 0; i <= xTicks; i++) {
      const t = tMin + (i / xTicks) * tSpan;
      const x = sx(t).toFixed(1);
      body.push(
        `<line x1="${x}" y1="${top}" x2="${x}" y2="${top + panelHeight}" stroke="#232833" stroke-width="1"/>`,
      );
      if (pIdx === opts.panels.length - 1) {
        body.push(
          `<text x="${x}" y="${top + panelHeight + 16}" text-anchor="middle" fill="#9aa4b2" font-size="10" font-family="ui-monospace, monospace">${t.toFixed(2)}s</text>`,
        );
      }
    }

    if (panel.vLines) {
      for (const vl of panel.vLines) {
        if (vl.timeS < tMin || vl.timeS > tMax) continue;
        const x = sx(vl.timeS).toFixed(1);
        body.push(
          `<line x1="${x}" y1="${top}" x2="${x}" y2="${top + panelHeight}" stroke="${vl.color}" stroke-width="1" stroke-dasharray="4 3"/>`,
        );
      }
    }

    body.push(
      `<rect x="${padL}" y="${top}" width="${plotW}" height="${panelHeight}" fill="none" stroke="#444d5e" stroke-width="1"/>`,
    );

    for (const s of panel.series) {
      const pts = opts.times
        .map((t, i) => `${i === 0 ? 'M' : 'L'}${sx(t).toFixed(2)},${sy(s.values[i] ?? 0).toFixed(2)}`)
        .join(' ');
      body.push(
        `<path d="${pts}" fill="none" stroke="${s.color}" stroke-width="1.8" stroke-linejoin="round"/>`,
      );
    }

    let lx = padL + 160;
    for (const s of panel.series) {
      body.push(
        `<rect x="${lx}" y="${top - 13}" width="12" height="3" fill="${s.color}"/>`,
        `<text x="${lx + 16}" y="${top - 7}" fill="#d6dce6" font-size="10" font-family="ui-sans-serif, system-ui, sans-serif">${escapeXml(s.label)}</text>`,
      );
      lx += Math.max(92, s.label.length * 6.5 + 28);
    }
  });

  body.push(`</svg>`);
  return body.join('\n');
}
