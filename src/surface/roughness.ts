import type { GroundHit, GroundProvider } from '../core/types.ts';
import { addScaledVec3, normalizeVec3, vec3, type Vec3 } from '../math/vec3_quat.ts';
import { NO_HIT } from './ground.ts';

export type Iso8608Class = 'A' | 'B' | 'C' | 'D';

/** ISO 8608 Gd(n0) values in m^3 at n0 = 0.1 cycles/m (CAR_PHYSICS_BRAIN.md Section 10). */
export const ISO_8608_GD_N0_M3: Readonly<Record<Iso8608Class, number>> = {
  A: 16e-6,
  B: 64e-6,
  C: 256e-6,
  D: 1024e-6,
};

export const ISO_8608_N0_CYCLES_PER_M = 0.1;

/** Deterministic Mulberry32 PRNG for repeatable road profiles and replays. */
export function createSeededRng(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export interface Iso8608Options {
  roadClass: Iso8608Class;
  seed: number;
  surfaceId?: string;
  /** Minimum spatial frequency (cycles/m), default 0.02 (50 m wavelength). */
  nMin?: number;
  /** Maximum spatial frequency (cycles/m), default 1.5 (0.67 m wavelength). */
  nMax?: number;
  /** Number of log-spaced harmonic components, default 48. */
  numHarmonics?: number;
  /** Spatial frequency threshold below which left/right tracks are correlated (cycles/m). */
  correlationCutoffCyclesPerM?: number;
  /** Track half-width used to blend left/right tracks across x (m). */
  trackHalfWidthM?: number;
  /** Length of precomputed fast LUT along z (m), default 200 (wrapped smoothly outside). */
  lutLengthM?: number;
  /** Spatial sample step for fast LUT (m), default 0.05. */
  lutStepM?: number;
  /** Optional active z range (smoothly blended in/out over blendLengthM). */
  zStart?: number;
  zEnd?: number;
  blendLengthM?: number;
  /** Optional active x range. */
  xMin?: number;
  xMax?: number;
}

/**
 * ISO 8608 road roughness profile ground generator:
 *   Gd(n) = Gd(n0) * (n / n0)^(-2), n0 = 0.1 cycles/m
 * Fixed deterministic seed ensures repeatable profiles and replays.
 * Left (+x) and right (-x) tracks correlate at long wavelengths only:
 *   expected correlation r(n) = exp(-n / correlationCutoffCyclesPerM).
 * Precomputed into O(1) Float64Array lookup tables for real-time 1000 Hz raycasting.
 */
export class Iso8608RoadGround implements GroundProvider {
  readonly roadClass: Iso8608Class;
  readonly seed: number;
  readonly surfaceId: string;
  private readonly trackHalfWidthM: number;
  private readonly lutStepM: number;
  private readonly lutCount: number;
  private readonly lutLeft: Float64Array;
  private readonly lutRight: Float64Array;
  private readonly zStart: number | undefined;
  private readonly zEnd: number | undefined;
  private readonly blendLengthM: number;
  private readonly xMin: number | undefined;
  private readonly xMax: number | undefined;

  constructor(opts: Iso8608Options) {
    this.roadClass = opts.roadClass;
    this.seed = opts.seed;
    this.surfaceId = opts.surfaceId ?? 'dry_asphalt';
    this.trackHalfWidthM = opts.trackHalfWidthM ?? 0.8;
    this.zStart = opts.zStart;
    this.zEnd = opts.zEnd;
    this.blendLengthM = opts.blendLengthM ?? 2.0;
    this.xMin = opts.xMin;
    this.xMax = opts.xMax;

    const rng = createSeededRng(opts.seed);
    const nMin = opts.nMin ?? 0.02;
    const nMax = opts.nMax ?? 1.5;
    const count = opts.numHarmonics ?? 48;
    const gdN0 = ISO_8608_GD_N0_M3[opts.roadClass];
    const cutoff = opts.correlationCutoffCyclesPerM ?? 0.25;

    const logMin = Math.log(nMin);
    const logMax = Math.log(nMax);
    const dLog = (logMax - logMin) / count;

    const omegas = new Float64Array(count);
    const amps = new Float64Array(count);
    const phiC = new Float64Array(count);
    const phiL = new Float64Array(count);
    const phiR = new Float64Array(count);
    const cohArr = new Float64Array(count);
    const indArr = new Float64Array(count);

    for (let i = 0; i < count; i++) {
      const n0 = Math.exp(logMin + i * dLog);
      const n1 = Math.exp(logMin + (i + 1) * dLog);
      const n = 0.5 * (n0 + n1);
      const dn = n1 - n0;
      const gd = gdN0 * Math.pow(n / ISO_8608_N0_CYCLES_PER_M, -2);
      // Set coherence amplitude = sqrt(r(n)) so track correlation r(n) = exp(-n / cutoff)
      const rTarget = Math.exp(-n / cutoff);
      const coh = Math.sqrt(rTarget);
      omegas[i] = 2 * Math.PI * n;
      amps[i] = Math.sqrt(2 * gd * dn);
      phiC[i] = rng() * 2 * Math.PI;
      phiL[i] = rng() * 2 * Math.PI;
      phiR[i] = rng() * 2 * Math.PI;
      cohArr[i] = coh;
      indArr[i] = Math.sqrt(Math.max(0, 1 - rTarget));
    }

    // Precompute fast LUT for left & right tracks
    const lutLen = opts.lutLengthM ?? 200;
    this.lutStepM = opts.lutStepM ?? 0.05;
    this.lutCount = Math.max(4, Math.ceil(lutLen / this.lutStepM) + 1);
    this.lutLeft = new Float64Array(this.lutCount);
    this.lutRight = new Float64Array(this.lutCount);

    for (let k = 0; k < this.lutCount; k++) {
      const z = k * this.lutStepM;
      let hL = 0;
      let hR = 0;
      for (let i = 0; i < count; i++) {
        const w = omegas[i]!;
        const a = amps[i]!;
        const coh = cohArr[i]!;
        const ind = indArr[i]!;
        const sC = Math.sin(w * z + phiC[i]!);
        hL += a * (coh * sC + ind * Math.sin(w * z + phiL[i]!));
        hR += a * (coh * sC + ind * Math.sin(w * z + phiR[i]!));
      }
      this.lutLeft[k] = hL;
      this.lutRight[k] = hR;
    }
  }

  private envelope(x: number, z: number): number {
    if (this.xMin !== undefined && x < this.xMin) return 0;
    if (this.xMax !== undefined && x > this.xMax) return 0;
    let env = 1;
    if (this.zStart !== undefined) {
      if (z <= this.zStart) return 0;
      if (z < this.zStart + this.blendLengthM) {
        const u = (z - this.zStart) / this.blendLengthM;
        env *= 0.5 * (1 - Math.cos(Math.PI * u));
      }
    }
    if (this.zEnd !== undefined) {
      if (z >= this.zEnd) return 0;
      if (z > this.zEnd - this.blendLengthM) {
        const u = (this.zEnd - z) / this.blendLengthM;
        env *= 0.5 * (1 - Math.cos(Math.PI * u));
      }
    }
    return env;
  }

  private sampleLut(lut: Float64Array, z: number): number {
    const maxIdx = this.lutCount - 1;
    const span = maxIdx * this.lutStepM;
    let zMod = z % span;
    if (zMod < 0) zMod += span;
    const f = zMod / this.lutStepM;
    const i0 = Math.floor(f);
    const i1 = i0 < maxIdx ? i0 + 1 : 0;
    const t = f - i0;
    return lut[i0]! + (lut[i1]! - lut[i0]!) * t;
  }

  heightAt(x: number, z: number): number {
    const env = this.envelope(x, z);
    if (env <= 0) return 0;
    const wL = Math.max(0, Math.min(1, 0.5 + 0.5 * (x / this.trackHalfWidthM)));
    const hL = this.sampleLut(this.lutLeft, z);
    const hR = this.sampleLut(this.lutRight, z);
    return env * (wL * hL + (1 - wL) * hR);
  }

  normalAt(x: number, z: number): Vec3 {
    const env = this.envelope(x, z);
    if (env <= 0) return vec3(0, 1, 0);
    const eps = 0.05;
    const dhdx = (this.heightAt(x + eps, z) - this.heightAt(x - eps, z)) / (2 * eps);
    const dhdz = (this.heightAt(x, z + eps) - this.heightAt(x, z - eps)) / (2 * eps);
    return normalizeVec3(vec3(-dhdx, 1, -dhdz));
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number): GroundHit {
    const dir = normalizeVec3(direction);
    // Fast path for nearly-vertical suspension rays (exact height lookup in O(1))
    if (Math.abs(dir.x) < 0.05 && Math.abs(dir.z) < 0.05 && dir.y < -0.5) {
      const hy = this.heightAt(origin.x, origin.z);
      if (origin.y < hy) return NO_HIT;
      const t = (origin.y - hy) / -dir.y;
      if (t > maxDistance) return NO_HIT;
      return {
        hit: true,
        point: vec3(origin.x + dir.x * t, hy, origin.z + dir.z * t),
        normal: this.normalAt(origin.x, origin.z),
        distance: t,
        surfaceId: this.surfaceId,
      };
    }
    const signedDist = (t: number): number => {
      const p = addScaledVec3(origin, dir, t);
      return p.y - this.heightAt(p.x, p.z);
    };
    const d0 = signedDist(0);
    if (d0 < 0) return NO_HIT;

    const marchStep = 0.05;
    const steps = Math.max(1, Math.ceil(maxDistance / marchStep));
    const step = maxDistance / steps;
    let prevT = 0;

    for (let i = 1; i <= steps; i++) {
      const t = i * step;
      if (signedDist(t) <= 0) {
        let lo = prevT;
        let hi = t;
        for (let iter = 0; iter < 8; iter++) {
          const mid = 0.5 * (lo + hi);
          if (signedDist(mid) <= 0) hi = mid;
          else lo = mid;
        }
        const hitT = 0.5 * (lo + hi);
        const point = addScaledVec3(origin, dir, hitT);
        return {
          hit: true,
          point,
          normal: this.normalAt(point.x, point.z),
          distance: hitT,
          surfaceId: this.surfaceId,
        };
      }
      prevT = t;
    }
    return NO_HIT;
  }
}
