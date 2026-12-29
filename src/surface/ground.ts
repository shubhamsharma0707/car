import type { GroundHit, GroundProvider, WheelDiscContact } from '../core/types.ts';
import { addScaledVec3, dotVec3, lengthVec3, normalizeVec3, subVec3, vec3, type Vec3 } from '../math/vec3_quat.ts';

export const NO_HIT: GroundHit = {
  hit: false,
  point: vec3(0, 0, 0),
  normal: vec3(0, 1, 0),
  distance: Number.POSITIVE_INFINITY,
  surfaceId: '',
};

/**
 * Analytic heightfield ground provider with exact ray-surface intersection
 * (bracketed bisection after uniform march) so multi-ray wheel sweeps
 * accurately catch sharp kerbs, potholes, speed bumps, and slopes.
 */
export interface HeightSurfaceSpec {
  heightAt(x: number, z: number): number;
  normalAt?(x: number, z: number): Vec3;
  surfaceIdAt?(x: number, z: number): string;
  defaultSurfaceId?: string;
}

export class HeightfieldGround implements GroundProvider {
  private readonly spec: HeightSurfaceSpec;
  private readonly defaultSurfaceId: string;
  private readonly marchStepM: number;

  constructor(spec: HeightSurfaceSpec, defaultSurfaceId = 'dry_asphalt', marchStepM = 0.025) {
    this.spec = spec;
    this.defaultSurfaceId = spec.defaultSurfaceId ?? defaultSurfaceId;
    this.marchStepM = marchStepM;
  }

  heightAt(x: number, z: number): number {
    return this.spec.heightAt(x, z);
  }

  private sampleNormal(x: number, z: number): Vec3 {
    if (this.spec.normalAt) return normalizeVec3(this.spec.normalAt(x, z));
    const eps = 0.01;
    const dhdx = (this.spec.heightAt(x + eps, z) - this.spec.heightAt(x - eps, z)) / (2 * eps);
    const dhdz = (this.spec.heightAt(x, z + eps) - this.spec.heightAt(x, z - eps)) / (2 * eps);
    return normalizeVec3(vec3(-dhdx, 1, -dhdz));
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number): GroundHit {
    const dir = normalizeVec3(direction);
    const signedDist = (t: number): number => {
      const p = addScaledVec3(origin, dir, t);
      return p.y - this.spec.heightAt(p.x, p.z);
    };

    const d0 = signedDist(0);
    // Origin starts below ground: don't report a bogus inverted hit from beneath
    if (d0 < 0) return NO_HIT;

    let prevT = 0;
    let prevD = d0;
    const steps = Math.max(1, Math.ceil(maxDistance / this.marchStepM));
    const step = maxDistance / steps;

    for (let i = 1; i <= steps; i++) {
      const t = i * step;
      const d = signedDist(t);
      if (d <= 0) {
        // Bisect [prevT, t] for sub-millimeter hit accuracy
        let lo = prevT;
        let hi = t;
        for (let iter = 0; iter < 16; iter++) {
          const mid = 0.5 * (lo + hi);
          if (signedDist(mid) <= 0) {
            hi = mid;
          } else {
            lo = mid;
          }
        }
        const hitT = 0.5 * (lo + hi);
        const point = addScaledVec3(origin, dir, hitT);
        const normal = this.sampleNormal(point.x, point.z);
        const surfaceId = this.spec.surfaceIdAt
          ? this.spec.surfaceIdAt(point.x, point.z)
          : this.defaultSurfaceId;
        return { hit: true, point, normal, distance: hitT, surfaceId };
      }
      prevT = t;
      prevD = d;
    }

    // Check if ray ends right on surface (floating point edge)
    if (Math.abs(prevD) <= 1e-9) {
      const point = addScaledVec3(origin, dir, maxDistance);
      return {
        hit: true,
        point,
        normal: this.sampleNormal(point.x, point.z),
        distance: maxDistance,
        surfaceId: this.spec.surfaceIdAt
          ? this.spec.surfaceIdAt(point.x, point.z)
          : this.defaultSurfaceId,
      };
    }

    return NO_HIT;
  }
}

/** Exact analytical flat horizontal plane y = planeY. */
export class FlatGround implements GroundProvider {
  readonly planeY: number;
  readonly surfaceId: string;

  constructor(planeY = 0, surfaceId = 'dry_asphalt') {
    this.planeY = planeY;
    this.surfaceId = surfaceId;
  }

  heightAt(_x: number, _z: number): number {
    return this.planeY;
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number): GroundHit {
    const dir = normalizeVec3(direction);
    // Reject rays pointing upward or parallel, or origins below the plane
    if (origin.y < this.planeY || dir.y >= -1e-9) return NO_HIT;
    const t = (this.planeY - origin.y) / dir.y;
    if (t < 0 || t > maxDistance) return NO_HIT;
    const point = addScaledVec3(origin, dir, t);
    return {
      hit: true,
      point,
      normal: vec3(0, 1, 0),
      distance: t,
      surfaceId: this.surfaceId,
    };
  }
}

/** Exact analytical constant-gradient slope rising in +z (or arbitrary direction). */
export class PlaneGround implements GroundProvider {
  readonly point: Vec3;
  readonly normal: Vec3;
  readonly surfaceId: string;

  constructor(point: Vec3, normal: Vec3, surfaceId = 'dry_asphalt') {
    this.point = point;
    this.normal = normalizeVec3(normal);
    this.surfaceId = surfaceId;
  }

  /** Create a slope rising along +z with grade rise/run (e.g. 0.10 for 10% grade). */
  static fromGrade(grade: number, surfaceId = 'dry_asphalt'): PlaneGround {
    const normal = normalizeVec3(vec3(0, 1, -grade));
    return new PlaneGround(vec3(0, 0, 0), normal, surfaceId);
  }

  heightAt(x: number, z: number): number {
    // dot((x, y, z) - point, normal) = 0
    return (
      this.point.y -
      (this.normal.x * (x - this.point.x) + this.normal.z * (z - this.point.z)) / this.normal.y
    );
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number): GroundHit {
    const dir = normalizeVec3(direction);
    const heightAbove = dotVec3(
      { x: origin.x - this.point.x, y: origin.y - this.point.y, z: origin.z - this.point.z },
      this.normal,
    );
    const denom = dotVec3(dir, this.normal);
    if (heightAbove < 0 || denom >= -1e-9) return NO_HIT;
    const t = -heightAbove / denom;
    if (t < 0 || t > maxDistance) return NO_HIT;
    const hitPoint = addScaledVec3(origin, dir, t);
    return {
      hit: true,
      point: hitPoint,
      normal: this.normal,
      distance: t,
      surfaceId: this.surfaceId,
    };
  }
}

/**
 * Real rigid axis-aligned box kerb resting on a flat base plane (y = baseY).
 * Uses exact slab ray-box intersection (true vertical front/back/side face normals)
 * and exact circle-vs-box wheel-disc contact (smooth corner normal sweep, zero
 * finite-difference heightfield smoothing).
 */
export class SteppedKerbGround implements GroundProvider {
  readonly baseY: number;
  readonly xMin: number;
  readonly xMax: number;
  readonly zStart: number;
  readonly zEnd: number;
  readonly heightM: number;
  readonly surfaceId: string;

  constructor(opts: {
    baseY?: number;
    xMin: number;
    xMax: number;
    zStart: number;
    zEnd: number;
    heightM: number;
    surfaceId?: string;
  }) {
    this.baseY = opts.baseY ?? 0;
    this.xMin = opts.xMin;
    this.xMax = opts.xMax;
    this.zStart = opts.zStart;
    this.zEnd = opts.zEnd;
    this.heightM = opts.heightM;
    this.surfaceId = opts.surfaceId ?? 'dry_asphalt';
  }

  get topY(): number {
    return this.baseY + this.heightM;
  }

  heightAt(x: number, z: number): number {
    if (x >= this.xMin && x <= this.xMax && z >= this.zStart && z <= this.zEnd) {
      return this.topY;
    }
    return this.baseY;
  }

  private raycastBox(origin: Vec3, dir: Vec3, maxDistance: number): GroundHit {
    const mins = [this.xMin, this.baseY, this.zStart] as const;
    const maxs = [this.xMax, this.topY, this.zEnd] as const;
    const orig = [origin.x, origin.y, origin.z] as const;
    const d = [dir.x, dir.y, dir.z] as const;

    let tMin = 0;
    let tMax = maxDistance;
    let hitNormal = vec3(0, 1, 0);

    for (let axis = 0; axis < 3; axis++) {
      const o = orig[axis]!;
      const da = d[axis]!;
      const lo = mins[axis]!;
      const hi = maxs[axis]!;
      if (Math.abs(da) < 1e-12) {
        if (o < lo || o > hi) return NO_HIT;
      } else {
        const inv = 1 / da;
        let t1 = (lo - o) * inv;
        let t2 = (hi - o) * inv;
        let nSign = -1;
        if (t1 > t2) {
          const tmp = t1;
          t1 = t2;
          t2 = tmp;
          nSign = 1;
        }
        if (t1 > tMin) {
          tMin = t1;
          hitNormal =
            axis === 0
              ? vec3(nSign, 0, 0)
              : axis === 1
                ? vec3(0, nSign, 0)
                : vec3(0, 0, nSign);
        }
        tMax = Math.min(tMax, t2);
        if (tMin > tMax) return NO_HIT;
      }
    }

    if (tMin <= 0 || tMin > maxDistance) return NO_HIT;
    return {
      hit: true,
      point: addScaledVec3(origin, dir, tMin),
      normal: hitNormal,
      distance: tMin,
      surfaceId: this.surfaceId,
    };
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number): GroundHit {
    const dir = normalizeVec3(direction);
    let best: GroundHit = NO_HIT;

    // Flat base plane
    if (origin.y >= this.baseY && dir.y < -1e-9) {
      const t = (this.baseY - origin.y) / dir.y;
      if (t >= 0 && t <= maxDistance) {
        best = {
          hit: true,
          point: addScaledVec3(origin, dir, t),
          normal: vec3(0, 1, 0),
          distance: t,
          surfaceId: this.surfaceId,
        };
      }
    }

    // Crisp box kerb
    const boxHit = this.raycastBox(origin, dir, Math.min(maxDistance, best.distance));
    if (boxHit.hit && boxHit.distance < best.distance) {
      best = boxHit;
    }

    return best;
  }

  /**
   * Exact analytical contact between the tyre cylinder (width 2*halfWidthM,
   * radius radiusM) and the flat base plane + crisp box kerb.
   * Only accepts contacts in the wheel's lower hemisphere so overturned wheels
   * always report no contact.
   */
  discContact(
    hubWorld: Vec3,
    leftAxis: Vec3,
    upAxis: Vec3,
    _forwardAxis: Vec3,
    radiusM: number,
    halfWidthM: number,
  ): WheelDiscContact {
    const contacts: Array<{ pen: number; point: Vec3; normal: Vec3 }> = [];

    // 1. Flat base plane contact (only if lower hemisphere reaches it)
    const planePen = radiusM - (hubWorld.y - this.baseY);
    if (planePen > 0 && upAxis.y > 0.05) {
      const cp = vec3(hubWorld.x, this.baseY, hubWorld.z);
      if (dotVec3(subVec3(cp, hubWorld), upAxis) < 0) {
        contacts.push({ pen: planePen, point: cp, normal: vec3(0, 1, 0) });
      }
    }

    // 2. Crisp box kerb contact (sample tyre width endpoints + center in x)
    const xSamples = [
      hubWorld.x - halfWidthM * Math.abs(leftAxis.x),
      hubWorld.x,
      hubWorld.x + halfWidthM * Math.abs(leftAxis.x),
    ];
    let bestBoxPen = 0;
    let bestBoxPt: Vec3 | null = null;
    let bestBoxN: Vec3 | null = null;

    for (const xs of xSamples) {
      // Closest point on the kerb box to (xs, hubWorld.y, hubWorld.z)
      const cx = Math.max(this.xMin, Math.min(this.xMax, xs));
      const cy = Math.max(this.baseY, Math.min(this.topY, hubWorld.y));
      const cz = Math.max(this.zStart, Math.min(this.zEnd, hubWorld.z));

      const dx = xs - cx;
      const dy = hubWorld.y - cy;
      const dz = hubWorld.z - cz;
      const dist = Math.sqrt(dx * dx + dy * dy + dz * dz);

      if (dist >= radiusM) continue;

      let normal: Vec3;
      let pen: number;
      if (dist > 1e-9) {
        normal = vec3(dx / dist, dy / dist, dz / dist);
        pen = radiusM - dist;
      } else {
        // Hub center is strictly inside the box — push out nearest face
        const dTop = this.topY - hubWorld.y;
        const dFront = hubWorld.z - this.zStart;
        const dBack = this.zEnd - hubWorld.z;
        const dLeft = this.xMax - xs;
        const dRight = xs - this.xMin;
        const m = Math.min(dTop, dFront, dBack, dLeft, dRight);
        if (m === dTop) {
          normal = vec3(0, 1, 0);
        } else if (m === dFront) {
          normal = vec3(0, 0, -1);
        } else if (m === dBack) {
          normal = vec3(0, 0, 1);
        } else if (m === dLeft) {
          normal = vec3(1, 0, 0);
        } else {
          normal = vec3(-1, 0, 0);
        }
        pen = radiusM + m;
      }

      const cp = vec3(cx, cy, cz);
      // Reject upper-hemisphere contacts (overturned wheel)
      if (dotVec3(subVec3(cp, hubWorld), upAxis) >= 0) continue;

      if (pen > bestBoxPen) {
        bestBoxPen = pen;
        bestBoxPt = cp;
        bestBoxN = normal;
      }
    }

    if (bestBoxPen > 0 && bestBoxPt && bestBoxN) {
      contacts.push({ pen: bestBoxPen, point: bestBoxPt, normal: bestBoxN });
    }

    if (contacts.length === 0) {
      return {
        grounded: false,
        penetrationM: 0,
        contactPoint: vec3(0, 0, 0),
        contactNormal: vec3(0, 1, 0),
        surfaceId: '',
        activeRayCount: 0,
      };
    }

    // Aggregate contact normal weighted by penetration, keep max penetration
    let maxPen = 0;
    let wSum = 0;
    let px = 0;
    let py = 0;
    let pz = 0;
    let nx = 0;
    let ny = 0;
    let nz = 0;
    for (const c of contacts) {
      if (c.pen > maxPen) maxPen = c.pen;
      wSum += c.pen;
      px += c.point.x * c.pen;
      py += c.point.y * c.pen;
      pz += c.point.z * c.pen;
      nx += c.normal.x * c.pen;
      ny += c.normal.y * c.pen;
      nz += c.normal.z * c.pen;
    }
    const invW = 1 / wSum;
    const avgN = normalizeVec3(vec3(nx, ny, nz));
    return {
      grounded: true,
      penetrationM: maxPen,
      contactPoint: vec3(px * invW, py * invW, pz * invW),
      contactNormal: lengthVec3(avgN) > 0.5 ? avgN : contacts[0]!.normal,
      surfaceId: this.surfaceId,
      activeRayCount: contacts.length,
    };
  }
}

/** Convenience factory returning a real rigid-geometry SteppedKerbGround. */
export function createKerbGround(opts: {
  xMin: number;
  xMax: number;
  zStart: number;
  zEnd: number;
  heightM: number;
  surfaceId?: string;
}): SteppedKerbGround {
  return new SteppedKerbGround(opts);
}

export interface SurfaceZone {
  xMin: number;
  xMax: number;
  zMin: number;
  zMax: number;
  surfaceId: string;
  waterDepthM?: number;
}

/**
 * Wraps any GroundProvider with rectangular per-(x, z) surface & standing-water zones.
 * Later zones in the array take precedence. Each wheel samples its own contact point,
 * so split-grip and single-wheel puddle/aquaplaning emerge automatically.
 */
export class SurfaceZoneGround implements GroundProvider {
  readonly base: GroundProvider;
  readonly zones: readonly SurfaceZone[];

  constructor(base: GroundProvider, zones: readonly SurfaceZone[]) {
    this.base = base;
    this.zones = zones;
  }

  private lookupZone(x: number, z: number): SurfaceZone | undefined {
    for (let i = this.zones.length - 1; i >= 0; i--) {
      const zn = this.zones[i]!;
      if (x >= zn.xMin && x <= zn.xMax && z >= zn.zMin && z <= zn.zMax) {
        return zn;
      }
    }
    return undefined;
  }

  surfaceIdAt(x: number, z: number, fallback: string): string {
    return this.lookupZone(x, z)?.surfaceId ?? fallback;
  }

  waterDepthAt(x: number, z: number): number | undefined {
    return this.lookupZone(x, z)?.waterDepthM;
  }

  heightAt(x: number, z: number): number {
    return this.base.heightAt(x, z);
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number): GroundHit {
    const hit = this.base.raycast(origin, direction, maxDistance);
    if (!hit.hit) return hit;
    const zn = this.lookupZone(hit.point.x, hit.point.z);
    if (!zn) return hit;
    return { ...hit, surfaceId: zn.surfaceId };
  }

  discContact(
    hubWorld: Vec3,
    leftAxis: Vec3,
    upAxis: Vec3,
    forwardAxis: Vec3,
    radiusM: number,
    halfWidthM: number,
  ): WheelDiscContact | null {
    if (!this.base.discContact) return null;
    const c = this.base.discContact(hubWorld, leftAxis, upAxis, forwardAxis, radiusM, halfWidthM);
    if (!c || !c.grounded) return c;
    const zn = this.lookupZone(c.contactPoint.x, c.contactPoint.z);
    if (!zn) return c;
    return { ...c, surfaceId: zn.surfaceId };
  }
}

/** Flat ground with a smooth cosine speed breaker spanning all x between zStart and zEnd. */
export function createSpeedBreakerGround(opts: {
  zStart: number;
  lengthM: number;
  heightM: number;
  surfaceId?: string;
}): HeightfieldGround {
  const surfaceId = opts.surfaceId ?? 'dry_asphalt';
  return new HeightfieldGround(
    {
      defaultSurfaceId: surfaceId,
      heightAt(_x: number, z: number): number {
        if (z <= opts.zStart || z >= opts.zStart + opts.lengthM) return 0;
        const u = (z - opts.zStart) / opts.lengthM;
        return 0.5 * opts.heightM * (1 - Math.cos(2 * Math.PI * u));
      },
      normalAt(_x: number, z: number): Vec3 {
        if (z <= opts.zStart || z >= opts.zStart + opts.lengthM) return vec3(0, 1, 0);
        const u = (z - opts.zStart) / opts.lengthM;
        const dhdz = (opts.heightM * Math.PI / opts.lengthM) * Math.sin(2 * Math.PI * u);
        return normalizeVec3(vec3(0, 1, -dhdz));
      },
    },
    surfaceId,
    0.015,
  );
}
