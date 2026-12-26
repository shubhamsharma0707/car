# PROGRESS.md — Car Physics Engine (Steps 1–3)

Spec: `CAR_PHYSICS_BRAIN.md` (build order updated so still-air drag is in Step 3).  
Remote: `https://github.com/shubhamsharma0707/car.git`

## What's built

- **Step 1 — Rigid body, coupled suspension, telemetry**
  - Right-handed math (`x` left, `y` up, `z` forward, unit quaternion `(x, y, z, w)`).
  - Exact 6×6 coupled Newton-Euler solver (`src/core/coupled_solver.ts`) for sprung body + 4 sliding unsprung wheel masses (centripetal, Coriolis, dynamic inertia shift, perpendicular rail constraints). Airborne zero-g momentum drift halves cleanly with `dt` (`0.0044%` linear, `0.158%` angular at `1 ms`; `2.00×` halving at `0.5` and `0.25 ms`).
  - Suspension (`src/suspension/suspension.ts`): coil springs (compression only), separate bump/rebound dampers (semi-implicit), progressive quadratic bump stops, droop stops, front/rear ARBs, vertical tyre spring + rim stop, travel-dependent camber/toe/caster.
  - Ground providers (`src/surface/ground.ts`): `FlatGround`, `PlaneGround`, `HeightfieldGround`, cosine speed breaker, and `SteppedKerbGround` (exact ray-box + circle-vs-box wheel-disc contact).
  - Hunt-Crossley unilateral chassis corner contact (`k * pen * (1 - alpha * vn)`) with data-driven approach/departure angles (`14° / 15°`, `floorpanHalfLengthM: 1.3`).
  - Telemetry (`src/telemetry/telemetry.ts`): per-frame snapshots, energy/momentum audits, CSV/JSON export, dependency-free single & multi-panel SVG plots.
- **Step 2 — Tyres with combined slip & relaxation** (`src/tyre/tyre.ts`)
  - Pacejka Magic Formula (long `B=12, C=1.65, E=0.3`; lat `B=12, C=1.4, E=-0.2`), load-sensitive `μ_eff`, friction-ellipse combined slip (includes camber thrust inside ellipse), exponential relaxation lag (`σ = 0.35 / 0.40 m`), aligning torque `Mz = -trail·Fy` with slip-shrinking trail, overturning moment, speed-dependent rolling resistance (applied as wheel torque, no double-count), Ackermann steering (`35°` max, rate-limited), semi-implicit wheel spin.
- **Step 3 — Powertrain, brakes, aids, still-air drag, static hold**
  - Still-air drag (`src/aero/aero.ts`): `ρ = p/(287.05·T)`, `Cd = 0.32`, `A = 2.2 m²`.
  - Powertrain (`src/powertrain/powertrain.ts`): `260 Nm @ 4500 rpm`, `6800 rpm` redline, `I = 0.15 kg·m²`, `3.6/2.2/1.5/1.15/0.9/R 3.4`, final drive `3.7`, `85%` efficiency, RWD, open/LSD/locked diff, auto/manual shift with torque interruption, clutch, idle control, rev limiter, engine braking, stall.
  - Brakes & aids (`src/brakes/brakes.ts`): 65% front bias, rear handbrake, disc temperature/fade, switchable ABS, TC, ESC (preserved across `spawn()`).
  - Static-friction hold on slopes/parked; test wheel torque removed from normal simulation.
- **3D debug viewer** (`viewer/index.html`, `scripts/serve_viewer.mjs`): 12 replay scenarios + **Drive Live (WASD)** running compiled `dist/` ES modules at 1000 Hz on `http://127.0.0.1:4300` (auto-falls back to next free port).

## File layout

```text
config/                  # Data-driven JSON configs (simulation, reference_car, tyres, aero, powertrain, brakes, surfaces)
src/
  math/vec3_quat.ts      # Vec3 & Quat math (three.js right-handed conventions)
  config/types.ts        # Config interfaces, validators, Node JSON loaders
  core/types.ts          # Shared simulation, wheel, ground, telemetry types
  core/coupled_solver.ts # Exact 6x6 coupled chassis + 4 unsprung wheel solver
  rigid_body/rigid_body.ts # Force accumulator, Hunt-Crossley chassis contacts, RK4 gyro
  suspension/suspension.ts # Contacts, springs, dampers, bump/droop stops, ARB, alignment
  tyre/tyre.ts           # Magic Formula, combined slip, relaxation, Ackermann, spin
  aero/aero.ts           # Still-air drag (Step 3)
  powertrain/powertrain.ts # Engine, clutch, gearbox, differential
  brakes/brakes.ts       # Bias, handbrake, disc temp/fade, ABS, TC, ESC
  surface/ground.ts      # Flat, slope, heightfield, cosine bump, SteppedKerbGround
  telemetry/telemetry.ts # Snapshots, energy, momentum, CSV/JSON/SVG exporters
  simulation.ts          # Fixed-step (>= 500 Hz) deterministic engine
  index.ts               # Public exports
tests/                   # step1.test.ts (21), step2.test.ts (14), step3.test.ts (6)
scripts/                 # run_step1_telemetry.ts, run_step2_telemetry.ts, run_step3_section14.ts, serve_viewer.mjs
viewer/                  # Offline 3D viewer + replays/*.json
telemetry_out/           # Generated CSVs and SVG plots
```

## Install, build, test, run

Requires Node v22+/v24 (tested on Node v24.7.0 with `--experimental-strip-types`).

```bash
npm install
npm run typecheck         # tsc --noEmit
npm test                  # 41 unit & physics tests (steps 1–3)
npm run telemetry         # Regenerate Step 1 CSV/SVG + viewer replays
npm run telemetry:step2   # Regenerate Step 2 tyre CSV/SVG
npm run section14         # Run Section 14 acceptance tests + manoeuvres
npm run build             # Compile src/ -> dist/ ES modules for browser viewer
npm run viewer            # Start 3D viewer on http://127.0.0.1:4300
```

Live drive controls: `W/S` or `↑/↓` throttle/brake, `A/D` or `←/→` steer, `Space` handbrake, `Q/E` shift, `1/2/3` toggle ABS/TC/ESC, `R` reset.

## Test results (current commit)

- `tsc --noEmit`: **0 errors**
- `npm run build`: **0 errors** (verified `dist/simulation.js` runs in ESM)
- `npm test`: **41 / 41 passed** (21 Step 1, 14 Step 2, 6 Step 3)
- Step 1 highlights: static `2943.0 N/wheel` (neutral/no-pt), `0.25 m` drop monotonic energy loss (`8693 -> 6323 J`), `0.80 m` Hunt-Crossley drop `8.35 g` (`29,099 N` floorpan, `7,924 N` bump stop), speed breaker `5/9/20/36 km/h` = `1.22 / 1.41 / 1.99 / 2.77 g` (`0 N` chassis scrape), rigid kerb `minFL_nz = -0.450` (`4.000 -> 3.772 m/s`), `10%` slope no-tyres `0.976 m/s` (exact theory).
- Section 14 (`npm run section14`, exact Section 2 specs, no secret tuning):
  - `[FAIL]` 1. Static load per wheel (Gear 1, no brake): `2972.1 / 2972.1 / 2915.5 / 2915.5 N` (target `~2940 N`)
  - `[PASS]` 2. 0–100 km/h: `9.36 s` (target `7–10 s`)
  - `[PASS]` 3. 100–0 km/h w/ ABS: `42.73 m`, `3.10 s`, disc peak `61 °C` (target `37–45 m`)
  - `[PASS]` 4. Steady cornering: `curv=0.892 g`, `v·r/g=0.906 g`, `sens=0.936 g`, `lim=0.936 g` (target `0.85–1.0 g & <= lim`)
  - `[PASS]` 5. Top speed (still air): `217.5 km/h`, gear 5, `6009 rpm` (target `190–220 km/h`)
  - `[PASS]` 6. Coast from 100 km/h: `100.0 -> 87.23 km/h` in `10 s` (monotonic)
  - `[PASS]` 7. Parked 10% slope + HB: `v=3.71e-14 m/s`, `drift=4.33e-5 m`, `hold=true`
  - `[PASS]` 8. Overturned, any input: `wheelFz=0.0 N`, `x/z=0/0`

## Known failing test

- **Section 14 #1 (`Static load per wheel`)** fails when spawned in Gear 1 (auto mode) with no brake: `createInitialPowertrainState` initializes `clutchEngagement = 1`, so during the `~0.12 s` ramp down to `0`, idle engine torque nudges the car to `0.096 m/s`, creating a `0.009°` nose-down shift (`2972.1 / 2915.5 N`). In Neutral (`initialGear: 0`), loads are exact: `2943.0 / 2943.0 / 2943.0 / 2943.0 N`.

## Open issues & notes

- Chassis contact uses 12 convex points (roof + floorpan + raised bumpers) instead of full convex geometry / Rapier (scheduled for Step 6).
- Browser viewer does not yet expose a speed breaker/slope selector inside Live Drive mode (only flat proving ground + rigid kerb at `z = 18..28 m`).
- `telemetry_out/` currently has a couple of legacy CSVs from earlier naming (`06a_bump_9kmh.csv`, `06b_bump_36kmh.csv`) alongside the current `06a`–`06d` files.
- Physics values are starting estimates from `CAR_PHYSICS_BRAIN.md`, not measured vehicle/tyre data.
- `dist/config/types.js` is emitted during `npm run build` (contains `node:fs/promises`), though `dist/simulation.js` never imports it at runtime.
- `npm run viewer` uses port `4300` (with auto-fallback) because `4173–4175` were occupied by another project's Vite preview servers.

## Next tasks

1. Fix auto-mode standstill clutch initialization (`clutchEngagement = 0` at standstill with no throttle) so Section 14 #1 passes in Gear 1 as well.
2. **Step 4:** Multi-surface grip table (dry/wet asphalt, gravel, mud, snow, ice), ISO 8608 road roughness, wind/gusts/lift/downforce/slipstream, and standing water/aquaplaning.
3. **Step 5:** Tyre temperature, pressure, wear, flat spots, punctures/blowouts.
4. **Step 6:** Convex collisions / Rapier, damage, passengers/luggage/roof load/trailer.
5. **Step 7:** Web Worker physics separation, sound, haptics, camera feel.
6. **Step 8:** Visuals & UI (three.js).
