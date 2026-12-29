# PROGRESS.md — Car Physics Engine (Steps 1–4)

Spec: `CAR_PHYSICS_BRAIN.md` (build order updated so still-air drag is in Step 3).  
Remote: `https://github.com/shubhamsharma0707/car.git`

## What's built

- **Step 1 — Rigid body, coupled suspension, telemetry**
  - Right-handed math (`x` left, `y` up, `z` forward, unit quaternion `(x, y, z, w)`).
  - Exact 6×6 coupled Newton-Euler solver (`src/core/coupled_solver.ts`) for sprung body + 4 sliding unsprung wheel masses. Airborne momentum drift halves `2.00×` cleanly with `dt` (`0.0044%` linear, `0.158%` angular at `1 ms`).
  - Suspension (`src/suspension/suspension.ts`): coil springs, separate bump/rebound dampers, progressive bump stops, droop stops, ARBs, vertical tyre spring + rim stop, travel-dependent camber/toe/caster.
  - Hunt-Crossley chassis contacts (`k * pen * (1 - alpha * vn)`) with `14° / 15°` approach/departure angles (`floorpanHalfLengthM: 1.3`).
- **Step 2 — Tyres with combined slip & relaxation** (`src/tyre/tyre.ts`)
  - Pacejka Magic Formula, load-sensitive `μ_eff`, friction ellipse (camber thrust inside ellipse), exponential relaxation lag, aligning torque `Mz = -trail·Fy`, overturning moment, rolling resistance (no double-count), Ackermann steering, semi-implicit wheel spin.
- **Step 3 — Powertrain, brakes, aids, still-air drag, static hold**
  - Powertrain (`src/powertrain/powertrain.ts`): `260 Nm @ 4500 rpm`, `6800 rpm` redline, `3.6/2.2/1.5/1.15/0.9/R 3.4`, final drive `3.7`, `85%` efficiency, RWD, open/LSD/locked diff, auto/manual shifts, clutch, idle control, rev limiter, engine braking, stall. Auto standstill clutch starts at `0` (`1` on rolling spawn).
  - Brakes & aids (`src/brakes/brakes.ts`): 65% front bias, rear handbrake, disc temp/fade, switchable ABS/TC/ESC (preserved across `spawn()`), static-friction slope hold. Test wheel torques removed from normal simulation.
- **Step 4 — Surfaces, roughness, wind, water**
  - Multi-surface table (`config/surfaces.json`): `dry_asphalt`, `wet_asphalt`, `gravel`, `mud`, `loose_snow`, `ice`, `painted_line_wet`, `oil`. Per-wheel sampling via `SurfaceZoneGround` (`src/surface/ground.ts`). Speed-sensitive wet grip decay, gravel/snow large-slip pile-up bonus, ploughing drag.
  - ISO 8608 road roughness (`src/surface/roughness.ts`): seeded deterministic Mulberry32 PRNG, classes A–D (`16/64/256/1024 × 10⁻⁶ m³`), O(1) LUT, long-wavelength left/right track coherence (`r(n) = exp(-n / 0.25)`).
  - Wind & gusts (`src/aero/aero.ts`, `config/aero.json`): `v_rel = v_car - v_wind`, steady wind + raised-cosine gusts, side force & yaw moment at centre of pressure, exposure multiplier (shelter/bridge), optional axle lift/downforce (`0` default).
  - Water & aquaplaning (`src/weather/weather.ts`, `config/weather.json`): Horne's `v = 6.35√p(kPa)` (`~94.2 km/h` @ `220 kPa`), tread depth, water depth, tyre width, load, macrotexture drainage, progressive smoothstep fade, hydrodynamic drag.
- **3D debug viewer** (`viewer/index.html`, `scripts/serve_viewer.mjs`, port `4300` w/ fallback): 12 replays + **Drive Live (WASD)** with rigid kerb (`z=18`), gravel (`z=30`), split-grip ice (`z=45`), mud (`z=85`), 8 mm water puddle (`z=120`), toggles for crosswind (`G`), ISO-C rough road (`V`), worn tyres (`T`), ABS/TC/ESC (`1/2/3`), and on-screen surface/wind/water label.

## Commands

```bash
npm install
npm run typecheck         # tsc --noEmit
npm test                  # 60 unit & physics tests (Steps 1–4)
npm run build             # Compile src/ -> dist/ ES modules for browser viewer
npm run section14         # 9/9 Section 14 acceptance tests + manoeuvres
npm run telemetry         # Regenerate Step 1 CSV/SVG + viewer replays
npm run telemetry:step2   # Regenerate Step 2 tyre CSV/SVG
npm run viewer            # Start 3D viewer on http://127.0.0.1:4300
```

Live controls: `W/S` or `↑/↓` throttle/brake, `A/D` or `←/→` steer, `Space` HB, `Q/E` shift, `1/2/3` ABS/TC/ESC, `G` crosswind, `V` ISO-C road, `T` worn tyres (`1.4 mm`), `R` reset.

## Test & benchmark results

- `tsc --noEmit`: **0 errors** · `npm run build`: **0 errors**
- `npm test`: **60 / 60 passed** (21 Step 1, 14 Step 2, 9 Step 3 incl. ABS/TC/ESC ON/OFF, 16 Step 4: surfaces/split-ice, ISO 8608 repeatability + 30/90 km/h, wind/gust @ 100 km/h, aquaplaning new vs worn)
- `npm run section14` (dry, smooth, no-wind — unchanged bit-for-bit):
  - `[PASS]` 1a. Static load (G1+brk): `2943.0 × 4 N` (`hold=true`)
  - `[PASS]` 1b. Static load (Neutral): `2943.0 × 4 N` (`pitch=0.000°`)
  - `[PASS]` 2. 0–100 km/h: `9.37 s` · 3. 100–0 ABS: `42.73 m`
  - `[PASS]` 4. Steady cornering: `curv=0.892 g | v·r/g=0.906 g | lim=0.936 g`
  - `[PASS]` 5. Top speed: `217.5 km/h` · 6. Coast 100: `-> 87.23 km/h` in `10 s`
  - `[PASS]` 7. Parked 10% slope + HB: `v=3.71e-14 m/s` · 8. Overturned: `0.0 N`
- Step 3 benchmark (`50k` steps @ 1000 Hz, dry/smooth/no-wind):
  - **Before Step 4:** `9.29 µs/step` pure · `9.95 µs/step` w/ 100 Hz telemetry
  - **After Step 4:** `9.58 µs/step` pure · `9.88 µs/step` w/ 100 Hz telemetry (`~101×` RT)

## Open issues & notes

- Chassis contact still uses 12 convex points (full convex/Rapier comes in Step 6).
- Slipstream behind trucks is deferred until traffic/other vehicles exist.
- Values are starting estimates from `CAR_PHYSICS_BRAIN.md`, not measured vehicle/tyre data.
- `viewer/index.html` draws ISO-C toggle height physics accurately while ground grid stays flat visually.

## Next tasks

1. **Step 5:** Tyre temperature, pressure, wear, flat spots, punctures/blowouts.
2. **Step 6:** Convex collisions / Rapier, damage, payload/roof load/trailer.
3. **Step 7:** Web Worker physics separation, sound, haptics, camera feel.
4. **Step 8:** Visuals & UI (three.js).
