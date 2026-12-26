# CAR_PHYSICS_BRAIN.md
Build specification for a realistic browser driving game. Give this whole file to the developer or coding agent.

## 0. Rules for the agent
1. **Forces only.** Never set car position, heading or velocity from input. Input moves pedals and steering; physics does the rest.
2. **No scripted outcomes.** No "if hit ramp then flip". Spins, rolls and jumps must emerge from forces and torques.
3. **No ground contact, no tyre force.** Airborne or overturned cars cannot be steered.
4. **No AI or predictive model in the physics loop.** Deterministic equations only.
5. **Data-driven.** Every car, surface and weather value lives in config files, not code.
6. **Test every feature** against section 14 before starting the next.
7. **Be honest about accuracy.** Values here are starting estimates for a generic car, to be tuned and validated. They are not measurements of a real model.

Scenarios cannot all be hand-written. Model each cause once (load, slip, surface, temperature and so on) and combinations follow. The catalogue in section 13 is for testing that they do.

## 1. Conventions
SI units (m, kg, s, N, rad). Display km/h. Body axes: x left, y up, z forward (right-handed, matches three.js). Orientation is a quaternion.

## 2. Reference car (compact rear-wheel-drive sedan)
| Parameter | Value |
|---|---|
| Mass with driver | 1200 kg |
| Inertia pitch / yaw / roll | 1800 / 2000 / 600 kg·m² |
| Wheelbase / track | 2.6 / 1.6 m |
| Centre of mass height | 0.5 m |
| Weight split front / rear | 50 / 50 |
| Wheel radius / inertia | 0.33 m / 1.2 kg·m² |
| Spring / damper per wheel | 35 kN/m / 3600 N·s/m |
| Peak engine torque | 260 Nm at 4500 rpm, limit 6800 |
| Gears / final drive | 3.6, 2.2, 1.5, 1.15, 0.9, R 3.4 / 3.7 |
| Cd / frontal area | 0.32 / 2.2 m² |
| Max road-wheel steer | 35° |

## 3. Simulation loop (fixed step, at least 500 Hz)
1. Sample inputs; move actuators at limited rates.
2. Update environment (wind, water, temperature).
3. For each wheel: find ground contact, height, normal, surface.
4. Suspension force gives normal load Fz.
5. Compute slips, then tyre forces and moments.
6. Solve engine, clutch, gearbox, differential, brakes and wheel spin.
7. Add gravity, aero, collisions.
8. Integrate: `v += F/m·dt`, `ω += I⁻¹(τ − ω×Iω)·dt`, then position and quaternion.
9. Update temperatures, wear, damage.
10. Render by interpolating between the last two physics states.

Stability: solve wheel spin semi-implicitly; put a floor (about 3 m/s) under the slip denominator; add a static-friction state so a parked car does not creep on slopes; cap frame time to avoid runaway catch-up.

## 4. Tyres (most important system)
- Slip ratio: `κ = (ωR − vx) / max(|vx|, v_min)`
- Slip angle: `α = atan2(vy, max(|vx|, v_min))`
- Magic Formula: `F = D·sin(C·atan(Bx − E(Bx − atan(Bx))))`, `D = μ·Fz`
- Start: longitudinal B 12, C 1.65, E 0.3; lateral B 12, C 1.4, E −0.2. Lateral force opposes vy.
- **Load sensitivity:** μ drops as Fz rises, `μ_eff = μ(1 − k(Fz − Fz0))`, k about 1.5e-5 per N.
- **Combined slip:** braking plus cornering share grip. Begin with a friction ellipse; later use Magic Formula weighting functions.
- **Relaxation length σ (0.3–0.5 m):** `dα_lag/dt = (|vx|/σ)(α − α_lag)`. Same for κ.
- **Aligning torque:** `Mz = −trail·Fy`; trail shrinks as the tyre nears its limit, so steering goes light.
- **Camber thrust**, overturning moment, rolling resistance `Fr = Crr·Fz` (Crr 0.010–0.015, rising with speed and low pressure).
- **Vertical tyre spring** (about 200 kN/m) and unsprung wheel mass (35–45 kg), needed for kerbs and rough roads.

Professional tyre models fit many coefficients to measured data (MF-Tyre uses well over 100). If real tyre data exists, load it instead of these values.

## 5. Suspension and chassis
- `Fz = k·x + c·ẋ`, never negative; separate bump and rebound damping; progressive bump stops; droop limit.
- Anti-roll bar: `F = k_arb·(x_left − x_right)`, added to one side and subtracted from the other.
- Contact: several rays or a disc sweep per wheel so kerbs and pothole edges work.
- Camber, toe and caster change with travel.
- Forces act at real contact and mounting points, so squat, dive and roll appear without animation tricks. Roll centres come later.

## 6. Steering
- Ackermann: `cot δ_outer − cot δ_inner = track / wheelbase`.
- Steering rack ratio about 15:1; rate-limit the wheel.
- Self-centring comes from caster and aligning torque.
- Keyboard: speed-sensitive angle limit (an input aid, not a physics change). Wheel: force feedback from front tyre moments. Gamepad: adjustable curve and deadzone.

## 7. Powertrain
- Engine: torque map over rpm and throttle; inertia about 0.15 kg·m²; idle control, rev limiter, engine braking, stall.
- Clutch: torque capacity times pedal engagement, opposing speed difference; can slip and overheat.
- Gearbox: manual (H pattern, sequential) and automatic; shift time with torque interruption; torque converter for true automatics.
- Differential: open, limited-slip, locked. Layouts: FWD, RWD, AWD with centre split.
- Power at wheels about 85% of engine. Thinner air (heat, altitude) reduces naturally aspirated power.
- Electric option: flat torque then constant power, regenerative braking, one gear.
- Fuel use changes mass over time.

## 8. Brakes and driver aids
- Torque per axle with front bias 60–70%; handbrake on rear.
- Disc temperature: `m·c·dT/dt = P_brake − h(v)·A·(T − T_air)`; fade above the pad's window.
- ABS: release and reapply per wheel to hold κ near the peak; pedal pulses.
- Traction control: cut torque when driven wheels exceed target slip.
- Stability control: target yaw rate `r = v·δ / (L + K·v²)`, capped by `μg/v`; brake single wheels to reduce error.
- All aids can be switched off.

## 9. Aerodynamics and wind
- Relative air velocity `v_rel = v_car − v_wind`.
- Drag `½ρ·Cd·A·v_rel²`; lift or downforce per axle; side force and yaw moment applied at the centre of pressure.
- Air density `ρ = p / (287·T)`.
- Wind has a steady part, gusts, shelter behind buildings and bridge exposure.
- Slipstream behind trucks reduces drag; passing them gives a side push.

## 10. Road and surfaces
| Surface | Starting peak μ | Behaviour |
|---|---|---|
| Dry asphalt | 0.9–1.0 | Sharp peak |
| Wet asphalt | 0.5–0.7 | Falls with speed and worn tread |
| Gravel | 0.55 | Grip builds at large slip; material piles ahead |
| Mud | 0.3–0.4 | Sinking, high rolling drag |
| Loose snow | 0.2–0.35 | Ploughing helps braking |
| Ice | 0.1–0.15 | Worst near 0 °C with a water film |

- **Roughness:** generate road height from ISO 8608 spectra, `Gd(n) = Gd(n0)·(n/n0)^−2`, n0 = 0.1 cycles/m; Gd(n0) in 1e-6 m³: class A 16, B 64, C 256, D 1024. Left and right tracks correlate at long wavelengths only.
- **Fine texture** (microtexture) sets μ; **coarse texture** (macrotexture) drains water and matters more at speed. Do not simulate individual stones.
- Features: potholes, speed breakers, kerbs, expansion joints, rumble strips, ruts, camber, banking, gradients, crests, dips, manhole covers, painted lines (slippery when wet), oil, sand, leaves, standing water.
- Each wheel samples its own surface, so split-grip behaviour is automatic.

## 11. Weather, temperature, tyre condition
- **Aquaplaning** onset for a smooth or worn tyre (Horne): `v(km/h) ≈ 6.35·√p(kPa)`, about 94 km/h at 220 kPa. With tread, depend also on water depth, tread depth, width and load. Fade grip progressively.
- **Tyre temperature:** heat from slip power and flexing; cooling by air, road and water. Grip is a curve with an optimum window (compound-specific).
- **Road temperature** follows sun and shade and can be below freezing on bridges first.
- **Pressure** rises with temperature. Low pressure: softer response, more heat and drag. High: smaller contact patch, harsher ride.
- **Wear** from slip energy; lowers wet grip most. Flat spots from lock-up cause vibration.
- **Puncture:** pressure decays; radius, stiffness and grip drop. **Blowout:** sudden, with large drag on that wheel.
- **Visibility** (rain, fog, night, glare) affects the view, not the physics.

## 12. Collisions, damage, payload
- Body uses a convex collision shape; resolve with impulses, restitution about 0.1–0.3, friction on scrape.
- Cars, barriers, poles and kerbs exchange momentum according to mass and stiffness.
- Damage changes parameters: toe and camber errors, leaking radiator then overheating, lost aero, broken suspension, detached wheel.
- Passengers, luggage, roof load and trailer change mass, centre of mass and inertia.

## 13. Scenario catalogue (expected to emerge, not be scripted)
**Longitudinal:** launch with wheelspin; stall; hill start and rollback; gear change jolt; downshift rear lock; engine braking on ice; emergency stop with and without ABS; brake fade downhill; regenerative braking.
**Cornering:** understeer; power oversteer; lift-off oversteer; trail braking; fishtail after overcorrection; spin; handbrake turn; drift; inner wheel spinning on corner exit; banked and off-camber bends.
**Split grip:** braking or accelerating with one side on ice; two wheels on the verge and snapping back; wet painted line mid-corner.
**Vertical:** pothole; speed breaker taken slow and fast; kerb strike; crest goes light; dip bottoms out; jump with pitch in air; landing nose first; washboard vibration.
**Rollover:** tripped by kerb or soft soil; ramp under one side; roof load in a swerve; resting on side or roof with no response to steering.
**Environment:** side gust on bridge; headwind and tailwind; aquaplaning on one or four wheels; cold tyres; overheated tyres; high altitude.
**Faults:** puncture at each corner; blowout at speed; brake failure; stuck throttle; flat battery; damaged steering.
**Low speed:** parking, full lock, creeping, holding on a slope, wheel stuck in a hole, rocking out of mud.

Also sweep combinations automatically: surface × speed × input × load × tyre state. Check for no NaNs, no energy gain while coasting, no jitter at rest, and left/right symmetry.

## 14. Acceptance tests (reference car, dry, warm tyres)
| Test | Plausible range |
|---|---|
| Static load per wheel | about 2940 N |
| 0–100 km/h | 7–10 s |
| 100–0 km/h with ABS | 37–45 m |
| Steady cornering | 0.85–1.0 g |
| Top speed | 190–220 km/h |
| Coast from 100 km/h | slows smoothly |
| Parked on 10% slope with handbrake | no creep |
| Overturned, any input | no driving or steering force |

Also run standard manoeuvres: step steer, constant-radius circle, double lane change. Record telemetry and plot it. To match a real car, use its specifications, tyre data and published or measured tests.

## 15. Feel
The player senses physics only through feedback:
- Camera: driver view with small head movement from acceleration; limited shake from road input.
- Sound: engine from rpm and load, tyre scrub from slip, road noise by surface, wind from air speed, suspension thuds, impacts.
- Haptics: rumble from roughness, ABS pulse, kerbs.
- Instruments: speed, rpm, gear, warning lamps.
- Latency under 50 ms from input to screen.

## 16. Code structure (browser)
TypeScript + three.js. Physics in a Web Worker, separate from rendering. Modules: `tyre`, `suspension`, `powertrain`, `brakes`, `aero`, `surface`, `weather`, `thermal`, `damage`, `collision`, `input`, `audio`, `telemetry`. Use a library (for example Rapier) for world collision; keep vehicle forces in your own code. Same inputs must give same results, for replays and tests.

## 17. Build order
1. Rigid body, suspension, telemetry.
2. Tyres with combined slip and relaxation.
3. Powertrain, brakes, aids, still-air drag; pass section 14.
4. Surfaces, roughness, wind (gusts, lift/downforce, slipstream), water.
5. Temperature, pressure, wear.
6. Collisions, damage, payload.
7. Sound, haptics, camera.
8. Visuals and UI (to be specified later).

## 18. Existing prototype
A single-file three.js prototype ("Contact Patch") has a rigid body, four ray suspensions, simplified Magic Formula tyres, automatic RWD gearbox, ABS, body contact points and global dry/wet/ice. It is untested and lacks most of sections 4–12. Treat it as a sketch.

## 19. References
- H. B. Pacejka, *Tire and Vehicle Dynamics*
- T. Gillespie, *Fundamentals of Vehicle Dynamics*
- W. and D. Milliken, *Race Car Vehicle Dynamics*
- ISO 8608 (road profiles)
- TNO MF-Tyre overview: https://publications.tno.nl/publication/34606988/ORSVMS/schmeitz-2013-mftyre-presentatie.pdf
- MathWorks combined slip wheel: https://www.mathworks.com/help//vdynblks/ref/combinedslipwheel2dof.html
- Hydroplaning and Horne's equation: https://library.ctr.utexas.edu/hostedPDFs/tti/147-1.pdf
