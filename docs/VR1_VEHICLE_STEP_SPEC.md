# VR1: rp_vehicle_step, a stateless rigid-body vehicle step (draft r1, 2026-11-26)

By RiftPhys Orchestration.
- **Why:** the Designer answered VH1 note §8, relayed by the RiftEngine Orchestrator: "Move to
  full physics asap". D120's kinematic cars are superseded, and cars become rigid bodies.
- **Order:** RiftEngine builds VH1 on Bullet's raycast-vehicle maths first. `rp_vehicle_step`
  goes in behind the same interface once it passes the criteria below and the Windows-Linux
  proof.
- **Status:** paper only, for the RiftPhys Reviewer. The interface names follow RiftPhys's
  proposal to the engine session (2026-11-26) and are **provisional** until the engine session
  settles the header. VR1 is then aligned to it exactly.

**Agreed with the engine session (2026-11-26):**
- The step is stateless, with callbacks into WorldSpace; Bullet's raycast-vehicle maths goes
  behind it first, rebuilt from the state on each call.
- **Body sweep:** a box in the def. Until WorldSpace has an oriented-box layer, the engine
  answers `sweep_body` with V1's capsule along the box's length, inside its half width. The
  interface stays the same either way. VR1's own test world sweeps the box exactly.
- **Direction:** an explicit input. The engine's input layer maps W/S to it.
- **Where it lives:** `RiftPhysics/api`, beside IRiftPhysics. An engine adapter implements
  IVehicleWorld over WorldSpace.
- **`pair_impulse`:** accepted.
- **Material:** `uint16`, widened from the engine's `uint8` on its side.
- **Settled header:** due with VH1's spec, probably on 2026-11-27.

**Update, later on 2026-11-26 (from the engine session, with the decision confirmed):**
- **Where the step lives:** `VehicleStep` is a pure function in RiftSpace (`Space/Vehicle.hpp`).
  It's the engine's own C++ step, not Bullet, and IVehicleWorld becomes WorldSpace's own queries.
- **RiftPhys joins through the C ABI.** `rp_vehicle_step`, behind an adapter with the same
  signature, replaces the engine's step after VR4.
- **Bullet stays presentation only:** the kinematic compound.
- **The scope widened** (the Designer: "including flight and thrust; and hovering (antigrav OR
  mag lev)"). One 6-DOF chassis with a support kind per vehicle:
  - wheels;
  - thrusters plus lift and drag (tilt-engine fliers, and convertibles that drive then take off);
  - hover: a ride-height spring and damper with lateral damping. Antigrav works over any ground;
    maglev only over maglev lanes.
- **Data bounds:** altitude limits, a hard-light barrier and no-fly volumes.

**VR1 stays the wheeled support (§2).** The thruster and hover supports become **VR1b**, specced
against the engine's header once it arrives. They reuse §2's chassis, integration and body sweep:
- **Thrust:** a force at each thruster's mount, along its tilted axis.
- **Lift and drag:** per-kind coefficients.
- **Hover:** §2's suspension with no tyre, plus lateral damping. Maglev answers "no support" off
  its lanes.

## 1. The contract

```
step(def, &mut state, input, &mut world, dt, &mut out)
```

- **Pure:** the same inputs, the same world answers and the same dt give the same bits in
  `state` and `out`.
- **No carried state:** nothing carries over between calls except `state`. There's no RiftPhys
  World, no warm start, no sleep state, no maps and no allocation. Wheel loops run in index order
  with fixed iteration counts.
- **The world** is reached only through `world`: `wheel_cast`, `sweep_body` and `grip_of`. In
  RiftEngine that's WorldSpace (heightfield, voxels, `ShapeLayer`).
- **Where it lives:** a new module in `riftphys-vehicles` (`rigid.rs`). The MVP
  (`VehicleInstance::step_with_host`) is untouched. riftphys-world depends on riftphys-vehicles
  but doesn't call the new module.
- **Exposed** as `rp_vehicle_step` in the C ABI (F), and as
  `MakeRiftPhysVehicleDynamics()->step` on the RiftEngine side.

**State:**
- the chassis centre-of-mass pose (position plus quaternion);
- linear and angular velocity (world frame);
- per wheel: `spin_angle`, `spin_rate`, `susp_length` and `steer`.

**Input:** `throttle` 0..1, `brake` 0..1, `steer` −1..1, `handbrake` 0..1, and `direction` ±1.

**Def** (per kind): mass, inertia diagonal, centre of mass, body half-extents, engine and reverse
torque, grip, drag, rolling resistance, and up to 8 wheels. Each wheel has: attach point,
suspension axis, axle, radius, rest length, travel, k, compression and rebound damping, max
steer, drive share, brake and handbrake torque, and wheel inertia.

## 2. One step (dt = 1/120 s by default; any dt > 0 is valid)

All maths is f32 through glam with `libm`, built with the core's `deterministic` feature
(`glam/scalar-math`). There are no `std` transcendental functions.

**1. Steer.** `steer_i = input.steer × max_steer_i`. Steering is set directly, not
rate-limited. Smoothing is the controller's job.

**2. Wheel casts.**
- Each wheel casts a sphere of its radius from `attach` along the suspension axis, over
  `rest_length + max_travel`.
- The suspension length is L = the hit distance, clamped to [0, rest + travel].
- With no hit: L = rest + travel, and no load.

**3. Suspension.**
- Compression x = rest − L. Its rate is ẋ = (L_prev − L)/dt, using the stored `susp_length`.
- The force is F = max(0, k·x + c·ẋ), with c = damp_compress when ẋ > 0 and damp_rebound
  otherwise.
- That force is the wheel's load Fz. It's applied as an impulse F·dt at the contact point,
  along the contact normal.
- At full compression (x = rest), a bump-stop impulse removes the approaching velocity at the
  wheel's contact point, with no bounce.

**4. Drive and brakes on the wheel.**
- Driven wheels get torque `throttle × engine_torque × drive_share × direction`. In reverse,
  `reverse_torque` replaces `engine_torque`.
- That torque changes `spin_rate` by T·dt / I_w.
- Brake and handbrake torques are a **clamped impulse** toward ω = 0. They never reverse the
  wheel, so a braked wheel locks rather than spinning backwards.

**5. Tyres: impulses, solved implicitly, so they're stable at any speed with no slip state.**
- For each wheel with load, in index order, with 4 passes:
  - The patch frame comes from the contact normal and the steered axle.
  - **Longitudinal:** the slip velocity is v_s = v_patch·fwd − ω·r. Its effective mass couples
    the chassis (mass and inertia at the patch) with the wheel's own inertia (I_w / r²). The
    impulse drives v_s toward 0, and the opposite torque goes back into ω.
  - **Lateral:** the patch velocity along the axle, driven toward 0 against the chassis's
    effective mass.
  - **Friction ellipse:** the accumulated (λ_long, λ_lat) is clamped to
    |λ| ≤ μ·Fz·dt, where μ = def.grip × `grip_of(material)`.
- What this produces:
  - **Wheel spin:** drive torque above the grip limit makes ω run away.
  - **Lock-up:** brake torque above the grip limit makes ω reach 0 while the car slides.
  - **Drift:** lateral demand above the limit slides.
- **Feel:** optional per-kind softness γ (a compliance added to the effective mass), 0 by
  default. Tuning drift feel is a later item.

**6. Gravity, drag and rolling resistance.**
- Gravity: g = (0, −9.81, 0). A per-kind or per-world gravity can come through the def later.
- Drag: −drag·|v|·v.
- Rolling resistance: −rr·Fz along each loaded wheel's forward direction, clamped so it never
  reverses that wheel's patch velocity.

**7. Integration** (semi-implicit Euler). The quaternion is renormalised.

**8. The body against the world.**
- The body box is swept from the old pose to the new one with `sweep_body`, using the new
  rotation. Sub-steps are at most half the smallest half-extent long, so it never passes a
  0.2 m wall.
- On a hit: move to the hit fraction minus a 1 mm skin. One impulse at the hit point removes
  the normal velocity with restitution e (default 0.1), plus Coulomb friction μ_body (default
  0.5). Then one more sweep covers the remaining motion; at most 2 hits per step.
- Each hit is reported in `out.body_hits`, with its impulse.
- There's no iterative solver, so nothing can push the car into a wall.

**9. Write-back.**
- `spin_angle += spin_rate·dt`, wrapped to (−π, π]. Store `susp_length = L`.
- `out.wheels`: hit, point, normal, load, slip ratio, slip angle and material (for drawing and
  sound).
- **Non-finite values:** if any value goes non-finite, the step leaves `state` unchanged and
  sets an error flag. This is the same guard idea as the rest of RiftPhys.

**Car-to-car and the strike** (a second pure function, for the host's V5 pass in entity-id
order):
- `pair_impulse(defA, &mut stateA, defB, &mut stateB, point, normal, e)`: one impulse,
  J = (1 + e)·v_n / (1/m_a + 1/m_b + angular terms), applied to both cars.
- A character uses the same formula with its mass and no angular terms. The resulting velocity
  starts the presentation ragdoll (VH1 note §4).

## 3. Criteria (to be fixed by the Reviewer before any build)

**Test world:** an analytic `IVehicleWorld` in Rust: a flat plane, a 10° slope, a 0.2 m wall,
a 0.12 m kerb, a 3 m ramp, and a material map with grip 1, 0.5 and 0.1. Bodies: a 1200 kg
sedan with 4 wheels, k = 30 kN/m and wheel radius 0.33 m; and a 2000 kg van.

| # | Test | Gate |
|---|---|---|
| C1 | At rest on the flat, 10 s | Each spring's compression equals its static load / k within 2%; drift < 1 mm |
| C2 | Full brake from 30 m/s, grip 1 | Stops within 10% of v²/(2μg) = 45.9 m; the wheels lock (ω = 0) when brake torque exceeds grip |
| C3 | Full throttle from rest, torque above the grip limit | Peak a_x ≤ μ·g·(driven load share) + 5%; wheel spin seen (ω·r > 1.1·v) |
| C4 | Steady circle, rising speed | Lateral acceleration ≤ μ·g + 5%; past the limit it slides, with no unbounded grip |
| C5 | Handbrake on 10°, grip 1, then grip 0.1 | Grip 1: < 1 cm in 10 s. Grip 0.1 (below tan 10° = 0.176): it slides down |
| C6 | 40 m/s into the 0.2 m wall | Never passes; rebound normal speed = e × incoming within 5%; a body hit reported |
| C7 | Coasting on the flat, drag and rr 0, 10 s | Speed lost < 0.5% (no tyre dissipation in a straight line) |
| C8 | A 60 s scripted drive: kerb, ramp, wall, handbrake turn, ice patch | (a) Bit-identical over two runs in one build. (b) **Statelessness:** restart from the state saved at 30 s, then run 30–60 s; bit-identical to the continuous run. (c) No NaN |
| C9 | `pair_impulse` | Momentum conserved within 1e-5 relative; with e = 1 and no angular terms, kinetic energy within 1e-4 |
| C10 | Cost | The release step for a 4-wheel car is ≤ 50 µs on this laptop, reported against V5's 0.5 ms total |
| C11 | Neutrality | The MVP and riftphys-world are untouched: the A5 goldens subset is identical (joint_bits, w6, distance_bits, seams) |
| C12 | Cross-OS (VR4; gates making RiftPhys the default, not VR1 itself) | C8's drive gives the same state hash on Windows and Linux, through RiftEngine's `Tools/det_compare.py` |

C1–C7 are physical sanity checks, not tuning. Tuning (feel, drift, softness) is VH1's work in
RiftEngine with the Designer.

## 4. Machine and order

1. The Reviewer fixes the criteria.
2. The build runs single-core under RiftEngine's governor, in engine hours (08:00–20:00), with
   the engine session's OK.
3. C1–C11 pass. Then VR2 (the C ABI) and VR4 (the cross-OS proof).

R1 (the ragdoll core) keeps its own order.
