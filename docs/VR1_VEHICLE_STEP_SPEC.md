# VR1: rp_vehicle_step, a stateless rigid-body vehicle step (draft r3, 2026-11-26)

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

**Settled with the engine session (2026-11-26):**
- **The tyre model is VR1's implicit impulses, option (a).** VH1's wheel support cites §2 steps
  1–9 as its model, with softness 0 by default.
- **Bounds:** the ceiling, the hard-light barrier and no-fly zones are solid to WorldSpace's
  sweep for the vehicle being stepped, by its class and permits. Step 8 handles them as walls.
- **C8(b)** is VH1's criterion 1b.
- **The engine's step uses DetMath; VR1 uses libm.** The two implementations will each be
  bit-identical across OSes, **but not with each other**. Swapping one for the other is a
  whole-game switch, never a mix of the two inside one session.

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
steer, drive share, brake and handbrake torque, and wheel inertia. (r2: there's no axle field;
step 1 derives it. The def also has `restitution` and `body_friction`, as in D210's
`VehicleDef`.)

## 2. One step (dt = 1/120 s by default; any dt > 0 is valid)

All maths is f32 through glam with `libm`, built with the core's `deterministic` feature
(`glam/scalar-math`). There are no `std` transcendental functions.

**r2 (2026-11-26, from checking D210 against this section):** steps 4–6 are reordered and the
brake moves into the tyre solve (D1 and D2 below). Each of those defects on its own failed C5.
Further changes: the pass order is pinned, the load goes along the suspension axis, the body
capsule is defined, the axle field is dropped, the sub-step rule is fixed, and the gyroscopic
term is stated. Steps 1–9 run once per sub-step.

**0. Sub-steps.** n = ceil(dt·120), h = dt/n. Steps 1–9 run n times with h. These are separate
from step 8's distance sub-steps.

**Frame** (RiftEngine's, left-handed): chassis +x forward, +y up, +z left. Rotations use the
Hamilton `q v q*` (RiftEngine's `QuatRotate`, which is glam's). A positive yaw ψ turns +x toward
+z, which is glam's `from_rotation_y(−ψ)`, so steering is written as vectors, never through
glam's yaw helper.

**1. Steer.** δ_i = input.steer × max_steer_i. Steering is set directly, not rate-limited;
smoothing is the controller's job. At δ the wheel's forward is (cos δ, 0, sin δ) and its axle
is (−sin δ, 0, cos δ), in the chassis frame. When the suspension axis isn't −y, both are
rotated about it. There's no per-wheel axle field.

**2. Wheel casts.**
- Each wheel casts a sphere of its radius from `attach` along the suspension axis, over
  `rest_length + max_travel`.
- The suspension length is L = the hit distance, clamped to [0, rest + travel].
- With no hit: L = rest + travel, and no load.

**3. Suspension.**
- Compression x = rest − L. Its rate is ẋ = (L_prev − L)/dt, using the stored `susp_length`.
- The force is F = max(0, k·x + c·ẋ), with c = damp_compress when ẋ > 0 and damp_rebound
  otherwise.
- That force is the wheel's load Fz. It's applied as an impulse F·h at the contact point,
  **along the suspension axis** (−down, in world). The contact normal sets only the tyre's
  patch frame. A sphere cast's normal at a kerb edge can be near horizontal, and along the
  normal the spring would become a sideways shove.
- At full compression (x = rest), a bump-stop impulse removes the approaching velocity at the
  wheel's contact point, with no bounce.

**4. Drive on the wheel.**
- Driven wheels get torque `throttle × engine_torque × drive_share × direction`. In reverse,
  `reverse_torque` replaces `engine_torque`.
- That torque changes `spin_rate` by T·h / I_w before the solve. This is right as it stands:
  the tyre passes it on as F = T/r up to the grip limit, and past it the wheel spins.
- **The brakes are not applied here** (r2, D1). They are part of step 6's longitudinal row.

**5. Gravity and drag** (r2, D2: they come before the tyre solve).
- Gravity: v += g·h, with g = (0, −9.81, 0). A per-kind or per-world gravity can come through
  the def later.
- Drag: v += −drag·|v|·v·h/m.
- **Why here:** in r1 they came after the solve, so each step's slope component g·sinθ·h was
  integrated before a tyre could cancel it. That's 1.2e-4 m per step, 14 cm in 10 s on 10°,
  even with perfect brakes.

**6. Tyres: impulses, solved implicitly, so they're stable at any speed with no slip state.**
- **Order (r2, pinned):** for pass 0..3, for each loaded wheel in index order: the brake and
  longitudinal row, then the lateral row, then the friction clamp.
- The patch frame comes from the contact normal and step 1's forward and axle, projected onto
  the contact plane.
- **The brake and longitudinal row** (r2, D1: one closed-form row per wheel).
  - B is the brake's angular-impulse budget: (brake_torque·brake + handbrake_torque·handbrake)·h,
    less what this wheel's earlier passes used.
  - **Locked case:** take ω_end = 0. λ drives v_patch·fwd to 0 against the **chassis's**
    effective mass alone. The brake impulse needed is b = |I_w·ω + λ·r|. If b ≤ B, the wheel is
    locked: ω = 0, the brake uses b, and λ stands, subject to the clamp.
  - **Slipping brake:** otherwise the brake gives B toward ω = 0 and never past it. Then the
    coupled row runs: v_s = v_patch·fwd − ω·r, with an effective mass coupling the chassis
    (mass and inertia at the patch) with I_w / r². λ drives v_s toward 0, and the opposite
    torque goes back into ω.
  - With no brake input (B = 0), only the coupled row runs.
  - **Why:** in r1 the brake was a clamp on ω before the solve, so the tyre spun the light wheel
    back up from the chassis every step. With I_w/r² ≈ 9 kg against 1500 kg, the brake could
    remove only the wheel's own angular momentum. A car with two handbraked wheels rolled down
    10° at about 1.2 m/s (v = m·g·sinθ·h·r² / (n·I_w)), and braking near a stop decayed
    exponentially instead of stopping.
- **Lateral:** the patch velocity along the axle, driven toward 0 against the chassis's
  effective mass.
- **The friction clamp:** the accumulated (λ_long, λ_lat) is clamped to the circle
  |λ| ≤ μ·Fz·h, where μ = def.grip × `grip_of(material)`. What's applied is the change from the
  previous accumulated pair. (It's an ellipse only if the two axes get different μ later.)
- What this produces:
  - **Wheel spin:** drive torque above the grip limit makes ω run away.
  - **Lock-up:** brake torque above the grip limit makes ω reach 0 while the car slides.
  - **Drift:** lateral demand above the limit slides.
- **Feel:** optional per-kind softness γ (a compliance added to the effective mass), 0 by
  default. Tuning drift feel is a later item.

**6b. Rolling resistance** (after the solve, as in r1): −rr·Fz·h along each loaded wheel's
forward direction, clamped so it never reverses that wheel's patch velocity.

**7. Integration** (semi-implicit Euler).
- ω is integrated in world space as ω += (R·I·Rᵀ)⁻¹·τ·h, with **no gyroscopic term**
  (ω × Iω is dropped). An explicit gyroscopic term is unstable at high spin.
- Then the position and the quaternion; the quaternion is renormalised.

**8. The body against the world.**
- Until the oriented-box layer exists, the body is the **capsule inscribed in the box**: its
  axis is chassis +x, its radius is min(half.y, half.z), and its half-length is
  half.x − radius.
- It's swept from the old position to the new one with the new rotation, through the world's
  capsule sweep (which takes the capsule's rotation). Sub-steps are at most radius/2 long, so it
  never passes a 0.2 m wall.
- On a hit: move to the hit fraction minus a 1 mm skin. One impulse at the hit point removes
  the normal velocity with restitution e, plus Coulomb friction μ_body. Both are def fields,
  `restitution` (default 0.1) and `body_friction` (default 0.5), as in D210. Then one more
  sweep covers the remaining motion; at most 2 hits per step.
- **From RiftEngine's review V1, matched in D210:**
  - The distance sub-steps are also bounded by the turn: |ω|·half_length·h ≤ radius/2.
  - Each sub-step's end pose is tested with the world's capsule overlap at its new rotation. An
    overlap is pushed out along its normal by the depth plus the 1 mm skin, and the normal
    velocity there is removed as for a hit.
  - So the world interface has three queries: the capsule sweep (with rotation), the capsule
    overlap, and grip.
  - The box's corners outside the capsule may clip a wall. That's drawn, not simulated, until
    the oriented-box layer.
- **Not the step's business** (D210, recorded so VR2 doesn't duplicate it):
  - one-sided bounds are a world answer;
  - car-against-car pairs are found by the host after every car steps, then `pair_impulse`,
    then a positional split;
  - an undriven vehicle is stepped by its caller with handbrake 1.
- Each hit is reported in `out.body_hits`, with its impulse.
- There's no iterative solver, so nothing can push the car into a wall.

**9. Write-back.**
- `spin_angle += spin_rate·dt`, wrapped to (−π, π]. Store `susp_length = L`.
- `out.wheels`: hit, point, normal, load, slip ratio, slip angle and material (for drawing and
  sound).
- **Non-finite values:** if any value goes non-finite, the step leaves `state` unchanged and
  sets an error flag. This is the same guard idea as the rest of RiftPhys.

**The drivetrain (r3, 2026-11-26).** This is the same text as RiftEngine's D210 §2a.7, which
is the text of record. Brinn's words were "real acceleration ... per car". It replaces step 4's
single `engine_torque`.
- **Def:**
  - `drive_wheels` (RWD, FWD or AWD sets each wheel's `drive_share`), `gears[]` (all positive,
    reverse stored positive), `final_drive`;
  - `idle_rpm`, `redline_rpm`, `limiter_rpm`, `shift_up_rpm`, `shift_down_rpm`,
    `shift_seconds`;
  - `peak_torque`, `torque_peak_rpm`, `peak_power`, `idle_torque_frac` (0.6), `engine_inertia`;
  - `cd_a`, `rolling`, `brake_g`, `reverse_top`.
- **State:** `gear` (i8: 0 is neutral, −1 is reverse) and `shift_left` (s). C8(b) still holds.
- **Shifting** is a pure rule at the start of each sub-step:
  - no shift while `shift_left > 0`; `shift_left −= h`, clamped at 0;
  - up at `shift_up_rpm`, down at `shift_down_rpm`;
  - direction −1 selects reverse, and gear 0 with direction +1 selects first.
  - The loader refuses a gearbox where any pair g, g+1 fails
    `shift_up·r_{g+1}/r_g > shift_down` or `shift_down·r_g/r_{g+1} < redline`.
- **rpm** = mean |ω| of the driven wheels × ratio × final × 60/2π, clamped from idle to the
  limiter.
- **The torque curve:** T = min(T_ramp, P_peak/ω) × clamp((limiter − rpm)/100, 0, 1). T_ramp is
  linear from idle_torque_frac·T_peak at idle to T_peak at torque_peak_rpm, then flat.
- **The drive torque** = T × ratio × final × throttle, signed by direction and split by
  `drive_share`. It's 0 while `shift_left > 0`.
- **The engine's inertia:** each driven wheel's inertia in step 6's coupled row is
  I_w + engine_inertia·(ratio·final)² / n_driven, for the gear engaged.
- **Drag and brakes:** step 5's drag coefficient is ½ρ·CdA / k. Brake torque per braked wheel is
  brake_g·m·g_world·r_world / n.
- **Units:** the step works in world metres, converted by the loader (D210 §2a.7's k table).
  `rp_vehicle_step` takes the converted def and never sees k.
- **The single-speed EV case:** agreed with the engine session, and in D210 §2a.7's "electric
  motor" bullet. TD has 4 EVs, and with idle 0 and torque_peak_rpm 0 the rules above would
  divide by zero twice. So:
  - **T_ramp** is T_peak when torque_peak_rpm ≤ idle_rpm;
  - **the power limit** is P_peak / max(ω, 1 rad/s);
  - **idle_rpm 0** is allowed;
  - **one gear:** shifting is skipped, and reverse uses that gear;
  - **the launch** is T_peak × ratio × final, limited by grip.
- **From the Reviewer's look at D210 §2a.7 (r3):**
  - An "ev" gearbox (`gears` empty) is one ratio, 1 × final_drive.
  - The loader refuses idle_rpm 0 for every gearbox except ev.
  - **Reverse** uses first gear's ratio (the EV's only one), signed by direction.
  - **The reverse drive fades** as × clamp((reverse_top − v_back)/(0.05·reverse_top), 0, 1):
    - v_back = −v_chassis·fwd, the backward speed in world units;
    - reverse_top is converted ×k by the loader.
  - Manual and automatic gearboxes both shift by the rule, at the car's own shift points.
  - D210's criterion 12 gains the reverse top within 5%.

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
| C4 | Steady circle, rising speed | Lateral acceleration on 1 s means ≤ μ·g + 2% (μ = grip × material, as in D210 2a.6 #3); past the limit it slides, with no unbounded grip |
| C5 | Handbrake on 10°, grip 1, then grip 0.1 | Grip 1: < 1 cm in 10 s. Grip 0.1 (below tan 10° = 0.176): it slides down |
| C6 | 40 m/s into the 0.2 m wall, at angles from 5° to 90° | Never passes; rebound normal speed = e × incoming within 5%; a body hit reported |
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
