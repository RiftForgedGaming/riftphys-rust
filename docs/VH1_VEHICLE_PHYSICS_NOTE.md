# VH1: vehicle physics on RiftPhys (design note, paper only, 2026-11-26)

By RiftPhys Orchestration, at the RiftEngine Orchestrator's request: the Designer said "Work with
RiftEngine Orchestrator today". It's input for VH1's spec (R:\RiftEngine Docs/Vehicles.md), so
that spec can start from a RiftPhys interface instead of Bullet's. **Nothing here is built or
agreed.**

## 1. Where VH1 starts

- **D120 (Vehicles.md §2):** a vehicle is engine movement, a pure function
  `VehicleStep(world space, def, state, input, dt)`. It's kinematic and arcade-tuned, never a
  Bullet body. That gives three guarantees:
  - the same inputs give the same city on every machine;
  - the driver's client predicts its own car and replays from the host's state;
  - a solver can't push a car into a wall.
- **K13.5 (throttle, brake, coast)** is kinematic and predicted today.
- **What Brinn wants next:** car hits that launch and ragdoll, and cars that drive with momentum.
  K13.1b's review also noted that shots pass through cars until VH1's compound shapes.
- **What RiftPhys has:** `riftphys-vehicles`, an MVP.
  - Raycast suspension against a heightfield.
  - **Linear velocity only:** no torque, so no pitch, roll or yaw from the wheels.
  - Each wheel's load is taken as m·g, not its suspension force.
  - No wheel spin state, so no wheel spin or locking.
  - Ground comes only from a heightfield sampler.
  - It's a starting point, not VH1's model.

**The proposal keeps all three D120 guarantees.** It replaces only the inside of `VehicleStep`:
from an arcade blend to a small rigid-body vehicle model that RiftPhys supplies as a **stateless
function**. The car's state stays in `rf.vehicle`, and the world stays the engine's world space.

## 2. Two layers, and which interface each belongs to

### 2a. Deterministic: host and the predicting client. Not `IRiftPhysics`.

`IRiftPhysics` is the per-view presentation world. It sits outside the deterministic simulation
(Vehicles.md §1: "RiftPhysics (Bullet) is outside the deterministic simulation"). The vehicle step
must live inside it, so it gets its own small C ABI call (part of F), **not** an `IRiftPhysics`
method:

```c
// Pure: the same (def, state, input, world answers, dt) give the same bits out. No hidden state.
rp_status rp_vehicle_step(const rp_vehicle_def* def, rp_vehicle_state* state,
                          const rp_drive_input* in, const rp_world_query* world, float dt);

typedef struct {               // all callbacks answered by RiftSpace's world space, deterministic
  void* ctx;
  int  (*shape_cast)(void* ctx, rp_vec3 from, rp_vec3 to, float radius, rp_hit* out); // wheels
  int  (*sweep_capsule)(void* ctx, rp_vec3 from, rp_vec3 to, float radius, float half_len,
                        rp_quat rot, rp_hit* out);                                       // body
  float (*grip_at)(void* ctx, rp_vec3 point);   // D121 material grip (asphalt 1, grass 0.5, ice 0.1)
} rp_world_query;
```

- **No RiftPhys World is involved.** There are no warm starts, sleep state, broadphase or island
  order, so replaying unacknowledged inputs from a host state gives the host's bits.
- **The city geometry stays the engine's.** It's queried through V1's `sweepCapsule` and a wheel
  cast built on the same layers (heightfield, voxels, `ShapeLayer`).
- **`rp_vehicle_state`** goes into `rf.vehicle` in full:
  - pose (position plus a quaternion);
  - linear and angular velocity;
  - per wheel: spin ω and the last suspension length (for the damper);
  - the convert progress.

  Nothing else carries over between steps.

### 2b. Presentation: per-view worlds. These are `IRiftPhysics` additions.

Ragdolls and debris in a view world have to hit the car where the host says it is, and must never
push it.

- `create_kinematic_compound(EID, const std::vector<ShapeDesc>&)`: boxes and capsules in the
  car's frame.
- `set_kinematic_pose(EID, Vec3 pos, Quat rot, Vec3 lin_vel, Vec3 ang_vel)`, called every view
  frame. It carries the velocity too, so a struck ragdoll picks up the car's speed through contact
  as well as through the strike impulse.
- Launching a ragdoll uses the agreed `apply_impulse_at`, plus an optional
  `set_ragdoll_velocity(parent, lin, ang)` that starts every body at the character's velocity at
  the moment of the strike.
- A full rotation readback for vehicles: `sync_to_state` is yaw-only, a known gap.

### 2c. Shots against cars: the world space, not `IRiftPhysics`

- **Where:** shots are host raycasts in `WorldSpace`, so a car's compound shape has to be in a
  layer that `Raycast` sees.
- **What's needed:** moving **oriented** boxes. Cars pitch and roll, but `ShapeLayer` turns about
  the vertical only.
- **RiftPhys can supply:** exact ray-against-box and ray-against-capsule functions, from
  riftphys-query's exact raycasts (`raycast_exact_test`), through the same C ABI. The layer itself
  remains RiftSpace's.

## 3. The vehicle model (inside rp_vehicle_step)

**Chassis:** a 6-DOF rigid body.
- Mass and inertia come from the def: `body` box dimensions plus a mass, or an explicit inertia.
- Integration is semi-implicit Euler at the engine's 1/120 s, with the quaternion renormalised
  every step.

**Wheels:** a sphere cast of the wheel's radius along the suspension axis.
- It's a cast rather than a ray so curbs and edges catch.
- Spring-damper per wheel: F = k·x + c·ẋ, with ẋ from the stored last length. It never pulls
  (F ≥ 0).
- **The wheel's load is that suspension force,** not m·g. Weight transfer (nose dip, body roll)
  comes from this.

**Tyres:**
- Slip ratio κ comes from the wheel's ω against its ground speed, and slip angle α from its
  lateral and longitudinal velocity.
- Forces rise linearly and saturate inside a friction ellipse of μ·Fz·grip (D121's material grip
  times the def's grip).
- A low-speed blend (a relaxation length) avoids the classic stiff-tyre jitter near 0 m/s.

**Drivetrain:**
- Throttle × a torque curve to the driven wheels, plus brake torque and a handbrake on the rear.
- Each wheel spins as I_w·ω̇ = T_drive − T_brake − F_x·r, which gives wheel spin and lock-ups.

**The body against the world:**
- The body capsule is swept with `sweep_capsule` in sub-steps of at most half its radius, which
  is V1's rule, so a 0.2 m wall is never passed.
- On a hit, the normal velocity is removed with restitution e, and tangential friction is applied.
- This is a closed-form response, cache-free, with no iterative solver to push a car into a wall.

**Air and convertible modes:** the same rigid body with lift and drag terms in place of the tyres,
and `hover` as a height-hold controller. These are VH2 detail.

## 4. Vehicle against vehicle, and against characters (the strike)

**Car against car:** V5's host pass stays: candidate pairs in entity-id order, each resolved once
per tick.
- It becomes momentum-correct: J = (1 + e)·v_n / (1/m_a + 1/m_b + angular terms) at the contact
  point, using each car's mass and inertia.
- A pure function, `rp_vehicle_pair_impulse`.

**Car against character (CarStrikes.md):**
- **The mass ratio arrives** (CarStrikes.md line 74, "Mass is not modelled. A mass ratio waits
  for VH1's vehicle masses."). The character's launch velocity is v_c = (1 + e)·m_car/(m_car +
  m_char)·v_n plus the car's tangential carry. The car loses the matching momentum.
- **Host:** the host computes it deterministically as part of the strike.
- **Each view:** each view's presentation ragdoll is started from that velocity (§2b).
- So the launch matches on every machine, and only the tumble is per view.

**Prediction:**
- The owning client predicts its own car, as V2 says.
- Collisions with remote cars are predicted against their interpolated poses, and the host's
  state corrects them, as for walking.
- The pair impulse is host-authoritative.

## 5. Determinism across machines

Windows clients and a Linux host must agree to the bit, as with DetMath.

**On the RiftPhys side:**
- Use glam with `libm` and the core's `deterministic` feature (`glam/scalar-math`), so there's no
  SIMD-dependent rounding between targets.
- Use no `std` transcendental functions: `sin`, `cos`, `atan2` and `sqrt` go through libm, which
  is deterministic across OSes.
- Rust doesn't fuse multiply-adds on its own, so no FMA contraction differences arise.

**What's not proven yet:** RiftPhys's A5 checks bit-identity within one build on Windows, and
parallel against serial. **Windows against Linux hasn't been measured,** so it's a VH1 criterion
(§7).

## 6. RiftPhys work items (proposed, unscheduled)

| Item | What | Layer |
|---|---|---|
| VR1 | riftphys-vehicles v2: §3's model as a stateless `vehicle_step(def, &mut state, input, &dyn WorldQuery, dt)`, replacing the MVP; the MVP stays until VR1's criteria pass | core |
| VR2 | The C ABI for VR1 (`rp_vehicle_step`, `rp_vehicle_pair_impulse`, the ray-against-box and ray-against-capsule functions for §2c) | F |
| VR3 | `IRiftPhysics` presentation additions (§2b); Bullet first in RiftEngine, RiftPhys through G | G |
| VR4 | The cross-OS proof: a recorded drive replayed on Windows and Linux | test |

## 7. Criteria sketch (VH1's spec fixes the real ones)

**Determinism:**
- A 60 s recorded drive (throttle, steering, brake, handbrake, a kerb, a ramp and a wall) replays
  bit-identically in one build.
- **The same drive gives the same state hash on Windows and Linux.**

**Physics:**
- Braking from 30 m/s with grip 1 stops within 10% of v²/(2μg), which is 45.9 m.
- Steady cornering lateral acceleration never exceeds μ·g·grip.
- At rest, the sag is m·g/(n·k) within 2%.
- With the handbrake on a 10° slope with grip 1, the car moves less than 1 cm in 10 s.
- At top speed, the car never passes a 0.2 m wall.

**Prediction:**
- With 150 ms simulated latency, a predicted car corrected by host states differs by no more than
  a stated bound after each correction.

**Cost:** the step's cost per vehicle is reported against V5's 0.5 ms budget for all vehicles.

## 8. The decision this needs

**This changes D120's "kinematic, arcade-tuned"** to "a rigid-body step, still a pure function".
It keeps D120's three guarantees, but it's the Designer's call through the RiftEngine Orchestrator.

**If D120 stays kinematic,** only §2b, §2c and §4's mass ratio apply:
- the presentation kinematic compound;
- the ray-against-box and ray-against-capsule functions;
- a momentum-correct strike from def masses.

That subset is small, and it still gives car hits that launch.
