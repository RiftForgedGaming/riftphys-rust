# RiftPhys as a RiftEngine physics backend

**Status:** r3, 2026-11-15. **The criteria in section 6 are fixed** (the RiftPhys Reviewer
accepted them once r2's two mediums were in the text), and any later change to them is a dated
amendment. Nothing is built yet.
- r1 went to the RiftPhys Reviewer and the RiftEngine Orchestrator.
- r2 folded in the Reviewer's 14 findings on r1.
- r3 folds in the Reviewer's 2 new mediums on r2. Section 9 lists all 16.
- The RiftEngine Orchestrator's agreements are in section 7. It still has the full read of the
  RiftEngine half to do.

**Request (the Designer, 2026-11-15, typed):** "Work with RiftEngine Orchestrator to build an API
for RiftPhys to run inside RiftEngine." The context is the embodied-URIEL world idea: RiftEngine
renders (vision, the sunrise, objects and spaces) and RiftPhys does the physics. The RiftEngine
Orchestrator treats it as URIEL work.

**Relation to the Designer's goal:** this is the first piece of step 3, the game API. That API is
a second surface beside the parity core: RiftForged/RiftEngine's game rules, run exactly, on
RiftPhys dynamics. The Designer's ruling of 2026-11-10 sets the bar: the rules match exactly, the
dynamics match within a tolerance over short horizons (not 1:1 with Bullet), and determinism is
bitwise. Reproducing Bullet's integration error isn't a goal. The parity core stays untouched:
every core change below is neutral by default, with golden hashes bit-identical (A5). Everything
else is new code above `World`.

## 1. What RiftEngine has today (read 2026-11-15, R:\RiftEngine)

- **The interface:** `RF::Physics::IRiftPhysics`
  (`RiftPhysics/RiftPhysics/RiftPhysics/include/RiftPhys/api/IRiftPhysics.hpp`). Bullet sits
  behind it (`BulletPhysics`, `src/api/RiftPhysicsAPI.cpp`), and `AsyncBulletPhysics` forwards to
  it.
- **Bullet's settings:** sequential impulse, 10 iterations, ERP 0.15, gravity (0, −9.81, 0).
  `step_fixed(dt)` calls `stepSimulation(dt × timeScale, 20, 1/120)`.
- **The caller:** RiftWorld's `RiftShard` (production) builds one physics world per 256 m tile.
  It steps the active tiles in parallel, one `std::async` per tile per tick. The engine tick is
  60 Hz by default.
- **Methods in use** (RiftShard, per the RiftEngine Orchestrator; checked against the source):
  - creation: static boxes, heightfields, BVH triangle meshes (voxel chunks), dynamic
    capsule/box/sphere, dynamic voxel compounds, sensor sphere/box/capsule, ragdoll skeletons;
  - destroy, teleport;
  - velocity get and set (linear and angular);
  - local gravity shift and reset, global time scale, central force;
  - raycast and capsule cast with masks;
  - simulation on/off, CCD;
  - sync_to_state;
  - the phase calls (begin_build, end_build, begin_query, end_query) and step_fixed.
- **Also in v1:** consume_contacts, which `RiftPhysicsTest.cpp:120` calls.
- **Not in v1:** rebase_world, apply_voxel_deformation, request_bvh_update,
  set_bvh_rebuild_callback and set_linear_velocity_batch return "unsupported". get_raw_body
  returns nullptr.
- **Frame:** SI metres, +y up, +x forward, left-handed by convention (`Math/Math.hpp`). The
  formulas are the same in either handedness, so the host passes its x, y, z and quaternion
  components unchanged.

## 2. The split

| Side | Owner | What |
|---|---|---|
| RiftPhys | RiftPhys Orchestration | Core changes C1–C6 (neutral by default), the game layer G, the C ABI v2 F, build outputs B |
| RiftEngine | RiftEngine Orchestrator | `RiftPhysBackend : IRiftPhysics` + factory; a generic async wrapper (`MakeAsyncPhysics(std::unique_ptr<IRiftPhysics>)`); a full-rotation pose and full-state sync beside the yaw-only one; `get_raw_body` deprecated; the cargo step in Build.ps1 and build_linux.sh with `RIFT_RIFTPHYS` pinned to a tagged commit; the acceptance tests parameterised over both backends, and the A3 harness |

**Design choice:** the game rules live in RiftPhys (G), not in the C++ adapter. These are the
velocity intents, local gravity, time scale, the tip lock and the materials. That way they're
tested in Rust and are the same for any host, and the C++ adapter stays thin. The yaw ↔
quaternion conversion stays in the C++ adapter, copied from Bullet's adapter.

## 3. Core changes (riftphys-world), each neutral by default

- **C1. Per-world threading.** `World::set_parallel(bool)`, default true (today's behaviour).
  - When false, `run_batch` (solver.rs:21) and both narrowphase `par_iter`s (step.rs:116, 138)
    run on the calling thread and never touch rayon's global pool.
  - RiftEngine creates every world with `parallel = false`: tiles are its parallelism.
  - Level scheduling claims identical results either way (solver.rs:15). A5 tests that on scenes
    whose batches reach `PAR_MIN` (64), comparing within a build only.
  - `BOUNCE_FALLBACKS` and `BOUNCE_LARGEST` (solver.rs:106, 114) are process-wide atomics. They're
    fine for logic, but their counts mix tiles: per-world reporting would need them moved into
    `World`. That's not needed in v1, and it's noted here.
- **C2. Collision groups and masks** (Bullet's rule, so masks mean the same thing):
  - each collider and environment gets `group: u32` and `mask: u32`, both all-ones by default;
  - a pair is tested only if `(a.group & b.mask) != 0 && (b.group & a.mask) != 0`;
  - raycast and capsule sweep gain `mask` and `ignore`, with Bullet's AllFilter group. A hit
    needs `collider.group & mask != 0` **and** `collider.mask != 0`, so a mask-0 collider is never
    hit, as in Bullet.
- **C3. Sensors, split off structurally.** A collider's `sensor` flag defaults to false.
  - Right after the narrowphase, a sensor's contacts go into their own `sensor_events` list and
    never enter `contacts`.
  - So nothing downstream sees them: the solver, the warm start, `contact_loaded`, `constrained`
    and the ballistic choice (step.rs:160-205), islands and sleep, W6's bounce candidates and
    components, the shock pass and the normal flip.
  - `consume_contacts` reads both lists: solid contacts and sensor events, the latter with impulse
    0.
- **C4. Per-body acceleration for the step.** It has two parts:
  - a gravity override, `World::set_body_gravity(id, Option<Vec3>)`, default `None`;
  - a transient extra acceleration, `World::set_body_extra_accel(id, Vec3)`, default zero. The
    game layer sets it per step (central forces as F/m), and the world clears it after the step.
  - A body's acceleration is (its gravity override or the world's) + its extra acceleration.
  - It's read everywhere world gravity is applied today: the force integration (step.rs:61), the
    ballistic average, W6's time of impact and the shock pass. Local gravity and central forces
    are then exact everywhere, bounces included.
  - **Shock ordering with mixed gravity** (step.rs:448 `project_contacts`, solver.rs:968):
    - contacts are grouped by the gravity their pair shares: the world's, or one identical
      override on both bodies (or on the one dynamic body against the static side);
    - each group is ordered along its own up (−g normalised) and freezes the lower body of each
      pair along that up;
    - a pair whose gravity doesn't match gets no shock freeze, only the plain iterations;
    - the extra acceleration doesn't define up (it's transient); only gravity does.
  - With no overrides there's one group, today's, so the step is bit-identical (A5).
  - **Configuration, not carried state:** the gravity override (like the groups, masks, sensor
    flags and restitution threshold below) isn't in `hash_carried` (world.rs:882). So A5's hashes
    can't move just because these settings exist, and a host doing rollback must reapply
    configuration along with the state. The extra acceleration is cleared every step and isn't
    carried either.
- **C5. Per-world restitution threshold.** `World::set_restitution_threshold(v)`. The default is
  today's 1 m/s (neutral); the game layer sets Bullet's 0.2 m/s.
- **C6. Environments:**
  - `add_environment` returns a handle, and `remove_environment(handle)` drops it;
  - a new `TriMeshEnvironment` holds owned vertices and indices, a static pose, material, group
    and mask, and a BVH (median split, built once) for `query_aabb` and rays;
  - the existing `riftphys-collision::Heightfield` gains an optional triangulation mode:
    Bullet's diamond subdivision and `flipQuadEdges`. The default is today's, so it's neutral, and
    the game layer selects Bullet's.
  - **Prerequisite: PARITY_SPEC 3.4c** (sphere–triangle contact behind the plane, and the A → B /
    B → A convention). Both environments go through the triangle narrowphase, where a centre
    behind the plane gets a reversed normal today. C6 isn't used, and A1's heightfield part isn't
    run, until 3.4c is fixed. 3.4c's rule is chosen per environment:
    - heightfields are one-sided, with "up" as the outside;
    - meshes: Bullet's mesh and heightfield shapes are two-sided. The proposal is a two-sided
      rule using the side the centre was on at the start of the step, which is closest to
      Bullet on voxel meshes.
    - If 3.4c's design settles differently, the difference goes under A3's known differences.

## 4. The game layer (G, new code above `World`, in a new `riftphys-game` crate used by the FFI)

One `GameWorld` per RiftEngine tile world, created with `parallel = false`,
`restitution_threshold = 0.2` and the Bullet heightfield triangulation.

- **Entity map:** host `u32` EIDs map to RiftPhys bodies, colliders and environments. A ragdoll's
  bones map to one EID, as the adapter does (section 7, quirk Q2).
- **Step, Bullet's arithmetic exactly** (a rule, so it's matched to the bit):
  - `timeStep = real_dt × time_scale` is computed in f32;
  - `local_time` is an f32 accumulator (btScalar in a default Bullet build): `local_time +=
    timeStep`, `n = (int)(local_time / h)`, `local_time -= n × h`;
  - then n is clamped to 20, so time beyond 20 substeps is dropped, not carried;
  - a time scale ≤ 1e-4 skips the step, as the adapter does;
  - h = 1/120 (f32), as Bullet's `FIXED_DT`.
- **Before the substeps** (once per `step`, as the adapter):
  - each body's pending linear intent is applied: v = (vx, vy if vy > 1 m/s else current vy, vz);
  - then the angular intent;
  - then both are cleared. These are set through `World::set_body_vel` (intents are a reset, as
    in Bullet).
- **Central forces:** the sum of a step's `apply_central_force` calls on a body is passed as C4's
  extra acceleration F/m for every substep of that step. The world clears it after each substep;
  the game layer sets it again before each one. After the step the force is cleared, as Bullet's
  `clearForces`.
- **Local gravity:** C4's gravity override; no impulse emulation.
- **Bodies:**
  - dynamic capsule, box and sphere; static box; sensors (C3); voxel compound (one body, one box
    collider per offset, exact inertia from the boxes);
  - capsule half-height follows RiftEngine's meaning (caps included): the RiftPhys hh is
    halfHeight − radius;
  - ragdoll bones are D6 joints with swing/twist limits on the rotational rows;
  - capsules get the **tip lock**: an **isotropic** body inertia of 1e12 kg·m², so the gyroscopic
    term sees a principal body and does nothing, with sleep off (Bullet's DISABLE_DEACTIVATION).
    Energy diagnostics must exclude tip-locked bodies, since ½·1e12·ω² is meaningless. If A2's
    tip-lock checks fail, a core flag replaces it, as a dated amendment.
- **Materials:** Bullet's per-body friction and restitution become per-pair props.
  - Each creation kind gets a fixed internal `MaterialId` tag (capsule 0.95/0.05, sphere 0/0.05,
    box and static 0.5/0, heightfield 0.5/0, mesh 0.8/0.1, compound 0.85/0.05, bone 0.1/0, as the
    adapter sets them).
  - `set_pair_props` installs every pair with Bullet's rules: friction f₁·f₂ (μs = μk, no
    Stribeck) and restitution r₁·r₂.
- **Simulation off:** `set_simulation_state(false)` freezes a body. It isn't integrated and acts
  as static in contacts.
- **CCD:** speculative contacts are always on; `set_continuous_collision_detection` is recorded
  and changes nothing. A2's fast drop covers tunnelling.
- **Queries:** raycast and capsule cast with mask and ignore (C2), in Bullet's hit format; the
  capsule cast keeps the adapter's 5 cm radius shrink.
- **Contacts:** the last substep's points with negative distance, solid (C3's `contacts`) and
  sensor events, in Bullet's form:
  - a < b, with the normal flipped when swapped;
  - local point on A, applied normal impulse (0 for sensors) and contactIndex;
  - sorted by (a, b, lz).
- **Sync:** the yaw-only `SyncState`, plus the full state (position, quaternion, linear and
  angular velocity), sorted by EID.
- **Bullet's adapter quirks:** reproduced as named flags, all on by default, present in both
  backends (section 7).

## 5. The C ABI v2 (F) and build outputs (B)

- **F, the ABI:** `crates/riftphys-ffi`, ABI version 2, beside v1 (v1 unchanged).
  - **Handles:** opaque world handles; POD structs with `size_bytes` first; every call returns
    `RPhysResult` with last-error text.
  - **Coverage:** one function per `IRiftPhysics` method in v1 (section 1), plus:
    - world create/destroy with parameters (gravity, h, solver iterations, max substeps,
      parallel, restitution threshold, quirk flags);
    - the full-state sync and the step hash.
    The others return `RPHYS_ERR_UNSUPPORTED`. v2's step sets the world's solver iterations (v1's
    `step_ex` ignores them).
  - **Panics:** every `extern "C"` entry wraps its body in `catch_unwind`, since a panic unwinding
    into C++ is undefined behaviour. A panic returns `RPHYS_ERR_PANIC` with its message and
    poisons that world: every later call on it returns `RPHYS_ERR_POISONED`.
  - **Floating-point environment, every build:**
    - each entry saves MXCSR, sets RiftPhys's value (0x1F80: no FTZ/DAZ, round to nearest), and
      restores the host's on exit;
    - debug builds also report a host value that differs.
    - So determinism doesn't depend on what the host or a linked library sets.
  - **Threads:** a world handle isn't thread-safe. Calls on one world must be serialised (the
    async wrapper does it), and different worlds may be stepped on different threads at once.
    Compile-time asserts check that `World` and `GameWorld` are `Send`.
  - **Header:** hand-written, `include/riftphys_v2.h`. Every struct carries `static_assert`s on
    its size and field offsets, so a C++ compile fails on drift. Rust tests assert the same
    numbers. No new crate dependency (no cbindgen).
- **B, build:**
  - **/MT:** the RiftEngine cargo step builds `riftphys_ffi` with
    `CARGO_TARGET_X86_64_PC_WINDOWS_MSVC_RUSTFLAGS="-C target-feature=+crt-static"` into its own
    target directory. RiftPhys's own builds don't change.
  - **System libraries:** the list from `--print native-static-libs` is written to
    `riftphys_v2.libs.txt`, one library per line, for premake and the vcxproj.
  - **CPU flags:** no `target-cpu=native`.
  - **Linux:** a `.a` built in WSL. Toolchains are Windows 1.91.1-msvc and WSL 1.92. Bitwise
    equality across platforms or toolchains isn't claimed.
  - **Release tag:** the tag `RIFT_RIFTPHYS` points to is made and pushed only on the Designer's
    word.

## 6. Criteria (fixed 2026-11-15, r3)

- **A1. RiftEngine acceptance.** All on the RiftPhys backend with the quirk flags on,
  parameterised beside Bullet:
  - `RiftPhysicsTest`'s 4 scenes and 16 checks pass;
  - the `RiftWorldTest` heightfield test (around line 1489) passes, after 3.4c;
  - RiftWorldTest and RiftInstancesTest pass.
- **A2. Game rules exact** (analytic, in Rust):
  - **Velocity intent:** after the applying step, horizontal velocity equals the intent to the
    last bit in free flight. vy is kept unless the intent's vy > 1 m/s, in which case it's that vy.
  - **Step accumulator:** the substep counts over 10 s at time scales 1, 0.5, 0.3 and 0.07, with
    a jittered host dt (seeded), equal Bullet's formula (section 4) exactly, step by step.
  - **Tip lock:**
    - a capsule's orientation changes by ≤ 1e-5 rad over 10 s of contact and pushes;
    - a yaw intent spins it at exactly the set rate (to f32 rounding of the integration) and it
      stays upright.
  - **Local gravity (C4):**
    - free-flight acceleration equals the set vector within 1e-4 relative;
    - free-flight position equals the exact parabola within 1e-5 relative over 1 s;
    - after a reset, the world's gravity applies;
    - a bounce under reversed gravity (off a ceiling) mirrors the same bounce under world gravity
      (off a floor): bounce times and heights equal within 1e-5 relative;
    - a 3-box stack resting on a ceiling under reversed gravity settles like its floor mirror,
      every box's pose within 1e-5 relative over 2 s (C4's shock grouping).
  - **Central force (C4's extra acceleration):** a body under a constant central force follows the
    exact parabola of g + F/m within 1e-5 relative. A bounce under it mirrors the same bounce
    under an equal world gravity within 1e-5 relative.
  - **Time scale:** the free-fall distance at 0.5× over the same host time is 0.25× that at 1×,
    within 1e-4 relative, given A2's substep counts. Bullet's own test allows 0.1 m.
  - **Teleport:** pose set, both velocities zero, the warm start dropped.
  - **Sensors (C3):** a body falling through a sensor follows the exact ballistic path, bit for
    bit against the same fall with no sensor, and a sensor event is reported each substep it
    overlaps.
  - **Masks (C2):** an exhaustive truth table over RiftEngine's 8 layers, plus a mask-0 collider,
    matches Bullet's rule for pairs, rays and sweeps.
  - **Restitution threshold (C5):** at 0.2, an approach at 0.25 m/s bounces and one at 0.15 m/s
    doesn't. At the default 1 m/s, today's behaviour holds (A5).
  - **Fast drop:** a 0.3 m sphere dropped at 50 m/s onto a 0.1 m thick static box doesn't tunnel.
- **A3. Dynamics within tolerance of Bullet** (the same scenes through both backends in
  RiftEngine's harness, h = 1/120, Bullet at its adapter's settings; numbers fixed now):
  - **Free flight, no contact.** The two integrators differ by design: RiftPhys flies free bodies
    on the exact ballistic average (step.rs:213-222), and Bullet is semi-implicit.
    - RiftPhys must match the exact parabola within 1e-5 relative;
    - Bullet's trace must match its semi-implicit closed form within 1e-5 relative (a harness
      check);
    - the residual RiftPhys − Bullet − ½·g·h·t must be ≤ 1 mm over 1 s.
  - **Ordered contact scenes** (the RiftPhysicsTest scenes; a box resting; a box sliding on a
    slope; a capsule walking with intents over the heightfield), at 0.5 s:
    - every body's position within 5 cm, and its velocity within 0.1 m/s + 10% of Bullet's;
    - the sliding box's distance slid within 5% of Bullet's, or 1 cm, whichever is larger;
    - the same reported at 2 s, not gated.
  - **Chaotic scenes** (a voxel compound tumbling to rest; a 6-bone ragdoll dropped), 5 seeded
    starts each. Contact order alone breaks per-body traces, so rest-state metrics are gated
    instead:
    - the mean final COM height within 3 cm of Bullet's;
    - the mean time to rest within 25% or 0.25 s, whichever is larger;
    - the resting face (compound) or pose class (ragdoll: supine, prone or side) equal in at least
      4 of 5 seeds;
    - per-body positions are reported, not gated.
  - **Known differences, reported, not failed:**
    - the integrator (above). Its gameplay face is a jump's apex: semi-implicit's is lower by about
      v_y·h/2, 2 cm at 5 m/s;
    - cone-twist's elliptical swing limit against RiftPhys's per-axis limits;
    - the compound's exact inertia against Bullet's AABB approximation;
    - triangle sidedness, if 3.4c's rule differs from Bullet's two-sided shapes.
    - Rolling friction is listed only if a Bullet trace shows it matters. The adapter gives spheres
      friction 0, so they shouldn't spin up, and both backends should slide.
- **A4. Determinism:**
  - each RiftEngine test scene gives the same per-world step hash over 3 runs, and with 1 tile
    thread against 4;
  - a test host that sets FTZ/DAZ before stepping gets the same hashes (F's MXCSR guard).
- **A5. Parity core unchanged**, with C1–C6 at their defaults:
  - every golden hash bit-identical: `joint_bits`, W6, `distance_bits`, the seam SHA-256, the rigid
    cube tosses, and any heightfield scene's hash;
  - the URIEL library 31 of 31;
  - the stepping probe of the nine URIEL workload configurations unchanged;
  - C1: the 105-brick pyramid and the 240 Hz pile, with `parallel` true and false, are
    bit-identical, release against release and debug against debug (the pile's open
    debug/release difference, 3.9, isn't a C1 failure);
    - **Addition (2026-11-16, the Reviewer):** a 12 × 12 grid of separate bricks with a ball
      dropped on each. The pyramid's contacts chain, so its widest batch is 14 and it never
      reaches the parallel solve; the grid's widest batch is 144.
  - once under `+crt-static`, the golden hashes are unchanged.
- **A6. Build:** the /MT link succeeds with the listed libraries; no `target-cpu=native`; the
  Linux `.a` builds and its tests pass; a deliberate panic in a test entry returns
  `RPHYS_ERR_PANIC` and poisons only that world.
- **Amendment 1 (2026-11-16, after a fail; accepted by the Reviewer): the parabola checks in
  A2.**
  - **The fail:** A2's central-force parabola measured 1.18e-5 relative from a 20 m start
    (against the 1 s displacement). The path is bit-identical to world gravity of g + F/m, and
    world gravity gives the same 1.18e-5 there (7.4e-7 from 10 m), so the error is f32
    accumulation of the position, not C4.
  - **The gate, for both the local-gravity and central-force parabolas:** bit-identity with
    world gravity of the same total acceleration, plus a derived guard
    |err| ≤ steps × ulp(max |pos|).
  - The relative error is reported, not gated, with each test's start height in its comment.
  - "Relative" for a trajectory is against the 1 s displacement, not each step's own (confirmed
    by the Reviewer).

## 6e. Gap: ragdoll teardown and pin (registered 2026-11-26 by RiftPhys Orchestration; with G)

- **From:** RiftEngine's K13.3c car-strike ragdolls (Docs/CarStrikes.md §4, R:\RiftEngine
  97a8604). On 2026-11-26 RiftPhys agreed four `IRiftPhysics` additions; the Bullet versions come
  first, in RiftEngine:
  1. `read_ragdoll_pose`: index-based, full quaternion;
  2. `apply_impulse_at`;
  3. `pin_ragdoll`: horizontal, tuned by frequency (Hz) and damping ratio;
  4. `destroy_ragdoll`: idempotent, also called by `destroy(parent)`.
- **What the RiftPhys backend needs for them:**
  - (1) is there already (full body poses).
  - (2) needs an at-point impulse: `apply_impulse` plus the angular term r × J.
  - (3) is a per-body force each substep, with k = m(2πf)² and c = 2ζm(2πf).
  - (4) needs **joint removal**. `World::remove_body` drops a body's colliders, warm starts and
    controllers, but leaves its joints, and there is no `remove_joint`.
- **Criteria are set with G's spec,** and each new World call goes through the full A5 (it has
  to be neutral when unused).

## 6d. Gap: FIX 1 holds world y (LOW-MEDIUM, registered 2026-11-17 by the RiftPhys Reviewer; with G)

- step.rs's FIX 1 (the terrain grounding snap) zeroes vel.y and restores pos.y in **world y**.
  Under C4's `set_body_gravity`, a body with sideways or upward gravity that's crushed into rigid
  terrain gets the wrong axis held.
- Since PARITY_SPEC 3.4c FIX 1 (i') it fires only on a true crush (penetration ≥ the slop), so
  it's rarer, but not gone.
- **Options, each through the full A5:**
  - (a) use the body's own up (−g normalised, as C4's shock grouping does) for the velocity
    component and the position revert;
  - (b) remove FIX 1. 3.4c makes terrain push and (i') confines FIX 1 to a true crush, so
    removal may well be A5-neutral too.
- Not now: register it, build it with G.

## 6c. Gap: rotation lock (MEDIUM, registered 2026-11-17 by the RiftPhys Reviewer; built with G)

- **Found by** PARITY_SPEC 3.4c's rotation-locked slope test: infinite inertia doesn't lock a
  body's rotation.
  - `World::add_body` (world.rs:771-772) maps a non-finite inertia determinant to
    `inv_inertia_local = None`.
  - `Bodies::add` (dynamics.rs:109-112) then falls back to diag(inv_mass): the loosest rotation,
    not a lock.
  - `MassProps::inertia_inv_local` (mass.rs:55) maps the same input to zero, so the two paths
    disagree.
- **Why it matters for G:** character capsules lock their rotation (finding 12's tip lock).
  IRiftPhysics will likely map Bullet's `setAngularFactor`.
- **The fix, designed before G wires character capsules:**
  - an explicit per-body rotation lock, or an angular factor per axis, applied as zero inverse
    inertia on the locked axes. A new API, neutral by default;
  - `add_body` maps a +inf determinant to zero inverse inertia. Only NaN or ≤ 0 keep today's
    fallback.
    - This changes behaviour only for a scene that passes infinite inertia today. A5 shows
      whether one exists.
- Until then, tests lock rotation with a very large finite inertia (1e9 kg m²).

## 6b. Sweep hit normals (2026-11-16, with PARITY_SPEC 3.4c r4): an FFI v1 behaviour change

- Every `sweep_capsule` hit's normal now points from the hit surface toward the caster.
- Before, T > 0 hits did (point = centre − n·r), but T = 0 (started-overlapping) hits returned
  `collide_shapes`' caster → hit normal, so one call reported opposite directions depending on
  `started_overlapping`. 3.4c's A → B fix had also inverted the environment T = 0 case.
- FFI v1's `rphys_world_capsule_sweep` passes the normal through (ffi lib.rs:1390), so its
  started-overlapping normals reverse.
- Bullet's convex sweep reports the hit normal toward the caster, which is what an
  `IRiftPhysics` capsule cast expects. This is checked again when the G layer wires casts.

## 6a. The C1-C5 build, measured (2026-11-16, with W1.1-W1.3)

**P4 (merged 2026-12-03) changed some of these hashes.** The values below are the pre-P4 record.
The current ones (release):
- `joint_bits` d832647797e5b71f / 08e13037992f77b5;
- `w6_jointed_bits` eec23adca1f947fd / 924ddc0a418548f3;
- W6 scenes 1cd978daa64f5b0b, 75f5412b43fa9cc0, 8f3ab320d4815ae3, 0022c0085558f74e,
  a88414ba7682a6ed, with the 60 Hz pile at 231868cdb0011b7c;
- C1 pyramid d1888e611f904086, pile 8f3ab320d4815ae3, grid unchanged;
- seam JSONL SHA-256: line c57b64a0…, ring 1e5deb91….
- The stepping probe's hashes wait for argref's own rerun.

**A5:** every item bit-identical before (a worktree at a5b2660, eee2217's engine) and after (the
main tree). All release, single-core.
- **Goldens:**
  - `joint_bits` 439c64aa347f97fa / 7fce4ddf51c95ed4;
  - `w6_jointed_bits` eec23adca1f947fd / 5e213f5f9b6fe2c6;
  - `distance_bits` passes;
  - W6 scene hashes 56a889bb6e73d42c, 75f5412b43fa9cc0, 1a15ce00411301fa, 90eac03965c85039,
    a88414ba7682a6ed.
- **Seam JSONL SHA-256:** line 98b5f2e1…, ring b1e4bbad….
- **Cube tosses:** all 570 identical.
- **URIEL library:** 31 of 31.
- **Stepping probe, all nine configurations** (`ARGREF=1`): M1 b2af51831118f8ce, M1b
  ad9dd895b179d9a3, M2 7efd64ab8f8e503e, seams dd517ea641e10ad8, 60eceaa33a9c88a5,
  cad0d86486de7993, 012078b0d5fc85a7, e7775c5dfe848118, b804b8a6a3bf1ddd.
- **World tests:** all 108 earlier world tests pass.
- **C1:** parallel on and off bit-identical, at RAYON_NUM_THREADS 1 and 4:
  - release: grid 9d9eb5fa0ff7a8da, pyramid a8ca66380300002c, pile 1a15ce00411301fa (equal to
    W6's pile golden);
  - debug: grid and pyramid the same; pile d3bdc0fa3f0257cf (3.9's open debug/release
    difference).
- **`+crt-static`:** see below.

**A2 core parts:**
- C2: the mask table, 1,696 cases (pairs, rays and sweeps, mask-0 included).
- C3: a fall through a sensor is bit-identical to one with no sensor; events on every
  overlapping step.
- C4:
  - the ceiling bounce mirrors the floor bounce (difference 0);
  - the 3-box ceiling stack mirrors its floor within 1e-5;
  - the parabolas under amendment 1.
- C5: at 0.2, an approach at 0.25 m/s rebounds at 0.200; 0.15 m/s doesn't bounce; at the
  default, 0.25 m/s doesn't.

- **Reported, not gated, in v1:** the cost per step against Bullet on the A1/A3 scenes. Nothing in
  gameplay uses rigid bodies yet (the RiftEngine Orchestrator: the playable game doesn't link
  RiftPhysics). A cost gate goes to the Designer before anything does.

## 7. Agreed with the RiftEngine side, and its decisions

**Agreed with the RiftEngine Orchestrator, 2026-11-15:**
- consume_contacts is in v1, in Bullet's format and order;
- the dt accumulator (now Bullet's arithmetic exactly);
- a thin adapter with the rules in RiftPhys, and yaw ↔ quaternion copied from Bullet's adapter;
- the quirks below are reproduced for A1. Fixing them is a separate RiftEngine step after A1
  passes, done in both backends at once;
- the A3 harness lives in RiftPhysicsTest on RiftEngine's side (the same scenes through both
  backends, with the full-state sync dumped);
- the pin is made only on the Designer's word.

**Quirks, named flags in both backends, on by default** (the Reviewer: fixing one later is one
switch on each side):
- **Q1:** `yaw_from_basis` returns atan2(fwd.z, fwd.x), which is −yaw for a body created with
  `setRotation(Y, yaw)`.
- **Q2:** ragdoll bones are all reported under the character's EID.
- **Q3:** a ragdoll limb capsule takes `extents.z` as its cylinder height.
- **Q4:** a ragdoll bone's rotation comes from `setEuler(yaw, 0, 0)`.
- Q1 lives in the C++ adapter (both backends share it); Q2–Q4 are game-layer flags on the RiftPhys
  side and C++ flags in BulletPhysics.

## 8. Order

1. Done: the RiftPhys Reviewer accepted the RiftPhys half and the criteria (r3). The RiftEngine
   Orchestrator reads the RiftEngine half in full, and its Reviewer reviews it.
2. RiftPhys:
   - C1–C5 with A5 first, since neutrality is the gate for touching the core;
   - then 3.4c (its own design to the Reviewer), then C6;
   - then G, F and B with A2, A4 and A6;
   - commits only on the Designer's word.
3. RiftEngine: its half, against the v2 header (it can start once the header is fixed).
4. Together: A1 and A3. The report goes to the Designer, and the pin tag is made on their word.
5. Heavy cargo builds are announced to the RiftEngine Orchestrator first: one build at a time,
   single-core, on the shared laptop. Its heat watcher pauses compilers at 92 °C, and idle reads
   about 90 °C.

## 9. The Reviewer's findings on r1 (2026-11-15) and how r2 resolves them

| # | Severity | Finding | r2 |
|---|---|---|---|
| 1 | high | A3's 1 mm free-flight gate can't pass: RiftPhys's exact ballistic average against Bullet's semi-implicit is ½·g·h·t apart (41 mm at 1 s) | Each is checked against its own closed form, and the residual is gated at 1 mm; the jump apex is a known difference (A3) |
| 2 | high | Local gravity as an impulse isn't exact through `set_body_vel` (it resets `last_lin_vel`), and breaks W6's time of impact either way | C4, a core per-body gravity override, neutral by default; A2 checks the parabola and a mirrored bounce |
| 3 | high | E3 sits on the open 3.4c triangle defect; Bullet's triangle shapes are two-sided | 3.4c is a prerequisite of C6 and of A1's heightfield part; sidedness is chosen per environment (C6) |
| 4 | high | Sensors excluded by a list still reach `constrained`, the ballistic choice, islands, sleep and W6 | C3 splits sensor contacts off right after the narrowphase; A2 requires the exact ballistic path |
| 5 | high | FFI safety: panics into C++, header drift, thread safety | catch_unwind, panic error, poisoned world; header static_asserts; serialised calls per world; Send asserts (F) |
| 6 | medium | E1's neutrality is only tested where batches reach 64; the narrowphase too; the atomics | A5 runs the pyramid and the pile with parallel on and off, within a build; C1 covers the narrowphase; the atomics are noted |
| 7 | medium | MXCSR should be guarded in every build | F saves, sets and restores it at every entry; A4 checks a host with FTZ/DAZ |
| 8 | medium | The accumulator is a rule: Bullet uses f32 and drops time past 20 substeps | G matches Bullet's arithmetic and clamp; A2 checks the substep sequences |
| 9 | medium | The heightfield triangulation change isn't neutral | An option in C6, defaulting to today's; heightfield hashes join A5 |
| 10 | medium | Bullet's restitution threshold is 0.2 m/s, W6's is 1 m/s | C5, per world, default 1 m/s; the game sets 0.2; A2 checks it |
| 11 | low | Rolling friction may not be a difference (spheres have friction 0) | Listed only if a Bullet trace shows it (A3) |
| 12 | low | Tip lock: isotropic inertia, sleep off, yaw check, energy diagnostics | G and A2 |
| 13 | low | Bullet's ray and sweep test also needs collider.mask ≠ 0 | C2; the mask-0 case is in A2's table |
| 14 | low | Per-body 5 cm is meaningless in chaotic scenes | A3 gates rest-state metrics over 5 seeds for those; the sliding tolerance is relative |

**The Reviewer's findings on r2 (2026-11-15).** The five highs were confirmed resolved. Two new
mediums came from r2's own changes, and r3 resolves them:

| # | Severity | Finding | r3 |
|---|---|---|---|
| 15 | medium | C4's "up" has no rule for mixed gravity: the shock ordering sorts every contact along one global up, and a body resting on a ceiling has its support above it | C4 groups contacts by shared gravity, orders each group along its own up, and gives mismatched pairs no shock freeze; A2's ceiling stack mirrors the floor stack |
| 16 | medium | Central forces through apply_impulse bring back finding 2's W6 gap: W6's time of impact misses F/m | C4 generalised to a per-body acceleration (gravity override + transient extra acceleration); central forces use it; A2 checks the parabola and a bounce under a central force |

The Reviewer's note, now in C4's text: the settings are configuration, not carried state, so a
rollback host must reapply them.
