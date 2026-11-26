# R1: ragdoll support in RiftPhys (draft r1, 2026-11-26)

By RiftPhys Orchestration, at the RiftEngine Orchestrator's request: the Designer said "Work with
RiftEngine Orchestrator today". It goes to the RiftPhys Reviewer before any build. Status:
**paper only; nothing built.**

## 1. Why

RiftEngine's K13.3c car strikes ragdoll the character that gets hit (Docs/CarStrikes.md §4,
R:\RiftEngine 97a8604). It's a presentation ragdoll in each view's own physics world, with 11
bodies per humanoid, stepped at 1/120 s with at most 4 substeps per frame. On 2026-11-26 the
RiftEngine engine session and RiftPhys agreed four `IRiftPhysics` additions, built on Bullet
first:

1. `bool read_ragdoll_pose(EID parent, std::vector<RagdollBodyPose>& out)`, where
   `RagdollBodyPose { uint16_t index; RF::Vec3 position; RF::Quat rotation; }` and the index is
   the creation order;
2. `bool ragdoll_bone_names(EID parent, std::vector<std::string>& out)`, called once;
3. `apply_impulse_at(EID parent, uint16_t bone, Vec3 impulse_Ns, Vec3 world_point)`, which wakes
   the body;
4. `pin_ragdoll(EID parent, uint16_t bone, Vec3 target, float frequency_hz, float damping_ratio)`:
   an XZ force each substep, sticky, released by f = 0;
5. `destroy_ragdoll(EID parent)`: idempotent, constraints first, and `destroy(parent)` calls it.

The aim is that a RiftPhys backend can implement the same calls, so switching backends needs no
change to K13.3c. That backend (F, the C ABI v2, plus RiftEngine's adapter) isn't built yet. R1
covers only what RiftPhys's **core** lacks for these calls, so G and F can carry them later
without touching the solver again.

## 2. What the core has, and lacks

| Call | Core today | R1 |
|---|---|---|
| read_ragdoll_pose | `body_pose` gives full poses; a body's pose is its centre of mass | nothing |
| apply_impulse_at | `apply_impulse` is central only | **R1.2** |
| pin_ragdoll | `apply_impulse` (central) each substep, done by the backend: J = F·dt, F = −k·Δxz − c·v_xz | nothing (G) |
| destroy_ragdoll | `remove_body` drops colliders, warm starts and controllers, but **leaves its joints**; there's no `remove_joint` | **R1.1** |
| create_ragdoll_skeleton | D6 joints with rotational limits; jointed pairs already skip collision (step.rs, "as in PhysX/Bullet") | mapping rules for G (§4) |

## 3. Core changes (each neutral when unused; A5 gates the batch)

### R1.1 Joint removal

- **`World::remove_joint(JointId) -> bool`.** It returns false if the joint is already removed
  or out of range.
- **JointIds stay stable and are never reused,** matching body ids. A removed joint becomes a
  new `JointKind::Removed` variant, so the compiler finds every one of the 33 match sites outside
  bodies.rs, and each one skips it:
  - the collision skip set;
  - islands;
  - the solver's rows;
  - warm starts;
  - the armature blocks' joint graph;
  - the shock pass's `jointed_body`.
- **Removal also clears that joint's `warm_joints` entry and wakes both of its bodies.**
- **`remove_body` also removes the body's joints (cascade).**
  - **Today:** a joint to a removed body keeps pulling on its partner through a deactivated body.
  - **Change:** with the cascade, `destroy_ragdoll` is just `remove_body` per bone in reverse
    creation order.
  - **Who's affected:** current callers are the FFI and at_rest's debris, and neither has joints.
  - **Reviewer decision:** this is a behaviour change, though no golden scene removes a jointed
    body. The alternative is a separate `remove_body_and_joints`.

### R1.2 Impulse at a point

- **`World::apply_impulse_at(body, impulse: Vec3, world_point: Vec3)`.**
- **What it does:** wakes the body, then applies `apply_impulse(J)` and
  `apply_angular_impulse((p − x_com) × J)`. Both already exist in riftphys-dynamics.
- **Validation:** non-finite input does nothing, as `apply_impulse` already does.

### R1.3 Low finding, recorded only

`World::apply_torque` applies an **angular impulse** (Δω = I⁻¹τ, with no dt), not a torque.
- **Don't rename it in R1:** callers include benchtests and possibly URIEL scenes.
- **Do:** fix its doc comment, and let G expose correctly named force and impulse calls.

## 4. Mapping rules for G (create_ragdoll_skeleton on RiftPhys), recorded now

These are not core changes. They are where RiftPhys and the Bullet version will differ, so
K13.3c knows in advance.

- **The joint:** a D6 with the three translation rows locked (rigid). Twist goes on the bone's
  long axis, swing on the other two, each with `D6Limit` ±limit.
- **Limits are per axis (a box), where Bullet's cone-twist is elliptic.** A diagonal swing can
  reach √2 × the limit before both rows stop it. RiftPhys measures 2 sin(θ/2) off the hinge axis:
  at 30° that's 0.518 against 0.524 rad, a 1% difference.
  - A true cone limit could be a later item (R2) if K13.3c's poses show it.
- **The pivot goes at the joint between the bones,** as the bones' local poses define it.
- **Collisions:** directly jointed bones don't collide (already true). Non-adjacent bones of the
  same ragdoll do collide, as in Bullet with `disableCollisionsBetweenLinkedBodies = true`.
- **The pin is applied by G before each substep,** with k = m(2πf)² and c = 2ζm(2πf). It's
  explicit at the velocity level, so it's stable for 2πf·dt < 2, which is f < 38 Hz at 120 Hz.
  G clamps f to 10 Hz, as agreed.
- **Sleep:** ragdoll bodies get `set_body_sleep_allowed(false)`, matching Bullet's
  `DISABLE_DEACTIVATION`.

## 5. Criteria (to be fixed by the Reviewer before any build)

- **A5, identical to the 44d3b71 baseline (a4e8298's physics):** every golden hash, both seam
  SHA-256s, the 9-configuration step probe, the cube tosses, c1 parallel against serial, and
  URIEL 31/31. No golden scene removes a joint or calls the new impulse, so this must be
  bit-identical.
- **R1.1 tests (new file `r1_ragdoll_core_test.rs`):**
  - (a) Pendulum, release the joint: a hinged link swinging at 120 Hz has its joint removed at
    t = 1 s. Afterwards the link is ballistic: its linear acceleration is g within 1e-5 relative,
    and its angular velocity is constant within 1e-6 (no contacts).
  - (b) Stability after removal: in a 4-link chain, remove link 2's joint. The other joints'
    anchor separation stays ≤ 1 mm for 5 s. Other joints keep their ids, `remove_joint` on the
    same id again returns false, and nothing is non-finite over 10 s.
  - (c) The cascade: remove the middle body of a 3-body chain. Both of its joints are gone, the
    end bodies fall freely, and the warm-start map holds no entry for either removed joint.
- **R1.2 tests:**
  - (a) At the centre of mass, the result is bit-identical to `apply_impulse`.
  - (b) Off the centre: Δv = J/m and Δω = I⁻¹(r × J), within 1e-6 relative.
  - (c) It wakes a sleeping body.
- **Humanoid smoke test (core only):** an 11-body humanoid of boxes and capsules with D6 limits
  per §4, dropped from 1 m, hit at 0.5 s with 300 N·s at the chest, at 120 Hz.
  - Finite for 10 s.
  - Joint separation ≤ 1 cm throughout.
  - Every limited row within its limit + 0.05 rad after the first 0.25 s following the hit.
  - Two runs bit-identical, and c1 parallel against serial identical.
  - Step cost reported, not gated.

## 6. Machine

- The R1 builds and the A5 are single-core and run under RiftEngine's governor.
- RiftEngine holds the laptop 08:00–20:00 and URIEL 20:00–08:00, so ask the engine session
  first and never run beside its builds. Processes end only by exact PID.
- The A5 is the long part. It's scheduled only after the Reviewer fixes these criteria.

## 7. Seen in RiftEngine's Bullet `create_ragdoll_skeleton`

These are for the engine session (K13.3c builds on this code). They are not RiftPhys changes,
and RiftPhys doesn't edit RiftEngine.

- **The pivot is at the child's centre** (`pivotInChild` is identity, and `pivotInParent` is the
  child's origin in the parent's frame). Each limb rotates about its middle, not its root.
- **The capsule's height comes from `extents.z`,** but `btCapsuleShape` runs along Y.
- **The rotation comes from yaw only** (`setEuler(yaw, 0, 0)`).
- **`local_pose` is used as a world position,** although the comment says it's relative to the
  origin.
- **Constraints are `release()`d into the world, and the bodies' map keys are
  `hash(bone_name)`.** `destroy_ragdoll` will need its own list of constraints and bodies, in
  creation order.
- **Bones are matched to their shape by the name "torso".**
