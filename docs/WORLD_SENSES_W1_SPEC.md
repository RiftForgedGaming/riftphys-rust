# World senses W1: contact force, slip and centre of pressure

Status: **r2, accepted 2026-11-16 by the RiftPhys Reviewer; the criteria are fixed.** r1's 8
findings and their resolutions are in §6. After acceptance, one text addition was made at the
Reviewer's request: T5's outcome rule keeps "heavy" unavailable if T5 fails. Nothing is built yet.

Source: argref Specs/Grounded_World_Narration_Spec.md §3.1, verified by the Designer 2026-11-16
(decision 6, "send all, W1 first"), relayed by URIEL Orchestration. The narrator may say a word
only when a measured predicate gates it. W1 unlocks grip, push, heavy and slip, and gives the
data for hit and slam.

## 1. Today (eee2217)

**Normal impulse.** `Contact` (world.rs:148) holds the normal impulse only: `acc_jn`, written
back at solver.rs:1268-1270. That value includes:
- the warm start;
- the iterations;
- the shock-propagation pass (solver.rs:964-993);
- restitution;
- the time-of-impact (TOI) rows.

It does not include the position projection.

**The shock pass.** It freezes the lower body of each pair. Its jn on a light body under a heavy
one is "far larger than a solve with real masses gives", as the comment above solver.rs:920 says.
That is why the warm-start cache stores impulses from before it.

**Friction.** It is solved in two places, and neither is reported:
- per contact, in `acc_jt` ([t1, t2] on the constraint's tangent basis);
- per patch for patch-friction pairs, in `patch_acc` ([t1, t2, torsion]).

For patches, friction is applied once, at the unweighted centroid of the points (solver.rs:602).

**Other gaps.**
- `World::normal_force` always returns 0, because `last_normal_impulse` is only ever zeroed
  (world.rs:611, 705, 813).
- The URIEL protocol (v0.2) carries no contact data. argref's E2 encoder reads
  `last_frame_contacts` in process.

**Sign convention,** kept for every new field: the normal points from A to B. A reported impulse
is the impulse on B; A receives its negative (`apply_contact_impulse`, solver.rs:455).

## 2. Changes

**W1.1, new `Contact` fields.** Every value is per step, in world frame, on B.
- `impulse` keeps its present meaning: the total normal impulse applied, shock pass included.
  This keeps code pinned at eee2217 and FFI v1 `RPhysContactEvent` (ffi lib.rs:1863) unchanged.
- `shock_impulse: f32`: the shock pass's change to this contact's jn (new − old, solver.rs:991).
  It can be negative.
- `Contact::normal_impulse()`, a method returning `(impulse − shock_impulse).max(0)`: the
  physical normal impulse. It covers iterations plus restitution and the TOI rows, which are
  real impulses. This is what every force reading uses: `normal_force`, `contact_force` and the
  protocol's `fn`.
- `tangent_impulse: Vec3`:
  - non-patch contacts: `t1 * acc_jt[2i] + t2 * acc_jt[2i+1]` after the iterations. Friction
    changes only in the warm start and the iterations; the shock, restitution and TOI passes
    are normal-only. Compliant contacts report the same way.
  - patch points: see W1.2.
- `slip: Vec3`: the tangential part of B's velocity relative to A at the contact. It is taken at
  the start-of-step geometry (`ra`, `rb`) with the velocities as they stand after the iterations,
  before the shock pass, restitution and the position projection. That is the slip the friction
  row last solved against, as T3 checks it.
  - Patch points report the patch's slip at its centroid.
- `sliding: bool` (as amended 2026-11-16, amendment 2 below: the clamp **and**
  |slip| ≥ `SLIDING_SLIP` = 1e-3 m/s; the clamp alone is `at_limit`). As first written: the
  friction clamp is active, |jt| ≥ μ_dyn(slip)·jn_iter·(1 − 1e-4), where
  jn_iter is jn after the iterations. Patch points report the patch's clamp state.

**W1.2, patch friction.**
- The patch's sliding impulse is split **equally** over its points. Since Σ(pᵢ − c) = 0, the
  points' forces then reproduce the force and moment the solver actually applied at the
  centroid. Splitting by jn share would move the line of action to the jn-weighted centre and
  misstate the moment whenever the load is uneven.
- Per-point patch friction is an attribution, not a measurement (§3).
- Torsion goes in a new `World::last_frame_patches: Vec<PatchReport>`, with fields
  `{ a_collider, b_collider, centroid, normal, tangent_impulse, torsion_impulse, slip, sliding }`.
  `torsion_impulse` is in N·m·s about the normal, on B.
- Patch friction is opt-in. It is off for every default pair, the biped's Rubber–Concrete
  included.

**W1.3, force readings.**
- `last_normal_impulse[body]` is written at write-back as the sum of `normal_impulse()` over
  every contact the body is on, as A or as B. `normal_force(body, dt)` is that sum divided by dt.
- New `World::contact_force(body, dt) -> Vec3`: the net contact force on the body,
  Σ (n·jn_phys + t) / dt, signed for that body.
- Both are reporting only.

**W1.4, URIEL protocol v0.3 (additive).**
- New optional field `sample.ents[].contacts`. It has one entry per (sensing body, counterpart
  body) pair that touched during the tick:
  ```json
  {"body": "foot_l", "with": {"eid": 0, "body": "ground"},
   "fn": 392.1, "fn_peak": 398.0, "ft": [0.4, 0.0, -1.2],
   "slip": [0.0, 0.0, 0.001], "sliding": false,
   "cop": [0.12, 0.0, 0.05], "pair": ["Rubber", "Concrete"], "n": 4}
  ```
- Contacts between two bodies of the same entity are left out: foot on foot, hand on thigh.
- **Over a control tick:**
  - `fn` and `ft` are means over the tick's physics steps, Σ impulse / tick duration, using
    `normal_impulse()`.
  - `fn_peak` is the largest single-step normal force in the tick, so a one-step landing isn't
    averaged away.
  - `cop` is the mean of the contact points weighted by `normal_impulse()` over all the tick's
    steps, or null if the total is 0.
  - `slip` and `sliding` come from the most-loaded contact of the pair in the tick's last step.
  - `n` counts the contacts with `normal_impulse()` > 0 in the last step. Speculative contacts
    carry 0 and don't count.
- **`with`** names the counterpart:
  - `eid` is its entity id, or null for static scenery and terrain;
  - `body` is its name within that entity, or the scenario's name for scenery ("ground").
- **Declaring sensing bodies:** kinds list them in `meta.kinds[].sensors` with `type: "contact"`
  and `bodies: [names]`.
- **Where it's computed:** in riftphys-uriel, from public `World` state. Nothing in the core
  depends on the protocol.
- **Version:** `PROTOCOL_VERSION` becomes "0.3". v0.2 readers ignore the field.
  docs/URIEL_PROTOCOL.md gets a v0.3 section.

**Not changed:** FFI v1 and ABI 1. The new fields join the ABI v2 contact record in
RIFTENGINE_BACKEND_SPEC section F.

## 3. Limits (stated, not fixed)

- **The position projection's share** of contact load is not reported. On jointed bodies it
  isn't split, so it turns into velocity (step.rs:322-327).
  - At rest it appears small: argref `walk_g0` measures 785.2 N of summed normal force against
    784.8 N of weight on the guided biped stand.
  - Under impacts it may not be small. N4 reports it.
- **The shock pass's share** is reported separately (`shock_impulse`) and left out of every force
  reading. It is a stacking aid, not a force a real solve gives.
- **Patch friction per point** is an equal split of one centroid impulse. It is right in sum
  (force and moment) and an attribution per point.
- **Points are manifold points, not a pressure field.** A box face gives at most 4 points, its
  clipped corners. The CoP is exact for the solve's resultant force and moment, not a pressure
  distribution.
- **The Baumgarte depth bias** is in the normal impulse. At rest it is small but not zero.
- **Slip** is the friction row's relative velocity at the start-of-step geometry after the
  iterations. It is not the end-of-step velocity, which on a jointed body includes the
  projection's correction. "Slip" words should gate on `sliding` plus a speed.
- **`fn` is a tick mean.** Impact words read `fn_peak`, which is still a whole-step mean at 240 Hz
  (4.2 ms). Shorter peaks are not resolved.

## 4. Criteria (fixed before the build)

Every run is single-core, as usual. Tolerances are relative to the analytic value unless stated.

- **N1 neutrality:**
  - every A5 golden hash (RIFTENGINE_BACKEND_SPEC §6, A5) is unchanged;
  - URIEL 31/31 is unchanged;
  - the biped stand, arm and drone step hashes are identical before and after.
  - Contacts are not hashed and none of the new values feeds the simulation, so any change means
    simulated state moved, and that is a fail.
  - `Contact` derives only Copy, Clone and Debug (no Hash, Ord or Eq used in any ordering). FFI v1
    builds its event from named fields and ignores the new ones. Both are checked at build.
- **T1 kinetic:** a 1 kg box slides on a static plane, Concrete on Concrete, starting at 2 m/s, at
  240 Hz. While it slides:
  - |Σ ft| = μ_dyn(slip)·Σ jn_iter / dt within 1%, using the jn the clamp saw;
  - the force direction opposes the slip, cos ≤ −0.999;
  - `sliding` is true.
- **T2 static:** a box rests on a plane tilted to 0.8·atan(μ_s), measured after 1 s.
  - Σ ft = m g sin θ within 1%;
  - Σ fn = m g cos θ within 1%;
  - |slip| < 1e-3 m/s;
  - `sliding` is false.
- **T3 Coulomb:** in T1, T2, T5 and the biped stand, every non-patch contact has
  |jt| ≤ μ_dyn(slip)·jn_iter·(1 + 1e-5) + 1e-6 N·s.
- **T4 patch:** the T1 box with patch friction on.
  - The points' tangent impulses sum to the `PatchReport` impulse within 1e-6 relative.
  - `torsion_impulse` equals `patch_acc[3k+2]` bit for bit.
  - Σ over the points of (pᵢ − x) × tᵢ, plus torsion·n, equals (c − x) × T plus torsion·n within
    1e-6. This is checked both about the centroid and about the body's COM, x.
  - The same scene with a spin of 3 rad/s reports torsion opposing the spin.
- **T5 heavy on light:** a 1000 kg box rests on a 1 kg box on the ground, read after 1 s.
  - The interface `fn` = 1000·g within 1%.
  - The ground contacts' Σ `fn` = 1001·g within 1%.
  - `shock_impulse` is reported, and N4 reports the projection's share.
  - If T5 fails on `normal_impulse()`, the result is reported as a finding against the solver
    (what a real-mass solve gives under a heavy load). Neither the reading nor the tolerance is
    changed to pass.
  - Until that finding is resolved, the narrator's "heavy" word stays unavailable, not merely
    flagged. A word gated on a reading known to be off by more than 1% in the case it exists for
    must not ship. URIEL Orchestration is told with the sha.
- **T6 rolling:** a sphere rolls without slipping, at 5 m/s and ω = v/r, on Concrete.
  - |slip| < 1e-3 m/s and `sliding` is false over 1 s.
  - The same sphere launched spinning backwards reports `sliding` true until it rolls.
- **F1 force readings:**
  - `normal_force(body, dt)·dt` equals Σ `normal_impulse()` over that body's contacts bit for bit,
    in T1, T2, T5 and the biped stand;
  - in the guided stand, the two feet sum to within 0.5% of body weight;
  - `contact_force` equals Σ (n·jn_phys + t) / dt, signed per side.
- **N4 shares (reported, not gated):** in the biped stand, T1's drop onto the plane and T5, report:
  - Σ fn / (m g), the reported weight share;
  - Σ `shock_impulse` / Σ `impulse`.
- **P1 protocol:**
  - v0.2 sample lines still parse under v0.3;
  - v0.3 lines round-trip through serde exactly;
  - argref's `tools/riftphys_to_jsonl.py` passes its test on a v0.3 sample file. argref runs
    that test; I send the file.
- **P2 tick aggregation:** in a biped episode with one push:
  - each entry's `fn`, `fn_peak`, `ft`, `cop` and `n` equal a manual computation over the tick's
    4 physics steps, within 1e-6 relative;
  - `cop` lies inside the sole's footprint whenever `fn` > 0;
  - a foot touching the other foot gets its own entry and never changes the ground entry's
    `pair`.
- **Cost:** reported, not gated. Biped step time with the contacts block on and off.

## 5. Order

1. The Reviewer reviews r2.
2. W1.1–W1.3 build in the same batch as RIFTENGINE_BACKEND_SPEC C1–C5, under the shared A5 run.
   N1 runs once for both.
3. W1.4 and P1–P2 come after, in riftphys-uriel.
4. The sha and the final field names go to URIEL Orchestration for argref's pin. argref's
   contact readers should switch from `impulse` to `normal_impulse()` at that pin. Commit and
   push wait for the Designer's word.
5. Heavy builds are announced to the RiftEngine Orchestrator first. None after 23:00.

## 6. r1 review (RiftPhys Reviewer, 2026-11-16) and resolutions

1. **HIGH: the jn-share patch split misstated the applied moment.** Now an equal split. T4 checks
   force and moment. §3 calls per-point patch friction an attribution.
2. **HIGH: the reported jn included the non-physical shock pass.** `impulse` keeps its old
   meaning for compatibility. `shock_impulse` and `normal_impulse()` were added, and every force
   reading uses the latter. T5 was added. T1 and T3 use the jn the clamp saw.
3. **MEDIUM: slip mixed start-of-step geometry with end-of-step velocity,** and showed the
   projection as jitter. Slip is now the friction row's post-iteration relative velocity at the
   start-of-step geometry. `sliding` was added. T6 was added, and T1 and T2 check `sliding`.
4. **MEDIUM: tick means hid impacts.** `fn_peak` was added and P2 checks it.
5. **MEDIUM: one entry per body mixed counterparts.** Now one entry per (body, counterpart), with
   `with` naming the counterpart and same-entity contacts left out. P2 checks it.
6. **LOW: `n` counted speculative contacts.** It now counts `normal_impulse()` > 0.
7. **LOW: §3 was missing limits.** It now covers the patch attribution, the shock share, the slip
   definition, and the mean against the peak.
8. **LOW: N1's assumptions.** The derives and the FFI v1 conversion were checked and stated
   (Contact: Copy, Clone, Debug only; FFI v1 maps named fields).

## 7. Built and measured (2026-11-16, with RIFTENGINE_BACKEND_SPEC C1-C5)

**N1: met.** Every A5 item is bit-identical before and after (RIFTENGINE_BACKEND_SPEC 6a).

**Amendment 2 (2026-11-16, after a fail; accepted by the Reviewer): `sliding`.**
- **The fail:** T2's resting box had exact totals (friction 5.0419 N, normal 8.4152 N, slip
  2e-10 m/s), but one lightly loaded corner sat at its friction limit (ratio 1.00000).
  Gauss–Seidel saturates a light corner at rest, so "clamp active" was true and T2's "sliding
  false" failed.
- **Now:** `sliding` = the clamp **and** |slip| ≥ `SLIDING_SLIP` (one constant, 1e-3 m/s, the
  same as T2's no-slip bound), on `Contact` and `PatchReport` alike. A new `at_limit` field holds
  the clamp alone. T2 prints the count of `at_limit` contacts (1 of 4).

**Results:**
- **T1:** μ_k·Σjn within 1% while sliding, opposing the slip, `sliding` true.
- **T2:** passes under amendment 2.
- **T3:** passes everywhere.
- **T4:** patch sums, and the moment about the centroid and the COM within 1e-6; the torsion
  opposes the spin.
- **T6:** rolling slip 0.0, not sliding. With back-spin, sliding for 99 steps, then rolling.
- **F1:** bit-exact. The biped stand's feet carry 784.81 N of 784.80 N weight (+0.001%; no
  guide; N4 shock share 0).
- **T5: fails as written; the cause is found.**
  - At 1 s (a 60-step window from 1.0 to 1.25 s), the interface reads 9700.4 N against
    9810.0 N, and the ground 9710.3 N against 9819.8 N.
  - The heavy box's momentum budget closes. The interface's total impulse, shock included, is
    40.876 N·s per step = m·g·dt, and the residual is about 0.001 N·s.
  - The shortfall is the shock pass's share (0.31–0.70 N·s per step, falling). It freezes the
    light box, so that impulse reaches the heavy box only: momentum the solve adds that no real
    force supplies, while a 1000:1 stack settles. It is not the position projection, as first
    reported.
  - It decays. Over 60-step windows ending at 1, 2, 3, 5, 10 and 20 s, the physical interface
    reads −2.95%, −0.07%, −0.01%, then −0.00% of 1000 g, with the shock share the same.
  - At rest, `normal_impulse()` is exact. The reading under-counts only while the shock pass
    props the stack up, which takes about 2 s for 1000:1 at 240 Hz.
  - "Heavy" stays unavailable, per T5's rule, until the Reviewer and the Designer rule on it.

**T5 ruling (the RiftPhys Reviewer, 2026-11-16).**
- T5 stays as registered: read after 1 s. It is recorded as **failed**, a solver finding: a
  1000:1 stack takes about 2 s to settle at 240 Hz, propped meanwhile by shock-pass momentum no
  force supplies (−2.95% in the window ending at 1 s).
- The fix (iterations, or the warm start stored before the shock pass) is a separate solver item,
  not a W1 blocker.

**Pre-registered 2026-11-16, before any run (the Reviewer's proposal; the Designer to see it, as
it conditions a narrator word):**
- **W1.4 settled rule:** a pair's force reading counts as settled when its shock share over the
  tick, Σ`shock_impulse` / Σ`impulse`, is ≤ 0.5%. "Heavy", and any weight word, is spoken only
  from settled readings; otherwise the narrator gives no weight word. The protocol's contacts
  entry gains `shock_share` so the rule can be applied.
- **T5b:** the T5 stack, 0 to 20 s at 240 Hz, in 60-step windows.
  - In every window whose shock share is ≤ 0.5%, the interface and ground read within 1% of
    1000 g and 1001 g.
  - At least one such window must occur before 5 s.
  - If T5b passes, "heavy" is available under the settled rule. T5 stays a recorded fail and an
    open solver item.

**T5b: failed (2026-11-16), recorded in the Reviewer's name, who proposed the pair-local rule.**
- At 0.25 s the ground pair's shock share was 0.15% while it carried 38% of the weight
  (3,761.7 N against 9,819.8): the propping was one contact up, at the interface (61.6%).
- The rule can't see that.

**W1.4 r2 candidate, the island-wide settled rule** (chosen after T5b's run, so the 1000:1 data
can't confirm it):
- A reading is settled when every contact pair in its island has a shock share ≤ 0.5% over the
  window.
- The island is the dynamic bodies connected by contacts and joints. Static, terrain and
  kinematic bodies don't connect it, so one shocked stack doesn't veto readings elsewhere on the
  same terrain.

**T5c, pre-registered before any run, on cases not yet seen:**
- **Cases:**
  - (i) a three-box stack of 1, 100 and 1000 kg, heaviest on top, at 60 Hz;
  - (ii) the 1000:1 pair at 120 Hz;
  - (iii) a 1:1 pair beside a 1000:1 pair on the same ground, at 240 Hz.
- **Criteria:**
  - In every 60-step window, 0–20 s, where the island's largest pair shock share is ≤ 0.5%,
    every pair in the island reads within 1% of its static load: g × the mass above it.
  - Each case has a settled window before 5 s.
  - In (iii), the 1:1 pair has a settled window before the 1000:1 pair does, or by 0.5 s.
- If T5c passes, W1.4 r2 still needs the Designer's sign-off, and "heavy" stays off until then.

**T5c: ran 2026-11-17, out of order, and failed at case (i).**
- It ran inside the A5 world-test sweep (07:41), before the slope diagnostics the Reviewer's
  order put first, because it wasn't marked `#[ignore]`. Its criteria were fixed before the
  run.
- (i) failed: "stack 0 window ending 3.00 s is settled (largest share 0.0000%) but pair 0 reads
  9.81 N against 10800.81".
  - Pair 0, the ground under the 1 kg box, reads exactly that box's own weight. The 100 and
    1000 kg boxes are probably no longer on it (the stack fell or squeezed out). Not diagnosed.
- (ii) and (iii) didn't run: the assert stops at (i).
- **The Reviewer's ruling (2026-11-17):**
  - The out-of-order run counts: its criteria were fixed first. The order deviation is process,
    not integrity.
  - (i) is a **failed case**, not an invalid scenario, unless the diagnosis shows a setup error.
    Three 0.2 m cubes stacked exactly are stable in reality for any masses, so if the stack came
    apart, the physics failed. The ground is a body, so FIX 1 isn't involved. A squeeze-out joins
    T5's shock-pass finding as a solver item.
- **Test defect, fixed after the fail without touching a criterion:**
  - A pair with no contacts read share 0 and so counted as settled. With the upper boxes gone,
    the window passed as settled, and pair 0 read only the 1 kg box's weight: a misleading fail.
  - Now, in any window the test treats as settled, every pair must carry contact. Otherwise it
    fails with "premise broken", plus the box poses.
  - This makes no pass more likely.
  - The test takes the island from the stack as built. **The real W1.4 rule must build the
    island from contacts**, as W1.4 r2 defines it.
- **Structure:** one test per case (`t5c_i_three_stack_60hz`, `t5c_ii_pair_120hz`,
  `t5c_iii_light_beside_heavy_240hz`), so one assert can't hide the others. Each window logs
  every box's pose and which pairs carried contact, for the diagnosis.
- (ii) and (iii) run now with the premise check: pre-registered, unseen and independent of (i).
  "Heavy" stays off.

**T5c results with the premise check (2026-11-17 08:44, one test per case):**
- **(i) fails, a topple.** It's not a setup error: the cubes start touching at y 0.1, 0.3,
  0.5 with no overlap, and pair 0 reads the 1 kg box's weight.
  - By 1.00 s the 100 kg box is at x +0.121, tilted about 14° about z, and the 1000 kg box at
    x +0.218.
  - By 2.00 s both lie on the ground, turned 90°.
  - The 1 kg base stays near x −0.04. It's a symmetry break toward +x under 1100:1 at 60 Hz,
    not a squeeze-out.
  - It's a solver finding beside T5's.
- **(ii) passes.** The 1000:1 pair at 120 Hz first settles in the window ending 3.50 s
  (largest share 0.24%). Every settled window to 20 s reads within 1%, and both pairs carry
  contact throughout.
- **(iii) passes.** At 240 Hz the 1:1 island settles at 0.25 s and the 1000:1 island at 1.50 s
  (0.44%). The light island is first, and every settled window is within 1%.
- So T5c doesn't pass as a whole. "Heavy" stays off. Whether W1.4 r2 can be judged on (ii) and
  (iii), with (i) a solver item, is the Reviewer's ruling, then the Designer's sign-off.

**The Reviewer's ruling on T5c and W1.4 r2 (2026-11-17):**
- (i) is a solver finding beside T5's: a symmetry-break topple at 1100:1 and 60 Hz, starting in
  the first second, with the base staying put. No fix now.
- (i) didn't falsify the rule. While the stack was intact its shares were high (80% at 1 s), so
  the rule correctly withheld readings. After the topple the premise was gone.
- (ii) and (iii) confirm the rule on unseen data, including the boundary that matters: a heavy
  island doesn't veto a light one.
- **W1.4 r2 is ready for the Designer's sign-off, scoped:**
  - confirmed on two-high stacks up to 1000:1 at 120 and 240 Hz;
  - three-high untested, because the solver can't hold 1/100/1000 at 60 Hz.
- **Its conditions:**
  - islands built from contacts;
  - no weight word from a body FIX 1 snapped that step;
  - no word from an island whose shock share exceeds 0.5%.
- "Heavy" stays off until the Designer signs it off.
- **Negative shares, by design:** the shock pass stores shock_impulse = new − old for each
  contact (solver.rs), so it can lower an impulse accumulated earlier. A share can then be
  negative.
  - The rule compares |share|, so a negative share never passes as more settled than zero. This
    makes no pass more likely.
  - The T5c test now does the same.
  - In T5c's data the most negative share was −0.0001%, so no result changes.
- **T5c (iv), pre-registered before any run, to widen the scope to three-high:**
  - a 1, 100, 1000 kg stack, heaviest on top, at 240 Hz;
  - T5c's criteria and premise check.
- **(iv) passes (2026-11-17 08:48).** The stack stays intact and first settles in the window
  ending 2.00 s (largest share 0.45%). Every settled window to 20 s reads within 1%. So W1.4
  r2's confirmed scope is two-high up to 1000:1 at 120 and 240 Hz, and three-high
  (1/100/1000) at 240 Hz. The 60 Hz three-high stack topples (i), a solver item.

**"Heavy": the Designer's rule (2026-11-17).**
- The Designer, verbatim: "Heavy, in terms of maximum motor torque output. A motor that can only
  lift 250 lb should be rated for 150 before anything is heavy. Use the same ratio going up.
  1:0.6".
- So "heavy" is relative to the body's own strength, not an absolute mass or a settled force:
  - each motor's **rated load is 0.6 × its maximum** (250 lb of lift → rated for 150 lb);
  - a load is heavy when lifting it needs **more than 60% of a carrying motor's maximum
    torque**;
  - the same 0.6 ratio applies to every motor, so a stronger body's threshold scales up with
    it.
- **Our reading, not yet confirmed by the Designer** (the Reviewer, 2026-11-17):
  - (1) "holding or lifting": he said "lift". A static hold also needs torque, so it's included
    here, pending his word.
  - (2) "any carrying motor above 0.6 × its maximum" is our aggregation. He named none. The
    alternative would be the limb's combined effort.
  - (3) torque, not weight: since the rule is torque-based, the same load can be heavy in one
    pose and not another, because the lever arm changes the torque. That's likely what "in
    terms of maximum motor torque output" intends.
- **Where the numbers come from:**
  - maximum torque: the actuator's limit. That's the body controller's own torque clamp, a URDF
    joint's `effort`, or, for a riftphys-world velocity-mode D6 drive, `max_impulse` / dt.
    `max_impulse` caps the motor row per step (solver.rs), so it's a torque only at the world's
    step dt (1/240 s at 240 Hz). Position-mode drives don't use it.
  - A motor with no stated maximum (no controller clamp, no URDF `effort`, and not a
    velocity-mode drive) gets no "heavy" word. The rule doesn't apply to it, and no maximum is
    invented (the Reviewer, 2026-11-17).
  - load torque: what the motor needs to hold the load.
  - The body controller (URIEL's) already knows both for its own motors, so this needs no new
    RiftPhys readings unless URIEL asks for them.
- **What this replaces:** "heavy" no longer comes from W1's contact force with the W1.4 r2
  settled rule. W1.4 r2 stays the rule for force words (what a foot or hand feels pressing), and
  the FIX 1 snapped-body guard stays with it.
- **The Designer's second answer (2026-11-17), verbatim:** "I would say based on both since the
  effort to lift is the static friction and the effort to hold it is much easier since an object
  in motion stays in motion. We need to actually applaud the laws of Newton here."
  - So reading (1) is confirmed: lifting and holding both count, and they are judged
    separately.
  - **Lifting:** the motor supplies the weight plus m·a to accelerate the load (Newton's
    second law), plus the joint's own breakaway (static) friction before anything moves. It's
    the higher effort.
  - **Holding**, still or at steady speed: the weight torque **minus** the joint's friction
    capacity, floored at 0 (the Reviewer's correction, 2026-11-17).
    - Gravity acts the whole time, so Newton's first law removes only the acceleration term.
      Holding isn't free.
    - Joint friction opposes the motion about to happen. Lifting, it adds to the motor's load;
      holding, the load is trying to drop, so friction helps. A self-locking gearbox can hold
      with no motor torque.
    - So **lift = W + m·a + friction** and **hold = max(0, W − friction)**: the hold is easier
      by the acceleration term plus twice the friction capacity. Without joint friction, holding
      takes the same torque as lifting at a steady speed.
  - **RiftPhys's joint friction:** each D6 axis has Coulomb friction (`set_d6_damping`'s
    `friction`, N m; a single capacity, no separate static and kinetic values). URDF
    `<dynamics friction>` maps to it. It defaults to 0, so without it hold = W.
  - So an object can be heavy to lift and not heavy to hold. Each phase uses the same test: more
    than 0.6 × the carrying motor's maximum torque.
  - **Felt case, no formula needed:**
    - URIEL's controller knows the torque it actually applies, which already includes weight,
      acceleration and friction. Judge |τ applied| against 0.6 × τ_max per motor.
    - Label the phase from joint speed: starting from rest is lift; |q̇| ≈ 0 under load is hold.
    - The formulas above are needed only if "both" also means predicting for untouched
      objects.
- **The Designer's third answer (2026-11-17), verbatim:** "Predicted, but without training on
  that data until URIEL can properly predict within 10% of the actual weight".
  - So "heavy" is also predicted for objects the body hasn't touched: their weight, through the
    lift and hold formulas above, against 0.6 × the motor's maximum torque.
  - **The gate:** predicted judgements aren't used as training data until URIEL's weight
    predictions are within 10% of the actual weight.
  - The actual weight is the simulation's ground truth, the body's mass × g, which RiftPhys
    knows exactly. So the gate can be checked against it.
  - Felt "heavy" (the measured torque) isn't gated.
  - **Open, for URIEL to propose and the Reviewer to check** (the Designer didn't specify):
    - how "within 10%" is measured: every prediction, a mean, or a share of trials;
    - on which objects: held-out ones, not trained on;
    - whether a gate once passed is re-checked.
  - **What the Reviewer will require of URIEL's proposal (2026-11-17):**
    - pre-registered: the measure, the object set and the threshold are fixed before the
      evaluation run, and not tuned after;
    - held-out objects never seen in training, differing in mass and in at least shape or
      material;
    - no leakage: the predictor never sees the ground-truth mass, or anything derived from it,
      when predicting. Ground truth is for scoring only. Felt readings may train it;
    - URIEL's measure (a share or a mean), with a confidence bound that clears 10% and the
      worst-case error reported beside it;
    - re-checked after every retrain. Predicted judgements leave training again if a re-check
      fails.
- **Still open, for the Designer:** readings (2) and (3) above. (1) is confirmed.

**Terrain readings under FIX 1 (2026-11-17; PARITY_SPEC 3.4c, the FIX 1 item).**
- step.rs's terrain grounding snap (FIX 1) can hold a body with no contact force. A sphere
  resting 2.9 mm above the field at 120 Hz reads 0.000 N, and a 10 m/s landing at 120 Hz reads
  −14.5%.
- Until FIX 1 is fixed, a body's terrain readings (`normal_force`, `contact_force`, its terrain
  contacts' `normal_impulse()`) are untrustworthy in any step where FIX 1 held it.
- `World::grounding_snapped(body)` says so. W1.4 carries it as a per-body `snapped` flag, and
  the narrator gives no weight or force word from a snapped body's terrain readings.
- The landing's terrain-force gate (PARITY_SPEC 3.4c) is a known fail until the fix.
