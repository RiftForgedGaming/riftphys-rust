# P4: portable maths, so Windows and Linux step bit-identically

**Status:** draft r2, 2026-11-30 (r2 adds the probe's parity rerun and Coralee's results to 4.4), by RiftPhys Orchestration, for the RiftPhys Reviewer. Nothing is built on master. A probe exists on branch `probe/libm-p4` (worktree `riftphys-libm-probe`, uncommitted).

**Parent:** PRECISION_SPEC P4. Its open condition, "only if decision D2 wants cross-platform determinism", is met: the Designer wants to quote cross-machine determinism to a networking expert and to funders. Confirming D2 is his call.

## 1. The evidence

All of it comes from `riftphys-detcheck` (commit 2913950): 30 checkpoints over the 200-box pile for 10,000 steps, W6's six scenes, the two joint probes and the 570 cube tosses. Release builds, one thread.

| comparison | result |
|---|---|
| laptop Windows (MSVC) against Coralee's PC, the same exe | 30 of 30 identical |
| laptop Linux (WSL, GNU) against Coralee's Linux, the same binary | 30 of 30 identical |
| Linux built with rustc 1.91.1 against Linux with 1.92.0 | 30 of 30 identical: the compiler isn't the cause |
| **Windows against Linux, same CPU, same rustc 1.91.1** | **21 of 30 differ** |
| the probe: Windows against Linux, with the step path on `libm` | **30 of 30 identical** (OVERALL ea6ccaaab6ee49bb) |
| the probe, built in WSL from a URIEL-free 15-crate tarball | 30 of 30 against Windows |

**What differed before the probe:**
- the 200-box pile from step 240;
- the 240 Hz 20-box pile;
- the hinged chain, which has no contacts, so the joints alone are enough;
- the cube tosses.

**What matched:** W6's stack and drone at both rates, the 60 Hz pile, and the jointed-contact probe.

**The cause:** Rust's `f32::atan2`, `acos`, `cos` and `exp` call the platform's C maths library: the UCRT on Windows, glibc on Linux. The two aren't correctly rounded in the same way. glam already avoids this through its `libm` feature (workspace `glam = { features = ["libm"] }`). The engine's own direct calls don't.

## 2. The change

**Tier A, the engine's step path. In scope, done as in the probe.**

| site | now | becomes |
|---|---|---|
| `articulation/src/bodies.rs:491` (hinge angle) | `d.acos()` | `libm::acosf(d)` |
| `bodies.rs:526` (SHAKE turn bound, a constant) | `SHAKE_MAX_TURN.cos()` | `libm::cosf(...)` |
| `bodies.rs:792, 855, 918, 1041` (joint angles) | `v.atan2(w)` | `libm::atan2f(v, w)` |
| `world/src/world/solver.rs:251` (patch point order) | `a.1.atan2(a.0)` | `libm::atan2f(a.1, a.0)` |
| `solver.rs:276` (patch radius) | `x.powi(2)` twice | `dx * dx`, `dy * dy` |
| `solver.rs:445` (Stribeck) | `(-(r).powi(2)).exp()` | `libm::expf(-(r * r))` |
| `world/src/world/world.rs:828` (aero angle of attack) | `cos_a.acos()` | `libm::acosf(cos_a)` |
| `materials/src/materials.rs:312-313` (Stribeck) | `powi(2)`, `t.exp()` | `r * r`, `libm::expf(t)` |
| `aero/src/isa.rs:44` (air density) | `base.powf(exp)` | `libm::powf(base, exp)` (not in the probe) |

**Dependency:** `libm = "0.2"` goes in articulation, world, materials and aero. It's version 0.2.15, already in Cargo.lock through glam, so nothing new is downloaded.

**`powi(2)` becomes `x * x`:** that's exact on every platform and costs nothing. PRECISION_SPEC already recommended it.

**Tier B, `riftphys-uriel`'s scenarios: 25 sites. The Designer's call.**
- **The sites:**
  - drone wind and yaw;
  - the seam's geometry and the torch angles;
  - arm and biped joint read-outs;
  - feature yaw.
- **Why they matter:** they set initial conditions, disturbances and the features a learner sees. A rollout's JSONL and hashes can therefore differ by OS even with Tier A done.
- **Recommendation:** the same swap, landed with Tier A, so argref records again once.
- **The licensing tension:** URIEL is the private tier, and its files are in the public riftphys-rust repo. Whether the change lands here or in argref's copy is the Designer's decision.

**Tier C: out of scope, and why.**
- **`riftphys-reality`, 63 sites:** CMA-ES, analytic references, data conversion, and the Cassie, pendulum and quadrotor model set-ups.
  - These are offline fitting and analysis. Their results are reported, not hashed.
  - A fit run on Linux could land on slightly different parameters. Fits are run on the laptop, so this is noted, not fixed.
- **`riftphys-render` (30), `riftphys-materials/src/vis.rs` (colour) and the bench crates:** not simulation.

## 3. The guard

**The test:** a new world test, `portable_math_guard`, scans Tier A's crates (and Tier B's, if adopted) for platform maths calls. That means `.sin( .cos( .tan( .asin( .acos( .atan( .atan2( .exp( .ln( .log*( .powf( .powi( .sinh( .cosh( .tanh( .sin_cos( .cbrt( .hypot(` and their `f32::`/`f64::` forms, outside `#[cfg(test)]` modules and comments.
- It fails with each file and line it finds.
- An allow-list holds the Tier C files.

**`sqrt` is allowed:** it's correctly rounded by IEEE 754 everywhere.

**Why a test rather than clippy's `disallowed-methods`:** it runs in the normal `cargo test` with no clippy step.

**A second check:** a test that the workspace's glam keeps `features = ["libm"]`.

## 4. Acceptance (set before building)

1. **Cross-OS:** `riftphys-detcheck` gives the same 30 checkpoints on laptop Windows (MSVC, static CRT) and laptop Linux (WSL, GNU, rustc 1.91.1). Coralee's PC gives the same on both systems, with the probe package already on her share.
2. **No regressions:** the world, articulation and materials test suites and the workspace tests pass. Their gates are physical, not hashes. With Tier B, the URIEL library is 31 of 31.
3. **Golden hashes recorded again:** each one gets its before and after value written into PARITY_SPEC and RIFTENGINE_BACKEND_SPEC.
   - The hashes: W6's six, `joint_bits`, `w6_jointed_bits`, the C1 grid/pyramid/pile, the seam JSONL SHA-256s, and the cube tosses.
   - On Windows, the probe moves 24 of the 30 detcheck checkpoints.
   - argref records its stepping-probe hashes again at the bump.
4. **Parity holds**, by the bar set before the rerun (`riftphys-libm-probe/PARITY_RERUN_BAR_2026-11-30.md`):
   - Cassie confirm with the frozen fit: 3.4n's rule, "better", lower on all 6, and the mean within 1% of 43.66;
   - the cubes' compliant held-out figures within ±0.2 / ±0.2° / ±0.01 of 14.0% / 16.9° / 0.28, and D2 against Drake;
   - the fitted parameters compared with 11-27's.
   - **The probe's result (r2, 2026-11-30): met.** Outputs are in `riftphys-parity-data/cassie_results/libm_probe_2026-11-30/`.
     - **Cassie, frozen fit:** RiftPhys 43.65 against MuJoCo 84.73, difference −41.08 (SE 13.51, 95% [−68.09, −16.56]). No worse and better, and lower on 6 of 6. The mean is 0.02% from 43.66, so the frozen fit applies.
     - **Cubes:** the refit's parameters are bit-identical to 11-27's: k 20068.109375, d 2.975994348526001, mu_s 0.6926091313362122, mu_k 0.1851678341627121. Held out it scores 14.0% / 16.9° / 0.28; only the 7th significant digit moves (13.982372 against 13.982374). D2 against Drake holds. The frozen fit applies, and no refit is needed.
     - **Coralee's PC on the probe:** Windows and Linux both give OVERALL ea6ccaaab6ee49bb, the same as the laptop on both systems: 30 of 30, four ways.
5. **Cost:** the 200-box pile's step time on one thread is within 3% of before, as the median of 5 runs. libm is portable code, not the vendor's tuned library.
6. **Not changed:** thread-count invariance (`parallel_replay_test`) still holds, and the 3.9 debug/release difference is reported (open, separate).

## 5. What this does and doesn't let us claim

**Claimed after P4:** on x86-64, Windows (MSVC) and Linux (GNU) step bit-identically, for the scenes `riftphys-detcheck` covers. It holds across the two machines tested, on release builds, at any rayon thread count.

**Not claimed:**
- ARM, or other CPUs beyond the two tested;
- debug against release (3.9 is open);
- builds with `target-cpu=native`, `-ffast-math`-style flags or a different glam feature set;
- scenes outside the check;
- the offline fits in Tier C.

Each of those gets its own measurement before it is quoted.

## 6. Risks

- **Moved goldens:** every consumer that pins hashes records them again, including argref, RiftEngine's backend tests and the URIEL bump list. That's one coordinated bump, not several.
- **libm isn't correctly rounded either.** It's deterministic because it's the same Rust code everywhere, not because it's exact. Its error is within about 1 ulp, the same size as the platform libraries'.
- **A future glam upgrade** that drops or renames the `libm` feature would bring the problem back silently. The guard's second check catches that.

## 7. The ask of the Reviewer

Review sections 2 to 4. In particular:
- whether Tier B lands with Tier A;
- whether any other Tier C site actually feeds a hashed step;
- whether the acceptance bar is right, especially 4's 1% bar and 5's 3% bar.

No code lands on master before the Reviewer's criteria and the Designer's go-ahead.
